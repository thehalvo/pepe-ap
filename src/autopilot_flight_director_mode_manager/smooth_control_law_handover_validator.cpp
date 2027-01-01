#include "smooth_control_law_handover_validator.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>

namespace ap {

namespace {

bool validAttitudeLimits(const HandoverValidationConfig& config) {
    return std::isfinite(config.max_attitude_deviation_deg) && config.max_attitude_deviation_deg >= 0.0 &&
           std::isfinite(config.deviation_rate_limit_deg_per_s) && config.deviation_rate_limit_deg_per_s >= 0.0;
}

HandoverValidationConfig boundedConfig(HandoverValidationConfig config) {
    if (!validAttitudeLimits(config)) return config;
    config.max_attitude_deviation_deg = std::min(config.max_attitude_deviation_deg,
                                                 HandoverValidationConfig::MAX_ATTITUDE_DEVIATION_DEG);
    return config;
}

bool hasFiniteAttitude(const Attitude& attitude) {
    return std::isfinite(attitude.pitch) &&
           std::isfinite(attitude.roll) &&
           std::isfinite(attitude.yaw);
}

}

SmoothControlLawHandoverValidator::SmoothControlLawHandoverValidator(const HandoverValidationConfig& config)
    : config_(boundedConfig(config)),
      handover_in_progress_(false),
      from_mode_(AutopilotMode::NONE),
      to_mode_(AutopilotMode::NONE),
      current_flight_phase_(FlightPhase::CRUISE),
      baseline_attitude_{0.0, 0.0, 0.0},
      current_attitude_{0.0, 0.0, 0.0},
      max_pitch_deviation_(0.0),
      max_roll_deviation_(0.0),
      max_yaw_deviation_(0.0),
      max_deviation_rate_(0.0),
      validation_passed_(false),
      constraint_violated_(false),
      failure_reason_("") {

    // Initialize metrics
    metrics_.total_handovers = 0;
    metrics_.successful_handovers = 0;
    metrics_.failed_handovers = 0;
    metrics_.constraint_violations = 0;
    metrics_.average_handover_duration_ms = 0.0;
    metrics_.max_handover_duration_ms = 0.0;
    metrics_.average_max_pitch_deviation = 0.0;
    metrics_.average_max_roll_deviation = 0.0;
    metrics_.average_max_yaw_deviation = 0.0;
    metrics_.worst_case_pitch_deviation = 0.0;
    metrics_.worst_case_roll_deviation = 0.0;
    metrics_.worst_case_yaw_deviation = 0.0;
}

SmoothControlLawHandoverValidator::~SmoothControlLawHandoverValidator() = default;

StatusCode SmoothControlLawHandoverValidator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Clear any existing state
    handover_in_progress_ = false;
    telemetry_history_.clear();

    // Log initialization
    if (config_.log_detailed_telemetry) {
        std::cout << "SmoothControlLawHandoverValidator initialized with:" << std::endl
                  << "  - Max attitude deviation: " << config_.max_attitude_deviation_deg << "°" << std::endl
                  << "  - Deviation rate limit: " << config_.deviation_rate_limit_deg_per_s << "°/s" << std::endl
                  << "  - Sampling interval: " << config_.sampling_interval.count() << "ms" << std::endl
                  << "  - Max handover duration: " << config_.max_handover_duration.count() << "ms" << std::endl;
    }

    return StatusCode::OK;
}

StatusCode SmoothControlLawHandoverValidator::startHandover(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const Attitude& baseline_attitude,
    FlightPhase flight_phase,
    std::optional<TimePoint> baseline_time) {

    std::lock_guard<std::mutex> lock(mutex_);

    // Check if handover is already in progress
    if (handover_in_progress_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (!validAttitudeLimits(config_)) return StatusCode::ERROR_INVALID_PARAMETER;
    if (!hasFiniteAttitude(baseline_attitude)) {
        return StatusCode::VALIDATION_FAILED;
    }

    // Initialize handover state
    handover_in_progress_ = true;
    from_mode_ = from_mode;
    to_mode_ = to_mode;
    current_flight_phase_ = flight_phase;
    baseline_attitude_ = baseline_attitude;
    current_attitude_ = baseline_attitude;
    handover_start_time_ = std::chrono::steady_clock::now();
    last_update_time_ = handover_start_time_;

    // Reset tracking variables
    max_pitch_deviation_ = 0.0;
    max_roll_deviation_ = 0.0;
    max_yaw_deviation_ = 0.0;
    max_deviation_rate_ = 0.0;
    validation_passed_ = true;
    constraint_violated_ = false;
    failure_reason_.clear();
    telemetry_history_.clear();

    // Log handover start
    if (config_.log_detailed_telemetry) {
        std::cout << "HANDOVER VALIDATION STARTED: "
                  << "Mode " << static_cast<int>(from_mode) << " -> " << static_cast<int>(to_mode)
                  << " (Phase: " << static_cast<int>(flight_phase) << ")"
                  << " Baseline: P=" << baseline_attitude.pitch
                  << "° R=" << baseline_attitude.roll
                  << "° Y=" << baseline_attitude.yaw << "°" << std::endl;
    }

    // Notify callbacks
    notifyHandoverStart();

    // Record initial telemetry point
    AttitudeDeviationData initial_data{};
    initial_data.timestamp = baseline_time.value_or(handover_start_time_);
    initial_data.time_since_start_ms = 0.0;
    telemetry_history_.push_back(initial_data);

    return StatusCode::OK;
}

StatusCode SmoothControlLawHandoverValidator::updateAttitude(
    const Attitude& current_attitude,
    std::optional<std::chrono::steady_clock::time_point> current_time) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!handover_in_progress_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Sensor acquisition times determine rates. Task scheduling latency
    // must neither inflate a measured rate nor extend a handover deadline.
    const auto wall_time = std::chrono::steady_clock::now();
    const auto now = current_time.value_or(wall_time);
    if (std::max(now, wall_time) - handover_start_time_ >= config_.max_handover_duration) {
        failure_reason_ = "Handover timeout exceeded";
        validation_passed_ = false;
        return StatusCode::ERROR_TIMEOUT;
    }

    if (now < telemetry_history_.back().timestamp) {
        validation_passed_ = false;
        failure_reason_ = "Out of order attitude sample";
        return StatusCode::VALIDATION_FAILED;
    }
    const auto elapsed = now - telemetry_history_.front().timestamp;
    const double raw_pitch_difference = current_attitude.pitch - baseline_attitude_.pitch;
    const double raw_roll_difference = current_attitude.roll - baseline_attitude_.roll;
    const double raw_yaw_difference = current_attitude.yaw - baseline_attitude_.yaw;
    if (!hasFiniteAttitude(current_attitude) ||
        !std::isfinite(raw_pitch_difference) ||
        !std::isfinite(raw_roll_difference) ||
        !std::isfinite(raw_yaw_difference)) {
        AttitudeDeviationData invalid_deviation{};
        invalid_deviation.timestamp = now;
        invalid_deviation.constraint_violated = true;
        invalid_deviation.time_since_start_ms =
            std::chrono::duration<double, std::milli>(elapsed).count();

        failure_reason_ = "Invalid attitude sample during handover";
        validation_passed_ = false;
        constraint_violated_ = true;
        violation_time_ = now;
        if (config_.enable_real_time_alerts) {
            notifyConstraintViolation(invalid_deviation);
        }
        return StatusCode::VALIDATION_FAILED;
    }

    // Update current attitude
    current_attitude_ = current_attitude;

    // Calculate deviations
    AttitudeDeviationData deviation = calculateDeviations(current_attitude, baseline_attitude_);
    deviation.timestamp = now;
    deviation.time_since_start_ms = std::chrono::duration<double, std::milli>(elapsed).count();

    // Update maximum deviations
    max_pitch_deviation_ = std::max(max_pitch_deviation_, std::abs(deviation.pitch_deviation));
    max_roll_deviation_ = std::max(max_roll_deviation_, std::abs(deviation.roll_deviation));
    max_yaw_deviation_ = std::max(max_yaw_deviation_, std::abs(deviation.yaw_deviation));

    // Calculate rate of change if we have previous data
    bool violation_notified = false;
    if (!telemetry_history_.empty()) {
        double rate = calculateDeviationRate(deviation, telemetry_history_.back());
        max_deviation_rate_ = std::max(max_deviation_rate_, rate);

        // Check rate limit
        if (rate > config_.deviation_rate_limit_deg_per_s) {
            deviation.constraint_violated = true;
            constraint_violated_ = true;
            validation_passed_ = false;
            failure_reason_ = "Attitude change rate exceeded limit";
            violation_time_ = now;

            if (config_.enable_real_time_alerts) {
                notifyConstraintViolation(deviation);
                violation_notified = true;
            }
        }
    }

    // Check constraint violation
    if (checkConstraintViolation(deviation)) {
        deviation.constraint_violated = true;
        constraint_violated_ = true;
        validation_passed_ = false;
        violation_time_ = now;

        failure_reason_ = "Attitude deviation exceeded the applicable handover limit";

        // Notify callbacks
        if (config_.enable_real_time_alerts && !violation_notified) {
            notifyConstraintViolation(deviation);
        }

        // Log violation
        if (config_.log_detailed_telemetry) {
            std::cout << "CONSTRAINT VIOLATION DETECTED at " << deviation.time_since_start_ms << "ms: "
                      << failure_reason_
                      << " (P=" << deviation.pitch_deviation
                      << "° R=" << deviation.roll_deviation
                      << "° Y=" << deviation.yaw_deviation << "°)" << std::endl;
        }
    }

    // Store telemetry data
    telemetry_history_.push_back(deviation);

    // Update progress
    notifyProgress();

    last_update_time_ = now;

    return constraint_violated_ ? StatusCode::VALIDATION_FAILED : StatusCode::OK;
}

StatusCode SmoothControlLawHandoverValidator::completeHandover() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!handover_in_progress_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(now - handover_start_time_);

    const bool timed_out = now - handover_start_time_ >= config_.max_handover_duration;
    if (timed_out) {
        failure_reason_ = "Handover timeout exceeded";
        validation_passed_ = false;
    }

    // Final validation check
    const bool success = validation_passed_ && !constraint_violated_ && !timed_out;
    last_update_time_ = now;

    // Update metrics
    updateMetrics(success);

    // Log completion
    if (config_.log_detailed_telemetry) {
        std::cout << "HANDOVER VALIDATION COMPLETED: "
                  << (success ? "SUCCESS" : "FAILED")
                  << " Duration: " << duration.count() << "ms"
                  << " Max deviations: P=" << max_pitch_deviation_
                  << "° R=" << max_roll_deviation_
                  << "° Y=" << max_yaw_deviation_ << "°";

        if (!success) {
            std::cout << " Reason: " << failure_reason_;
        }
        std::cout << std::endl;
    }

    // Notify callbacks
    notifyHandoverComplete(success);

    // Reset state
    handover_in_progress_ = false;

    if (timed_out) return StatusCode::ERROR_TIMEOUT;
    return success ? StatusCode::OK : StatusCode::VALIDATION_FAILED;
}

StatusCode SmoothControlLawHandoverValidator::abortHandover(const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!handover_in_progress_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    validation_passed_ = false;
    failure_reason_ = "Handover aborted: " + reason;

    // Update metrics
    updateMetrics(false);

    // Log abort
    if (config_.log_detailed_telemetry) {
        std::cout << "HANDOVER VALIDATION ABORTED: " << reason << std::endl;
    }

    // Notify callbacks
    notifyHandoverComplete(false);

    // Reset state
    handover_in_progress_ = false;

    return StatusCode::OK;
}

bool SmoothControlLawHandoverValidator::isHandoverInProgress() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return handover_in_progress_;
}

double SmoothControlLawHandoverValidator::getHandoverProgress() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!handover_in_progress_) {
        return 0.0;
    }

    auto elapsed = std::chrono::steady_clock::now() - handover_start_time_;
    double progress = 0.0;
    if (config_.max_handover_duration.count() > 0) {
        progress = std::chrono::duration<double, std::milli>(elapsed).count() * 100.0 /
                   static_cast<double>(config_.max_handover_duration.count());
    }

    return std::clamp(progress, 0.0, 100.0);
}

bool SmoothControlLawHandoverValidator::getCurrentMaxDeviations(
    double& pitch_dev, double& roll_dev, double& yaw_dev) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!handover_in_progress_) {
        return false;
    }

    pitch_dev = max_pitch_deviation_;
    roll_dev = max_roll_deviation_;
    yaw_dev = max_yaw_deviation_;

    return true;
}

AttitudeDeviationData SmoothControlLawHandoverValidator::getCurrentDeviationData() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!handover_in_progress_ || telemetry_history_.empty()) {
        return AttitudeDeviationData{};
    }

    return telemetry_history_.back();
}

std::vector<AttitudeDeviationData> SmoothControlLawHandoverValidator::getTelemetryHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return telemetry_history_;
}

HandoverValidationMetrics SmoothControlLawHandoverValidator::getValidationMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

AttitudeDeviationData SmoothControlLawHandoverValidator::predictFutureDeviation(
    std::chrono::milliseconds prediction_horizon_ms) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!handover_in_progress_ || telemetry_history_.size() < 2) {
        return AttitudeDeviationData{};
    }

    // Get recent deviation rate
    const auto& current = telemetry_history_.back();
    const auto& previous = telemetry_history_[telemetry_history_.size() - 2];

    double time_diff_s = (current.time_since_start_ms - previous.time_since_start_ms) / 1000.0;
    if (time_diff_s <= 0) {
        return current; // No valid rate data
    }

    double pitch_rate = (current.pitch_deviation - previous.pitch_deviation) / time_diff_s;
    double roll_rate = (current.roll_deviation - previous.roll_deviation) / time_diff_s;
    double yaw_rate = (current.yaw_deviation - previous.yaw_deviation) / time_diff_s;

    // Predict future deviations
    double prediction_s = prediction_horizon_ms.count() / 1000.0;
    AttitudeDeviationData predicted = current;
    predicted.pitch_deviation += pitch_rate * prediction_s;
    predicted.roll_deviation += roll_rate * prediction_s;
    predicted.yaw_deviation += yaw_rate * prediction_s;
    predicted.time_since_start_ms += prediction_horizon_ms.count();

    // Check predicted constraint violation
    predicted.constraint_violated = checkConstraintViolation(predicted);

    // Calculate total deviation
    predicted.total_deviation = std::sqrt(
        predicted.pitch_deviation * predicted.pitch_deviation +
        predicted.roll_deviation * predicted.roll_deviation +
        predicted.yaw_deviation * predicted.yaw_deviation);

    return predicted;
}

void SmoothControlLawHandoverValidator::registerHandoverStartCallback(HandoverStartCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    start_callbacks_.push_back(callback);
}

void SmoothControlLawHandoverValidator::registerHandoverCompleteCallback(HandoverCompleteCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    complete_callbacks_.push_back(callback);
}

void SmoothControlLawHandoverValidator::registerConstraintViolationCallback(ConstraintViolationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callbacks_.push_back(callback);
}

void SmoothControlLawHandoverValidator::registerHandoverProgressCallback(HandoverProgressCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    progress_callbacks_.push_back(callback);
}

StatusCode SmoothControlLawHandoverValidator::updateConfiguration(const HandoverValidationConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (handover_in_progress_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (!validAttitudeLimits(config)) return StatusCode::ERROR_INVALID_PARAMETER;
    config_ = boundedConfig(config);
    return StatusCode::OK;
}

std::chrono::milliseconds SmoothControlLawHandoverValidator::getMaxHandoverDuration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_.max_handover_duration;
}

StatusCode SmoothControlLawHandoverValidator::resetMetrics() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (handover_in_progress_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    metrics_ = HandoverValidationMetrics{};
    return StatusCode::OK;
}

std::string SmoothControlLawHandoverValidator::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream report;
    report << std::fixed << std::setprecision(2);

    report << "=== Smooth Control Law Handover Validation Report ===" << std::endl;
    report << "DO-178C Section 2.1 Compliance: Mode Transition Attitude Constraints" << std::endl;
    report << std::endl;

    report << "Summary Statistics:" << std::endl;
    report << "  - Total handovers: " << metrics_.total_handovers << std::endl;
    report << "  - Successful: " << metrics_.successful_handovers
           << " (" << (metrics_.total_handovers > 0 ?
                      100.0 * metrics_.successful_handovers / metrics_.total_handovers : 0.0) << "%)" << std::endl;
    report << "  - Failed: " << metrics_.failed_handovers << std::endl;
    report << "  - Constraint violations: " << metrics_.constraint_violations << std::endl;
    report << std::endl;

    report << "Performance Metrics:" << std::endl;
    report << "  - Average handover duration: " << metrics_.average_handover_duration_ms << " ms" << std::endl;
    report << "  - Maximum handover duration: " << metrics_.max_handover_duration_ms << " ms" << std::endl;
    report << std::endl;

    report << "Attitude Deviation Statistics:" << std::endl;
    report << "  - Average max pitch deviation: " << metrics_.average_max_pitch_deviation << "°" << std::endl;
    report << "  - Average max roll deviation: " << metrics_.average_max_roll_deviation << "°" << std::endl;
    report << "  - Average max yaw deviation: " << metrics_.average_max_yaw_deviation << "°" << std::endl;
    report << "  - Worst-case pitch deviation: " << metrics_.worst_case_pitch_deviation << "°" << std::endl;
    report << "  - Worst-case roll deviation: " << metrics_.worst_case_roll_deviation << "°" << std::endl;
    report << "  - Worst-case yaw deviation: " << metrics_.worst_case_yaw_deviation << "°" << std::endl;
    report << std::endl;

    report << "Mode Transition Analysis:" << std::endl;
    for (const auto& [transition, count] : metrics_.transition_counts) {
        auto failures = metrics_.transition_failures.count(transition) > 0 ?
                       metrics_.transition_failures.at(transition) : 0;
        double success_rate = count > 0 ? 100.0 * (count - failures) / count : 100.0;

        report << "  - Mode " << static_cast<int>(transition.first)
               << " -> " << static_cast<int>(transition.second)
               << ": " << count << " attempts, "
               << success_rate << "% success rate" << std::endl;
    }
    report << std::endl;

    report << "Compliance Status:" << std::endl;
    bool compliant = (metrics_.worst_case_pitch_deviation <= 5.0 &&
                     metrics_.worst_case_roll_deviation <= 5.0 &&
                     metrics_.worst_case_yaw_deviation <= 5.0);

    report << "  - ±5° constraint compliance: " << (compliant ? "PASS" : "FAIL") << std::endl;
    report << "  - Certification recommendation: "
           << (compliant ? "System meets DO-178C requirements" : "System requires corrective action") << std::endl;

    return report.str();
}

bool SmoothControlLawHandoverValidator::wasLastHandoverSuccessful() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return validation_passed_ && !constraint_violated_;
}

std::string SmoothControlLawHandoverValidator::getLastFailureReason() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return failure_reason_;
}

// Private methods implementation

AttitudeDeviationData SmoothControlLawHandoverValidator::calculateDeviations(
    const Attitude& current,
    const Attitude& baseline) const {

    AttitudeDeviationData data{};
    data.timestamp = std::chrono::steady_clock::now();

    // Calculate raw deviations
    data.pitch_deviation = current.pitch - baseline.pitch;
    data.roll_deviation = current.roll - baseline.roll;
    data.yaw_deviation = normalizeAngleDifference(current.yaw - baseline.yaw);

    // Calculate total deviation magnitude
    data.total_deviation = std::sqrt(
        data.pitch_deviation * data.pitch_deviation +
        data.roll_deviation * data.roll_deviation +
        data.yaw_deviation * data.yaw_deviation);

    data.constraint_violated = false;

    return data;
}

bool SmoothControlLawHandoverValidator::checkConstraintViolation(const AttitudeDeviationData& deviation) const {
    const double constraint = config_.enable_adaptive_constraints
        ? std::min(config_.max_attitude_deviation_deg, getAdaptiveConstraint(current_flight_phase_))
        : config_.max_attitude_deviation_deg;
    return (std::abs(deviation.pitch_deviation) > constraint ||
            std::abs(deviation.roll_deviation) > constraint ||
            std::abs(deviation.yaw_deviation) > constraint);
}

double SmoothControlLawHandoverValidator::getAdaptiveConstraint(FlightPhase flight_phase) const {
    // Adaptive constraints based on flight phase
    switch (flight_phase) {
        case FlightPhase::TAXI:
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::LANDING:
            return 3.0;  // Tighter constraint during critical phases

        case FlightPhase::APPROACH:
            return 4.0;  // Slightly relaxed for approach

        case FlightPhase::CRUISE:
        case FlightPhase::CLIMB:
        case FlightPhase::DESCENT:
        case FlightPhase::EMERGENCY:
            return HandoverValidationConfig::MAX_ATTITUDE_DEVIATION_DEG;

        default:
            return config_.max_attitude_deviation_deg;
    }
}

double SmoothControlLawHandoverValidator::normalizeAngleDifference(double angle_diff) const {
    return std::remainder(angle_diff, 360.0);
}

double SmoothControlLawHandoverValidator::calculateDeviationRate(
    const AttitudeDeviationData& current,
    const AttitudeDeviationData& previous) const {

    double time_diff_s = (current.time_since_start_ms - previous.time_since_start_ms) / 1000.0;
    const double minimum_interval_s =
        static_cast<double>(config_.sampling_interval.count()) / 1000.0;
    if (time_diff_s <= 0.0 || time_diff_s < minimum_interval_s) {
        return 0.0;
    }

    double pitch_rate = std::abs(current.pitch_deviation - previous.pitch_deviation) / time_diff_s;
    double roll_rate = std::abs(current.roll_deviation - previous.roll_deviation) / time_diff_s;
    double yaw_rate = std::abs(normalizeAngleDifference(current.yaw_deviation - previous.yaw_deviation)) / time_diff_s;

    // Return maximum rate across all axes
    return std::max({pitch_rate, roll_rate, yaw_rate});
}

void SmoothControlLawHandoverValidator::notifyHandoverStart() {
    for (const auto& callback : start_callbacks_) {
        callback(from_mode_, to_mode_);
    }
}

void SmoothControlLawHandoverValidator::notifyHandoverComplete(bool success) {
    for (const auto& callback : complete_callbacks_) {
        callback(from_mode_, to_mode_, success);
    }
}

void SmoothControlLawHandoverValidator::notifyConstraintViolation(const AttitudeDeviationData& violation) {
    for (const auto& callback : violation_callbacks_) {
        callback(violation);
    }
}

void SmoothControlLawHandoverValidator::notifyProgress() {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = now - handover_start_time_;
    double progress = 0.0;
    if (config_.max_handover_duration.count() > 0) {
        progress = std::chrono::duration<double, std::milli>(elapsed).count() * 100.0 /
                   static_cast<double>(config_.max_handover_duration.count());
        progress = std::clamp(progress, 0.0, 100.0);
    }

    AttitudeDeviationData current = calculateDeviations(current_attitude_, baseline_attitude_);
    current.timestamp = now;
    current.time_since_start_ms = std::chrono::duration<double, std::milli>(elapsed).count();

    for (const auto& callback : progress_callbacks_) {
        callback(progress, current);
    }
}

void SmoothControlLawHandoverValidator::updateMetrics(bool success) {
    // Update counters
    metrics_.total_handovers++;
    if (success) {
        metrics_.successful_handovers++;
    } else {
        metrics_.failed_handovers++;
        if (constraint_violated_) {
            metrics_.constraint_violations++;
        }
    }

    // Update transition counts
    auto transition = std::make_pair(from_mode_, to_mode_);
    metrics_.transition_counts[transition]++;
    if (!success) {
        metrics_.transition_failures[transition]++;
    }

    // An abort or deadline can occur long after the last observation.
    const auto end_time = std::max(last_update_time_, std::chrono::steady_clock::now());
    const auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - handover_start_time_).count();

    double total_duration = metrics_.average_handover_duration_ms * (metrics_.total_handovers - 1) + duration;
    metrics_.average_handover_duration_ms = total_duration / metrics_.total_handovers;
    metrics_.max_handover_duration_ms = std::max(metrics_.max_handover_duration_ms, static_cast<double>(duration));

    // Update deviation metrics
    double total_pitch = metrics_.average_max_pitch_deviation * (metrics_.total_handovers - 1) + max_pitch_deviation_;
    double total_roll = metrics_.average_max_roll_deviation * (metrics_.total_handovers - 1) + max_roll_deviation_;
    double total_yaw = metrics_.average_max_yaw_deviation * (metrics_.total_handovers - 1) + max_yaw_deviation_;

    metrics_.average_max_pitch_deviation = total_pitch / metrics_.total_handovers;
    metrics_.average_max_roll_deviation = total_roll / metrics_.total_handovers;
    metrics_.average_max_yaw_deviation = total_yaw / metrics_.total_handovers;

    // Update worst-case metrics
    metrics_.worst_case_pitch_deviation = std::max(metrics_.worst_case_pitch_deviation, max_pitch_deviation_);
    metrics_.worst_case_roll_deviation = std::max(metrics_.worst_case_roll_deviation, max_roll_deviation_);
    metrics_.worst_case_yaw_deviation = std::max(metrics_.worst_case_yaw_deviation, max_yaw_deviation_);
}

// Factory function implementation

std::unique_ptr<SmoothControlLawHandoverValidator> createHandoverValidatorForPhase(FlightPhase flight_phase) {
    HandoverValidationConfig config;

    // Configure based on flight phase
    switch (flight_phase) {
        case FlightPhase::TAXI:
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::LANDING:
            config.max_attitude_deviation_deg = 3.0;
            config.deviation_rate_limit_deg_per_s = 5.0;
            config.sampling_interval = std::chrono::milliseconds(5);
            config.enable_predictive_monitoring = true;
            break;

        case FlightPhase::APPROACH:
            config.max_attitude_deviation_deg = 4.0;
            config.deviation_rate_limit_deg_per_s = 8.0;
            config.sampling_interval = std::chrono::milliseconds(10);
            break;

        case FlightPhase::EMERGENCY:
            config.deviation_rate_limit_deg_per_s = 15.0;
            config.max_handover_duration = std::chrono::milliseconds(5000);
            break;

        default:
            // Use default configuration
            break;
    }

    return std::make_unique<SmoothControlLawHandoverValidator>(config);
}

} // namespace ap
