#include "autopilot_flight_director.h"
#include "smooth_control_law_handover_validator.h"
#include <iostream>
#include <iomanip>

namespace ap {

// Enhanced handover validation methods for AutopilotFlightDirector

/**
 * @brief Initialize smooth handover validator in AutopilotFlightDirector
 *
 * This method should be called during AutopilotFlightDirector initialization
 * to set up the enhanced handover validation system.
 */
StatusCode AutopilotFlightDirector::initializeHandoverValidator() {
    // Create validator with appropriate configuration
    HandoverValidationConfig config;
    config.max_attitude_deviation_deg = 5.0;
    config.deviation_rate_limit_deg_per_s = 10.0;
    config.sampling_interval = std::chrono::milliseconds(10);
    config.max_handover_duration = std::chrono::milliseconds(3000);
    config.enable_real_time_alerts = true;
    config.enable_predictive_monitoring = true;
    config.log_detailed_telemetry = true;

    handover_validator_ = std::make_unique<SmoothControlLawHandoverValidator>(config);

    // Initialize the validator
    StatusCode init_result = handover_validator_->initialize();
    if (init_result != StatusCode::OK) {
        std::cerr << "Failed to initialize handover validator" << std::endl;
        return init_result;
    }

    // Register callbacks for real-time monitoring
    registerHandoverCallbacks();

    return StatusCode::OK;
}

/**
 * @brief Register callbacks for handover validation events
 */
void AutopilotFlightDirector::registerHandoverCallbacks() {
    if (!handover_validator_) {
        return;
    }

    // Callback for handover start events
    handover_validator_->registerHandoverStartCallback(
        [this](AutopilotMode from, AutopilotMode to) {
            std::cout << "[HANDOVER] Starting validation: Mode "
                     << static_cast<int>(from) << " -> " << static_cast<int>(to) << std::endl;

            // Update timing metrics
            timing_metrics_["last_handover_start_time"] =
                std::chrono::steady_clock::now().time_since_epoch().count();

            // Trigger mode transition alert
            if (aural_alert_system_) {
                std::string alert_msg = "Mode transition in progress";
                triggerCustomAutopilotAlert(alert_msg, AuralAlertPriority::ADVISORY);
            }
        });

    // Callback for constraint violations
    handover_validator_->registerConstraintViolationCallback(
        [this](const AttitudeDeviationData& violation) {
            std::cout << "[HANDOVER] CONSTRAINT VIOLATION at "
                     << std::fixed << std::setprecision(1)
                     << violation.time_since_start_ms << "ms - "
                     << "P:" << violation.pitch_deviation
                     << "° R:" << violation.roll_deviation
                     << "° Y:" << violation.yaw_deviation << "°" << std::endl;

            // Update violation metrics
            timing_metrics_["handover_constraint_violations"]++;
            timing_metrics_["last_violation_time_ms"] = violation.time_since_start_ms;

            // Trigger warning alert
            if (aural_alert_system_) {
                std::string alert_msg = "Attitude deviation exceeding limits";
                triggerCustomAutopilotAlert(alert_msg, AuralAlertPriority::WARNING);
            }

            // Consider automatic corrective action
            if (violation.total_deviation > 7.0) {
                // Severe deviation - consider mode reversion
                std::cout << "[HANDOVER] Severe deviation detected - evaluating mode reversion" << std::endl;
            }
        });

    // Callback for handover completion
    handover_validator_->registerHandoverCompleteCallback(
        [this](AutopilotMode from, AutopilotMode to, bool success) {
            std::cout << "[HANDOVER] Validation complete: Mode "
                     << static_cast<int>(from) << " -> " << static_cast<int>(to)
                     << " Result: " << (success ? "SUCCESS" : "FAILED") << std::endl;

            // Update completion metrics
            timing_metrics_["total_handovers_completed"]++;
            if (success) {
                timing_metrics_["successful_handovers"]++;
            } else {
                timing_metrics_["failed_handovers"]++;
            }

            // Generate certification evidence
            if (!success) {
                std::string failure_reason = handover_validator_->getLastFailureReason();
                std::cout << "[HANDOVER] Failure reason: " << failure_reason << std::endl;

                // Log for certification tracking
                certification_evidence_["last_handover_failure"] = failure_reason;
                certification_evidence_["last_failure_timestamp"] =
                    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
            }

            // Clear handover state in parent class
            handover_state_.handover_in_progress = false;
        });

    // Callback for progress updates
    handover_validator_->registerHandoverProgressCallback(
        [this](double progress_percent, const AttitudeDeviationData& current) {
            // Update progress metrics every 10%
            static double last_reported_progress = 0.0;
            if (progress_percent - last_reported_progress >= 10.0) {
                std::cout << "[HANDOVER] Progress: " << std::fixed << std::setprecision(0)
                         << progress_percent << "% - "
                         << "Current deviations: P:" << std::setprecision(2)
                         << current.pitch_deviation
                         << "° R:" << current.roll_deviation
                         << "° Y:" << current.yaw_deviation << "°" << std::endl;

                last_reported_progress = progress_percent;
            }

            // Check for predictive violations
            if (handover_validator_) {
                auto predicted = handover_validator_->predictFutureDeviation(std::chrono::milliseconds(500));
                if (predicted.constraint_violated && !current.constraint_violated) {
                    std::cout << "[HANDOVER] WARNING: Predicted constraint violation in 500ms" << std::endl;
                }
            }
        });
}

/**
 * @brief Enhanced validateControlLawHandover using the new validator
 */
StatusCode AutopilotFlightDirector::validateControlLawHandover(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const AircraftState& current_state) {

    std::lock_guard<std::mutex> lock(mutex_);

    // Use the smooth control law handover validator if available
    if (handover_validator_) {
        // Start handover validation with the new system
        StatusCode start_result = handover_validator_->startHandover(
            from_mode, to_mode, current_state.attitude, flight_phase_context_.current_phase);

        if (start_result != StatusCode::OK) {
            std::cerr << "Failed to start handover validation: "
                     << static_cast<int>(start_result) << std::endl;
            return start_result;
        }

        // Update legacy handover state for compatibility
        handover_state_.handover_in_progress = true;
        handover_state_.from_mode = from_mode;
        handover_state_.to_mode = to_mode;
        handover_state_.handover_start_time = std::chrono::steady_clock::now();
        handover_state_.baseline_attitude = current_state.attitude;

        return StatusCode::OK;
    } else {
        // Fallback to legacy implementation
        return startHandoverValidation(from_mode, to_mode, current_state.attitude);
    }
}

/**
 * @brief Enhanced updateHandoverValidation using the new validator
 */
StatusCode AutopilotFlightDirector::updateHandoverValidation(const AircraftState& current_state) {
    // No mutex lock here as this is called from methods that already have the lock

    if (handover_validator_ && handover_validator_->isHandoverInProgress()) {
        // Update with the new validator
        StatusCode update_result = handover_validator_->updateAttitude(current_state.attitude);

        // Sync with legacy handover state
        if (handover_validator_->getCurrentMaxDeviations(
                handover_state_.max_pitch_deviation,
                handover_state_.max_roll_deviation,
                handover_state_.max_yaw_deviation)) {

            handover_state_.current_attitude = current_state.attitude;

            // Check if validation has failed
            if (update_result == StatusCode::VALIDATION_FAILED) {
                handover_state_.validation_passed = false;

                // Consider automatic corrective action
                if (config_.enable_automatic_correction) {
                    std::cout << "[HANDOVER] Initiating automatic correction" << std::endl;
                    // Could implement smooth transition back to previous mode
                    // or gradual control law blending
                }
            }
        }

        return update_result;
    } else {
        // Fallback to legacy implementation
        if (!handover_state_.handover_in_progress) {
            return StatusCode::ERROR_INVALID_STATE;
        }

        // Legacy validation logic...
        handover_state_.current_attitude = current_state.attitude;

        double pitch_deviation = std::abs(current_state.attitude.pitch - handover_state_.baseline_attitude.pitch);
        double roll_deviation = std::abs(current_state.attitude.roll - handover_state_.baseline_attitude.roll);
        double yaw_deviation = std::abs(current_state.attitude.yaw - handover_state_.baseline_attitude.yaw);

        if (yaw_deviation > 180.0) {
            yaw_deviation = 360.0 - yaw_deviation;
        }

        handover_state_.max_pitch_deviation = std::max(handover_state_.max_pitch_deviation, pitch_deviation);
        handover_state_.max_roll_deviation = std::max(handover_state_.max_roll_deviation, roll_deviation);
        handover_state_.max_yaw_deviation = std::max(handover_state_.max_yaw_deviation, yaw_deviation);

        const double MAX_ALLOWED_DEVIATION = 5.0;
        if (pitch_deviation > MAX_ALLOWED_DEVIATION ||
            roll_deviation > MAX_ALLOWED_DEVIATION ||
            yaw_deviation > MAX_ALLOWED_DEVIATION) {

            handover_state_.validation_passed = false;
            std::cerr << "[HANDOVER] Legacy validation failed - deviation exceeded ±5°" << std::endl;
            return StatusCode::VALIDATION_FAILED;
        }

        return StatusCode::OK;
    }
}

/**
 * @brief Enhanced completeHandoverValidation using the new validator
 */
StatusCode AutopilotFlightDirector::completeHandoverValidation() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (handover_validator_ && handover_validator_->isHandoverInProgress()) {
        // Complete with the new validator
        StatusCode complete_result = handover_validator_->completeHandover();

        // Update legacy state
        handover_state_.handover_in_progress = false;
        handover_state_.validation_passed = (complete_result == StatusCode::OK);

        // Generate certification report if needed
        if (config_.generate_certification_reports) {
            std::string report = handover_validator_->generateCertificationReport();
            certification_evidence_["last_handover_report"] = report;

            // Also get metrics for tracking
            auto metrics = handover_validator_->getValidationMetrics();
            timing_metrics_["handover_success_rate"] =
                metrics.total_handovers > 0 ?
                (100.0 * metrics.successful_handovers / metrics.total_handovers) : 100.0;
            timing_metrics_["worst_pitch_deviation"] = metrics.worst_case_pitch_deviation;
            timing_metrics_["worst_roll_deviation"] = metrics.worst_case_roll_deviation;
            timing_metrics_["worst_yaw_deviation"] = metrics.worst_case_yaw_deviation;
        }

        return complete_result;
    } else {
        // Fallback to legacy implementation
        if (!handover_state_.handover_in_progress) {
            return StatusCode::ERROR_INVALID_STATE;
        }

        auto current_time = std::chrono::steady_clock::now();
        handover_state_.handover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            current_time - handover_state_.handover_start_time);

        const double MAX_ALLOWED_DEVIATION = 5.0;
        bool validation_passed = (handover_state_.max_pitch_deviation <= MAX_ALLOWED_DEVIATION &&
                                 handover_state_.max_roll_deviation <= MAX_ALLOWED_DEVIATION &&
                                 handover_state_.max_yaw_deviation <= MAX_ALLOWED_DEVIATION);

        handover_state_.validation_passed = validation_passed;
        handover_state_.handover_in_progress = false;

        std::cout << "[HANDOVER] Legacy validation complete: "
                 << (validation_passed ? "PASS" : "FAIL")
                 << " (P:" << handover_state_.max_pitch_deviation
                 << "° R:" << handover_state_.max_roll_deviation
                 << "° Y:" << handover_state_.max_yaw_deviation << "°)" << std::endl;

        timing_metrics_["last_handover_result"] = validation_passed ? 1.0 : 0.0;
        timing_metrics_["last_handover_duration_ms"] = handover_state_.handover_duration.count();

        return validation_passed ? StatusCode::OK : StatusCode::VALIDATION_FAILED;
    }
}

/**
 * @brief Get handover validation telemetry for analysis
 */
std::vector<AttitudeDeviationData> AutopilotFlightDirector::getHandoverTelemetry() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (handover_validator_) {
        return handover_validator_->getTelemetryHistory();
    }

    return std::vector<AttitudeDeviationData>{};
}

/**
 * @brief Get comprehensive handover validation metrics
 */
HandoverValidationMetrics AutopilotFlightDirector::getHandoverValidationMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (handover_validator_) {
        return handover_validator_->getValidationMetrics();
    }

    return HandoverValidationMetrics{};
}

/**
 * @brief Configure handover validation parameters
 */
StatusCode AutopilotFlightDirector::configureHandoverValidation(const HandoverValidationConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (handover_validator_) {
        return handover_validator_->updateConfiguration(config);
    }

    return StatusCode::ERROR_NOT_INITIALIZED;
}

/**
 * @brief Generate handover validation certification report
 */
std::string AutopilotFlightDirector::generateHandoverCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (handover_validator_) {
        return handover_validator_->generateCertificationReport();
    }

    return "Handover validator not initialized";
}

} // namespace ap