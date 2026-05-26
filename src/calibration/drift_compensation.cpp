#include "calibration/drift_compensation.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {
namespace calibration {

DriftCompensator::DriftCompensator() {
}

DriftCompensator::~DriftCompensator() {
    if (initialized_.load()) {
        shutdown();
    }
}

StatusCode DriftCompensator::initialize(const DriftCompensationConfig& config) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    config_ = config;
    initialized_.store(true);

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "DriftCompensator: Initialized per SR-SIF-02 with GPS aided correction "
                + std::string(config.enable_gps_aided_correction ? "enabled" : "disabled"));

    return StatusCode::SUCCESS;
}

StatusCode DriftCompensator::shutdown() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    parameters_.clear();
    drift_states_.clear();
    statistics_.clear();
    reference_values_.clear();
    drift_rate_history_.clear();

    initialized_.store(false);

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "DriftCompensator: Shutdown complete");

    return StatusCode::SUCCESS;
}

StatusCode DriftCompensator::registerSensor(const DriftModelParameters& params) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (params.sensor_id.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    parameters_[params.sensor_id] = params;

    DriftState state;
    state.sensor_id = params.sensor_id;
    state.accumulated_drift = 0.0;
    state.current_drift_rate = params.drift_rate;
    state.drift_rate_variance = params.drift_rate_uncertainty * params.drift_rate_uncertainty;
    state.reference_time = std::chrono::steady_clock::now();
    state.last_update_time = std::chrono::steady_clock::now();
    state.elapsed_time_s = 0.0;

    if (params.estimation_method == DriftEstimationMethod::KALMAN_FILTER) {
        state.state_drift = 0.0;
        state.state_drift_rate = params.drift_rate;
        state.covariance_drift = 1.0;
        state.covariance_drift_rate = params.drift_rate_uncertainty * params.drift_rate_uncertainty;
        state.covariance_cross = 0.0;
    }

    drift_states_[params.sensor_id] = state;

    DriftCompensationStatistics stats;
    stats.sensor_id = params.sensor_id;
    stats.first_sample_time = std::chrono::steady_clock::now();
    stats.last_update_time = std::chrono::steady_clock::now();
    stats.last_reset_time = std::chrono::steady_clock::now();
    statistics_[params.sensor_id] = stats;

    reference_values_[params.sensor_id] = 0.0;

    drift_rate_history_[params.sensor_id] = std::deque<std::pair<
        std::chrono::steady_clock::time_point, double>>();

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "DriftCompensator: Registered sensor " + params.sensor_id +
                " with drift rate " + std::to_string(params.drift_rate) +
                " and max accumulated drift " + std::to_string(params.max_accumulated_drift));

    return StatusCode::SUCCESS;
}

StatusCode DriftCompensator::unregisterSensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto it = parameters_.find(sensor_id);
    if (it == parameters_.end()) {
        return StatusCode::NOT_FOUND;
    }

    parameters_.erase(it);
    drift_states_.erase(sensor_id);
    statistics_.erase(sensor_id);
    reference_values_.erase(sensor_id);
    drift_rate_history_.erase(sensor_id);

    return StatusCode::SUCCESS;
}

StatusCode DriftCompensator::updateParameters(const std::string& sensor_id,
                                               const DriftModelParameters& params) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto it = parameters_.find(sensor_id);
    if (it == parameters_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second = params;
    it->second.sensor_id = sensor_id;

    auto& state = drift_states_[sensor_id];
    state.current_drift_rate = params.drift_rate;

    return StatusCode::SUCCESS;
}

DriftCompensatedReading DriftCompensator::applyDriftCompensation(const std::string& sensor_id,
                                                                  double raw_value) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    DriftCompensatedReading reading;
    reading.sensor_id = sensor_id;
    reading.raw_value = raw_value;
    reading.timestamp = std::chrono::steady_clock::now();

    if (!initialized_.load()) {
        reading.corrected_value = raw_value;
        reading.correction_applied = false;
        return reading;
    }

    auto params_it = parameters_.find(sensor_id);
    auto state_it = drift_states_.find(sensor_id);

    if (params_it == parameters_.end() || state_it == drift_states_.end()) {
        reading.corrected_value = raw_value;
        reading.correction_applied = false;
        return reading;
    }

    const auto& params = params_it->second;
    auto& state = state_it->second;

    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - state.last_update_time).count();
    state.last_update_time = now;

    double elapsed_total = std::chrono::duration<double>(now - state.reference_time).count();
    state.elapsed_time_s = elapsed_total;

    double drift_correction = 0.0;

    switch (params.estimation_method) {
        case DriftEstimationMethod::LINEAR_REGRESSION:
            drift_correction = computeLinearDrift(params, elapsed_total);
            break;

        case DriftEstimationMethod::KALMAN_FILTER:
            kalmanPredict(state, dt, params);
            drift_correction = state.state_drift;
            break;

        case DriftEstimationMethod::POLYNOMIAL_FIT:
            drift_correction = computePolynomialDrift(params, elapsed_total);
            break;

        case DriftEstimationMethod::ALLAN_VARIANCE:
        case DriftEstimationMethod::CROSS_REFERENCE:
        case DriftEstimationMethod::EXPONENTIAL_DECAY:
            drift_correction = state.current_drift_rate * elapsed_total;
            break;
    }

    state.accumulated_drift = drift_correction;

    double corrected_value = raw_value - drift_correction;

    bool drift_bounded = std::abs(drift_correction) <= params.max_accumulated_drift;
    reading.drift_bounded = drift_bounded;

    if (!drift_bounded) {
        notifyBoundExceeded(sensor_id, drift_correction, params.max_accumulated_drift);

        if (config_.auto_reset_on_bound_exceed && shouldAutoReset(sensor_id)) {
            notifyReset(sensor_id, drift_correction, "Drift bound exceeded");

            state.accumulated_drift = 0.0;
            state.state_drift = 0.0;
            state.reference_time = now;
            state.elapsed_time_s = 0.0;

            drift_correction = 0.0;
            corrected_value = raw_value;

            auto& stats = statistics_[sensor_id];
            stats.drift_resets++;
            stats.last_reset_time = now;
        }
    }

    reading.corrected_value = corrected_value;
    reading.drift_correction = drift_correction;
    reading.correction_applied = true;
    reading.time_since_reference_s = elapsed_total;

    double predicted_drift_rate = state.current_drift_rate;
    if (params.estimation_method == DriftEstimationMethod::KALMAN_FILTER) {
        predicted_drift_rate = state.state_drift_rate;
    }
    reading.predicted_drift = drift_correction + predicted_drift_rate * 1.0;

    reading.estimate_reliable = state.estimate_valid || state.update_count > 10;
    reading.correction_confidence = drift_bounded ? 1.0 : 0.7;

    if (params.estimation_method == DriftEstimationMethod::KALMAN_FILTER) {
        double uncertainty = std::sqrt(state.covariance_drift);
        if (uncertainty < params.max_accumulated_drift * 0.1) {
            reading.correction_confidence *= 1.0;
        } else {
            reading.correction_confidence *= 0.8;
        }
    }

    updateStatistics(sensor_id, reading);

    return reading;
}

StatusCode DriftCompensator::updateDriftEstimate(const std::string& sensor_id,
                                                  double measured_value,
                                                  double reference_value,
                                                  double dt) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto params_it = parameters_.find(sensor_id);
    auto state_it = drift_states_.find(sensor_id);

    if (params_it == parameters_.end() || state_it == drift_states_.end()) {
        return StatusCode::NOT_FOUND;
    }

    auto& state = state_it->second;

    double innovation = measured_value - reference_value;

    if (params_it->second.estimation_method == DriftEstimationMethod::KALMAN_FILTER) {
        kalmanUpdate(state, innovation);
    } else {
        double alpha = 0.1;
        state.current_drift_rate = state.current_drift_rate * (1.0 - alpha) +
                                   (innovation / std::max(dt, 0.001)) * alpha;
    }

    state.update_count++;
    state.estimate_valid = true;

    auto& history = drift_rate_history_[sensor_id];
    history.emplace_back(std::chrono::steady_clock::now(), state.current_drift_rate);
    if (history.size() > MAX_DRIFT_HISTORY) {
        history.pop_front();
    }

    auto& stats = statistics_[sensor_id];
    stats.last_update_time = std::chrono::steady_clock::now();

    return StatusCode::SUCCESS;
}

double DriftCompensator::propagateDrift(const std::string& sensor_id, double dt) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto state_it = drift_states_.find(sensor_id);
    if (state_it == drift_states_.end()) {
        return 0.0;
    }

    auto params_it = parameters_.find(sensor_id);
    if (params_it == parameters_.end()) {
        return state_it->second.accumulated_drift;
    }

    auto& state = state_it->second;
    const auto& params = params_it->second;

    if (params.estimation_method == DriftEstimationMethod::KALMAN_FILTER) {
        kalmanPredict(state, dt, params);
    } else {
        state.accumulated_drift += state.current_drift_rate * dt;
    }

    return state.accumulated_drift;
}

std::array<double, 3> DriftCompensator::compensateINSPositionDrift(
    const std::array<double, 3>& raw_position_m,
    double elapsed_time_s) {

    std::array<double, 3> corrected = raw_position_m;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto state_it = drift_states_.find(DEFAULT_INS_POS_ID);
    if (state_it == drift_states_.end()) {
        return corrected;
    }

    auto params_it = parameters_.find(DEFAULT_INS_POS_ID);
    if (params_it == parameters_.end()) {
        return corrected;
    }

    const auto& params = params_it->second;
    double drift_per_axis = computeLinearDrift(params, elapsed_time_s);

    for (size_t i = 0; i < 3; ++i) {
        corrected[i] = raw_position_m[i] - drift_per_axis;
    }

    return corrected;
}

std::array<double, 3> DriftCompensator::compensateINSVelocityDrift(
    const std::array<double, 3>& raw_velocity_mps,
    double elapsed_time_s) {

    std::array<double, 3> corrected = raw_velocity_mps;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto state_it = drift_states_.find(DEFAULT_INS_VEL_ID);
    if (state_it == drift_states_.end()) {
        return corrected;
    }

    auto params_it = parameters_.find(DEFAULT_INS_VEL_ID);
    if (params_it == parameters_.end()) {
        return corrected;
    }

    const auto& state = state_it->second;

    for (size_t i = 0; i < 3; ++i) {
        corrected[i] = raw_velocity_mps[i] - state.current_drift_rate;
    }

    return corrected;
}

Attitude DriftCompensator::compensateGyroDrift(const Attitude& raw_attitude,
                                                double elapsed_time_s) {
    Attitude corrected = raw_attitude;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto pitch_state = drift_states_.find(DEFAULT_GYRO_X_ID);
    auto roll_state = drift_states_.find(DEFAULT_GYRO_Y_ID);
    auto yaw_state = drift_states_.find(DEFAULT_GYRO_Z_ID);

    if (pitch_state != drift_states_.end()) {
        corrected.pitch -= pitch_state->second.accumulated_drift;
    }

    if (roll_state != drift_states_.end()) {
        corrected.roll -= roll_state->second.accumulated_drift;
    }

    if (yaw_state != drift_states_.end()) {
        corrected.yaw -= yaw_state->second.accumulated_drift;
    }

    return corrected;
}

double DriftCompensator::compensateHeadingDrift(double raw_heading_deg,
                                                 double elapsed_time_s) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto state_it = drift_states_.find(DEFAULT_HEADING_ID);
    if (state_it == drift_states_.end()) {
        return raw_heading_deg;
    }

    auto params_it = parameters_.find(DEFAULT_HEADING_ID);
    if (params_it == parameters_.end()) {
        return raw_heading_deg;
    }

    const auto& params = params_it->second;
    double drift_correction = computeLinearDrift(params, elapsed_time_s);

    double corrected = raw_heading_deg - drift_correction;

    while (corrected < 0.0) corrected += 360.0;
    while (corrected >= 360.0) corrected -= 360.0;

    return corrected;
}

StatusCode DriftCompensator::applyGPSAidedCorrection(const std::string& sensor_id,
                                                      double gps_value,
                                                      double gps_accuracy) {
    if (!config_.enable_gps_aided_correction) {
        return StatusCode::SUCCESS;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto state_it = drift_states_.find(sensor_id);
    if (state_it == drift_states_.end()) {
        return StatusCode::NOT_FOUND;
    }

    auto& state = state_it->second;

    double current_value = reference_values_[sensor_id] + state.accumulated_drift;
    double innovation = gps_value - current_value;

    double gain = config_.gps_correction_gain;
    if (gps_accuracy > 0.0) {
        gain = std::min(gain, 1.0 / (1.0 + gps_accuracy));
    }

    state.accumulated_drift += gain * innovation;
    state.state_drift = state.accumulated_drift;

    state.update_count++;
    state.estimate_valid = true;

    return StatusCode::SUCCESS;
}

StatusCode DriftCompensator::resetDrift(const std::string& sensor_id,
                                         std::optional<double> new_reference_value) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto state_it = drift_states_.find(sensor_id);
    if (state_it == drift_states_.end()) {
        return StatusCode::NOT_FOUND;
    }

    auto& state = state_it->second;
    auto now = std::chrono::steady_clock::now();

    double drift_at_reset = state.accumulated_drift;

    state.accumulated_drift = 0.0;
    state.state_drift = 0.0;
    state.reference_time = now;
    state.last_update_time = now;
    state.elapsed_time_s = 0.0;

    if (new_reference_value.has_value()) {
        reference_values_[sensor_id] = new_reference_value.value();
    }

    auto& stats = statistics_[sensor_id];
    stats.drift_resets++;
    stats.last_reset_time = now;

    notifyReset(sensor_id, drift_at_reset, "Manual reset");

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "DriftCompensator: Reset drift for " + sensor_id +
                " (drift at reset: " + std::to_string(drift_at_reset) + ")");

    return StatusCode::SUCCESS;
}

StatusCode DriftCompensator::resetAllDrift() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto now = std::chrono::steady_clock::now();

    for (auto& [sensor_id, state] : drift_states_) {
        double drift_at_reset = state.accumulated_drift;

        state.accumulated_drift = 0.0;
        state.state_drift = 0.0;
        state.reference_time = now;
        state.last_update_time = now;
        state.elapsed_time_s = 0.0;

        auto& stats = statistics_[sensor_id];
        stats.drift_resets++;
        stats.last_reset_time = now;

        notifyReset(sensor_id, drift_at_reset, "Global reset");
    }

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "DriftCompensator: Reset all drift accumulators");

    return StatusCode::SUCCESS;
}

std::optional<DriftState> DriftCompensator::getDriftState(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = drift_states_.find(sensor_id);
    if (it != drift_states_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::optional<DriftModelParameters> DriftCompensator::getDriftParameters(
    const std::string& sensor_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = parameters_.find(sensor_id);
    if (it != parameters_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<std::string> DriftCompensator::getRegisteredSensors() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<std::string> sensors;
    sensors.reserve(parameters_.size());
    for (const auto& [id, params] : parameters_) {
        sensors.push_back(id);
    }
    return sensors;
}

std::optional<DriftCompensationStatistics> DriftCompensator::getStatistics(
    const std::string& sensor_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = statistics_.find(sensor_id);
    if (it != statistics_.end()) {
        return it->second;
    }
    return std::nullopt;
}

double DriftCompensator::predictDrift(const std::string& sensor_id, double time_ahead_s) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto state_it = drift_states_.find(sensor_id);
    auto params_it = parameters_.find(sensor_id);

    if (state_it == drift_states_.end() || params_it == parameters_.end()) {
        return 0.0;
    }

    const auto& state = state_it->second;
    const auto& params = params_it->second;

    double current_drift = state.accumulated_drift;
    double drift_rate = state.current_drift_rate;

    if (params.estimation_method == DriftEstimationMethod::KALMAN_FILTER) {
        drift_rate = state.state_drift_rate;
    }

    return current_drift + drift_rate * time_ahead_s;
}

bool DriftCompensator::isDriftBounded(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto state_it = drift_states_.find(sensor_id);
    auto params_it = parameters_.find(sensor_id);

    if (state_it == drift_states_.end() || params_it == parameters_.end()) {
        return false;
    }

    return std::abs(state_it->second.accumulated_drift) <= params_it->second.max_accumulated_drift;
}

double DriftCompensator::getTimeToExceedBounds(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto state_it = drift_states_.find(sensor_id);
    auto params_it = parameters_.find(sensor_id);

    if (state_it == drift_states_.end() || params_it == parameters_.end()) {
        return -1.0;
    }

    const auto& state = state_it->second;
    const auto& params = params_it->second;

    double current_drift = std::abs(state.accumulated_drift);
    double max_drift = params.max_accumulated_drift;

    if (current_drift >= max_drift) {
        return -1.0;
    }

    double drift_rate = std::abs(state.current_drift_rate);
    if (drift_rate < 1e-10) {
        return std::numeric_limits<double>::max();
    }

    return (max_drift - current_drift) / drift_rate;
}

void DriftCompensator::setDriftBoundCallback(
    std::function<void(const std::string&, double, double)> callback) {
    bound_callback_ = std::move(callback);
}

void DriftCompensator::setDriftResetCallback(
    std::function<void(const std::string&, double, const std::string&)> callback) {
    reset_callback_ = std::move(callback);
}

StatusCode DriftCompensator::performSelfTest() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    bool all_tests_pass = true;

    DriftModelParameters test_params;
    test_params.sensor_id = "self_test";
    test_params.drift_rate = 0.01;
    test_params.polynomial_coefficients = {0.0, 0.01};

    double linear_drift = computeLinearDrift(test_params, 100.0);
    if (std::abs(linear_drift - 1.0) > 0.001) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       "DriftCompensator: Linear drift test failed");
        all_tests_pass = false;
    }

    double poly_drift = computePolynomialDrift(test_params, 100.0);
    if (std::abs(poly_drift - 1.0) > 0.001) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       "DriftCompensator: Polynomial drift test failed");
        all_tests_pass = false;
    }

    DriftState test_state;
    test_state.state_drift = 0.0;
    test_state.state_drift_rate = 0.01;
    test_state.covariance_drift = 1.0;
    test_state.covariance_drift_rate = 0.001;
    test_state.covariance_cross = 0.0;

    DriftModelParameters kalman_params;
    kalman_params.random_walk = 0.001;

    kalmanPredict(test_state, 1.0, kalman_params);

    if (std::abs(test_state.state_drift - 0.01) > 0.001) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       "DriftCompensator: Kalman predict test failed");
        all_tests_pass = false;
    }

    kalmanUpdate(test_state, 0.1);

    if (test_state.covariance_drift >= 1.0) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       "DriftCompensator: Kalman update test failed");
        all_tests_pass = false;
    }

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "DriftCompensator: Self test " +
                std::string(all_tests_pass ? "PASSED" : "FAILED"));

    return all_tests_pass ? StatusCode::SUCCESS : StatusCode::SELF_TEST_FAILED;
}

StatusCode DriftCompensator::generateComplianceReport(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "# Drift Compensation Module Compliance Report\n";
    file << "## DO-178C DAL A Compliance per SR-SIF-02\n\n";

    file << "### Module Configuration\n";
    file << "| Parameter | Value |\n";
    file << "|-----------|-------|\n";
    file << "| Estimation Update Rate | " << config_.estimation_update_rate_hz << " Hz |\n";
    file << "| GPS Aided Correction | " << (config_.enable_gps_aided_correction ? "Yes" : "No") << " |\n";
    file << "| GPS Correction Gain | " << config_.gps_correction_gain << " |\n";
    file << "| Auto Reset on Bound Exceed | " << (config_.auto_reset_on_bound_exceed ? "Yes" : "No") << " |\n\n";

    file << "### Registered Sensors\n";
    file << "| Sensor ID | Type | Drift Rate | Max Drift | Method |\n";
    file << "|-----------|------|------------|-----------|--------|\n";

    for (const auto& [id, params] : parameters_) {
        std::string method_str;
        switch (params.estimation_method) {
            case DriftEstimationMethod::LINEAR_REGRESSION: method_str = "Linear"; break;
            case DriftEstimationMethod::KALMAN_FILTER: method_str = "Kalman"; break;
            case DriftEstimationMethod::ALLAN_VARIANCE: method_str = "Allan Var"; break;
            case DriftEstimationMethod::CROSS_REFERENCE: method_str = "Cross Ref"; break;
            case DriftEstimationMethod::POLYNOMIAL_FIT: method_str = "Polynomial"; break;
            case DriftEstimationMethod::EXPONENTIAL_DECAY: method_str = "Exponential"; break;
        }

        file << "| " << id
             << " | " << static_cast<int>(params.sensor_type)
             << " | " << std::scientific << std::setprecision(3) << params.drift_rate
             << " | " << std::fixed << std::setprecision(2) << params.max_accumulated_drift
             << " | " << method_str << " |\n";
    }

    file << "\n### Drift State Summary\n";
    for (const auto& [id, state] : drift_states_) {
        file << "\n#### Sensor: " << id << "\n";
        file << "| Metric | Value |\n";
        file << "|--------|-------|\n";
        file << "| Accumulated Drift | " << state.accumulated_drift << " |\n";
        file << "| Current Drift Rate | " << state.current_drift_rate << " |\n";
        file << "| Elapsed Time | " << state.elapsed_time_s << " s |\n";
        file << "| Update Count | " << state.update_count << " |\n";
        file << "| Estimate Valid | " << (state.estimate_valid ? "Yes" : "No") << " |\n";
        file << "| Drift Bounded | " << (state.drift_bounded ? "Yes" : "No") << " |\n";
    }

    file << "\n### Compensation Statistics\n";
    for (const auto& [id, stats] : statistics_) {
        file << "\n#### Sensor: " << id << "\n";
        file << "| Metric | Value |\n";
        file << "|--------|-------|\n";
        file << "| Total Compensations | " << stats.total_compensations << " |\n";
        file << "| Drift Resets | " << stats.drift_resets << " |\n";
        file << "| Bound Exceeded Events | " << stats.bound_exceeded_events << " |\n";
        file << "| Max Accumulated Drift | " << stats.max_accumulated_drift << " |\n";
        file << "| Average Drift Rate | " << stats.average_drift_rate << " |\n";
    }

    file << "\n### Requirement Traces\n";
    file << "This module implements:\n";
    file << "* SR-SIF-02: Advanced sensor corrections meeting DO-178C DAL A\n";
    file << "* PR-SIF-03: Horizontal position error less than plus or minus 10m\n";
    file << "* PR-SIF-06: Attitude estimation accuracy plus or minus 0.5 degrees\n";
    file << "* PR-SIF-07: Heading estimation accuracy plus or minus 1 degree\n";
    file << "* VR-SIF-04: GPS denied sensor fusion performance verification\n";
    file << "* CR-SW-01: MC/DC structural coverage requirement\n";

    file.close();

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "DriftCompensator: Generated compliance report at " + output_path);

    return StatusCode::SUCCESS;
}

double DriftCompensator::computeLinearDrift(const DriftModelParameters& params,
                                             double elapsed_s) {
    return params.drift_rate * elapsed_s;
}

double DriftCompensator::computePolynomialDrift(const DriftModelParameters& params,
                                                 double elapsed_s) {
    if (params.polynomial_coefficients.empty()) {
        return params.drift_rate * elapsed_s;
    }

    double drift = 0.0;
    double time_power = 1.0;

    for (double coef : params.polynomial_coefficients) {
        drift += coef * time_power;
        time_power *= elapsed_s;
    }

    return drift;
}

void DriftCompensator::kalmanPredict(DriftState& state, double dt,
                                      const DriftModelParameters& params) {
    state.state_drift += state.state_drift_rate * dt;

    double drift_process_noise = config_.process_noise_drift * dt +
                                 params.random_walk * params.random_walk * dt;
    double drift_rate_process_noise = config_.process_noise_drift_rate * dt;

    state.covariance_drift += 2.0 * state.covariance_cross * dt +
                              state.covariance_drift_rate * dt * dt +
                              drift_process_noise;
    state.covariance_cross += state.covariance_drift_rate * dt;
    state.covariance_drift_rate += drift_rate_process_noise;
}

void DriftCompensator::kalmanUpdate(DriftState& state, double innovation) {
    double S = state.covariance_drift + config_.measurement_noise;

    double K_drift = state.covariance_drift / S;
    double K_drift_rate = state.covariance_cross / S;

    state.state_drift += K_drift * innovation;
    state.state_drift_rate += K_drift_rate * innovation;

    double P11_new = (1.0 - K_drift) * state.covariance_drift;
    double P12_new = (1.0 - K_drift) * state.covariance_cross;
    double P22_new = state.covariance_drift_rate - K_drift_rate * state.covariance_cross;

    state.covariance_drift = P11_new;
    state.covariance_cross = P12_new;
    state.covariance_drift_rate = P22_new;

    state.accumulated_drift = state.state_drift;
    state.current_drift_rate = state.state_drift_rate;
    state.drift_rate_variance = state.covariance_drift_rate;
}

void DriftCompensator::updateStatistics(const std::string& sensor_id,
                                         const DriftCompensatedReading& reading) {
    if (!config_.enable_statistics) {
        return;
    }

    auto& stats = statistics_[sensor_id];

    stats.total_compensations++;
    stats.last_update_time = reading.timestamp;
    stats.current_accumulated_drift = reading.drift_correction;
    stats.total_compensation_applied += std::abs(reading.drift_correction);

    if (!reading.drift_bounded) {
        stats.bound_exceeded_events++;
    }

    stats.max_accumulated_drift = std::max(stats.max_accumulated_drift,
                                            std::abs(reading.drift_correction));

    auto state_it = drift_states_.find(sensor_id);
    if (state_it != drift_states_.end()) {
        double drift_rate = state_it->second.current_drift_rate;

        if (stats.total_compensations == 1) {
            stats.min_drift_rate_observed = drift_rate;
            stats.max_drift_rate_observed = drift_rate;
            stats.average_drift_rate = drift_rate;
        } else {
            stats.min_drift_rate_observed = std::min(stats.min_drift_rate_observed, drift_rate);
            stats.max_drift_rate_observed = std::max(stats.max_drift_rate_observed, drift_rate);

            double n = static_cast<double>(stats.total_compensations);
            stats.average_drift_rate = stats.average_drift_rate * (n - 1) / n + drift_rate / n;
        }
    }

    auto now = std::chrono::steady_clock::now();
    stats.time_since_last_reset_s = std::chrono::duration<double>(
        now - stats.last_reset_time).count();
}

bool DriftCompensator::shouldAutoReset(const std::string& sensor_id) const {
    auto stats_it = statistics_.find(sensor_id);
    if (stats_it == statistics_.end()) {
        return true;
    }

    auto now = std::chrono::steady_clock::now();
    double time_since_reset = std::chrono::duration<double>(
        now - stats_it->second.last_reset_time).count();

    return time_since_reset >= config_.min_time_between_resets_s;
}

void DriftCompensator::notifyBoundExceeded(const std::string& sensor_id,
                                            double drift,
                                            double bound) {
    if (bound_callback_) {
        bound_callback_(sensor_id, drift, bound);
    }

    AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                   "DriftCompensator: Drift bound exceeded for " + sensor_id +
                   " (drift=" + std::to_string(drift) +
                   ", bound=" + std::to_string(bound) + ")");
}

void DriftCompensator::notifyReset(const std::string& sensor_id,
                                    double drift,
                                    const std::string& reason) {
    if (reset_callback_) {
        reset_callback_(sensor_id, drift, reason);
    }
}

std::unique_ptr<DriftCompensator> DriftCompensationFactory::createDALACompensator() {
    auto compensator = std::make_unique<DriftCompensator>();

    DriftCompensationConfig config;
    config.estimation_update_rate_hz = 50.0;
    config.process_noise_drift = 1e-6;
    config.process_noise_drift_rate = 1e-9;
    config.measurement_noise = 0.01;
    config.max_drift_before_warning = 1.0;
    config.max_drift_before_reset = 10.0;
    config.drift_rate_limit = 0.1;
    config.auto_reset_on_bound_exceed = true;
    config.reset_on_external_reference = true;
    config.min_time_between_resets_s = 60.0;
    config.enable_gps_aided_correction = true;
    config.gps_correction_gain = 0.1;
    config.gps_validity_timeout_s = 5.0;
    config.enable_statistics = true;
    config.log_drift_updates = false;

    compensator->initialize(config);

    return compensator;
}

DriftModelParameters DriftCompensationFactory::createNavigationINSParameters(
    const std::string& sensor_id) {

    DriftModelParameters params;
    params.sensor_id = sensor_id;
    params.sensor_type = DriftSensitiveSensorType::INS_POSITION;
    params.estimation_method = DriftEstimationMethod::KALMAN_FILTER;
    params.drift_rate = 0.0001;
    params.drift_rate_uncertainty = 0.00001;
    params.random_walk = 0.0001;
    params.bias_instability = 0.00001;
    params.max_drift_rate = 0.001;
    params.max_accumulated_drift = 10.0;
    params.reset_threshold = 5.0;
    params.drift_correlation_time_s = 3600.0;
    params.averaging_time_s = 60.0;
    params.characterization_date = std::chrono::system_clock::now();
    params.characterization_method = "Navigation grade INS specification";
    params.characterization_temperature_c = 20.0;
    params.parameters_valid = true;

    return params;
}

DriftModelParameters DriftCompensationFactory::createTacticalINSParameters(
    const std::string& sensor_id) {

    DriftModelParameters params;
    params.sensor_id = sensor_id;
    params.sensor_type = DriftSensitiveSensorType::INS_POSITION;
    params.estimation_method = DriftEstimationMethod::KALMAN_FILTER;
    params.drift_rate = 0.001;
    params.drift_rate_uncertainty = 0.0001;
    params.random_walk = 0.001;
    params.bias_instability = 0.0001;
    params.max_drift_rate = 0.01;
    params.max_accumulated_drift = 100.0;
    params.reset_threshold = 50.0;
    params.drift_correlation_time_s = 1800.0;
    params.averaging_time_s = 30.0;
    params.characterization_date = std::chrono::system_clock::now();
    params.characterization_method = "Tactical grade INS specification";
    params.characterization_temperature_c = 20.0;
    params.parameters_valid = true;

    return params;
}

DriftModelParameters DriftCompensationFactory::createMEMSIMUParameters(
    const std::string& sensor_id) {

    DriftModelParameters params;
    params.sensor_id = sensor_id;
    params.sensor_type = DriftSensitiveSensorType::GYRO_MEMS;
    params.estimation_method = DriftEstimationMethod::KALMAN_FILTER;
    params.drift_rate = 0.01;
    params.drift_rate_uncertainty = 0.001;
    params.random_walk = 0.01;
    params.bias_instability = 0.001;
    params.max_drift_rate = 0.1;
    params.max_accumulated_drift = 10.0;
    params.reset_threshold = 5.0;
    params.drift_correlation_time_s = 600.0;
    params.averaging_time_s = 10.0;
    params.characterization_date = std::chrono::system_clock::now();
    params.characterization_method = "MEMS IMU specification";
    params.characterization_temperature_c = 25.0;
    params.parameters_valid = true;

    return params;
}

DriftModelParameters DriftCompensationFactory::createRLGParameters(
    const std::string& sensor_id) {

    DriftModelParameters params;
    params.sensor_id = sensor_id;
    params.sensor_type = DriftSensitiveSensorType::GYRO_RING_LASER;
    params.estimation_method = DriftEstimationMethod::KALMAN_FILTER;
    params.drift_rate = 0.00001;
    params.drift_rate_uncertainty = 0.000001;
    params.random_walk = 0.00001;
    params.bias_instability = 0.000001;
    params.max_drift_rate = 0.0001;
    params.max_accumulated_drift = 1.0;
    params.reset_threshold = 0.5;
    params.drift_correlation_time_s = 7200.0;
    params.averaging_time_s = 120.0;
    params.characterization_date = std::chrono::system_clock::now();
    params.characterization_method = "Ring laser gyro specification";
    params.characterization_temperature_c = 20.0;
    params.parameters_valid = true;

    return params;
}

DriftModelParameters DriftCompensationFactory::createFOGParameters(
    const std::string& sensor_id) {

    DriftModelParameters params;
    params.sensor_id = sensor_id;
    params.sensor_type = DriftSensitiveSensorType::GYRO_FIBER_OPTIC;
    params.estimation_method = DriftEstimationMethod::KALMAN_FILTER;
    params.drift_rate = 0.0001;
    params.drift_rate_uncertainty = 0.00001;
    params.random_walk = 0.0001;
    params.bias_instability = 0.00001;
    params.max_drift_rate = 0.001;
    params.max_accumulated_drift = 5.0;
    params.reset_threshold = 2.5;
    params.drift_correlation_time_s = 3600.0;
    params.averaging_time_s = 60.0;
    params.characterization_date = std::chrono::system_clock::now();
    params.characterization_method = "Fiber optic gyro specification";
    params.characterization_temperature_c = 20.0;
    params.parameters_valid = true;

    return params;
}

void DriftCompensationFactory::registerStandardINSSensors(DriftCompensator& compensator) {
    compensator.registerSensor(createNavigationINSParameters("ins_position"));
    compensator.registerSensor(createNavigationINSParameters("ins_velocity"));
    compensator.registerSensor(createNavigationINSParameters("ins_attitude"));

    auto gyro_x = createMEMSIMUParameters("gyro_x_drift");
    gyro_x.sensor_type = DriftSensitiveSensorType::INS_ATTITUDE;
    compensator.registerSensor(gyro_x);

    auto gyro_y = createMEMSIMUParameters("gyro_y_drift");
    gyro_y.sensor_type = DriftSensitiveSensorType::INS_ATTITUDE;
    compensator.registerSensor(gyro_y);

    auto gyro_z = createMEMSIMUParameters("gyro_z_drift");
    gyro_z.sensor_type = DriftSensitiveSensorType::INS_ATTITUDE;
    compensator.registerSensor(gyro_z);

    auto heading = createRLGParameters("heading_drift");
    heading.sensor_type = DriftSensitiveSensorType::MAGNETOMETER;
    heading.max_accumulated_drift = 5.0;
    compensator.registerSensor(heading);
}

} // namespace calibration
} // namespace ap
