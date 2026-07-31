#include "input_data_mismatch_detector.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace ap {

InputDataMismatchDetector::InputDataMismatchDetector(const MismatchDetectionConfig& config)
    : config_(config) {

    // Initialize statistics
    stats_.total_comparisons = 0;
    stats_.total_mismatches = 0;
    stats_.average_detection_time_ms = 0.0;

    // Set default sensor criteria if not provided
    if (config_.sensor_criteria.empty()) {
        // Altitude sensor
        SensorValidationCriteria altitude_criteria;
        altitude_criteria.value_tolerance = 50.0;  // 50 ft
        altitude_criteria.rate_tolerance = 100.0;  // 100 ft/s
        altitude_criteria.noise_threshold = 10.0;  // 10 ft
        altitude_criteria.freeze_timeout = 2000.0; // 2 seconds
        altitude_criteria.spike_filter_samples = 3;
        altitude_criteria.drift_rate_limit = 5.0;  // 5 ft/s
        config_.sensor_criteria["altitude"] = altitude_criteria;

        // Airspeed sensor
        SensorValidationCriteria airspeed_criteria;
        airspeed_criteria.value_tolerance = 5.0;   // 5 kt
        airspeed_criteria.rate_tolerance = 20.0;   // 20 kt/s
        airspeed_criteria.noise_threshold = 2.0;   // 2 kt
        airspeed_criteria.freeze_timeout = 2000.0; // 2 seconds
        airspeed_criteria.spike_filter_samples = 3;
        airspeed_criteria.drift_rate_limit = 2.0;  // 2 kt/s
        config_.sensor_criteria["airspeed"] = airspeed_criteria;

        // Attitude sensors
        SensorValidationCriteria attitude_criteria;
        attitude_criteria.value_tolerance = 2.0;   // 2 degrees
        attitude_criteria.rate_tolerance = 30.0;   // 30 deg/s
        attitude_criteria.noise_threshold = 0.5;   // 0.5 degrees
        attitude_criteria.freeze_timeout = 1000.0; // 1 second
        attitude_criteria.spike_filter_samples = 3;
        attitude_criteria.drift_rate_limit = 1.0;  // 1 deg/s
        config_.sensor_criteria["pitch"] = attitude_criteria;
        config_.sensor_criteria["roll"] = attitude_criteria;
        config_.sensor_criteria["yaw"] = attitude_criteria;

        // Angle of Attack
        SensorValidationCriteria aoa_criteria;
        aoa_criteria.value_tolerance = 1.0;    // 1 degree
        aoa_criteria.rate_tolerance = 10.0;    // 10 deg/s
        aoa_criteria.noise_threshold = 0.2;    // 0.2 degrees
        aoa_criteria.freeze_timeout = 1000.0;  // 1 second
        aoa_criteria.spike_filter_samples = 3;
        aoa_criteria.drift_rate_limit = 0.5;   // 0.5 deg/s
        config_.sensor_criteria["aoa"] = aoa_criteria;
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Input data mismatch detector created with " +
                std::to_string(config_.sensor_criteria.size()) + " sensor criteria");
}

StatusCode InputDataMismatchDetector::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Clear any existing history
    sensor_history_.clear();
    mismatch_history_.clear();
    consecutive_mismatch_counts_.clear();
    last_values_.clear();
    last_update_times_.clear();

    // Initialize adaptive thresholds to base values
    for (const auto& [sensor_name, criteria] : config_.sensor_criteria) {
        adaptive_thresholds_[sensor_name] = criteria.value_tolerance;
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Input data mismatch detector initialized");

    return StatusCode::OK;
}

std::vector<InputDataMismatch> InputDataMismatchDetector::detectMismatches(
    const ChannelSensorSnapshot& channel_a_data,
    const ChannelSensorSnapshot& channel_b_data) {

    std::lock_guard<std::mutex> lock(mutex_);

    auto detection_start = std::chrono::steady_clock::now();
    std::vector<InputDataMismatch> mismatches;

    // Verify both channels have valid data
    if (!channel_a_data.data_valid || !channel_b_data.data_valid) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                      "Invalid sensor data from one or both channels");
        return mismatches;
    }

    // Update sensor history
    updateSensorHistory(channel_a_data.channel_id, channel_a_data.sensor_data);
    updateSensorHistory(channel_b_data.channel_id, channel_b_data.sensor_data);

    // Define sensor parameters to check
    std::vector<std::pair<std::string, std::string>> sensor_params = {
        {"altitude", "altitude_ft"},
        {"airspeed", "indicated_airspeed_kt"},
        {"pitch", "pitch_deg"},
        {"roll", "roll_deg"},
        {"yaw", "yaw_deg"},
        {"aoa", "angle_of_attack_deg"}
    };

    // Check each sensor parameter
    for (const auto& [sensor_name, param_field] : sensor_params) {
        auto criteria_it = config_.sensor_criteria.find(sensor_name);
        if (criteria_it == config_.sensor_criteria.end()) {
            continue;
        }

        const auto& criteria = criteria_it->second;

        // Get values from both channels
        double value_a = getSensorValue(channel_a_data.sensor_data, param_field);
        double value_b = getSensorValue(channel_b_data.sensor_data, param_field);

        // 1. Check value deviation
        auto value_mismatch = detectValueDeviation(sensor_name, value_a, value_b,
                                                  adaptive_thresholds_[sensor_name]);
        if (value_mismatch.has_value()) {
            mismatches.push_back(value_mismatch.value());
        }

        // 2. Check rate deviation
        auto rate_mismatch = detectRateDeviation(sensor_name,
                                               channel_a_data.channel_id,
                                               channel_b_data.channel_id);
        if (rate_mismatch.has_value()) {
            mismatches.push_back(rate_mismatch.value());
        }

        // 3. Check for frozen sensors
        bool frozen_a = detectFrozenSensor(sensor_name, channel_a_data.channel_id);
        bool frozen_b = detectFrozenSensor(sensor_name, channel_b_data.channel_id);

        if (frozen_a || frozen_b) {
            InputDataMismatch frozen_mismatch;
            frozen_mismatch.parameter_name = sensor_name;
            frozen_mismatch.type = MismatchType::FROZEN_SENSOR;
            frozen_mismatch.severity = MismatchSeverity::SEVERE;
            frozen_mismatch.channel_a_value = value_a;
            frozen_mismatch.channel_b_value = value_b;
            frozen_mismatch.deviation = 0.0;
            frozen_mismatch.threshold = 0.0;
            frozen_mismatch.detection_time = std::chrono::steady_clock::now();
            frozen_mismatch.is_persistent = true;
            mismatches.push_back(frozen_mismatch);
        }

        // 4. Check for spikes
        bool spike_a = detectSpike(sensor_name, channel_a_data.channel_id, value_a);
        bool spike_b = detectSpike(sensor_name, channel_b_data.channel_id, value_b);

        if (spike_a || spike_b) {
            InputDataMismatch spike_mismatch;
            spike_mismatch.parameter_name = sensor_name;
            spike_mismatch.type = MismatchType::SPIKE_DETECTED;
            spike_mismatch.severity = MismatchSeverity::MODERATE;
            spike_mismatch.channel_a_value = value_a;
            spike_mismatch.channel_b_value = value_b;
            spike_mismatch.deviation = std::abs(value_a - value_b);
            spike_mismatch.threshold = criteria.value_tolerance * 3.0;  // 3x normal
            spike_mismatch.detection_time = std::chrono::steady_clock::now();
            spike_mismatch.is_persistent = false;
            mismatches.push_back(spike_mismatch);
        }

        // 5. Check for drift
        auto drift_rate = detectDrift(sensor_name,
                                     channel_a_data.channel_id,
                                     channel_b_data.channel_id);
        if (drift_rate.has_value() &&
            std::abs(drift_rate.value()) > criteria.drift_rate_limit) {
            InputDataMismatch drift_mismatch;
            drift_mismatch.parameter_name = sensor_name;
            drift_mismatch.type = MismatchType::DRIFT_DETECTED;
            drift_mismatch.severity = MismatchSeverity::MODERATE;
            drift_mismatch.channel_a_value = value_a;
            drift_mismatch.channel_b_value = value_b;
            drift_mismatch.deviation = drift_rate.value();
            drift_mismatch.threshold = criteria.drift_rate_limit;
            drift_mismatch.detection_time = std::chrono::steady_clock::now();
            drift_mismatch.is_persistent = true;
            mismatches.push_back(drift_mismatch);
        }

        // 6. Check noise levels
        double noise_a = calculateNoiseLevel(sensor_name, channel_a_data.channel_id);
        double noise_b = calculateNoiseLevel(sensor_name, channel_b_data.channel_id);

        if (noise_a > criteria.noise_threshold || noise_b > criteria.noise_threshold) {
            InputDataMismatch noise_mismatch;
            noise_mismatch.parameter_name = sensor_name;
            noise_mismatch.type = MismatchType::NOISE_EXCESSIVE;
            noise_mismatch.severity = MismatchSeverity::MINOR;
            noise_mismatch.channel_a_value = noise_a;
            noise_mismatch.channel_b_value = noise_b;
            noise_mismatch.deviation = std::max(noise_a, noise_b);
            noise_mismatch.threshold = criteria.noise_threshold;
            noise_mismatch.detection_time = std::chrono::steady_clock::now();
            noise_mismatch.is_persistent = false;
            mismatches.push_back(noise_mismatch);
        }

        // 7. Check phase shift
        double phase_shift_ms = detectPhaseShift(sensor_name,
                                                channel_a_data.channel_id,
                                                channel_b_data.channel_id);
        if (std::abs(phase_shift_ms) > config_.phase_shift_tolerance_ms) {
            InputDataMismatch phase_mismatch;
            phase_mismatch.parameter_name = sensor_name;
            phase_mismatch.type = MismatchType::PHASE_SHIFT;
            phase_mismatch.severity = MismatchSeverity::MODERATE;
            phase_mismatch.channel_a_value = value_a;
            phase_mismatch.channel_b_value = value_b;
            phase_mismatch.deviation = phase_shift_ms;
            phase_mismatch.threshold = config_.phase_shift_tolerance_ms;
            phase_mismatch.detection_time = std::chrono::steady_clock::now();
            phase_mismatch.is_persistent = true;
            mismatches.push_back(phase_mismatch);
        }
    }

    // Update consecutive mismatch counts
    for (const auto& mismatch : mismatches) {
        consecutive_mismatch_counts_[mismatch.parameter_name]++;

        // Check if this is a persistent mismatch
        if (consecutive_mismatch_counts_[mismatch.parameter_name] >=
            config_.min_consecutive_samples) {
            const_cast<InputDataMismatch&>(mismatch).is_persistent = true;
            const_cast<InputDataMismatch&>(mismatch).consecutive_occurrences =
                consecutive_mismatch_counts_[mismatch.parameter_name];
        }
    }

    // Clear consecutive counts for parameters without mismatches
    for (const auto& [sensor_name, _] : config_.sensor_criteria) {
        bool has_mismatch = std::any_of(mismatches.begin(), mismatches.end(),
            [&sensor_name](const auto& m) { return m.parameter_name == sensor_name; });

        if (!has_mismatch) {
            consecutive_mismatch_counts_[sensor_name] = 0;
        }
    }

    // Update statistics
    stats_.total_comparisons++;
    stats_.total_mismatches += mismatches.size();

    for (const auto& mismatch : mismatches) {
        stats_.mismatch_counts_by_parameter[mismatch.parameter_name]++;
        stats_.mismatch_counts_by_type[mismatch.type]++;
        updateMismatchHistory(mismatch);
    }

    if (!mismatches.empty()) {
        stats_.last_mismatch_time = std::chrono::steady_clock::now();
    }

    // Update average detection time
    auto detection_end = std::chrono::steady_clock::now();
    auto detection_time_ms = std::chrono::duration_cast<std::chrono::microseconds>(
        detection_end - detection_start).count() / 1000.0;

    stats_.average_detection_time_ms =
        (stats_.average_detection_time_ms * (stats_.total_comparisons - 1) +
         detection_time_ms) / stats_.total_comparisons;

    // Log if detection time exceeds requirement
    if (detection_time_ms > config_.detection_window_ms) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                      "Mismatch detection time exceeded window: " +
                      std::to_string(detection_time_ms) + " ms");
    }

    return mismatches;
}

std::optional<InputDataMismatch> InputDataMismatchDetector::detectValueDeviation(
    const std::string& param_name,
    double value_a, double value_b,
    double threshold) {

    double deviation = std::abs(value_a - value_b);

    if (deviation > threshold) {
        InputDataMismatch mismatch;
        mismatch.parameter_name = param_name;
        mismatch.type = MismatchType::VALUE_DEVIATION;
        mismatch.severity = determineSeverity(deviation, threshold);
        mismatch.channel_a_value = value_a;
        mismatch.channel_b_value = value_b;
        mismatch.deviation = deviation;
        mismatch.threshold = threshold;
        mismatch.detection_time = std::chrono::steady_clock::now();
        mismatch.consecutive_occurrences = consecutive_mismatch_counts_[param_name] + 1;
        mismatch.is_persistent = false;  // Will be updated later

        AP_LOG_DEBUG(Subsystem::SENSOR_FUSION,
                    "Value deviation detected for " + param_name +
                    ": " + std::to_string(deviation) +
                    " (threshold: " + std::to_string(threshold) + ")");

        return mismatch;
    }

    return std::nullopt;
}

std::optional<InputDataMismatch> InputDataMismatchDetector::detectRateDeviation(
    const std::string& param_name,
    int channel_a, int channel_b) {

    double rate_a = calculateRateOfChange(param_name, channel_a);
    double rate_b = calculateRateOfChange(param_name, channel_b);

    auto criteria_it = config_.sensor_criteria.find(param_name);
    if (criteria_it == config_.sensor_criteria.end()) {
        return std::nullopt;
    }

    double rate_threshold = criteria_it->second.rate_tolerance;
    double rate_deviation = std::abs(rate_a - rate_b);

    if (rate_deviation > rate_threshold) {
        InputDataMismatch mismatch;
        mismatch.parameter_name = param_name;
        mismatch.type = MismatchType::RATE_DEVIATION;
        mismatch.severity = determineSeverity(rate_deviation, rate_threshold);
        mismatch.channel_a_value = rate_a;
        mismatch.channel_b_value = rate_b;
        mismatch.deviation = rate_deviation;
        mismatch.threshold = rate_threshold;
        mismatch.detection_time = std::chrono::steady_clock::now();
        mismatch.consecutive_occurrences = 0;
        mismatch.is_persistent = false;

        return mismatch;
    }

    return std::nullopt;
}

bool InputDataMismatchDetector::detectFrozenSensor(
    const std::string& param_name, int channel_id) {

    auto history_it = sensor_history_.find(param_name);
    if (history_it == sensor_history_.end()) {
        return false;
    }

    auto channel_it = history_it->second.find(channel_id);
    if (channel_it == history_it->second.end() || channel_it->second.size() < 2) {
        return false;
    }

    const auto& history = channel_it->second;

    // Check if the latest values are all the same
    if (history.size() >= 3) {
        double last_value = history.back().value;
        bool all_same = true;

        for (auto it = history.rbegin(); it != history.rbegin() + 3 && it != history.rend(); ++it) {
            if (std::abs(it->value - last_value) > 0.001) {
                all_same = false;
                break;
            }
        }

        if (all_same) {
            // Check time duration
            auto time_diff = history.back().timestamp - (history.rbegin() + 2)->timestamp;
            auto diff_ms = std::chrono::duration_cast<std::chrono::milliseconds>(time_diff).count();

            auto criteria_it = config_.sensor_criteria.find(param_name);
            if (criteria_it != config_.sensor_criteria.end() &&
                diff_ms > criteria_it->second.freeze_timeout) {
                return true;
            }
        }
    }

    return false;
}

bool InputDataMismatchDetector::detectSpike(
    const std::string& param_name, int channel_id, double current_value) {

    auto history_it = sensor_history_.find(param_name);
    if (history_it == sensor_history_.end()) {
        return false;
    }

    auto channel_it = history_it->second.find(channel_id);
    if (channel_it == history_it->second.end() || channel_it->second.size() < 3) {
        return false;
    }

    const auto& history = channel_it->second;

    // Calculate median of recent values (excluding current)
    std::vector<double> recent_values;
    int count = 0;
    for (auto it = history.rbegin() + 1;  // Skip current value
         it != history.rend() && count < 5; ++it, ++count) {
        recent_values.push_back(it->value);
    }

    if (recent_values.size() < 3) {
        return false;
    }

    std::sort(recent_values.begin(), recent_values.end());
    double median = recent_values[recent_values.size() / 2];

    // Check if current value deviates significantly from median
    auto criteria_it = config_.sensor_criteria.find(param_name);
    if (criteria_it != config_.sensor_criteria.end()) {
        double spike_threshold = criteria_it->second.value_tolerance * 3.0;
        return std::abs(current_value - median) > spike_threshold;
    }

    return false;
}

std::optional<double> InputDataMismatchDetector::detectDrift(
    const std::string& param_name, int channel_a, int channel_b) {

    auto history_it = sensor_history_.find(param_name);
    if (history_it == sensor_history_.end()) {
        return std::nullopt;
    }

    auto channel_a_it = history_it->second.find(channel_a);
    auto channel_b_it = history_it->second.find(channel_b);

    if (channel_a_it == history_it->second.end() ||
        channel_b_it == history_it->second.end()) {
        return std::nullopt;
    }

    const auto& history_a = channel_a_it->second;
    const auto& history_b = channel_b_it->second;

    if (history_a.size() < 10 || history_b.size() < 10) {
        return std::nullopt;
    }

    // Calculate trend over last 10 samples
    std::vector<double> differences;
    size_t samples = std::min(size_t(10), std::min(history_a.size(), history_b.size()));

    auto it_a = history_a.rbegin();
    auto it_b = history_b.rbegin();

    for (size_t i = 0; i < samples && it_a != history_a.rend() && it_b != history_b.rend();
         ++i, ++it_a, ++it_b) {
        differences.push_back(it_a->value - it_b->value);
    }

    // Calculate drift rate (change in difference over time)
    if (differences.size() >= 2) {
        double first_diff = differences.back();
        double last_diff = differences.front();
        double time_span = 0.1 * (differences.size() - 1);  // Assuming 10Hz

        double drift_rate = (last_diff - first_diff) / time_span;
        return drift_rate;
    }

    return std::nullopt;
}

double InputDataMismatchDetector::calculateNoiseLevel(
    const std::string& param_name, int channel_id) {

    auto history_it = sensor_history_.find(param_name);
    if (history_it == sensor_history_.end()) {
        return 0.0;
    }

    auto channel_it = history_it->second.find(channel_id);
    if (channel_it == history_it->second.end() || channel_it->second.size() < 5) {
        return 0.0;
    }

    const auto& history = channel_it->second;

    // Calculate standard deviation of recent values
    std::vector<double> recent_values;
    int count = 0;
    for (auto it = history.rbegin();
         it != history.rend() && count < 10; ++it, ++count) {
        recent_values.push_back(it->value);
    }

    if (recent_values.size() < 5) {
        return 0.0;
    }

    // Calculate mean
    double mean = std::accumulate(recent_values.begin(), recent_values.end(), 0.0) /
                  recent_values.size();

    // Calculate standard deviation
    double variance = 0.0;
    for (double value : recent_values) {
        variance += std::pow(value - mean, 2);
    }
    variance /= recent_values.size();

    return std::sqrt(variance);
}

double InputDataMismatchDetector::detectPhaseShift(
    const std::string& param_name, int channel_a, int channel_b) {

    // This would require more sophisticated time-series analysis
    // For now, return a simple time difference estimate
    auto last_a_it = last_update_times_.find(param_name);
    if (last_a_it == last_update_times_.end()) {
        return 0.0;
    }

    auto channel_a_it = last_a_it->second.find(channel_a);
    auto channel_b_it = last_a_it->second.find(channel_b);

    if (channel_a_it == last_a_it->second.end() ||
        channel_b_it == last_a_it->second.end()) {
        return 0.0;
    }

    auto time_diff = channel_a_it->second - channel_b_it->second;
    return std::chrono::duration_cast<std::chrono::microseconds>(time_diff).count() / 1000.0;
}

MismatchSeverity InputDataMismatchDetector::determineSeverity(
    double deviation, double threshold) {

    double ratio = deviation / threshold;

    if (ratio <= 1.2) {
        return MismatchSeverity::MINOR;
    } else if (ratio <= 1.5) {
        return MismatchSeverity::MODERATE;
    } else if (ratio <= 2.0) {
        return MismatchSeverity::SEVERE;
    } else {
        return MismatchSeverity::CRITICAL;
    }
}

void InputDataMismatchDetector::updateSensorHistory(
    int channel_id, const SensorData& sensor_data) {

    auto timestamp = std::chrono::steady_clock::now();

    // Define sensor parameters
    std::vector<std::pair<std::string, double>> sensor_values = {
        {"altitude", sensor_data.altitude_ft},
        {"airspeed", sensor_data.airspeed_knots},
        {"pitch", sensor_data.attitude.pitch},
        {"roll", sensor_data.attitude.roll},
        {"yaw", sensor_data.attitude.yaw},
        {"aoa", sensor_data.aoa_deg}
    };

    for (const auto& [param_name, value] : sensor_values) {
        SensorHistoryEntry entry{value, timestamp};

        auto& channel_history = sensor_history_[param_name][channel_id];
        channel_history.push_back(entry);

        // Limit history size
        if (channel_history.size() > 100) {
            channel_history.pop_front();
        }

        // Update last values
        last_values_[param_name][channel_id] = value;
        last_update_times_[param_name][channel_id] = timestamp;
    }
}

void InputDataMismatchDetector::updateMismatchHistory(const InputDataMismatch& mismatch) {
    mismatch_history_.push_back(mismatch);

    if (mismatch_history_.size() > MAX_MISMATCH_HISTORY) {
        mismatch_history_.pop_front();
    }
}

double InputDataMismatchDetector::getSensorValue(
    const SensorData& sensor_data, const std::string& param_name) const {

    if (param_name == "altitude_ft") {
        return sensor_data.altitude_ft;
    } else if (param_name == "indicated_airspeed_kt" || param_name == "airspeed") {
        return sensor_data.airspeed_knots;
    } else if (param_name == "pitch_deg" || param_name == "pitch") {
        return sensor_data.attitude.pitch;
    } else if (param_name == "roll_deg" || param_name == "roll") {
        return sensor_data.attitude.roll;
    } else if (param_name == "yaw_deg" || param_name == "yaw") {
        return sensor_data.attitude.yaw;
    } else if (param_name == "angle_of_attack_deg" || param_name == "aoa") {
        return sensor_data.aoa_deg;
    }

    return 0.0;
}

double InputDataMismatchDetector::calculateRateOfChange(
    const std::string& param_name, int channel_id) {

    auto history_it = sensor_history_.find(param_name);
    if (history_it == sensor_history_.end()) {
        return 0.0;
    }

    auto channel_it = history_it->second.find(channel_id);
    if (channel_it == history_it->second.end() || channel_it->second.size() < 2) {
        return 0.0;
    }

    const auto& history = channel_it->second;

    // Get last two entries
    auto current = history.rbegin();
    auto previous = current + 1;

    double value_diff = current->value - previous->value;
    auto time_diff = current->timestamp - previous->timestamp;
    double time_diff_seconds = std::chrono::duration<double>(time_diff).count();

    if (time_diff_seconds > 0.0) {
        return value_diff / time_diff_seconds;
    }

    return 0.0;
}

SensorHealthAssessment InputDataMismatchDetector::assessSensorHealth(
    const std::string& sensor_name) const {

    std::lock_guard<std::mutex> lock(mutex_);

    SensorHealthAssessment assessment;
    assessment.sensor_name = sensor_name;
    assessment.assessment_time = std::chrono::steady_clock::now();
    assessment.health_score = 1.0;
    assessment.is_healthy = true;

    // Check mismatch history for this sensor
    int recent_mismatches = 0;
    int severe_mismatches = 0;

    for (const auto& mismatch : mismatch_history_) {
        if (mismatch.parameter_name == sensor_name) {
            auto age = std::chrono::steady_clock::now() - mismatch.detection_time;
            if (age < std::chrono::seconds(60)) {  // Last minute
                recent_mismatches++;

                if (mismatch.severity >= MismatchSeverity::SEVERE) {
                    severe_mismatches++;
                }
            }
        }
    }

    // Calculate health score
    if (recent_mismatches > 0) {
        assessment.health_score -= 0.1 * recent_mismatches;
        assessment.health_score -= 0.2 * severe_mismatches;
        assessment.health_score = std::max(0.0, assessment.health_score);
    }

    // Check for persistent issues
    auto consecutive_it = consecutive_mismatch_counts_.find(sensor_name);
    if (consecutive_it != consecutive_mismatch_counts_.end() &&
        consecutive_it->second > config_.min_consecutive_samples) {
        assessment.health_score -= 0.3;
        assessment.issues.push_back("Persistent mismatch detected");
    }

    // Determine health status
    assessment.is_healthy = assessment.health_score > 0.5;

    if (!assessment.is_healthy) {
        assessment.issues.push_back("Health score below threshold: " +
            std::to_string(assessment.health_score));
    }

    return assessment;
}

std::unordered_map<std::string, SensorHealthAssessment>
InputDataMismatchDetector::getOverallSensorHealth() const {

    std::unordered_map<std::string, SensorHealthAssessment> health_map;

    for (const auto& [sensor_name, _] : config_.sensor_criteria) {
        health_map[sensor_name] = assessSensorHealth(sensor_name);
    }

    return health_map;
}

void InputDataMismatchDetector::updateAdaptiveThresholds(
    FlightPhase flight_phase,
    const sensors::validation::EnvironmentalConditions& environmental_conditions) {

    if (!config_.enable_adaptive_thresholds) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Adjust thresholds based on flight phase
    double phase_multiplier = 1.0;

    switch (flight_phase) {
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::LANDING:
            phase_multiplier = 1.5;  // More tolerance during critical phases
            break;
        case FlightPhase::CLIMB:
        case FlightPhase::DESCENT:
            phase_multiplier = 1.2;
            break;
        case FlightPhase::CRUISE:
            phase_multiplier = 1.0;  // Nominal tolerance
            break;
        default:
            phase_multiplier = 1.0;
    }

    // Adjust for environmental conditions
    double env_multiplier = 1.0;

    // Turbulence adjustment
    if (environmental_conditions.turbulence_intensity > 0.5) {
        env_multiplier += 0.3 * environmental_conditions.turbulence_intensity;
    }

    // Apply adjustments
    for (auto& [sensor_name, threshold] : adaptive_thresholds_) {
        auto criteria_it = config_.sensor_criteria.find(sensor_name);
        if (criteria_it != config_.sensor_criteria.end()) {
            double base_threshold = criteria_it->second.value_tolerance;
            threshold = base_threshold * phase_multiplier * env_multiplier;

            // Limit threshold growth
            threshold = std::min(threshold, base_threshold * 2.0);
        }
    }

    AP_LOG_DEBUG(Subsystem::SENSOR_FUSION,
                "Updated adaptive thresholds for flight phase " +
                std::to_string(static_cast<int>(flight_phase)));
}

MismatchDetectionStats InputDataMismatchDetector::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void InputDataMismatchDetector::setSensorCriteria(
    const std::string& sensor_name,
    const SensorValidationCriteria& criteria) {

    std::lock_guard<std::mutex> lock(mutex_);
    config_.sensor_criteria[sensor_name] = criteria;
    adaptive_thresholds_[sensor_name] = criteria.value_tolerance;
}

bool InputDataMismatchDetector::hasPersistentMismatch(
    const std::string& sensor_name) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = consecutive_mismatch_counts_.find(sensor_name);
    return it != consecutive_mismatch_counts_.end() &&
           it->second >= config_.min_consecutive_samples;
}

} // namespace ap