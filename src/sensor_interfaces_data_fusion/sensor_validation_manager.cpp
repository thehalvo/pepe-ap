#include "sensor_validation_manager.h"
#include "arinc_429_interface.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <limits>

namespace ap {

SensorValidationManager::SensorValidationManager() 
    : timing_monitor_active_(true),
      last_validation_cycle_(std::chrono::steady_clock::now()) {
    
    // Initialize real-time metrics
    real_time_metrics_.active_validations = 0;
    real_time_metrics_.validations_per_second = 0;
    real_time_metrics_.current_latency_ms = 0.0;
    real_time_metrics_.max_latency_ms = 0.0;
    real_time_metrics_.is_200ms_compliant = true;
    
    // Initialize compliance statistics
    compliance_stats_.total_detections = 0;
    compliance_stats_.detections_within_200ms = 0;
    compliance_stats_.compliance_percentage = 100.0;
    compliance_stats_.max_detection_time_ms = 0.0;
    compliance_stats_.avg_detection_time_ms = 0.0;
    compliance_stats_.violations_by_sensor.clear();
}

StatusCode SensorValidationManager::initialize(std::shared_ptr<SensorReasonablenessBounds> reasonableness_bounds) {
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "200ms sensor flagging requirement for invalid/spurious data");
    
    std::unique_lock<std::mutex> lock(mutex_);
    
    if (!reasonableness_bounds) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Invalid reasonableness bounds provided");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    reasonableness_bounds_ = reasonableness_bounds;
    
    // Clear all existing data
    validation_configs_.clear();
    validation_states_.clear();
    previous_readings_.clear();
    sensor_statistics_.clear();
    fault_timing_history_.clear();
    next_fault_event_id_ = 1;
    
    // Reset metrics
    real_time_metrics_.active_validations = 0;
    real_time_metrics_.validations_per_second = 0;
    real_time_metrics_.current_latency_ms = 0.0;
    real_time_metrics_.max_latency_ms = 0.0;
    real_time_metrics_.is_200ms_compliant = true;
    compliance_stats_.total_detections = 0;
    compliance_stats_.detections_within_200ms = 0;
    compliance_stats_.compliance_percentage = 100.0;
    compliance_stats_.max_detection_time_ms = 0.0;
    compliance_stats_.avg_detection_time_ms = 0.0;
    compliance_stats_.violations_by_sensor.clear();
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Sensor validation manager initialized with 200ms detection guarantee");
    return StatusCode::OK;
}

StatusCode SensorValidationManager::configureValidation(const ValidationConfig& config) {
    std::unique_lock<std::mutex> lock(mutex_);
    
    if (config.sensor_type.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    validation_configs_[config.sensor_type] = config;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Configured validation for sensor type: " + config.sensor_type);
    
    return StatusCode::OK;
}

SensorValidationManager::ValidationResult SensorValidationManager::validateSensorData(
    const std::string& sensor_id,
    const std::string& sensor_type,
    const SensorData& current_data,
    std::chrono::steady_clock::time_point timestamp,
    std::optional<std::chrono::steady_clock::time_point> fault_occurrence_time,
    AirspeedEncoding encoding) {
    
    auto validation_start = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(mutex_);

    // A second bus can complete a vote after a poll has already observed
    // the first word for this acquisition. Recheck it against the same
    // preceding sample, without counting another acquisition.
    auto& history = previous_readings_[sensor_id];
    const bool bus_airspeed = encoding == AirspeedEncoding::ARINC429 &&
                              current_data.airspeed_valid;
    if (bus_airspeed && (timestamp == TimePoint{} || timestamp > validation_start ||
        (history.latest && timestamp < history.latest->timestamp))) {
        ValidationResult rejected;
        rejected.is_valid = false;
        rejected.validation_time = timestamp;
        rejected.failure_type = ValidationFailureType::TIMING_VIOLATION;
        rejected.confidence_factor = 0.0;
        rejected.failure_details = "Invalid airspeed acquisition time";
        return rejected;
    }
    const bool revised_vote = bus_airspeed && history.latest &&
                              timestamp == history.latest->timestamp;
    real_time_metrics_.active_validations++;
    
    // Initialize validation result
    ValidationResult result;
    result.is_valid = true;
    result.failure_type = ValidationFailureType::NO_FAILURE;
    result.confidence_factor = 1.0;
    result.validation_time = timestamp;
    
    // Get or create validation state
    auto& state = validation_states_[sensor_id];
    if (state.sensor_id.empty()) {
        state.sensor_id = sensor_id;
        state.is_currently_valid = true;
        state.current_failure = ValidationFailureType::NO_FAILURE;
        state.last_valid_time = timestamp;
        state.consecutive_failures = 0;
        state.total_validations = 0;
        state.violations_200ms = 0;
        state.max_detection_time_ms = 0.0;
        state.avg_detection_time_ms = 0.0;
        state.average_confidence = 1.0;
    }
    
    // Get validation configuration
    auto config_it = validation_configs_.find(sensor_type);
    if (config_it == validation_configs_.end()) {
        // No specific config, use defaults
        ValidationConfig default_config;
        default_config.sensor_type = sensor_type;
        default_config.enable_range_check = true;
        default_config.enable_rate_check = true;
        default_config.enable_spike_detection = true;
        default_config.enable_noise_detection = true;
        default_config.enable_frozen_detection = true;
        default_config.enable_cross_check = false;
        default_config.spike_threshold_sigma = 3.0;
        default_config.noise_threshold_rms = 0.1;
        default_config.frozen_time_threshold_ms = 1000.0;
        default_config.consecutive_failures_allowed = 3;
        validation_configs_[sensor_type] = default_config;
        config_it = validation_configs_.find(sensor_type);
    }
    
    const ValidationConfig& config = config_it->second;
    
    // Perform various validation checks
    std::vector<ValidationResult> check_results;
    
    // 1. Range validation using reasonableness bounds
    if (config.enable_range_check && reasonableness_bounds_) {
        auto range_result = validateRange(sensor_type, current_data);
        if (!range_result.is_valid) {
            check_results.push_back(range_result);
        }
    }
    
    // 2. Rate of change validation
    const auto& prior = revised_vote ? history.previous : history.latest;
    if (config.enable_rate_check && prior && timestamp > prior->timestamp) {
        const double dt = std::chrono::duration<double>(timestamp - prior->timestamp).count();
        const auto rate_result = validateRate(sensor_id, sensor_type, current_data, prior->data, dt);
        if (!rate_result.is_valid) {
            check_results.push_back(rate_result);
        }
    }
    
    // Both checks share one history entry per airspeed measurement.
    if ((config.enable_spike_detection || config.enable_noise_detection) &&
        current_data.airspeed_valid && std::isfinite(current_data.state.airspeed)) {
        auto& stats = sensor_statistics_[sensor_id];
        stats.addValue(timestamp, current_data.state.airspeed);
        const auto trend = stats.fitTrend();
        if (config.enable_spike_detection) {
            auto spike = detectSpike(trend, current_data.state.airspeed,
                                     config.spike_threshold_sigma, encoding);
            if (!spike.is_valid) {
                check_results.push_back(spike);
            }
        }
        if (config.enable_noise_detection && stats.count >= 10) {
            auto noise = detectNoise(trend.rms, config.noise_threshold_rms);
            if (!noise.is_valid) {
                check_results.push_back(noise);
            }
        }
    }

    // 5. Frozen value detection
    if (config.enable_frozen_detection) {
        if (bus_airspeed) {
            auto& anchor = sensor_statistics_[sensor_id].unchanged_since;
            if (revised_vote) {
                anchor = history.prior_frozen_anchor;
            } else {
                history.prior_frozen_anchor = anchor;
            }
        }
        auto frozen_result = detectFrozenValue(sensor_id, current_data, timestamp,
                                               config.frozen_time_threshold_ms);
        if (!frozen_result.is_valid) {
            check_results.push_back(frozen_result);
        }
    }
    
    // Combine validation results
    if (!check_results.empty()) {
        // Take the most severe failure
        result = check_results[0];
        for (const auto& check : check_results) {
            if (check.confidence_factor < result.confidence_factor) {
                result = check;
            }
        }
        result.is_valid = false;
        if (state.consecutive_failures == 0) {
            AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                "Validation rejected " + sensor_id + ". " + result.failure_details);
        }
    }

    // Preserve the input sample timestamp when a validation check replaces
    // the default result with a failure result.
    result.validation_time = timestamp;
    
    // Update validation state with timing enforcement
    const bool was_valid_before_update = state.is_currently_valid;
    updateValidationState(sensor_id, result, fault_occurrence_time,
                          config.consecutive_failures_allowed, revised_vote);

    std::optional<FaultTimingRecord> detected_fault;
    CrewAlertDispatcher alert_dispatcher;
    if (was_valid_before_update && !state.is_currently_valid && !fault_timing_history_.empty()) {
        detected_fault = fault_timing_history_.back();
        alert_dispatcher = crew_alert_dispatcher_;
    }

    // Include validation state transitions and timing bookkeeping in the
    // measured processing latency.
    auto validation_end = std::chrono::steady_clock::now();
    auto validation_duration = validation_end - validation_start;
    result.validation_latency_ms = std::chrono::duration<double, std::milli>(validation_duration).count();
    
    // Store current reading for next validation
    if (bus_airspeed && !revised_vote) {
        history.previous = std::move(history.latest);
    }
    history.latest = Reading{current_data, timestamp};
    
    // Update real-time metrics
    real_time_metrics_.current_latency_ms = result.validation_latency_ms;
    real_time_metrics_.max_latency_ms = std::max(
        real_time_metrics_.max_latency_ms.load(), 
        result.validation_latency_ms
    );
    real_time_metrics_.active_validations--;

    lock.unlock();

    if (detected_fault && alert_dispatcher) {
        try {
            const auto presentation_time = alert_dispatcher(*detected_fault);
            if (presentation_time) {
                const auto alert_status = recordCrewAlert(detected_fault->event_id, *presentation_time);
                if (alert_status != StatusCode::OK) {
                    AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                        "Crew alert delivery time was rejected for sensor fault event " +
                        std::to_string(detected_fault->event_id));
                }
            }
        } catch (const std::exception& error) {
            AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                "Crew alert dispatcher failed for sensor fault event " +
                std::to_string(detected_fault->event_id) + ": " + error.what());
        } catch (...) {
            AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                "Crew alert dispatcher failed for sensor fault event " +
                std::to_string(detected_fault->event_id));
        }
    }
    
    return result;
}

std::unordered_map<std::string, SensorValidationManager::ValidationResult> SensorValidationManager::validateBatch(
    const std::unordered_map<std::string, SensorData>& sensor_readings) {
    
    std::unordered_map<std::string, ValidationResult> results;
    auto batch_start = std::chrono::steady_clock::now();
    
    for (const auto& [sensor_id, sensor_data] : sensor_readings) {
        // Infer sensor type from data (in real implementation, this would be provided)
        std::string sensor_type = "unknown";
        if (sensor_data.airspeed_valid) sensor_type = "airspeed";
        else if (sensor_data.altitude_valid) sensor_type = "altitude";
        else if (sensor_data.attitude_valid) sensor_type = "attitude";
        
        results[sensor_id] = validateSensorData(sensor_id, sensor_type, sensor_data);
    }
    
    // Update validations per second metric
    static auto last_rate_update = std::chrono::steady_clock::now();
    static int validations_count = 0;
    
    validations_count += sensor_readings.size();
    auto now = std::chrono::steady_clock::now();
    auto rate_duration = now - last_rate_update;
    
    if (std::chrono::duration<double>(rate_duration).count() >= 1.0) {
        real_time_metrics_.validations_per_second = validations_count;
        validations_count = 0;
        last_rate_update = now;
    }
    
    return results;
}

SensorValidationManager::SensorValidationState SensorValidationManager::getValidationState(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_states_.find(sensor_id);
    if (it != validation_states_.end()) {
        return it->second;
    }
    
    // Return default state
    SensorValidationState state;
    state.sensor_id = sensor_id;
    state.is_currently_valid = true;
    state.current_failure = ValidationFailureType::NO_FAILURE;
    return state;
}

bool SensorValidationManager::isSensorFlagged(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_states_.find(sensor_id);
    if (it != validation_states_.end()) {
        return !it->second.is_currently_valid;
    }
    
    return false;
}

double SensorValidationManager::getTimeSinceFlagged(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_states_.find(sensor_id);
    if (it != validation_states_.end() && !it->second.is_currently_valid) {
        auto duration = std::chrono::steady_clock::now() - it->second.failure_flagged_time;
        return std::chrono::duration<double, std::milli>(duration).count();
    }
    
    return 0.0;
}

void SensorValidationManager::clearFault(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_states_.find(sensor_id);
    if (it != validation_states_.end()) {
        it->second.is_currently_valid = true;
        it->second.current_failure = ValidationFailureType::NO_FAILURE;
        it->second.consecutive_failures = 0;
        it->second.last_valid_time = std::chrono::steady_clock::now();
        it->second.failure_detection_start = {};
        it->second.failure_flagged_time = {};
        it->second.crew_alert_time = {};
        it->second.time_to_flag_ms = 0.0;
        it->second.occurrence_time_is_estimated = true;
        it->second.crew_alert_recorded = false;
        
        AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Cleared fault for sensor: " + sensor_id);
    }
}

SensorValidationManager::ComplianceStatistics SensorValidationManager::get200msComplianceStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return compliance_stats_;
}

StatusCode SensorValidationManager::recordCrewAlert(
    uint64_t event_id,
    std::chrono::steady_clock::time_point alert_time) {

    std::lock_guard<std::mutex> lock(mutex_);

    auto event = std::find_if(
        fault_timing_history_.begin(),
        fault_timing_history_.end(),
        [event_id](const FaultTimingRecord& record) {
            return record.event_id == event_id;
        });

    if (event == fault_timing_history_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    if (event->crew_alert_recorded) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    if (alert_time > std::chrono::steady_clock::now() ||
        alert_time < event->detection_time ||
        alert_time < event->fault_occurrence_time) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    event->crew_alert_time = alert_time;
    event->fault_to_crew_alert_ms = std::chrono::duration<double, std::milli>(
        alert_time - event->fault_occurrence_time).count();
    event->detection_to_crew_alert_ms = std::chrono::duration<double, std::milli>(
        alert_time - event->detection_time).count();
    event->crew_alert_recorded = true;
    event->crew_alert_within_500ms = event->fault_to_crew_alert_ms <= MAX_CREW_ALERT_TIME_MS;

    auto state = std::find_if(
        validation_states_.begin(),
        validation_states_.end(),
        [event_id](const auto& item) {
            return item.second.fault_event_id == event_id;
        });
    if (state != validation_states_.end()) {
        state->second.crew_alert_time = alert_time;
        state->second.crew_alert_recorded = true;
    }

    return StatusCode::OK;
}

std::vector<SensorValidationManager::FaultTimingRecord>
SensorValidationManager::getFaultTimingHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::vector<FaultTimingRecord>(fault_timing_history_.begin(), fault_timing_history_.end());
}

SensorValidationManager::FaultTimingStatistics
SensorValidationManager::getFaultTimingStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    FaultTimingStatistics statistics;
    double detection_time_sum = 0.0;
    double alert_time_sum = 0.0;
    double detection_to_alert_sum = 0.0;

    for (const auto& event : fault_timing_history_) {
        statistics.detected_faults++;
        detection_time_sum += event.fault_to_detection_ms;
        statistics.maximum_fault_to_detection_ms = std::max(
            statistics.maximum_fault_to_detection_ms,
            event.fault_to_detection_ms);

        if (event.occurrence_time_is_estimated) {
            statistics.estimated_occurrence_times++;
        }
        if (event.detection_within_200ms) {
            statistics.detections_within_200ms++;
        } else {
            statistics.detection_timing_violations++;
        }

        if (!event.crew_alert_recorded) {
            statistics.faults_without_crew_alert++;
            continue;
        }

        statistics.crew_alerts_recorded++;
        alert_time_sum += event.fault_to_crew_alert_ms;
        detection_to_alert_sum += event.detection_to_crew_alert_ms;
        if (event.crew_alert_within_500ms) {
            statistics.crew_alerts_within_500ms++;
        } else {
            statistics.crew_alert_timing_violations++;
        }
    }

    if (statistics.detected_faults > 0) {
        statistics.detection_compliance_percentage =
            100.0 * statistics.detections_within_200ms / statistics.detected_faults;
        statistics.average_fault_to_detection_ms = detection_time_sum / statistics.detected_faults;
        statistics.crew_alert_compliance_percentage =
            100.0 * statistics.crew_alerts_within_500ms / statistics.detected_faults;
    }
    if (statistics.crew_alerts_recorded > 0) {
        statistics.average_fault_to_crew_alert_ms = alert_time_sum / statistics.crew_alerts_recorded;
        statistics.average_detection_to_crew_alert_ms =
            detection_to_alert_sum / statistics.crew_alerts_recorded;
    }

    return statistics;
}

void SensorValidationManager::setCrewAlertDispatcher(CrewAlertDispatcher dispatcher) {
    std::lock_guard<std::mutex> lock(mutex_);
    crew_alert_dispatcher_ = std::move(dispatcher);
}

void SensorValidationManager::enableRangeChecking(const std::string& sensor_type, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_configs_.find(sensor_type);
    if (it != validation_configs_.end()) {
        it->second.enable_range_check = enable;
    }
}

void SensorValidationManager::enableRateChecking(const std::string& sensor_type, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_configs_.find(sensor_type);
    if (it != validation_configs_.end()) {
        it->second.enable_rate_check = enable;
    }
}

void SensorValidationManager::enableSpikeDetection(const std::string& sensor_type, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_configs_.find(sensor_type);
    if (it != validation_configs_.end()) {
        it->second.enable_spike_detection = enable;
    }
}

void SensorValidationManager::enableNoiseDetection(const std::string& sensor_type, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_configs_.find(sensor_type);
    if (it != validation_configs_.end()) {
        it->second.enable_noise_detection = enable;
    }
}

void SensorValidationManager::enableFrozenValueDetection(const std::string& sensor_type, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_configs_.find(sensor_type);
    if (it != validation_configs_.end()) {
        it->second.enable_frozen_detection = enable;
    }
}

void SensorValidationManager::enableCrossChecking(const std::string& sensor_type, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = validation_configs_.find(sensor_type);
    if (it != validation_configs_.end()) {
        it->second.enable_cross_check = enable;
    }
}

void SensorValidationManager::registerCrossCheck(const std::string& sensor_id,
                                                const std::vector<std::string>& cross_check_sensors,
                                                double tolerance) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Find sensor type for this ID
    for (auto& [sensor_type, config] : validation_configs_) {
        // In real implementation, would have proper sensor ID to type mapping
        config.cross_check_sensors = cross_check_sensors;
        config.cross_check_tolerance = tolerance;
        config.enable_cross_check = true;
    }
}

SensorValidationManager::RealTimeValidationMetrics SensorValidationManager::getRealTimeMetrics() const {
    RealTimeValidationMetrics result;
    result.active_validations.store(real_time_metrics_.active_validations.load());
    result.validations_per_second.store(real_time_metrics_.validations_per_second.load());
    result.current_latency_ms.store(real_time_metrics_.current_latency_ms.load());
    result.max_latency_ms.store(real_time_metrics_.max_latency_ms.load());
    result.is_200ms_compliant.store(real_time_metrics_.is_200ms_compliant.load());
    result.last_violation_time = real_time_metrics_.last_violation_time;
    return result;
}

SensorValidationManager::ValidationResult SensorValidationManager::validateRange(const std::string& sensor_type,
                                                       const SensorData& data) {
    ValidationResult result;
    result.is_valid = true;
    result.failure_type = ValidationFailureType::NO_FAILURE;
    result.confidence_factor = 1.0;
    
    if (!reasonableness_bounds_) {
        return result;
    }
    
    // Get current flight phase
    auto flight_phase = SensorReasonablenessBounds::determineFlightPhase(data);
    
    // Create a dummy previous data for range checking (rate not needed here)
    SensorData dummy_prev = data;
    
    // Check all sensor data
    auto checks = reasonableness_bounds_->checkAllSensorData(data, dummy_prev, 0.1, flight_phase);
    
    for (const auto& [param, check] : checks) {
        if (!check.value_in_bounds) {
            result.is_valid = false;
            result.failure_type = ValidationFailureType::RANGE_EXCEEDED;
            result.confidence_factor = 0.0;
            result.failure_details = param + " out of range: " + 
                                   std::to_string(check.actual_value) + 
                                   " (" + check.failure_reason + ")";
            break;
        }
    }
    
    return result;
}

SensorValidationManager::ValidationResult SensorValidationManager::validateRate(const std::string& sensor_id,
                                                      const std::string& sensor_type,
                                                      const SensorData& current_data,
                                                      const SensorData& previous_data,
                                                      double dt) {
    ValidationResult result;
    result.is_valid = true;
    result.failure_type = ValidationFailureType::NO_FAILURE;
    result.confidence_factor = 1.0;
    
    if (!reasonableness_bounds_ || dt <= 0) {
        return result;
    }
    
    // Get current flight phase
    auto flight_phase = SensorReasonablenessBounds::determineFlightPhase(current_data);
    
    // Check all sensor data rates
    auto checks = reasonableness_bounds_->checkAllSensorData(current_data, previous_data, dt, flight_phase);
    
    for (const auto& [param, check] : checks) {
        if (!check.rate_in_bounds) {
            result.is_valid = false;
            result.failure_type = ValidationFailureType::RATE_EXCEEDED;
            result.confidence_factor = 0.2;
            result.failure_details = param + " rate exceeded: " + 
                                   std::to_string(check.actual_rate) + 
                                   " units/s";
            break;
        }
    }
    
    return result;
}

SensorValidationManager::ValidationResult SensorValidationManager::detectSpike(
    const MovingStatistics::Trend& trend, double value, double threshold,
    AirspeedEncoding encoding) const {
    ValidationResult result;
    // The aggregate uncertainty combines unlike quantities. Use the actual
    // airspeed transfer resolution only when the bus supplied the data.
    const double resolution = encoding == AirspeedEncoding::ARINC429
        ? 1.0 / avionics::arinc429_utils::AIRSPEED_COUNTS_PER_KNOT
        : std::numeric_limits<double>::epsilon() * std::abs(value);
    const double residual = std::abs(value - trend.expected);
    const bool distinct_step = encoding != AirspeedEncoding::ARINC429 ||
                               trend.step > resolution;
    if (distinct_step && residual > resolution && residual > threshold * trend.residual_sigma) {
        result.is_valid = false;
        result.failure_type = ValidationFailureType::SPIKE_DETECTED;
        result.confidence_factor = 0.3;
        result.failure_details = "Airspeed spike detected at " + std::to_string(value) +
            " knots (expected " + std::to_string(trend.expected) +
            ", step " + std::to_string(trend.step) +
            ", residual sigma " + std::to_string(trend.residual_sigma) + ")";
    }
    return result;
}

SensorValidationManager::ValidationResult SensorValidationManager::detectNoise(
    double rms, double threshold) const {
    ValidationResult result;
    if (rms > threshold) {
        result.is_valid = false;
        result.failure_type = ValidationFailureType::NOISE_EXCESSIVE;
        result.confidence_factor = 0.5;
        result.failure_details = "Excessive noise detected, RMS " + std::to_string(rms);
    }
    return result;
}

SensorValidationManager::ValidationResult SensorValidationManager::detectFrozenValue(
    const std::string& sensor_id, const SensorData& current_data,
    TimePoint timestamp, double threshold_ms) {
    ValidationResult result;
    auto& anchor = sensor_statistics_[sensor_id].unchanged_since;
    const double value = current_data.state.airspeed;
    if (!current_data.airspeed_valid || !std::isfinite(value)) {
        anchor.reset();
    } else if (!anchor || std::abs(value - anchor->value) >= 0.001) {
        anchor = MovingStatistics::Sample{timestamp, value};
    } else {
        // Repeated callbacks do not advance the interval. New acquisitions
        // with the same reading must accumulate against the original sample.
        const double elapsed_ms =
            std::chrono::duration<double, std::milli>(timestamp - anchor->timestamp).count();
        if (elapsed_ms >= threshold_ms) {
            result.is_valid = false;
            result.failure_type = ValidationFailureType::FROZEN_VALUE;
            result.confidence_factor = 0.2;
            result.failure_details = "Value frozen for " + std::to_string(elapsed_ms) + " ms";
        }
    }
    return result;
}

void SensorValidationManager::updateValidationState(const std::string& sensor_id,
                                                   const ValidationResult& result,
                                                   std::optional<TimePoint> fault_occurrence_time,
                                                   int failures_allowed, bool revised_vote) {
    auto& state = validation_states_[sensor_id];
    const bool replace = revised_vote && !state.recent_validations.empty();
    const bool failure_counted = replace && !state.recent_validations.back().is_valid;
    if (replace) {
        state.recent_validations.back() = result;
    } else {
        ++state.total_validations;
        state.recent_validations.push_back(result);
    }
    if (state.recent_validations.size() > 100) {
        state.recent_validations.pop_front();
    }
    
    // Update average confidence
    double total_confidence = 0.0;
    for (const auto& val : state.recent_validations) {
        total_confidence += val.confidence_factor;
    }
    state.average_confidence = total_confidence / state.recent_validations.size();
    
    // Handle state transitions with 200ms timing enforcement
    if (result.is_valid && !state.is_currently_valid) {
        // Transition from invalid to valid
        state.is_currently_valid = true;
        state.current_failure = ValidationFailureType::NO_FAILURE;
        state.consecutive_failures = 0;
        state.last_valid_time = result.validation_time;
        state.failure_detection_start = {};
        state.failure_flagged_time = {};
        state.crew_alert_time = {};
        state.time_to_flag_ms = 0.0;
        state.occurrence_time_is_estimated = true;
        state.crew_alert_recorded = false;
        
        AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                   "Sensor " + sensor_id + " returned to valid state");
        
    } else if (!result.is_valid) {
        if (state.is_currently_valid && state.consecutive_failures == 0) {
            const auto detection_time = std::chrono::steady_clock::now();
            const auto sample_time = result.validation_time <= detection_time
                ? result.validation_time
                : detection_time;
            const auto supplied_occurrence = fault_occurrence_time.value_or(sample_time);
            const bool supplied_time_is_valid = fault_occurrence_time.has_value() &&
                supplied_occurrence <= detection_time;

            state.failure_detection_start = supplied_time_is_valid ? supplied_occurrence : sample_time;
            state.occurrence_time_is_estimated = !supplied_time_is_valid;
        }

        if (!failure_counted) {
            ++state.consecutive_failures;
        }
        
        if (state.is_currently_valid && state.consecutive_failures >= failures_allowed) {
            // Transition from valid to invalid
            state.is_currently_valid = false;
            state.current_failure = result.failure_type;
            state.failure_flagged_time = std::chrono::steady_clock::now();
            
            // Calculate time to flag
            auto flag_duration = state.failure_flagged_time - state.failure_detection_start;
            state.time_to_flag_ms = std::chrono::duration<double, std::milli>(flag_duration).count();

            FaultTimingRecord timing_record;
            timing_record.event_id = next_fault_event_id_++;
            timing_record.sensor_id = sensor_id;
            timing_record.failure_type = result.failure_type;
            timing_record.fault_occurrence_time = state.failure_detection_start;
            timing_record.detection_time = state.failure_flagged_time;
            timing_record.fault_to_detection_ms = state.time_to_flag_ms;
            timing_record.occurrence_time_is_estimated = state.occurrence_time_is_estimated;
            timing_record.detection_within_200ms =
                timing_record.fault_to_detection_ms <= MAX_FAULT_DETECTION_TIME_MS;
            state.fault_event_id = timing_record.event_id;
            state.crew_alert_recorded = false;
            state.crew_alert_time = {};

            fault_timing_history_.push_back(timing_record);
            if (fault_timing_history_.size() > FAULT_TIMING_HISTORY_SIZE) {
                fault_timing_history_.pop_front();
            }
            
            // Update 200ms compliance statistics
            compliance_stats_.total_detections++;
            if (timing_record.detection_within_200ms) {
                compliance_stats_.detections_within_200ms++;
            } else {
                state.violations_200ms++;
                compliance_stats_.violations_by_sensor[sensor_id]++;
                real_time_metrics_.is_200ms_compliant = false;
                real_time_metrics_.last_violation_time = result.validation_time;
                
                AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                             "200ms VIOLATION: Sensor " + sensor_id + 
                             " flagged in " + std::to_string(state.time_to_flag_ms) + " ms");
            }
            
            // Update max and average detection times
            compliance_stats_.max_detection_time_ms = std::max(
                compliance_stats_.max_detection_time_ms, 
                state.time_to_flag_ms
            );
            
            double total_time = compliance_stats_.avg_detection_time_ms * 
                               (compliance_stats_.total_detections - 1);
            compliance_stats_.avg_detection_time_ms = 
                (total_time + state.time_to_flag_ms) / compliance_stats_.total_detections;
            
            // Update compliance percentage
            compliance_stats_.compliance_percentage = 
                (100.0 * compliance_stats_.detections_within_200ms) / 
                compliance_stats_.total_detections;
            
            AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                         "Sensor " + sensor_id + " flagged as invalid: " + 
                         result.failure_details + 
                         " (detection time: " + std::to_string(state.time_to_flag_ms) + " ms)");
        }
    } else if (result.is_valid) {
        // Reset consecutive failures on valid reading
        state.consecutive_failures = 0;
        state.last_valid_time = result.validation_time;
        if (state.is_currently_valid) {
            state.failure_detection_start = {};
            state.occurrence_time_is_estimated = true;
        }
    }
    
    // Update state metrics
    state.max_detection_time_ms = std::max(state.max_detection_time_ms, state.time_to_flag_ms);
    if (!replace && state.total_validations > 0) {
        state.avg_detection_time_ms = 
            ((state.avg_detection_time_ms * (state.total_validations - 1)) + 
             state.time_to_flag_ms) / state.total_validations;
    }
}

void SensorValidationManager::MovingStatistics::addValue(TimePoint timestamp, double value) {
    if (count > 0) {
        auto& latest = samples[(next + samples.size() - 1) % samples.size()];
        if (latest.timestamp == timestamp) {
            latest.value = value;
            return;
        }
    }
    samples[next] = {timestamp, value};
    next = (next + 1) % samples.size();
    count = std::min(count + 1, samples.size());
}

SensorValidationManager::MovingStatistics::Trend
SensorValidationManager::MovingStatistics::fitTrend() const {
    // Fit once at the acquisition times. Use the same residuals for the
    // individual spike check and the noise across the entire window.
    if (count == 0) return {};
    const auto& latest = samples[(next + samples.size() - 1) % samples.size()];
    const auto elapsed = [&](size_t index) {
        return std::chrono::duration<double>(samples[index].timestamp - latest.timestamp).count();
    };
    double mean = 0.0;
    double mean_time = 0.0;
    for (size_t i = 0; i < count; ++i) {
        mean += samples[i].value;
        mean_time += elapsed(i);
    }
    mean /= count;
    mean_time /= count;
    double covariance = 0.0;
    double variance = 0.0;
    for (size_t i = 0; i < count; ++i) {
        const double dt = elapsed(i) - mean_time;
        covariance += dt * (samples[i].value - mean);
        variance += dt * dt;
    }
    const double slope = variance > 0.0 ? covariance / variance : 0.0;
    double energy = 0.0;
    for (size_t i = 0; i < count; ++i) {
        const double residual = samples[i].value - mean - slope * (elapsed(i) - mean_time);
        energy += residual * residual;
    }
    // The fitted intercept and, when observable, slope consume one degree
    // of freedom each. The noise limit still applies to the original RMS.
    const size_t parameters = variance > 0.0 ? 2 : 1;
    const double rms = std::sqrt(energy / count);
    const double sigma = count > parameters ? std::sqrt(energy / (count - parameters)) : rms;
    const double step = count > 1
        ? std::abs(latest.value - samples[(next + samples.size() - 2) % samples.size()].value)
        : 0.0;
    return {mean - slope * mean_time, rms, sigma, step};
}

} // namespace ap
