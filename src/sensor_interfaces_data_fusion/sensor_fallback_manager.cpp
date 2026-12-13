#include "sensor_fallback_manager.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "certification.h"
#include <algorithm>
#include <cmath>

namespace ap {

SensorFallbackManager::SensorFallbackManager() 
    : last_update_time_(std::chrono::steady_clock::now()) {
    // Initialize statistics
    statistics_.total_fallbacks_triggered = 0;
    statistics_.active_fallbacks = 0;
    statistics_.avg_time_in_fallback_ms = 0.0;
    statistics_.max_time_in_fallback_ms = 0.0;
    statistics_.stats_start_time = std::chrono::steady_clock::now();
}

StatusCode SensorFallbackManager::initialize() {
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Fallback data source management when primary sensors fail");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Clear all existing data
    fallback_configs_.clear();
    active_fallbacks_.clear();
    sensor_health_.clear();
    last_known_good_.clear();
    previous_sensor_values_.clear();
    rate_of_change_states_.clear();
    
    // Reset statistics
    statistics_.total_fallbacks_triggered = 0;
    statistics_.active_fallbacks = 0;
    statistics_.fallbacks_by_type.clear();
    statistics_.failures_by_mode.clear();
    statistics_.avg_time_in_fallback_ms = 0.0;
    statistics_.max_time_in_fallback_ms = 0.0;
    statistics_.stats_start_time = std::chrono::steady_clock::now();
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Sensor fallback manager initialized");
    return StatusCode::OK;
}

StatusCode SensorFallbackManager::configureFallback(const FallbackConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (config.sensor_type.empty()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Invalid fallback config: empty sensor type");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Validate configuration
    if (config.primary_sensor_ids.empty()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Invalid fallback config: no primary sensors");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Store configuration
    fallback_configs_[config.sensor_type] = config;
    
    // Initialize health metrics for all sensors in config
    for (const auto& sensor_id : config.primary_sensor_ids) {
        if (sensor_health_.find(sensor_id) == sensor_health_.end()) {
            SensorHealthMetrics health;
            health.sensor_id = sensor_id;
            health.is_valid = true;
            health.current_failure_mode = FailureMode::NO_FAILURE;
            health.consecutive_failures = 0;
            health.failure_rate_per_hour = 0.0;
            health.last_valid_reading = std::chrono::steady_clock::now();
            health.mean_time_between_failures_hours = 0.0;
            sensor_health_[sensor_id] = health;
        }
    }
    
    for (const auto& sensor_id : config.fallback_sensor_ids) {
        if (sensor_health_.find(sensor_id) == sensor_health_.end()) {
            SensorHealthMetrics health;
            health.sensor_id = sensor_id;
            health.is_valid = true;
            health.current_failure_mode = FailureMode::NO_FAILURE;
            health.consecutive_failures = 0;
            health.failure_rate_per_hour = 0.0;
            health.last_valid_reading = std::chrono::steady_clock::now();
            health.mean_time_between_failures_hours = 0.0;
            sensor_health_[sensor_id] = health;
        }
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Configured fallback for sensor type: " + config.sensor_type);
    
    return StatusCode::OK;
}

StatusCode SensorFallbackManager::processSensorData(const std::string& sensor_type,
                                                   const SensorData& primary_data,
                                                   const std::vector<SensorData>& all_sensor_data,
                                                   SensorData& output_data) {
    std::lock_guard<std::mutex> lock(mutex_);

    output_data = primary_data;
    
    // Check if we have fallback configuration for this sensor type
    auto config_it = fallback_configs_.find(sensor_type);
    if (config_it == fallback_configs_.end()) {
        // No fallback configured, use primary data as-is
        output_data = primary_data;
        return StatusCode::OK;
    }
    
    const FallbackConfig& config = config_it->second;
    
    // Detect failure mode in primary sensor
    FailureMode failure_mode = detectFailureMode(primary_data, config.primary_sensor_ids[0]);
    
    // Update sensor health
    updateSensorHealth(config.primary_sensor_ids[0], 
                      failure_mode == FailureMode::NO_FAILURE,
                      failure_mode);
    
    // If primary is healthy, use it
    if (failure_mode == FailureMode::NO_FAILURE) {
        output_data = primary_data;
        
        // Clear any active fallback
        auto fallback_it = active_fallbacks_.find(sensor_type);
        if (fallback_it != active_fallbacks_.end()) {
            auto duration = std::chrono::steady_clock::now() - fallback_it->second.fallback_start_time;
            double duration_ms = std::chrono::duration<double, std::milli>(duration).count();
            
            // Update statistics
            statistics_.active_fallbacks--;
            statistics_.max_time_in_fallback_ms = std::max(statistics_.max_time_in_fallback_ms, duration_ms);
            
            AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                       "Fallback cleared for " + sensor_type + " after " + 
                       std::to_string(duration_ms) + " ms");
            
            active_fallbacks_.erase(fallback_it);
        }
        
        // Store as last known good
        if (sensor_type == "airspeed" && primary_data.airspeed_valid) {
            last_known_good_[sensor_type] = {primary_data.state.airspeed, primary_data.timestamp};
        } else if (sensor_type == "altitude" && primary_data.altitude_valid) {
            last_known_good_[sensor_type] = {primary_data.state.altitude, primary_data.timestamp};
        }
        
        return StatusCode::OK;
    }
    
    // Primary sensor failed, need fallback
    AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                   "Primary sensor failure detected for " + sensor_type + 
                   ", failure mode: " + std::to_string(static_cast<int>(failure_mode)));
    
    // Select best fallback source
    const auto [source_type, source_id, measurement] = selectDataSource(sensor_type, all_sensor_data);
    
    // Create or update fallback status
    FallbackStatus status{};
    status.sensor_type = sensor_type;
    status.active_source = source_type;
    status.active_sensor_id = source_id;
    status.detected_failure = failure_mode;
    status.is_degraded = (source_type != DataSourceType::PRIMARY_SENSOR);
    
    auto existing_fallback = active_fallbacks_.find(sensor_type);
    if (existing_fallback != active_fallbacks_.end()) {
        status.fallback_start_time = existing_fallback->second.fallback_start_time;
    } else {
        status.fallback_start_time = std::chrono::steady_clock::now();
        statistics_.total_fallbacks_triggered++;
        statistics_.active_fallbacks++;
        statistics_.fallbacks_by_type[sensor_type]++;
        statistics_.failures_by_mode[failure_mode]++;
    }
    
    auto duration = std::chrono::steady_clock::now() - status.fallback_start_time;
    status.time_in_fallback_ms = std::chrono::duration<double, std::milli>(duration).count();
    
    // Apply fallback based on selected source
    switch (source_type) {
        case DataSourceType::SECONDARY_SENSOR:
        case DataSourceType::TERTIARY_SENSOR: {
            if (!measurement) return StatusCode::ERROR_INVALID_SOURCE;
            output_data = *measurement;
            status.data_quality_factor = std::min(0.9, output_data.signalQuality);
            status.status_message = "Using backup sensor";
            break;
        }

        case DataSourceType::ANALYTICAL_MODEL: {
            if (config.enable_analytical_model && config.analytical_model) {
                double model_value = config.analytical_model(primary_data);
                output_data = primary_data; // Copy structure
                
                if (sensor_type == "airspeed") {
                    output_data.state.airspeed = model_value;
                    output_data.airspeed_valid = true;
                } else if (sensor_type == "altitude") {
                    output_data.state.altitude = model_value;
                    output_data.altitude_valid = true;
                }
                
                status.data_quality_factor = config.analytical_model_confidence;
                status.status_message = "Using analytical model";
            }
            break;
        }
        
        case DataSourceType::LAST_KNOWN_GOOD: {
            if (config.enable_last_known_good && !isFrozenValueTimeout(sensor_type)) {
                auto lkg_it = last_known_good_.find(sensor_type);
                if (lkg_it != last_known_good_.end()) {
                    output_data = primary_data;
                    output_data.timestamp = lkg_it->second.second;
                    output_data.state.timestamp = output_data.timestamp;
                    output_data.fusion_metadata.fusion_time = output_data.timestamp;
                    if (sensor_type == "airspeed") {
                        output_data.state.airspeed = lkg_it->second.first;
                        output_data.airspeed_valid = true;
                    } else if (sensor_type == "altitude") {
                        output_data.state.altitude = lkg_it->second.first;
                        output_data.altitude_valid = true;
                    }
                    
                    status.data_quality_factor = 0.5; // Degraded quality for frozen value
                    status.status_message = "Using last known good value";
                }
            }
            break;
        }
        
        case DataSourceType::DEFAULT_SAFE_VALUE: {
            output_data = primary_data; // Copy structure
            
            if (sensor_type == "airspeed") {
                output_data.state.airspeed = config.default_safe_value;
                output_data.airspeed_valid = true;
            } else if (sensor_type == "altitude") {
                output_data.state.altitude = config.default_safe_value;
                output_data.altitude_valid = true;
            }
            
            status.data_quality_factor = 0.3; // Low quality for default
            status.status_message = "Using default safe value: " + config.default_safe_value_description;
            break;
        }
        
        default:
            // Should not reach here
            output_data = primary_data;
            status.data_quality_factor = 0.0;
            status.status_message = "No fallback available";
            break;
    }
    
    if (sensor_type == "airspeed") output_data.airspeed_knots = output_data.state.airspeed;
    if (sensor_type == "altitude") output_data.altitude_ft = output_data.state.altitude;

    // Store active fallback status
    active_fallbacks_[sensor_type] = status;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Fallback active for " + sensor_type + ": " + status.status_message);
    
    return StatusCode::OK;
}

void SensorFallbackManager::reportSensorFailure(const std::string& sensor_id,
                                               FailureMode failure_mode,
                                               std::chrono::steady_clock::time_point timestamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto health_it = sensor_health_.find(sensor_id);
    if (health_it != sensor_health_.end()) {
        auto& health = health_it->second;
        
        health.current_failure_mode = failure_mode;
        health.is_valid = (failure_mode == FailureMode::NO_FAILURE);
        health.last_failure_time = timestamp;
        
        if (failure_mode != FailureMode::NO_FAILURE) {
            health.consecutive_failures++;
            health.recent_failures.push_back({timestamp, failure_mode});
            
            // Keep only last 100 failures
            if (health.recent_failures.size() > 100) {
                health.recent_failures.erase(health.recent_failures.begin());
            }
            
            // Calculate failure rate
            auto duration = timestamp - statistics_.stats_start_time;
            double hours = std::chrono::duration<double, std::ratio<3600>>(duration).count();
            if (hours > 0) {
                health.failure_rate_per_hour = health.recent_failures.size() / hours;
            }
        } else {
            health.consecutive_failures = 0;
            health.last_valid_reading = timestamp;
        }
    }
}

SensorFallbackManager::FallbackStatus SensorFallbackManager::getFallbackStatus(const std::string& sensor_type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = active_fallbacks_.find(sensor_type);
    if (it != active_fallbacks_.end()) {
        return it->second;
    }
    
    // Return no fallback status
    FallbackStatus status{};
    status.sensor_type = sensor_type;
    status.active_source = DataSourceType::PRIMARY_SENSOR;
    status.detected_failure = FailureMode::NO_FAILURE;
    status.is_degraded = false;
    status.data_quality_factor = 1.0;
    status.status_message = "Primary sensor operational";
    return status;
}

std::unordered_map<std::string, SensorFallbackManager::FallbackStatus> SensorFallbackManager::getAllFallbackStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_fallbacks_;
}

SensorFallbackManager::SensorHealthMetrics SensorFallbackManager::getSensorHealth(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = sensor_health_.find(sensor_id);
    if (it != sensor_health_.end()) {
        return it->second;
    }
    
    // Return default healthy status
    SensorHealthMetrics health;
    health.sensor_id = sensor_id;
    health.is_valid = true;
    health.current_failure_mode = FailureMode::NO_FAILURE;
    health.consecutive_failures = 0;
    health.failure_rate_per_hour = 0.0;
    health.last_valid_reading = std::chrono::steady_clock::now();
    return health;
}

bool SensorFallbackManager::isAnyFallbackActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return !active_fallbacks_.empty();
}

double SensorFallbackManager::getDataQualityFactor(const std::string& sensor_type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = active_fallbacks_.find(sensor_type);
    if (it != active_fallbacks_.end()) {
        return it->second.data_quality_factor;
    }
    
    return 1.0; // Full quality if no fallback active
}

void SensorFallbackManager::enableAnalyticalFallback(const std::string& sensor_type, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = fallback_configs_.find(sensor_type);
    if (it != fallback_configs_.end()) {
        it->second.enable_analytical_model = enable;
    }
}

void SensorFallbackManager::setAnalyticalModel(const std::string& sensor_type,
                                              std::function<double(const SensorData&)> model,
                                              double confidence) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = fallback_configs_.find(sensor_type);
    if (it != fallback_configs_.end()) {
        it->second.analytical_model = model;
        it->second.analytical_model_confidence = std::max(0.0, std::min(1.0, confidence));
    }
}

void SensorFallbackManager::clearSensorFailureHistory(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = sensor_health_.find(sensor_id);
    if (it != sensor_health_.end()) {
        it->second.recent_failures.clear();
        it->second.consecutive_failures = 0;
        it->second.failure_rate_per_hour = 0.0;
    }
}

SensorFallbackManager::FallbackStatistics SensorFallbackManager::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return statistics_;
}

SensorFallbackManager::FailureMode SensorFallbackManager::detectFailureMode(const SensorData& sensor_data,
                                                    const std::string& sensor_id) {
    AP_REQUIREMENT_TRACE("FR-SIF-06", "System shall flag invalid or spurious sensor data including frozen pitot tube conditions");

    bool has_valid_data = sensor_data.airspeed_valid || sensor_data.altitude_valid ||
                         sensor_data.attitude_valid || sensor_data.aoa_valid;

    if (!has_valid_data) {
        return FailureMode::TOTAL_FAILURE;
    }

    // Check for range exceedances
    if (sensor_data.airspeed_valid) {
        if (!std::isfinite(sensor_data.state.airspeed) ||
            sensor_data.state.airspeed < 0 || sensor_data.state.airspeed > 600) {
            return FailureMode::RANGE_EXCEEDANCE;
        }
    }

    if (sensor_data.altitude_valid) {
        if (!std::isfinite(sensor_data.state.altitude) ||
            sensor_data.state.altitude < -2000 || sensor_data.state.altitude > 60000) {
            return FailureMode::RANGE_EXCEEDANCE;
        }
    }

    // Check for external frozen pitot notification (from FrozenPitotFallbackIntegration)
    auto frozen_state_it = frozen_pitot_states_.find(sensor_id);
    if (frozen_state_it != frozen_pitot_states_.end() && frozen_state_it->second.frozen_detected) {
        auto time_since_detection = std::chrono::steady_clock::now() -
                                    frozen_state_it->second.detection_time;
        if (time_since_detection < std::chrono::seconds(30)) {
            return FailureMode::FROZEN_VALUE;
        }
    }

    // Count acquired samples, since the consumer can run faster than the bus.
    const auto received = std::chrono::steady_clock::now();
    const auto now = sensor_data.timestamp == TimePoint{} ? received : sensor_data.timestamp;
    if (now > received) return FailureMode::INTERMITTENT;
    double current_value = 0.0;
    std::string value_key = sensor_id;

    if (sensor_data.airspeed_valid) {
        current_value = sensor_data.state.airspeed;
        value_key = sensor_id + "_airspeed";
    } else if (sensor_data.altitude_valid) {
        current_value = sensor_data.state.altitude;
        value_key = sensor_id + "_altitude";
    }

    auto [previous, inserted] = previous_sensor_values_.try_emplace(
        value_key, PreviousSensorValue{current_value, current_value, now, 0});
    if (!inserted) {
        auto& history = previous->second;
        if (now < history.timestamp) return FailureMode::INTERMITTENT;
        if (now > history.timestamp) {
            // A changing quantized value can move to either side of its first reading.
            history.minimum_value = std::min(history.minimum_value, current_value);
            history.maximum_value = std::max(history.maximum_value, current_value);
            if (history.maximum_value - history.minimum_value >= FROZEN_VALUE_TOLERANCE) {
                history.minimum_value = current_value;
                history.maximum_value = current_value;
                history.frozen_sample_count = 0;
            } else if (history.frozen_sample_count < FROZEN_SAMPLE_THRESHOLD) {
                ++history.frozen_sample_count;
                if (history.frozen_sample_count == FROZEN_SAMPLE_THRESHOLD) {
                    AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                                   "Frozen value detected for sensor " + sensor_id);
                }
            }
            history.timestamp = now;
        }
        if (history.frozen_sample_count == FROZEN_SAMPLE_THRESHOLD) return FailureMode::FROZEN_VALUE;
    }

    // Rate exceedance detection
    auto rate_it = rate_of_change_states_.find(value_key);
    if (rate_it != rate_of_change_states_.end()) {
        auto time_diff = std::chrono::duration<double>(now - rate_it->second.last_time).count();

        if (time_diff > 0.001) {
            double rate = std::abs(current_value - rate_it->second.last_value) / time_diff;

            double max_rate = sensor_data.airspeed_valid ? MAX_AIRSPEED_RATE_KTS_SEC : MAX_ALTITUDE_RATE_FT_SEC;

            if (rate > max_rate) {
                AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                    "Rate exceedance detected for sensor: " + sensor_id +
                    " (rate=" + std::to_string(rate) + ", max=" + std::to_string(max_rate) + ")");
                return FailureMode::RATE_EXCEEDANCE;
            }
        }

        rate_it->second.last_value = current_value;
        rate_it->second.last_time = now;
    } else {
        RateOfChangeState new_state;
        new_state.last_value = current_value;
        new_state.last_time = now;
        new_state.max_rate_per_second = sensor_data.airspeed_valid ?
            MAX_AIRSPEED_RATE_KTS_SEC : MAX_ALTITUDE_RATE_FT_SEC;
        rate_of_change_states_[value_key] = new_state;
    }

    return FailureMode::NO_FAILURE;
}

SensorFallbackManager::SourceSelection SensorFallbackManager::selectDataSource(
    const std::string& sensor_type, const std::vector<SensorData>& all_sensor_data) const {
    const auto& config = fallback_configs_.at(sensor_type);
    const auto now = std::chrono::steady_clock::now();
    // Slot zero is the rejected primary. Named backups must match their registered
    // identity. Inputs without identifiers follow the configured physical order.
    for (size_t channel = 0; channel < config.fallback_sensor_ids.size(); ++channel) {
        const auto& id = config.fallback_sensor_ids[channel];
        const auto health = sensor_health_.find(id);
        if (id.empty() || health == sensor_health_.end() || !health->second.is_valid ||
            std::find(config.primary_sensor_ids.begin(), config.primary_sensor_ids.end(), id) !=
                config.primary_sensor_ids.end()) {
            continue;
        }
        for (size_t index = 1; index < all_sensor_data.size(); ++index) {
            const auto& sample = all_sensor_data[index];
            const auto& source = sample.fusion_metadata.source_id;
            if (source.empty() ? index != channel + 1 : source != id) continue;
            if (sample.timestamp == TimePoint{} || sample.timestamp > now ||
                now - sample.timestamp > std::chrono::milliseconds(200) ||
                !std::isfinite(sample.signalQuality) || sample.signalQuality <= 0.0 ||
                sample.signalQuality > 1.0) continue;
            const bool valid = (sensor_type == "airspeed" && sample.airspeed_valid &&
                                sample.state.airspeed >= 0.0 && sample.state.airspeed <= 600.0) ||
                               (sensor_type == "altitude" && sample.altitude_valid &&
                                sample.state.altitude >= -2000.0 && sample.state.altitude <= 60000.0);
            if (valid) {
                return {channel == 0 ? DataSourceType::SECONDARY_SENSOR : DataSourceType::TERTIARY_SENSOR,
                        id, &sample};
            }
        }
    }

    // Try analytical model
    if (config.enable_analytical_model && config.analytical_model) {
        return {DataSourceType::ANALYTICAL_MODEL, "analytical_model"};
    }
    
    // Try last known good
    if (config.enable_last_known_good && !isFrozenValueTimeout(sensor_type)) {
        return {DataSourceType::LAST_KNOWN_GOOD, "last_known_good"};
    }
    
    // Fall back to default safe value
    return {DataSourceType::DEFAULT_SAFE_VALUE, "default_safe"};
}

bool SensorFallbackManager::isFrozenValueTimeout(const std::string& sensor_type) const {
    auto config_it = fallback_configs_.find(sensor_type);
    if (config_it == fallback_configs_.end()) {
        return true;
    }
    
    auto lkg_it = last_known_good_.find(sensor_type);
    if (lkg_it == last_known_good_.end()) {
        return true;
    }
    
    auto duration = std::chrono::steady_clock::now() - lkg_it->second.second;
    double duration_ms = std::chrono::duration<double, std::milli>(duration).count();
    
    return duration_ms > config_it->second.max_frozen_duration_ms;
}

void SensorFallbackManager::updateSensorHealth(const std::string& sensor_id, 
                                              bool is_valid, 
                                              FailureMode failure_mode) {
    auto health_it = sensor_health_.find(sensor_id);
    if (health_it != sensor_health_.end()) {
        auto& health = health_it->second;
        health.is_valid = is_valid;
        health.current_failure_mode = failure_mode;
        
        if (is_valid) {
            health.last_valid_reading = std::chrono::steady_clock::now();
            health.consecutive_failures = 0;
        } else {
            health.consecutive_failures++;
            health.last_failure_time = std::chrono::steady_clock::now();
            health.recent_failures.push_back({health.last_failure_time, failure_mode});
            
            // Limit history size
            if (health.recent_failures.size() > 100) {
                health.recent_failures.erase(health.recent_failures.begin());
            }
        }
    }
}

double SensorFallbackManager::calculateQualityFactor(DataSourceType source_type, 
                                                   const SensorHealthMetrics& sensor_health) const {
    double base_quality = 1.0;
    
    switch (source_type) {
        case DataSourceType::PRIMARY_SENSOR:
            base_quality = 1.0;
            break;
        case DataSourceType::SECONDARY_SENSOR:
            base_quality = 0.9;
            break;
        case DataSourceType::TERTIARY_SENSOR:
            base_quality = 0.8;
            break;
        case DataSourceType::ANALYTICAL_MODEL:
            base_quality = 0.7;
            break;
        case DataSourceType::CROSS_CHANNEL_DATA:
            base_quality = 0.85;
            break;
        case DataSourceType::LAST_KNOWN_GOOD:
            base_quality = 0.5;
            break;
        case DataSourceType::DEFAULT_SAFE_VALUE:
            base_quality = 0.3;
            break;
    }
    
    // Adjust based on sensor health
    if (sensor_health.consecutive_failures > 0) {
        base_quality *= std::max(0.5, 1.0 - (sensor_health.consecutive_failures * 0.1));
    }
    
    return base_quality;
}

void SensorFallbackManager::notifyFrozenPitotDetected(const std::string& sensor_id,
                                                      double confidence,
                                                      std::chrono::steady_clock::time_point timestamp) {
    AP_REQUIREMENT_TRACE("FR-SIF-06", "System shall flag invalid sensor data including frozen pitot");
    AP_REQUIREMENT_TRACE("FR-SIF-07", "System shall trigger fallback data sources when invalid sensor data detected");

    {
        std::lock_guard<std::mutex> lock(mutex_);

        FrozenPitotState state;
        state.frozen_detected = true;
        state.detection_confidence = confidence;
        state.detection_time = timestamp;
        state.last_update = std::chrono::steady_clock::now();

        frozen_pitot_states_[sensor_id] = state;
        statistics_.failures_by_mode[FailureMode::FROZEN_VALUE]++;
    }

    reportSensorFailure(sensor_id, FailureMode::FROZEN_VALUE, timestamp);

    AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
        "Frozen pitot notification received for sensor: " + sensor_id +
        " (confidence=" + std::to_string(confidence) + ")");

}

void SensorFallbackManager::notifyFrozenPitotRecovered(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = frozen_pitot_states_.find(sensor_id);
    if (it != frozen_pitot_states_.end()) {
        it->second.frozen_detected = false;
        it->second.last_update = std::chrono::steady_clock::now();
    }

    auto prev_it = previous_sensor_values_.find(sensor_id + "_airspeed");
    if (prev_it != previous_sensor_values_.end()) {
        prev_it->second.frozen_sample_count = 0;
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
        "Frozen pitot recovery notification for sensor: " + sensor_id);
}

bool SensorFallbackManager::isFrozenPitotFallbackActive(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto frozen_it = frozen_pitot_states_.find(sensor_id);
    if (frozen_it != frozen_pitot_states_.end() && frozen_it->second.frozen_detected) {
        return true;
    }

    auto health_it = sensor_health_.find(sensor_id);
    if (health_it != sensor_health_.end() &&
        health_it->second.current_failure_mode == FailureMode::FROZEN_VALUE) {
        return true;
    }

    return false;
}

} // namespace ap
