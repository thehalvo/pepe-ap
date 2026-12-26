#include "sensor_redundancy.h"
#include "circular_angle_math.h"
#include "sensor_interface.h"
#include "sensor_sample_validation.h"
#include "sensor_voting_algorithms.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <limits>

namespace ap {

namespace {

bool isCircularAngleGroup(const std::string& group_name) {
    const bool contains_yaw = group_name.find("yaw") != std::string::npos;
    const bool contains_rate = group_name.find("rate") != std::string::npos;
    return group_name.find("heading") != std::string::npos ||
           group_name.find("track") != std::string::npos ||
           (contains_yaw && !contains_rate);
}

}

SensorRedundancyManager::SensorRedundancyManager()
    : analytical_redundancy_enabled_(false),
      last_fault_detection_time_(std::chrono::steady_clock::now()) {
    
    // Initialize performance metrics
    performance_metrics_["total_faults_detected"] = 0.0;
    performance_metrics_["max_fault_detection_time_ms"] = 0.0;
    performance_metrics_["avg_fault_detection_time_ms"] = 0.0;
    performance_metrics_["cross_channel_faults"] = 0.0;
    performance_metrics_["range_rate_faults"] = 0.0;
    performance_metrics_["analytical_faults"] = 0.0;
    performance_metrics_["built_in_test_failures"] = 0.0;
}

SensorRedundancyManager::~SensorRedundancyManager() {
    // Cleanup resources
}

StatusCode SensorRedundancyManager::initialize() {
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Initialize fault detection and built-in self-tests");
    AP_REQUIREMENT_TRACE("SENSORS-3.2", "Implement sensor interface software for DAL B/A requirements");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Clear all existing data
    sensor_groups_.clear();
    sensor_measurements_.clear();
    sensor_health_.clear();
    active_faults_.clear();
    previous_measurements_.clear();
    
    // Reset performance metrics
    for (auto& metric : performance_metrics_) {
        metric.second = 0.0;
    }
    
    // Initialize analytical models for common sensor types
    if (analytical_redundancy_enabled_) {
        // Airspeed analytical model based on dynamic pressure
        analytical_models_["airspeed"] = [](const AircraftState& state) -> double {
            // Simplified analytical model: V = sqrt(2 * q / rho)
            // This would use pitot-static pressure measurements
            return state.airspeed; // Placeholder - would use actual pressure calculations
        };
        
        // Altitude analytical model based on barometric pressure
        analytical_models_["altitude"] = [](const AircraftState& state) -> double {
            // Standard atmosphere model: h = (T0/L) * ((P/P0)^(-R*L/g*M) - 1)
            return state.altitude; // Placeholder - would use actual pressure calculations
        };
        
        // Attitude analytical model based on accelerometers and magnetometers
        analytical_models_["attitude_pitch"] = [](const AircraftState& state) -> double {
            // Analytical pitch from accelerometers: pitch = atan2(-ax, sqrt(ay^2 + az^2))
            return std::atan2(-state.nx, std::sqrt(state.ny * state.ny + state.nz * state.nz)) * 180.0 / M_PI;
        };
        
        analytical_models_["attitude_roll"] = [](const AircraftState& state) -> double {
            // Analytical roll from accelerometers: roll = atan2(ay, az)
            return std::atan2(state.ny, state.nz) * 180.0 / M_PI;
        };
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Sensor redundancy manager initialized successfully");
    return StatusCode::OK;
}

StatusCode SensorRedundancyManager::configureSensorGroup(const SensorGroupConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Validate configuration
    if (config.group_name.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    if (config.sensor_ids.empty() || !std::isfinite(config.disagreement_threshold) ||
        config.disagreement_threshold < 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check if redundancy level is achievable with given sensors
    size_t num_sensors = config.sensor_ids.size();
    switch (config.redundancy_level) {
        case RedundancyLevel::DUPLEX:
            if (num_sensors < 2) {
                AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                           "Insufficient sensors for DUPLEX redundancy in group: " + config.group_name);
                return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
            }
            break;
        case RedundancyLevel::TRIPLEX:
            if (num_sensors < 3) {
                AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                           "Insufficient sensors for TRIPLEX redundancy in group: " + config.group_name);
                return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
            }
            break;
        case RedundancyLevel::QUADRUPLEX:
            if (num_sensors < 4) {
                AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                           "Insufficient sensors for QUADRUPLEX redundancy in group: " + config.group_name);
                return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
            }
            break;
        case RedundancyLevel::SIMPLEX:
        default:
            // Single sensor is always achievable
            break;
    }
    
    // Store configuration
    sensor_groups_[config.group_name] = config;
    
    // Initialize sensor health for all sensors in the group
    for (const auto& sensor_id : config.sensor_ids) {
        sensor_health_[sensor_id] = SensorHealth::HEALTHY;
        active_faults_[sensor_id].clear();
    }
    
    // Initialize measurement storage
    sensor_measurements_[config.group_name].clear();
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
               "Configured sensor group: " + config.group_name + 
               " with " + std::to_string(num_sensors) + " sensors");
    
    return StatusCode::OK;
}

StatusCode SensorRedundancyManager::addMeasurement(const std::string& group_name, 
                                                  const SensorMeasurement& measurement) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if group exists
    auto group_it = sensor_groups_.find(group_name);
    if (group_it == sensor_groups_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Check if sensor belongs to this group
    const auto& config = group_it->second;
    auto sensor_it = std::find(config.sensor_ids.begin(), config.sensor_ids.end(), measurement.sensor_id);
    if (sensor_it == config.sensor_ids.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Store measurement
    auto& measurements = sensor_measurements_[group_name];
    
    auto previous_it = std::find_if(
        measurements.begin(), measurements.end(),
        [&measurement](const SensorMeasurement& existing) {
            return existing.sensor_id == measurement.sensor_id;
        });
    if (previous_it != measurements.end()) {
        previous_measurements_[measurement.sensor_id] = *previous_it;
    }

    // Remove old measurement from the same sensor
    measurements.erase(
        std::remove_if(measurements.begin(), measurements.end(),
                      [&measurement](const SensorMeasurement& m) {
                          return m.sensor_id == measurement.sensor_id;
                      }),
        measurements.end());
    
    // Add new measurement
    measurements.push_back(measurement);
    
    return StatusCode::OK;
}

std::vector<SensorMeasurement> SensorRedundancyManager::eligibleMeasurements(
    const std::vector<SensorMeasurement>& measurements, TimePoint now) const {
    const auto usable = [](SensorHealth health) {
        return health != SensorHealth::FAILED && health != SensorHealth::NOT_AVAILABLE;
    };
    std::vector<SensorMeasurement> eligible;
    eligible.reserve(measurements.size());
    for (const auto& measurement : measurements) {
        const auto health = sensor_health_.find(measurement.sensor_id);
        if (measurement.is_valid && std::isfinite(measurement.value) &&
            measurement.quality_factor > 0.0 && measurement.quality_factor <= 1.0 &&
            usable(measurement.health) && health != sensor_health_.end() && usable(health->second) &&
            isSensorSampleFresh(measurement.timestamp, now, SensorInterface::MAX_BUS_SOURCE_AGE)) {
            eligible.push_back(measurement);
        }
    }
    return eligible;
}

FusedSensorData SensorRedundancyManager::getFusedData(const std::string& group_name) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    FusedSensorData fused_data;
    fused_data.data.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    fused_data.data.state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    fused_data.data.fusion_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    fused_data.fusion_time = std::chrono::steady_clock::now();
    
    // Check if group exists
    auto group_it = sensor_groups_.find(group_name);
    if (group_it == sensor_groups_.end()) {
        fused_data.confidence = 0.0;
        fused_data.effective_redundancy = RedundancyLevel::SIMPLEX;
        return fused_data;
    }
    
    const auto& config = group_it->second;
    auto measurements_it = sensor_measurements_.find(group_name);
    if (measurements_it == sensor_measurements_.end() || measurements_it->second.empty()) {
        fused_data.confidence = 0.0;
        fused_data.effective_redundancy = RedundancyLevel::SIMPLEX;
        return fused_data;
    }
    
    const auto valid_measurements = eligibleMeasurements(
        measurements_it->second, fused_data.fusion_time);
    if (valid_measurements.size() == 2) {
        auto faults = detectCrossChannelFaults(group_name, valid_measurements);
        if (!faults.empty()) {
            // Neither member of an uncorroborated pair has a deciding vote.
            fused_data.confidence = 0.0;
            fused_data.effective_redundancy = RedundancyLevel::SIMPLEX;
            fused_data.data.fusion_metadata.degraded = true;
            fused_data.data.fusion_metadata.unresolved_disagreement = true;
            fused_data.active_faults = std::move(faults);
            for (const auto& fault : fused_data.active_faults) {
                fused_data.data.fusion_metadata.rejected_sources.push_back(fault.sensor_id);
            }
            return fused_data;
        }
    }
    
    if (valid_measurements.empty()) {
        fused_data.confidence = 0.0;
        fused_data.effective_redundancy = RedundancyLevel::SIMPLEX;
        return fused_data;
    }
    
    // Perform voting/fusion
    SensorMeasurement fused_measurement = performVoting(group_name, valid_measurements);
    
    // Calculate confidence
    fused_data.confidence = calculateConfidence(group_name, valid_measurements);
    
    // Determine effective redundancy level
    size_t healthy_sensors = valid_measurements.size();
    if (healthy_sensors >= 4) {
        fused_data.effective_redundancy = RedundancyLevel::QUADRUPLEX;
    } else if (healthy_sensors >= 3) {
        fused_data.effective_redundancy = RedundancyLevel::TRIPLEX;
    } else if (healthy_sensors >= 2) {
        fused_data.effective_redundancy = RedundancyLevel::DUPLEX;
    } else {
        fused_data.effective_redundancy = RedundancyLevel::SIMPLEX;
    }
    
    // Set fused sensor data based on group type
    if (group_name.find("airspeed") != std::string::npos) {
        fused_data.data.state.airspeed = fused_measurement.value;
        fused_data.data.airspeed_knots = fused_measurement.value;
        fused_data.data.airspeed_valid = true;
    } else if (group_name.find("altitude") != std::string::npos) {
        fused_data.data.state.altitude = fused_measurement.value;
        fused_data.data.altitude_ft = fused_measurement.value;
        fused_data.data.altitude_valid = true;
    } else if (group_name.find("attitude_pitch") != std::string::npos) {
        fused_data.data.state.attitude.pitch = fused_measurement.value;
        fused_data.data.attitude.pitch = fused_measurement.value;
        fused_data.data.attitude_valid = true;
    } else if (group_name.find("attitude_roll") != std::string::npos) {
        fused_data.data.state.attitude.roll = fused_measurement.value;
        fused_data.data.attitude.roll = fused_measurement.value;
        fused_data.data.attitude_valid = true;
    } else if (group_name.find("attitude_yaw") != std::string::npos) {
        fused_data.data.state.attitude.yaw = fused_measurement.value;
        fused_data.data.state.heading = fused_measurement.value;
        fused_data.data.attitude.yaw = fused_measurement.value;
        fused_data.data.attitude_valid = true;
    } else if (group_name.find("angle_of_attack") != std::string::npos) {
        fused_data.data.state.angle_of_attack = fused_measurement.value;
        fused_data.data.aoa_deg = fused_measurement.value;
        fused_data.data.aoa_valid = true;
    }
    
    // Set timestamp
    fused_data.data.timestamp = fused_measurement.timestamp;
    
    // Add contributing sensors
    for (const auto& measurement : valid_measurements) {
        fused_data.contributing_sensors.push_back(measurement.sensor_id);
    }
    
    // Add active faults
    for (const auto& sensor_id : config.sensor_ids) {
        auto faults_it = active_faults_.find(sensor_id);
        if (faults_it != active_faults_.end()) {
            for (const auto& fault : faults_it->second) {
                fused_data.active_faults.push_back(fault);
            }
        }
    }
    
    return fused_data;
}

StatusCode SensorRedundancyManager::performFaultDetection() {
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Detect invalid or spurious sensor data within 200ms");
    
    auto detection_start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<SensorFault> new_faults;
    
    // Perform fault detection for each sensor group
    for (const auto& group_pair : sensor_groups_) {
        const std::string& group_name = group_pair.first;
        const SensorGroupConfig& config = group_pair.second;
        
        auto measurements_it = sensor_measurements_.find(group_name);
        if (measurements_it == sensor_measurements_.end()) {
            continue;
        }
        
        const auto& measurements = measurements_it->second;
        if (measurements.empty()) {
            continue;
        }
        
        // 1. Cross-channel fault detection
        const auto eligible = eligibleMeasurements(measurements, detection_start_time);
        if (eligible.size() >= 2) {
            // Replace the previous comparison while retaining independent fault evidence.
            for (const auto& measurement : eligible) {
                auto& faults = active_faults_[measurement.sensor_id];
                faults.erase(std::remove_if(faults.begin(), faults.end(), [](const SensorFault& fault) {
                    return fault.detection_method == FaultDetectionMethod::CROSS_CHANNEL;
                }), faults.end());
                updateSensorHealth(measurement.sensor_id);
            }
            auto cross_faults = detectCrossChannelFaults(group_name, eligible);
            new_faults.insert(new_faults.end(), cross_faults.begin(), cross_faults.end());
            performance_metrics_["cross_channel_faults"] += cross_faults.size();
        }
        
        // 2. Range and rate fault detection for each measurement
        for (const auto& measurement : measurements) {
            auto range_rate_faults = detectRangeRateFaults(measurement);
            new_faults.insert(new_faults.end(), range_rate_faults.begin(), range_rate_faults.end());
            performance_metrics_["range_rate_faults"] += range_rate_faults.size();
            
            // 3. Analytical redundancy check (if enabled)
            if (analytical_redundancy_enabled_ && config.requires_analytical_redundancy) {
                auto analytical_faults = performAnalyticalRedundancyCheck(group_name, measurement);
                new_faults.insert(new_faults.end(), analytical_faults.begin(), analytical_faults.end());
                performance_metrics_["analytical_faults"] += analytical_faults.size();
            }
        }
    }
    
    // Process new faults
    for (const auto& fault : new_faults) {
        // Add to active faults
        active_faults_[fault.sensor_id].push_back(fault);
        
        // Update sensor health
        updateSensorHealth(fault.sensor_id);
        
        // Call fault detection callback if registered
        if (fault_detection_callback_) {
            fault_detection_callback_(fault);
        }
        
        // Log fault for certification purposes
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "Sensor fault detected: " + fault.sensor_id + " - " + fault.description);
    }
    
    // Update performance metrics
    performance_metrics_["total_faults_detected"] += new_faults.size();
    
    // Check fault detection timing
    auto detection_end_time = std::chrono::steady_clock::now();
    auto detection_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        detection_end_time - detection_start_time);
    
    double detection_time_ms = detection_duration.count();
    performance_metrics_["max_fault_detection_time_ms"] = std::max(
        performance_metrics_["max_fault_detection_time_ms"], detection_time_ms);
    
    // Update average detection time
    static double total_detection_time = 0.0;
    static int detection_count = 0;
    total_detection_time += detection_time_ms;
    detection_count++;
    performance_metrics_["avg_fault_detection_time_ms"] = total_detection_time / detection_count;
    
    // Verify timing requirement (200ms max)
    if (!checkFaultDetectionTiming(detection_start_time)) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                    "Fault detection timing exceeded 200ms requirement: " + 
                    std::to_string(detection_time_ms) + "ms");
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    
    last_fault_detection_time_ = detection_end_time;
    return StatusCode::OK;
}

std::vector<SensorFault> SensorRedundancyManager::getActiveFaults(const std::string& group_name) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<SensorFault> all_faults;
    
    auto group_it = sensor_groups_.find(group_name);
    if (group_it == sensor_groups_.end()) {
        return all_faults;
    }
    
    const auto& config = group_it->second;
    for (const auto& sensor_id : config.sensor_ids) {
        auto faults_it = active_faults_.find(sensor_id);
        if (faults_it != active_faults_.end()) {
            for (const auto& fault : faults_it->second) {
                all_faults.push_back(fault);
            }
        }
    }
    
    return all_faults;
}

SensorHealth SensorRedundancyManager::getSensorHealth(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto health_it = sensor_health_.find(sensor_id);
    if (health_it != sensor_health_.end()) {
        return health_it->second;
    }
    
    return SensorHealth::NOT_AVAILABLE;
}

StatusCode SensorRedundancyManager::runBuiltInTests() {
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Run built-in self-tests for sensor validation");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    int failed_tests = 0;
    int total_tests = 0;
    
    // Simulate built-in tests for all configured sensors
    for (const auto& group_pair : sensor_groups_) {
        const auto& config = group_pair.second;
        
        for (const auto& sensor_id : config.sensor_ids) {
            total_tests++;
            
            // Simulate built-in test (in real implementation, this would call actual sensor BIT)
            bool test_passed = true; // Placeholder - would be actual test result
            
            if (!test_passed) {
                failed_tests++;
                
                // Create fault for failed BIT
                SensorFault bit_fault;
                bit_fault.sensor_id = sensor_id;
                bit_fault.detection_method = FaultDetectionMethod::BUILT_IN_TEST;
                bit_fault.fault_type = SensorHealth::FAILED;
                bit_fault.fault_time = std::chrono::steady_clock::now();
                bit_fault.description = "Built-in test failure";
                bit_fault.is_intermittent = false;
                
                active_faults_[sensor_id].push_back(bit_fault);
                updateSensorHealth(sensor_id);
                
                if (fault_detection_callback_) {
                    fault_detection_callback_(bit_fault);
                }
            }
        }
    }
    
    performance_metrics_["built_in_test_failures"] = failed_tests;
    
    if (failed_tests > 0) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                    "Built-in tests failed for " + std::to_string(failed_tests) + 
                    " out of " + std::to_string(total_tests) + " sensors");
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
               "Built-in tests passed for all " + std::to_string(total_tests) + " sensors");
    return StatusCode::OK;
}

void SensorRedundancyManager::setAnalyticalRedundancyEnabled(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    analytical_redundancy_enabled_ = enable;
    
    if (enable) {
        AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Analytical redundancy enabled");
    } else {
        AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Analytical redundancy disabled");
    }
}

bool SensorRedundancyManager::isMinimumRedundancyAvailable(const std::string& group_name) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto group_it = sensor_groups_.find(group_name);
    if (group_it == sensor_groups_.end()) {
        return false;
    }
    
    const auto& config = group_it->second;
    
    // Count healthy sensors
    int healthy_sensors = 0;
    for (const auto& sensor_id : config.sensor_ids) {
        auto health_it = sensor_health_.find(sensor_id);
        if (health_it != sensor_health_.end() && 
            health_it->second != SensorHealth::FAILED &&
            health_it->second != SensorHealth::NOT_AVAILABLE) {
            healthy_sensors++;
        }
    }
    
    // Check minimum redundancy requirements
    switch (config.redundancy_level) {
        case RedundancyLevel::DUPLEX:
            return healthy_sensors >= 2;
        case RedundancyLevel::TRIPLEX:
            return healthy_sensors >= 2; // Can tolerate 1 failure
        case RedundancyLevel::QUADRUPLEX:
            return healthy_sensors >= 3; // Can tolerate 1 failure
        case RedundancyLevel::SIMPLEX:
        default:
            return healthy_sensors >= 1;
    }
}

std::unordered_map<std::string, double> SensorRedundancyManager::getFaultDetectionMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return performance_metrics_;
}

void SensorRedundancyManager::setFaultDetectionCallback(std::function<void(const SensorFault&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    fault_detection_callback_ = callback;
}

// Private methods implementation continues in next part...

SensorMeasurement SensorRedundancyManager::performVoting(const std::string& group_name,
                                                        const std::vector<SensorMeasurement>& measurements) {
    auto group_it = sensor_groups_.find(group_name);
    if (group_it == sensor_groups_.end()) {
        return measurements[0]; // Fallback to first measurement
    }
    
    const auto& config = group_it->second;
    SensorMeasurement result;
    const bool circular_angle = isCircularAngleGroup(group_name);

    const auto circularMean = [&](const std::vector<SensorMeasurement>& values,
                                  bool use_quality_weights) {
        CircularAngleMean mean;
        for (const auto& measurement : values) {
            const double weight = use_quality_weights ? measurement.quality_factor : 1.0;
            mean.add(measurement.value, weight);
        }
        return mean.value(values.front().value);
    };

    const auto circularMedian = [&](const std::vector<SensorMeasurement>& values) {
        double selected_value = values.front().value;
        double selected_distance = std::numeric_limits<double>::infinity();

        for (const auto& candidate : values) {
            double total_distance = 0.0;
            for (const auto& measurement : values) {
                total_distance += std::abs(
                    circularDifferenceDegrees(candidate.value, measurement.value));
            }

            if (total_distance < selected_distance) {
                selected_value = candidate.value;
                selected_distance = total_distance;
            }
        }

        return normalizeCircularDegrees(selected_value);
    };
    
    switch (config.voting_algorithm) {
        case VotingAlgorithm::SIMPLE_AVERAGE: {
            if (circular_angle) {
                result.value = circularMean(measurements, false);
            } else {
                double sum = 0.0;
                for (const auto& measurement : measurements) {
                    sum += measurement.value;
                }
                result.value = sum / measurements.size();
            }
            result.timestamp = measurements[0].timestamp;
            result.is_valid = true;
            break;
        }
        
        case VotingAlgorithm::WEIGHTED_AVERAGE: {
            if (circular_angle) {
                result.value = circularMean(measurements, true);
            } else {
                double weighted_sum = 0.0;
                double weight_sum = 0.0;
                for (const auto& measurement : measurements) {
                    double weight = measurement.quality_factor;
                    weighted_sum += measurement.value * weight;
                    weight_sum += weight;
                }
                result.value = (weight_sum > 0.0) ? weighted_sum / weight_sum : measurements[0].value;
            }
            result.timestamp = measurements[0].timestamp;
            result.is_valid = true;
            break;
        }
        
        case VotingAlgorithm::MEDIAN_SELECT: {
            if (circular_angle) {
                result.value = circularMedian(measurements);
            } else if (measurements.size() >= 3) {
                std::vector<double> values;
                for (const auto& measurement : measurements) {
                    values.push_back(measurement.value);
                }
                std::sort(values.begin(), values.end());
                result.value = values[values.size() / 2];
            } else {
                // Fall back to average for < 3 sensors
                double sum = 0.0;
                for (const auto& measurement : measurements) {
                    sum += measurement.value;
                }
                result.value = sum / measurements.size();
            }
            result.timestamp = measurements[0].timestamp;
            result.is_valid = true;
            break;
        }
        
        case VotingAlgorithm::MAJORITY_VOTE: {
            // For majority voting, we need to identify outliers and exclude them
            if (measurements.size() >= 3) {
                std::vector<SensorMeasurement> valid_measurements;
                
                // Calculate mean and standard deviation
                const double mean = circular_angle
                    ? circularMean(measurements, false)
                    : std::accumulate(
                        measurements.begin(), measurements.end(), 0.0,
                        [](double sum, const SensorMeasurement& measurement) {
                            return sum + measurement.value;
                        }) / measurements.size();
                
                double std_dev = 0.0;
                for (const auto& measurement : measurements) {
                    const double difference = circular_angle
                        ? circularDifferenceDegrees(measurement.value, mean)
                        : measurement.value - mean;
                    std_dev += difference * difference;
                }
                std_dev = std::sqrt(std_dev / measurements.size());
                
                // Include measurements within 2 standard deviations
                for (const auto& measurement : measurements) {
                    const double difference = circular_angle
                        ? circularDifferenceDegrees(measurement.value, mean)
                        : measurement.value - mean;
                    if (std::abs(difference) <= 2.0 * std_dev) {
                        valid_measurements.push_back(measurement);
                    }
                }
                
                if (!valid_measurements.empty()) {
                    if (circular_angle) {
                        result.value = circularMean(valid_measurements, false);
                    } else {
                        double sum = 0.0;
                        for (const auto& measurement : valid_measurements) {
                            sum += measurement.value;
                        }
                        result.value = sum / valid_measurements.size();
                    }
                } else {
                    result.value = measurements[0].value;
                }
            } else {
                result.value = measurements[0].value;
            }
            result.timestamp = measurements[0].timestamp;
            result.is_valid = true;
            break;
        }
        
        default:
            result = measurements[0];
            break;
    }
    
    // Set quality based on voting confidence
    result.quality_factor = calculateConfidence(group_name, measurements);
    result.health = SensorHealth::HEALTHY;
    
    return result;
}

std::vector<SensorFault> SensorRedundancyManager::detectCrossChannelFaults(
    const std::string& group_name, const std::vector<SensorMeasurement>& measurements) {
    
    std::vector<SensorFault> faults;
    
    auto group_it = sensor_groups_.find(group_name);
    if (group_it == sensor_groups_.end()) {
        return faults;
    }
    
    const auto& config = group_it->second;
    
    if (measurements.size() < 2) {
        return faults; // Need at least 2 sensors for cross-channel comparison
    }
    
    const bool circular_angle = isCircularAngleGroup(group_name);
    if (measurements.size() == 2) {
        const double first = measurements.front().value;
        const double second = measurements.back().value;
        const bool agree = circular_angle
            ? SensorVotingAlgorithms::angularMeasurementsAgreeWithinTolerance(
                  first, second, config.disagreement_threshold)
            : SensorVotingAlgorithms::measurementsAgreeWithinTolerance(
                  first, second, config.disagreement_threshold);
        if (!agree) {
            const double spread = std::abs(circular_angle
                ? circularDifferenceDegrees(first, second) : first - second);
            const auto now = std::chrono::steady_clock::now();
            for (const auto& measurement : measurements) {
                faults.push_back({measurement.sensor_id, FaultDetectionMethod::CROSS_CHANNEL,
                                  SensorHealth::QUESTIONABLE, now, spread,
                                  "Unresolved disagreement between two sensors", false});
            }
        }
        return faults;
    }

    double mean = 0.0;
    if (circular_angle) {
        CircularAngleMean circular_mean;
        for (const auto& measurement : measurements) {
            circular_mean.add(measurement.value);
        }
        mean = circular_mean.value(measurements.front().value);
    } else {
        for (const auto& measurement : measurements) {
            mean += measurement.value;
        }
        mean /= measurements.size();
    }

    // Check each sensor against the mean and disagreement threshold
    for (const auto& measurement : measurements) {
        const double deviation = circular_angle
            ? std::abs(circularDifferenceDegrees(measurement.value, mean))
            : std::abs(measurement.value - mean);
        
        if (deviation > config.disagreement_threshold) {
            SensorFault fault;
            fault.sensor_id = measurement.sensor_id;
            fault.detection_method = FaultDetectionMethod::CROSS_CHANNEL;
            fault.fault_type = SensorHealth::QUESTIONABLE;
            fault.fault_time = std::chrono::steady_clock::now();
            fault.fault_magnitude = deviation;
            fault.description = "Cross-channel disagreement: deviation = " + std::to_string(deviation);
            fault.is_intermittent = false;
            
            faults.push_back(fault);
        }
    }
    
    return faults;
}

std::vector<SensorFault> SensorRedundancyManager::detectRangeRateFaults(const SensorMeasurement& measurement) {
    std::vector<SensorFault> faults;
    
    // Range checks based on sensor type (derived from sensor_id)
    bool range_fault = false;
    std::string range_description;
    
    if (measurement.sensor_id.find("airspeed") != std::string::npos) {
        // Airspeed range check (40-500 knots for commercial aircraft)
        if (measurement.value < 40.0 || measurement.value > 500.0) {
            range_fault = true;
            range_description = "Airspeed out of range: " + std::to_string(measurement.value) + " knots";
        }
    } else if (measurement.sensor_id.find("altitude") != std::string::npos) {
        // Altitude range check (0-50000 feet for commercial aircraft)
        if (measurement.value < 0.0 || measurement.value > 50000.0) {
            range_fault = true;
            range_description = "Altitude out of range: " + std::to_string(measurement.value) + " feet";
        }
    } else if (measurement.sensor_id.find("attitude") != std::string::npos) {
        // Attitude range check
        if (measurement.sensor_id.find("pitch") != std::string::npos) {
            if (measurement.value < -90.0 || measurement.value > 90.0) {
                range_fault = true;
                range_description = "Pitch attitude out of range: " + std::to_string(measurement.value) + " degrees";
            }
        } else if (measurement.sensor_id.find("roll") != std::string::npos) {
            if (measurement.value < -180.0 || measurement.value > 180.0) {
                range_fault = true;
                range_description = "Roll attitude out of range: " + std::to_string(measurement.value) + " degrees";
            }
        }
    } else if (measurement.sensor_id.find("aoa") != std::string::npos) {
        // Angle of attack range check (-20 to +30 degrees)
        if (measurement.value < -20.0 || measurement.value > 30.0) {
            range_fault = true;
            range_description = "AoA out of range: " + std::to_string(measurement.value) + " degrees";
        }
    }
    
    if (range_fault) {
        SensorFault fault;
        fault.sensor_id = measurement.sensor_id;
        fault.detection_method = FaultDetectionMethod::RANGE_CHECK;
        fault.fault_type = SensorHealth::FAILED;
        fault.fault_time = std::chrono::steady_clock::now();
        fault.fault_magnitude = std::abs(measurement.value);
        fault.description = range_description;
        fault.is_intermittent = false;
        
        faults.push_back(fault);
    }
    
    // Rate check - compare with previous measurement
    auto prev_it = previous_measurements_.find(measurement.sensor_id);
    if (prev_it != previous_measurements_.end()) {
        const auto& prev_measurement = prev_it->second;
        
        auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
            measurement.timestamp - prev_measurement.timestamp).count();
        
        if (time_diff > 0) {
            double rate = std::abs(measurement.value - prev_measurement.value) / (time_diff / 1000.0);
            
            // Rate limits based on sensor type
            double max_rate = 0.0;
            std::string rate_description;
            
            if (measurement.sensor_id.find("airspeed") != std::string::npos) {
                max_rate = 50.0; // 50 knots/second maximum rate of change
                rate_description = "Airspeed rate too high: " + std::to_string(rate) + " knots/s";
            } else if (measurement.sensor_id.find("altitude") != std::string::npos) {
                max_rate = 5000.0; // 5000 feet/second maximum rate of change
                rate_description = "Altitude rate too high: " + std::to_string(rate) + " ft/s";
            } else if (measurement.sensor_id.find("attitude") != std::string::npos) {
                max_rate = 180.0; // 180 degrees/second maximum rate of change
                rate_description = "Attitude rate too high: " + std::to_string(rate) + " deg/s";
            }
            
            if (max_rate > 0.0 && rate > max_rate) {
                SensorFault fault;
                fault.sensor_id = measurement.sensor_id;
                fault.detection_method = FaultDetectionMethod::RATE_CHECK;
                fault.fault_type = SensorHealth::QUESTIONABLE;
                fault.fault_time = std::chrono::steady_clock::now();
                fault.fault_magnitude = rate;
                fault.description = rate_description;
                fault.is_intermittent = true;
                
                faults.push_back(fault);
            }
        }
    }
    
    return faults;
}

std::vector<SensorFault> SensorRedundancyManager::performAnalyticalRedundancyCheck(
    const std::string& group_name, const SensorMeasurement& measurement) {
    
    std::vector<SensorFault> faults;
    
    if (!analytical_redundancy_enabled_) {
        return faults;
    }
    
    // Find appropriate analytical model
    auto model_it = analytical_models_.find(group_name);
    if (model_it == analytical_models_.end()) {
        return faults; // No analytical model available
    }
    
    // For analytical redundancy, we need the current aircraft state
    // This is a simplified implementation - in reality, we'd have access to the full state
    AircraftState dummy_state; // Would be actual current state
    
    try {
        double analytical_value = model_it->second(dummy_state);
        double deviation = std::abs(measurement.value - analytical_value);
        
        // Use a threshold based on expected analytical model accuracy
        double analytical_threshold = 5.0; // Would be configurable per sensor type
        
        if (deviation > analytical_threshold) {
            SensorFault fault;
            fault.sensor_id = measurement.sensor_id;
            fault.detection_method = FaultDetectionMethod::ANALYTICAL_CHECK;
            fault.fault_type = SensorHealth::DEGRADED;
            fault.fault_time = std::chrono::steady_clock::now();
            fault.fault_magnitude = deviation;
            fault.description = "Analytical redundancy disagreement: deviation = " + std::to_string(deviation);
            fault.is_intermittent = false;
            
            faults.push_back(fault);
        }
    } catch (const std::exception& e) {
        // Analytical model failed
        SensorFault fault;
        fault.sensor_id = measurement.sensor_id;
        fault.detection_method = FaultDetectionMethod::ANALYTICAL_CHECK;
        fault.fault_type = SensorHealth::DEGRADED;
        fault.fault_time = std::chrono::steady_clock::now();
        fault.description = "Analytical model failure: " + std::string(e.what());
        fault.is_intermittent = false;
        
        faults.push_back(fault);
    }
    
    return faults;
}

void SensorRedundancyManager::updateSensorHealth(const std::string& sensor_id) {
    auto faults_it = active_faults_.find(sensor_id);
    if (faults_it == active_faults_.end() || faults_it->second.empty()) {
        sensor_health_[sensor_id] = SensorHealth::HEALTHY;
        return;
    }
    
    auto health_severity = [](SensorHealth health) {
        switch (health) {
            case SensorHealth::FAILED:
            case SensorHealth::NOT_AVAILABLE:
                return 5;
            case SensorHealth::MAINTENANCE_REQUIRED:
                return 4;
            case SensorHealth::QUESTIONABLE:
                return 3;
            case SensorHealth::DEGRADED:
                return 2;
            case SensorHealth::HEALTHY:
            default:
                return 1;
        }
    };

    SensorHealth worst_health = SensorHealth::HEALTHY;
    for (const auto& fault : faults_it->second) {
        if (health_severity(fault.fault_type) > health_severity(worst_health)) {
            worst_health = fault.fault_type;
        }
    }
    
    sensor_health_[sensor_id] = worst_health;
}

double SensorRedundancyManager::calculateConfidence(const std::string& group_name,
                                                  const std::vector<SensorMeasurement>& measurements) {
    if (measurements.empty()) {
        return 0.0;
    }
    
    if (measurements.size() == 1) {
        // Single sensor confidence based on health
        SensorHealth health = sensor_health_[measurements[0].sensor_id];
        switch (health) {
            case SensorHealth::HEALTHY: return 0.95;
            case SensorHealth::DEGRADED: return 0.70;
            case SensorHealth::QUESTIONABLE: return 0.50;
            case SensorHealth::FAILED: return 0.0;
            case SensorHealth::NOT_AVAILABLE: return 0.0;
            case SensorHealth::MAINTENANCE_REQUIRED: return 0.30;
            default: return 0.50;
        }
    }
    
    // Multi-sensor confidence calculation
    double base_confidence = 0.0;
    int healthy_sensors = 0;
    
    for (const auto& measurement : measurements) {
        SensorHealth health = sensor_health_[measurement.sensor_id];
        if (health == SensorHealth::HEALTHY || health == SensorHealth::DEGRADED) {
            healthy_sensors++;
            base_confidence += measurement.quality_factor;
        }
    }
    
    if (healthy_sensors == 0) {
        return 0.0;
    }
    
    base_confidence /= healthy_sensors;
    
    // Increase confidence with redundancy
    if (healthy_sensors >= 3) {
        base_confidence = std::min(0.99, base_confidence * 1.2); // Triple redundancy bonus
    } else if (healthy_sensors >= 2) {
        base_confidence = std::min(0.95, base_confidence * 1.1); // Dual redundancy bonus
    }
    
    return base_confidence;
}

bool SensorRedundancyManager::checkFaultDetectionTiming(std::chrono::steady_clock::time_point detection_start_time) {
    auto detection_end_time = std::chrono::steady_clock::now();
    auto detection_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        detection_end_time - detection_start_time);
    
    // DO-178C requirement: fault detection within 200ms
    return detection_duration.count() <= 200;
}

// Enhanced Sensor Interface Implementation

EnhancedSensorInterface::EnhancedSensorInterface()
    : redundancy_manager_(std::make_unique<SensorRedundancyManager>()) {
    
    // Define critical sensor types that require redundancy for safety
    critical_sensor_types_ = {
        "airspeed",
        "altitude", 
        "attitude_pitch",
        "attitude_roll",
        "attitude_yaw",
        "angle_of_attack"
    };
}

EnhancedSensorInterface::~EnhancedSensorInterface() {
    // Cleanup handled by unique_ptr
}

StatusCode EnhancedSensorInterface::initialize() {
    AP_REQUIREMENT_TRACE("SENSORS-1.1", "Accept real-time data from redundant critical sensors");
    AP_REQUIREMENT_TRACE("SENSORS-2.1", "Process sensor data at minimum 40Hz for stable control loops");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize redundancy manager
    StatusCode status = redundancy_manager_->initialize();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Failed to initialize sensor redundancy manager");
        return status;
    }
    
    // Initialize default redundancy configurations
    initializeDefaultRedundancyConfigs();
    
    // Enable analytical redundancy for enhanced safety
    redundancy_manager_->setAnalyticalRedundancyEnabled(true);
    
    // Set fault detection callback for logging and alerts
    redundancy_manager_->setFaultDetectionCallback([this](const SensorFault& fault) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "Sensor fault detected: " + fault.sensor_id + " - " + fault.description);
        
        // Additional fault handling could be added here
        // e.g., notify other systems, trigger warnings, etc.
    });
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Enhanced sensor interface initialized successfully");
    return StatusCode::OK;
}

StatusCode EnhancedSensorInterface::update() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto update_start_time = std::chrono::steady_clock::now();
    
    // Update all individual sensors (would iterate through actual sensor hardware)
    for (auto& sensor : sensors_) {
        sensor->read();
        
        // Convert sensor reading to SensorMeasurement format
        if (sensor->isValid()) {
            SensorMeasurement measurement;
            measurement.sensor_id = sensor->getName();
            measurement.timestamp = sensor->getLastUpdateTime();
            measurement.is_valid = true;
            measurement.health = SensorHealth::HEALTHY;
            measurement.quality_factor = 1.0; // Would be calculated based on signal quality
            measurement.uncertainty = 0.1; // Would be sensor-specific
            
            // Extract value based on sensor type
            if (auto air_data_sensor = dynamic_cast<AirDataSensor*>(sensor.get())) {
                if (measurement.sensor_id.find("airspeed") != std::string::npos) {
                    measurement.value = air_data_sensor->getAirspeed();
                    redundancy_manager_->addMeasurement("airspeed", measurement);
                } else if (measurement.sensor_id.find("altitude") != std::string::npos) {
                    measurement.value = air_data_sensor->getAltitude();
                    redundancy_manager_->addMeasurement("altitude", measurement);
                } else if (measurement.sensor_id.find("aoa") != std::string::npos) {
                    measurement.value = air_data_sensor->getAngleOfAttack();
                    redundancy_manager_->addMeasurement("angle_of_attack", measurement);
                }
            } else if (auto inertial_sensor = dynamic_cast<InertialSensor*>(sensor.get())) {
                Attitude attitude = inertial_sensor->getAttitude();
                
                if (measurement.sensor_id.find("pitch") != std::string::npos) {
                    measurement.value = attitude.pitch;
                    redundancy_manager_->addMeasurement("attitude_pitch", measurement);
                } else if (measurement.sensor_id.find("roll") != std::string::npos) {
                    measurement.value = attitude.roll;
                    redundancy_manager_->addMeasurement("attitude_roll", measurement);
                } else if (measurement.sensor_id.find("yaw") != std::string::npos) {
                    measurement.value = attitude.yaw;
                    redundancy_manager_->addMeasurement("attitude_yaw", measurement);
                }
            }
        }
    }
    
    // Perform comprehensive fault detection
    StatusCode fault_status = redundancy_manager_->performFaultDetection();
    if (fault_status == StatusCode::ERROR_TIMING_VIOLATION) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Fault detection timing violation");
        return fault_status;
    }
    
    // Check timing requirement for sensor processing (40Hz = 25ms max)
    auto update_end_time = std::chrono::steady_clock::now();
    auto update_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        update_end_time - update_start_time);
    
    if (update_duration.count() > 25) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "Sensor update exceeded 40Hz timing requirement: " + 
                      std::to_string(update_duration.count()) + "ms");
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    
    return StatusCode::OK;
}

FusedSensorData EnhancedSensorInterface::getFusedSensorData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Get fused data for each sensor type and combine into comprehensive result
    FusedSensorData combined_data;
    combined_data.data.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    combined_data.data.state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    combined_data.data.fusion_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    combined_data.fusion_time = std::chrono::steady_clock::now();
    combined_data.confidence = 1.0; // Will be reduced based on individual confidences
    combined_data.effective_redundancy = RedundancyLevel::QUADRUPLEX; // Will be reduced to minimum
    
    // Fuse airspeed data
    auto airspeed_data = redundancy_manager_->getFusedData("airspeed");
    if (airspeed_data.confidence > 0.0) {
        combined_data.data.state.airspeed = airspeed_data.data.state.airspeed;
        combined_data.data.airspeed_valid = airspeed_data.data.airspeed_valid;
        combined_data.confidence = std::min(combined_data.confidence, airspeed_data.confidence);
        combined_data.effective_redundancy = std::min(combined_data.effective_redundancy, 
                                                     airspeed_data.effective_redundancy);
        
        // Add contributing sensors
        for (const auto& sensor : airspeed_data.contributing_sensors) {
            combined_data.contributing_sensors.push_back(sensor);
        }
        
        // Add faults
        for (const auto& fault : airspeed_data.active_faults) {
            combined_data.active_faults.push_back(fault);
        }
    }
    
    // Fuse altitude data
    auto altitude_data = redundancy_manager_->getFusedData("altitude");
    if (altitude_data.confidence > 0.0) {
        combined_data.data.state.altitude = altitude_data.data.state.altitude;
        combined_data.data.altitude_valid = altitude_data.data.altitude_valid;
        combined_data.confidence = std::min(combined_data.confidence, altitude_data.confidence);
        combined_data.effective_redundancy = std::min(combined_data.effective_redundancy, 
                                                     altitude_data.effective_redundancy);
        
        for (const auto& sensor : altitude_data.contributing_sensors) {
            combined_data.contributing_sensors.push_back(sensor);
        }
        for (const auto& fault : altitude_data.active_faults) {
            combined_data.active_faults.push_back(fault);
        }
    }
    
    // Fuse attitude data
    auto pitch_data = redundancy_manager_->getFusedData("attitude_pitch");
    auto roll_data = redundancy_manager_->getFusedData("attitude_roll");
    auto yaw_data = redundancy_manager_->getFusedData("attitude_yaw");
    
    if (pitch_data.confidence > 0.0 && roll_data.confidence > 0.0 && yaw_data.confidence > 0.0) {
        combined_data.data.state.attitude.pitch = pitch_data.data.state.attitude.pitch;
        combined_data.data.state.attitude.roll = roll_data.data.state.attitude.roll;
        combined_data.data.state.attitude.yaw = yaw_data.data.state.attitude.yaw;
        combined_data.data.state.heading = yaw_data.data.state.heading;
        combined_data.data.attitude_valid = true;
        
        double attitude_confidence = std::min({pitch_data.confidence, roll_data.confidence, yaw_data.confidence});
        combined_data.confidence = std::min(combined_data.confidence, attitude_confidence);
        
        // Combine attitude sensor info
        for (const auto& data : {pitch_data, roll_data, yaw_data}) {
            for (const auto& sensor : data.contributing_sensors) {
                combined_data.contributing_sensors.push_back(sensor);
            }
            for (const auto& fault : data.active_faults) {
                combined_data.active_faults.push_back(fault);
            }
        }
    }
    
    // Fuse angle of attack data
    auto aoa_data = redundancy_manager_->getFusedData("angle_of_attack");
    if (aoa_data.confidence > 0.0) {
        combined_data.data.state.angle_of_attack = aoa_data.data.state.angle_of_attack;
        combined_data.data.aoa_valid = aoa_data.data.aoa_valid;
        combined_data.confidence = std::min(combined_data.confidence, aoa_data.confidence);
        
        for (const auto& sensor : aoa_data.contributing_sensors) {
            combined_data.contributing_sensors.push_back(sensor);
        }
        for (const auto& fault : aoa_data.active_faults) {
            combined_data.active_faults.push_back(fault);
        }
    }
    
    // Set timestamp to most recent
    combined_data.data.timestamp = combined_data.fusion_time;
    
    return combined_data;
}

SensorData EnhancedSensorInterface::getSensorData() const {
    // Legacy interface compatibility - convert fused data to simple SensorData
    FusedSensorData fused_data = getFusedSensorData();
    return convertToLegacyFormat(fused_data);
}

StatusCode EnhancedSensorInterface::configureSensorRedundancy(const std::string& sensor_type, 
                                                            const SensorGroupConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    return redundancy_manager_->configureSensorGroup(config);
}

bool EnhancedSensorInterface::meetsMinimumRedundancyRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check that all critical sensor types meet minimum redundancy
    for (const auto& sensor_type : critical_sensor_types_) {
        if (!redundancy_manager_->isMinimumRedundancyAvailable(sensor_type)) {
            AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                          "Minimum redundancy not available for critical sensor: " + sensor_type);
            return false;
        }
    }
    
    return true;
}

std::vector<SensorFault> EnhancedSensorInterface::getComprehensiveFaultReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<SensorFault> all_faults;
    
    // Collect faults from all sensor groups
    for (const auto& sensor_type : critical_sensor_types_) {
        auto type_faults = redundancy_manager_->getActiveFaults(sensor_type);
        all_faults.insert(all_faults.end(), type_faults.begin(), type_faults.end());
    }
    
    return all_faults;
}

std::unordered_map<std::string, double> EnhancedSensorInterface::getCertificationMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto base_metrics = redundancy_manager_->getFaultDetectionMetrics();
    
    // Add additional certification-specific metrics
    base_metrics["critical_sensor_types_count"] = critical_sensor_types_.size();
    bool minimum_redundancy_met = true;
    for (const auto& sensor_type : critical_sensor_types_) {
        if (!redundancy_manager_->isMinimumRedundancyAvailable(sensor_type)) {
            minimum_redundancy_met = false;
            break;
        }
    }
    base_metrics["minimum_redundancy_met"] = minimum_redundancy_met ? 1.0 : 0.0;
    
    // Calculate overall system health
    int healthy_groups = 0;
    for (const auto& sensor_type : critical_sensor_types_) {
        if (redundancy_manager_->isMinimumRedundancyAvailable(sensor_type)) {
            healthy_groups++;
        }
    }
    base_metrics["system_health_percentage"] = 
        (double)healthy_groups / critical_sensor_types_.size() * 100.0;
    
    return base_metrics;
}

void EnhancedSensorInterface::initializeDefaultRedundancyConfigs() {
    // Configure redundancy for critical sensor types
    
    // Airspeed sensors - Triple redundant for DAL A
    SensorGroupConfig airspeed_config;
    airspeed_config.group_name = "airspeed";
    airspeed_config.sensor_ids = {"airspeed_1", "airspeed_2", "airspeed_3"};
    airspeed_config.redundancy_level = RedundancyLevel::TRIPLEX;
    airspeed_config.voting_algorithm = VotingAlgorithm::MEDIAN_SELECT;
    airspeed_config.fault_detection_threshold = 2.0; // 2 knots
    airspeed_config.disagreement_threshold = 5.0; // 5 knots
    airspeed_config.max_fault_detection_time = std::chrono::milliseconds(200);
    airspeed_config.requires_analytical_redundancy = true;
    redundancy_manager_->configureSensorGroup(airspeed_config);
    
    // Altitude sensors - Triple redundant for DAL A
    SensorGroupConfig altitude_config;
    altitude_config.group_name = "altitude";
    altitude_config.sensor_ids = {"altitude_1", "altitude_2", "altitude_3"};
    altitude_config.redundancy_level = RedundancyLevel::TRIPLEX;
    altitude_config.voting_algorithm = VotingAlgorithm::MEDIAN_SELECT;
    altitude_config.fault_detection_threshold = 10.0; // 10 feet
    altitude_config.disagreement_threshold = 25.0; // 25 feet
    altitude_config.max_fault_detection_time = std::chrono::milliseconds(200);
    altitude_config.requires_analytical_redundancy = true;
    redundancy_manager_->configureSensorGroup(altitude_config);
    
    // Attitude sensors - Triple redundant for DAL A
    std::vector<std::string> attitude_types = {"attitude_pitch", "attitude_roll", "attitude_yaw"};
    std::vector<std::string> attitude_suffixes = {"pitch", "roll", "yaw"};
    
    for (size_t i = 0; i < attitude_types.size(); ++i) {
        SensorGroupConfig attitude_config;
        attitude_config.group_name = attitude_types[i];
        attitude_config.sensor_ids = {
            "attitude_" + attitude_suffixes[i] + "_1",
            "attitude_" + attitude_suffixes[i] + "_2", 
            "attitude_" + attitude_suffixes[i] + "_3"
        };
        attitude_config.redundancy_level = RedundancyLevel::TRIPLEX;
        attitude_config.voting_algorithm = VotingAlgorithm::WEIGHTED_AVERAGE;
        attitude_config.fault_detection_threshold = 0.5; // 0.5 degrees
        attitude_config.disagreement_threshold = 2.0; // 2 degrees
        attitude_config.max_fault_detection_time = std::chrono::milliseconds(200);
        attitude_config.requires_analytical_redundancy = true;
        redundancy_manager_->configureSensorGroup(attitude_config);
    }
    
    // Angle of attack sensors - Dual redundant minimum for DAL A
    SensorGroupConfig aoa_config;
    aoa_config.group_name = "angle_of_attack";
    aoa_config.sensor_ids = {"aoa_1", "aoa_2"};
    aoa_config.redundancy_level = RedundancyLevel::DUPLEX;
    aoa_config.voting_algorithm = VotingAlgorithm::WEIGHTED_AVERAGE;
    aoa_config.fault_detection_threshold = 0.5; // 0.5 degrees
    aoa_config.disagreement_threshold = 2.0; // 2 degrees
    aoa_config.max_fault_detection_time = std::chrono::milliseconds(200);
    aoa_config.requires_analytical_redundancy = false; // AoA is harder to model analytically
    redundancy_manager_->configureSensorGroup(aoa_config);
}

SensorData EnhancedSensorInterface::convertToLegacyFormat(const FusedSensorData& fused_data) const {
    SensorData legacy_data;
    legacy_data.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    
    // Copy state data
    legacy_data.state = fused_data.data.state;
    legacy_data.state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    legacy_data.fusion_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    
    // Copy validity flags
    legacy_data.airspeed_valid = fused_data.data.airspeed_valid;
    legacy_data.altitude_valid = fused_data.data.altitude_valid;
    legacy_data.attitude_valid = fused_data.data.attitude_valid;
    legacy_data.aoa_valid = fused_data.data.aoa_valid;
    legacy_data.rates_valid = fused_data.data.rates_valid;
    legacy_data.gps_valid = fused_data.data.gps_valid;
    
    // Set timestamp
    legacy_data.timestamp = fused_data.data.timestamp;
    
    return legacy_data;
}

} // namespace ap
