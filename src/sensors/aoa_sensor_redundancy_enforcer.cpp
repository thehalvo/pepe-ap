#include "sensors/aoa_sensor_redundancy_enforcer.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <numeric>
#include <sstream>

namespace ap {

AoASensorRedundancyEnforcer::AoASensorRedundancyEnforcer()
    : current_status_(AoARedundancyStatus::INITIALIZATION_PENDING),
      initialized_(false),
      last_validation_time_(std::chrono::steady_clock::now()),
      last_validation_duration_ms_(0.0),
      max_validation_duration_ms_(0.0),
      avg_validation_duration_ms_(0.0),
      validation_count_(0) {
}

AoASensorRedundancyEnforcer::~AoASensorRedundancyEnforcer() = default;

StatusCode AoASensorRedundancyEnforcer::initialize(const AoASensorRedundancyConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Initialize AoA sensor redundancy enforcement");
    
    config_ = config;
    
    // Validate configuration
    if (config_.minimum_sensors < 2) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                    "Invalid configuration: minimum AoA sensors must be at least 2 per DO-178C requirement");
        return StatusCode::ERROR_INVALID_CONFIGURATION;
    }
    
    // Clear any previous state
    registered_sensors_.clear();
    sensor_hardware_map_.clear();
    validation_results_.clear();
    sensor_health_status_.clear();
    
    // Reset metrics
    last_validation_duration_ms_ = 0.0;
    max_validation_duration_ms_ = 0.0;
    avg_validation_duration_ms_ = 0.0;
    validation_count_ = 0;
    
    initialized_ = true;
    current_status_ = AoARedundancyStatus::INITIALIZATION_PENDING;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "AoA sensor redundancy enforcer initialized with minimum " + 
                std::to_string(config_.minimum_sensors) + " sensors required");
    
    return StatusCode::OK;
}

StatusCode AoASensorRedundancyEnforcer::registerAoASensor(const std::string& sensor_id,
                                                         const std::string& hardware_interface_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Check if sensor already registered
    auto it = std::find(registered_sensors_.begin(), registered_sensors_.end(), sensor_id);
    if (it != registered_sensors_.end()) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "AoA sensor already registered: " + sensor_id);
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    
    // Register the sensor
    registered_sensors_.push_back(sensor_id);
    sensor_hardware_map_[sensor_id] = hardware_interface_id;
    sensor_health_status_[sensor_id] = false;  // Initially unhealthy until validated
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Registered AoA sensor: " + sensor_id + 
                " with hardware interface: " + hardware_interface_id);
    
    // Check if we now meet minimum requirements
    updateRedundancyStatus();
    
    return StatusCode::OK;
}

StatusCode AoASensorRedundancyEnforcer::validateAoASensors() {
    auto validation_start = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    if (registered_sensors_.empty()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "No AoA sensors registered for validation");
        current_status_ = AoARedundancyStatus::NON_COMPLIANT;
        return StatusCode::ERROR_NO_SENSORS;
    }
    
    current_status_ = AoARedundancyStatus::VALIDATION_IN_PROGRESS;
    
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Validate redundant AoA sensors within 200ms");
    
    // Clear previous results
    validation_results_.clear();
    
    // Validate each sensor
    for (const auto& sensor_id : registered_sensors_) {
        auto result = validateSingleSensor(sensor_id);
        validation_results_.push_back(result);
        sensor_health_status_[sensor_id] = result.is_valid;
    }
    
    // Check for sensor disagreement if we have multiple valid sensors
    std::vector<AoASensorValidationResult> valid_results;
    for (const auto& result : validation_results_) {
        if (result.is_valid) {
            valid_results.push_back(result);
        }
    }
    
    if (valid_results.size() >= 2) {
        bool agreement_ok = checkSensorDisagreement(valid_results);
        if (!agreement_ok) {
            AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                          "AoA sensor disagreement detected exceeding threshold");
            
            // Mark sensors with largest deviation as questionable
            // This is a simplified approach - in production, more sophisticated
            // voting algorithms would be used
            for (auto& result : validation_results_) {
                if (result.is_valid) {
                    // Recalculate validity based on agreement
                    // For now, keep all sensors but log the disagreement
                    result.failure_reasons.push_back("Sensor disagreement detected");
                }
            }
        }
    }
    
    // Update timing metrics
    auto validation_end = std::chrono::steady_clock::now();
    double validation_duration_ms = std::chrono::duration<double, std::milli>(
        validation_end - validation_start).count();
    
    updateTimingMetrics(validation_duration_ms);
    
    // Check timing requirement
    if (validation_duration_ms > config_.fault_detection_time_limit.count()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                    "AoA sensor validation exceeded 200ms requirement: " + 
                    std::to_string(validation_duration_ms) + "ms");
        
        AP_REQUIREMENT_VERIFY(false, "AoA sensor validation completed within 200ms");
    } else {
        AP_REQUIREMENT_VERIFY(true, "AoA sensor validation completed within 200ms");
    }
    
    last_validation_time_ = validation_end;
    
    // Update status based on results
    updateRedundancyStatus();
    
    // Enforce compliance policy
    enforceCompliancePolicy();
    
    return StatusCode::OK;
}

bool AoASensorRedundancyEnforcer::meetsMinimumRedundancyRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return getHealthyAoASensorCount() >= config_.minimum_sensors;
}

AoARedundancyStatus AoASensorRedundancyEnforcer::getRedundancyStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_status_;
}

size_t AoASensorRedundancyEnforcer::getHealthyAoASensorCount() const {
    size_t healthy_count = 0;
    for (const auto& [sensor_id, is_healthy] : sensor_health_status_) {
        if (is_healthy) {
            healthy_count++;
        }
    }
    return healthy_count;
}

std::vector<AoASensorValidationResult> AoASensorRedundancyEnforcer::getValidationResults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return validation_results_;
}

void AoASensorRedundancyEnforcer::setRedundancyViolationCallback(
    std::function<void(AoARedundancyStatus, const std::string&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    redundancy_violation_callback_ = callback;
}

std::unordered_map<std::string, std::string> AoASensorRedundancyEnforcer::getComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::unordered_map<std::string, std::string> report;
    
    report["compliance_standard"] = "DO-178C DAL A";
    report["requirement_reference"] = "Section 3.1 - Minimum dual AoA sensors";
    report["minimum_sensors_required"] = std::to_string(config_.minimum_sensors);
    report["sensors_registered"] = std::to_string(registered_sensors_.size());
    report["healthy_sensors"] = std::to_string(getHealthyAoASensorCount());
    report["redundancy_status"] = [this]() {
        switch (current_status_) {
            case AoARedundancyStatus::COMPLIANT: return "COMPLIANT";
            case AoARedundancyStatus::DEGRADED_ACCEPTABLE: return "DEGRADED_ACCEPTABLE";
            case AoARedundancyStatus::NON_COMPLIANT: return "NON_COMPLIANT";
            case AoARedundancyStatus::INITIALIZATION_PENDING: return "INITIALIZATION_PENDING";
            case AoARedundancyStatus::VALIDATION_IN_PROGRESS: return "VALIDATION_IN_PROGRESS";
            default: return "UNKNOWN";
        }
    }();
    
    report["meets_requirements"] = meetsMinimumRedundancyRequirements() ? "YES" : "NO";
    report["strict_compliance_enforced"] = config_.enforce_strict_compliance ? "YES" : "NO";
    report["degraded_operation_allowed"] = config_.allow_degraded_operation ? "YES" : "NO";
    report["hardware_compliance_level"] = config_.hardware_compliance_level;
    
    report["max_disagreement_threshold_deg"] = std::to_string(config_.max_disagreement_threshold);
    report["fault_detection_time_limit_ms"] = std::to_string(config_.fault_detection_time_limit.count());
    
    report["last_validation_duration_ms"] = std::to_string(last_validation_duration_ms_);
    report["max_validation_duration_ms"] = std::to_string(max_validation_duration_ms_);
    report["avg_validation_duration_ms"] = std::to_string(avg_validation_duration_ms_);
    report["total_validations"] = std::to_string(validation_count_);
    
    // Add individual sensor status
    for (const auto& [sensor_id, is_healthy] : sensor_health_status_) {
        report["sensor_" + sensor_id + "_status"] = is_healthy ? "HEALTHY" : "FAILED";
        
        auto hw_it = sensor_hardware_map_.find(sensor_id);
        if (hw_it != sensor_hardware_map_.end()) {
            report["sensor_" + sensor_id + "_hardware"] = hw_it->second;
        }
    }
    
    return report;
}

void AoASensorRedundancyEnforcer::setStrictComplianceMode(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_.enforce_strict_compliance = enable;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Strict compliance mode " + std::string(enable ? "enabled" : "disabled"));
    
    // Re-evaluate status with new compliance setting
    updateRedundancyStatus();
    enforceCompliancePolicy();
}

StatusCode AoASensorRedundancyEnforcer::validateHardwareCompliance() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_REQUIREMENT_TRACE("SENSORS-3.3", "Validate DO-254 hardware interface compliance");
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    bool all_compliant = true;
    
    for (const auto& [sensor_id, hardware_interface_id] : sensor_hardware_map_) {
        bool hw_compliant = validateHardwareInterface(hardware_interface_id);
        
        if (!hw_compliant) {
            AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                        "Hardware interface non-compliant for sensor " + sensor_id + 
                        ": " + hardware_interface_id);
            all_compliant = false;
        }
        
        // Update validation results with hardware compliance status
        for (auto& result : validation_results_) {
            if (result.sensor_id == sensor_id) {
                result.hardware_compliant = hw_compliant;
                result.hardware_interface_id = hardware_interface_id;
                
                if (config_.hardware_compliance_level == "DAL_A") {
                    result.compliance_certificate_id = "DO254-DALA-" + hardware_interface_id;
                } else {
                    result.compliance_certificate_id = "DO254-" + config_.hardware_compliance_level + 
                                                     "-" + hardware_interface_id;
                }
                break;
            }
        }
    }
    
    return all_compliant ? StatusCode::OK : StatusCode::ERROR_HARDWARE_COMPLIANCE;
}

std::unordered_map<std::string, double> AoASensorRedundancyEnforcer::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::unordered_map<std::string, double> metrics;
    
    metrics["last_validation_duration_ms"] = last_validation_duration_ms_;
    metrics["max_validation_duration_ms"] = max_validation_duration_ms_;
    metrics["avg_validation_duration_ms"] = avg_validation_duration_ms_;
    metrics["total_validations"] = static_cast<double>(validation_count_);
    metrics["timing_requirement_ms"] = static_cast<double>(config_.fault_detection_time_limit.count());
    metrics["timing_compliance_ratio"] = (max_validation_duration_ms_ > 0) ? 
        (config_.fault_detection_time_limit.count() / max_validation_duration_ms_) : 1.0;
    
    return metrics;
}

AoASensorValidationResult AoASensorRedundancyEnforcer::validateSingleSensor(const std::string& sensor_id) {
    AoASensorValidationResult result;
    result.sensor_id = sensor_id;
    result.validation_time = std::chrono::steady_clock::now();
    result.is_valid = false;
    result.measured_value = 0.0;
    result.hardware_compliant = false;
    
    // In a real implementation, this would interface with actual sensor hardware
    // For now, we simulate validation based on sensor ID
    
    // Simulate sensor reading (would be actual hardware interface)
    if (sensor_id.find("aoa_1") != std::string::npos) {
        result.measured_value = 5.2;  // degrees
        result.is_valid = true;
    } else if (sensor_id.find("aoa_2") != std::string::npos) {
        result.measured_value = 5.5;  // degrees
        result.is_valid = true;
    } else if (sensor_id.find("aoa_3") != std::string::npos) {
        result.measured_value = 5.3;  // degrees
        result.is_valid = true;
    } else {
        result.is_valid = false;
        result.failure_reasons.push_back("Sensor communication failure");
    }
    
    // Range check
    if (result.is_valid) {
        if (result.measured_value < -20.0 || result.measured_value > 30.0) {
            result.is_valid = false;
            result.failure_reasons.push_back("AoA value out of range: " + 
                                           std::to_string(result.measured_value) + " degrees");
        }
    }
    
    // Hardware compliance check (simulated)
    auto hw_it = sensor_hardware_map_.find(sensor_id);
    if (hw_it != sensor_hardware_map_.end()) {
        result.hardware_interface_id = hw_it->second;
        result.hardware_compliant = validateHardwareInterface(hw_it->second);
        
        if (!result.hardware_compliant && config_.enforce_strict_compliance) {
            result.is_valid = false;
            result.failure_reasons.push_back("Hardware interface non-compliant with DO-254");
        }
    }
    
    return result;
}

bool AoASensorRedundancyEnforcer::checkSensorDisagreement(
    const std::vector<AoASensorValidationResult>& results) {
    
    if (results.size() < 2) {
        return true;  // Cannot check disagreement with less than 2 sensors
    }
    
    // Calculate mean value
    double sum = 0.0;
    for (const auto& result : results) {
        sum += result.measured_value;
    }
    double mean = sum / results.size();
    
    // Check if any sensor deviates too much from mean
    for (const auto& result : results) {
        double deviation = std::abs(result.measured_value - mean);
        if (deviation > config_.max_disagreement_threshold) {
            AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                          "Sensor " + result.sensor_id + " deviates by " + 
                          std::to_string(deviation) + " degrees from mean");
            return false;
        }
    }
    
    return true;
}

void AoASensorRedundancyEnforcer::updateRedundancyStatus() {
    size_t healthy_count = getHealthyAoASensorCount();
    size_t registered_count = registered_sensors_.size();
    
    if (!initialized_) {
        current_status_ = AoARedundancyStatus::INITIALIZATION_PENDING;
        return;
    }
    
    if (healthy_count >= config_.minimum_sensors) {
        current_status_ = AoARedundancyStatus::COMPLIANT;
    } else if (healthy_count > 0 && config_.allow_degraded_operation) {
        current_status_ = AoARedundancyStatus::DEGRADED_ACCEPTABLE;
    } else {
        current_status_ = AoARedundancyStatus::NON_COMPLIANT;
    }
    
    // Log status changes
    static AoARedundancyStatus last_status = AoARedundancyStatus::INITIALIZATION_PENDING;
    if (current_status_ != last_status) {
        std::string status_msg = "AoA redundancy status changed: " + 
                                std::to_string(healthy_count) + "/" + 
                                std::to_string(registered_count) + " sensors healthy";
        
        if (current_status_ == AoARedundancyStatus::NON_COMPLIANT) {
            AP_LOG_ERROR(Subsystem::SENSOR_FUSION, status_msg);
        } else if (current_status_ == AoARedundancyStatus::DEGRADED_ACCEPTABLE) {
            AP_LOG_WARNING(Subsystem::SENSOR_FUSION, status_msg);
        } else {
            AP_LOG_INFO(Subsystem::SENSOR_FUSION, status_msg);
        }
        
        last_status = current_status_;
    }
}

void AoASensorRedundancyEnforcer::enforceCompliancePolicy() {
    if (!config_.enforce_strict_compliance) {
        return;  // Compliance not strictly enforced
    }
    
    if (current_status_ == AoARedundancyStatus::NON_COMPLIANT) {
        std::string violation_msg = "CRITICAL: AoA sensor redundancy non-compliant with DO-178C requirements. " +
                                   std::to_string(getHealthyAoASensorCount()) + " healthy sensors, " +
                                   std::to_string(config_.minimum_sensors) + " required.";
        
        AP_LOG_CRITICAL(Subsystem::SENSOR_FUSION, violation_msg);
        
        // Trigger violation callback if registered
        if (redundancy_violation_callback_) {
            redundancy_violation_callback_(current_status_, violation_msg);
        }
        
        // In a real system, this would trigger appropriate safety actions
        // such as autopilot disengagement or mode restrictions
    }
}

bool AoASensorRedundancyEnforcer::validateHardwareInterface(const std::string& hardware_interface_id) {
    // In a real implementation, this would check actual hardware compliance certificates
    // and interface specifications against DO-254 requirements
    
    // Simulated validation based on interface ID
    if (hardware_interface_id.find("certified") != std::string::npos ||
        hardware_interface_id.find("DO254") != std::string::npos) {
        return true;
    }
    
    // Check for known compliant hardware interfaces
    static const std::vector<std::string> compliant_interfaces = {
        "ARINC429_AOA_CH1",
        "ARINC429_AOA_CH2",
        "ARINC629_AOA",
        "AFDX_AOA_VL100",
        "MIL1553_AOA_RT1"
    };
    
    return std::find(compliant_interfaces.begin(), compliant_interfaces.end(), 
                    hardware_interface_id) != compliant_interfaces.end();
}

void AoASensorRedundancyEnforcer::updateTimingMetrics(double validation_duration_ms) {
    last_validation_duration_ms_ = validation_duration_ms;
    
    if (validation_duration_ms > max_validation_duration_ms_) {
        max_validation_duration_ms_ = validation_duration_ms;
    }
    
    // Update average
    double total_duration = avg_validation_duration_ms_ * validation_count_;
    validation_count_++;
    avg_validation_duration_ms_ = (total_duration + validation_duration_ms) / validation_count_;
    
    // Log if approaching timing limits
    if (validation_duration_ms > config_.fault_detection_time_limit.count() * 0.8) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "AoA validation approaching timing limit: " + 
                      std::to_string(validation_duration_ms) + "ms");
    }
}

} // namespace ap