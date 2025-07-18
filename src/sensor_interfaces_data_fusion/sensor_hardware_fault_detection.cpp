#include "sensor_hardware_fault_detection.h"
#include <iostream>
#include <algorithm>
#include <numeric>
#include <cmath>

namespace ap {

SensorHardwareFaultDetection::SensorHardwareFaultDetection() {
    // Enable all fault detection types by default
    fault_detection_enabled_.set();
}

void SensorHardwareFaultDetection::setConfiguration(const HardwareMonitoringConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
}

SensorHardwareFaultDetection::HardwareFaultStatus 
SensorHardwareFaultDetection::detectHardwareFaults(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto& state = sensor_states_[sensor_id];
    HardwareFaultStatus status;
    status.detection_time = std::chrono::steady_clock::now();
    
    // Initialize monitoring if first time
    if (state.monitoring_start_time == std::chrono::steady_clock::time_point()) {
        state.monitoring_start_time = status.detection_time;
    }
    
    // Simulate hardware measurements (in real implementation, these would come from hardware)
    // For demonstration, using reasonable values with some variation
    status.voltage_reading = config_.nominal_voltage + (rand() % 100 - 50) / 1000.0;
    status.current_reading = config_.quiescent_current_ma + (rand() % 20 - 10);
    status.temperature_reading = 25.0 + (rand() % 10);
    status.resistance_reading = 1000.0 + (rand() % 100);
    status.communication_errors = rand() % 3;
    status.checksum_failures = rand() % 2;
    
    // Check for various fault types
    std::vector<HardwareFaultType> detected_faults;
    
    // Voltage faults
    if (fault_detection_enabled_[static_cast<int>(HardwareFaultType::OVERVOLTAGE)] &&
        status.voltage_reading > config_.overvoltage_threshold) {
        detected_faults.push_back(HardwareFaultType::OVERVOLTAGE);
    }
    
    if (fault_detection_enabled_[static_cast<int>(HardwareFaultType::UNDERVOLTAGE)] &&
        status.voltage_reading < config_.undervoltage_threshold) {
        detected_faults.push_back(HardwareFaultType::UNDERVOLTAGE);
    }
    
    // Current faults
    if (fault_detection_enabled_[static_cast<int>(HardwareFaultType::OVERCURRENT)] &&
        status.current_reading > config_.overcurrent_threshold_ma) {
        detected_faults.push_back(HardwareFaultType::OVERCURRENT);
    }
    
    // Temperature faults
    if (fault_detection_enabled_[static_cast<int>(HardwareFaultType::OVERTEMPERATURE)] &&
        status.temperature_reading > config_.max_temperature_c) {
        detected_faults.push_back(HardwareFaultType::OVERTEMPERATURE);
    }
    
    // Communication faults
    auto comm_fault_type = checkPowerSupply(sensor_id, status.voltage_reading, status.current_reading);
    if (comm_fault_type != HardwareFaultType::NO_FAULT) {
        detected_faults.push_back(comm_fault_type);
    }
    
    // Update fault status
    if (!detected_faults.empty()) {
        status.fault_detected = true;
        status.primary_fault = detected_faults[0];
        if (detected_faults.size() > 1) {
            status.secondary_faults.assign(detected_faults.begin() + 1, detected_faults.end());
        }
        
        // Determine severity
        if (status.primary_fault == HardwareFaultType::OVERVOLTAGE ||
            status.primary_fault == HardwareFaultType::OVERCURRENT ||
            status.primary_fault == HardwareFaultType::BOARD_FAILURE) {
            status.severity = FaultSeverity::CRITICAL;
        } else if (status.primary_fault == HardwareFaultType::UNDERVOLTAGE ||
                   status.primary_fault == HardwareFaultType::OVERTEMPERATURE) {
            status.severity = FaultSeverity::MAJOR;
        } else {
            status.severity = FaultSeverity::MINOR;
        }
        
        // Generate fault description
        status.fault_description = "Hardware fault detected: ";
        switch (status.primary_fault) {
            case HardwareFaultType::OVERVOLTAGE:
                status.fault_description += "Overvoltage condition (" + 
                    std::to_string(status.voltage_reading) + "V)";
                break;
            case HardwareFaultType::UNDERVOLTAGE:
                status.fault_description += "Undervoltage condition (" + 
                    std::to_string(status.voltage_reading) + "V)";
                break;
            case HardwareFaultType::OVERCURRENT:
                status.fault_description += "Overcurrent condition (" + 
                    std::to_string(status.current_reading) + "mA)";
                break;
            case HardwareFaultType::OVERTEMPERATURE:
                status.fault_description += "Overtemperature condition (" + 
                    std::to_string(status.temperature_reading) + "°C)";
                break;
            default:
                status.fault_description += "Unknown fault type";
        }
        
        // Calculate fault confidence
        std::map<std::string, double> indicators;
        indicators["voltage_deviation"] = std::abs(status.voltage_reading - config_.nominal_voltage);
        indicators["current_deviation"] = std::abs(status.current_reading - config_.quiescent_current_ma);
        indicators["temperature_margin"] = config_.max_temperature_c - status.temperature_reading;
        status.fault_confidence = calculateFaultConfidence(indicators);
        
        // Update consecutive fault count
        state.consecutive_fault_count++;
        state.last_fault_time = status.detection_time;
    } else {
        status.fault_detected = false;
        status.primary_fault = HardwareFaultType::NO_FAULT;
        status.severity = FaultSeverity::NONE;
        status.fault_description = "No hardware faults detected";
        status.fault_confidence = 0.0;
        state.consecutive_fault_count = 0;
    }
    
    // Update state
    state.current_status = status;
    state.fault_history.push_back(status);
    if (state.fault_history.size() > HISTORY_SIZE) {
        state.fault_history.erase(state.fault_history.begin());
    }
    
    // Update measurement histories
    state.voltage_history.push_back(status.voltage_reading);
    state.current_history.push_back(status.current_reading);
    state.temperature_history.push_back(status.temperature_reading);
    
    // Limit history sizes
    if (state.voltage_history.size() > HISTORY_SIZE) {
        state.voltage_history.erase(state.voltage_history.begin());
    }
    if (state.current_history.size() > HISTORY_SIZE) {
        state.current_history.erase(state.current_history.begin());
    }
    if (state.temperature_history.size() > HISTORY_SIZE) {
        state.temperature_history.erase(state.temperature_history.begin());
    }
    
    // Check for intermittent faults if enabled
    if (config_.enable_intermittent_fault_detection && status.fault_detected) {
        state.fault_timestamps.push_back(status.detection_time);
        if (detectIntermittentFault(sensor_id)) {
            state.intermittent_fault_count++;
        }
    }
    
    // Predictive diagnostics if enabled
    if (config_.enable_predictive_diagnostics) {
        state.estimated_time_to_failure_hours = predictTimeToFailure(sensor_id);
    }
    
    return status;
}

bool SensorHardwareFaultDetection::detectOpenCircuit(const std::string& sensor_id, 
                                                    double line_resistance) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!fault_detection_enabled_[static_cast<int>(HardwareFaultType::OPEN_CIRCUIT)]) {
        return false;
    }
    
    return line_resistance > OPEN_CIRCUIT_RESISTANCE_OHMS;
}

bool SensorHardwareFaultDetection::detectShortCircuit(const std::string& sensor_id, 
                                                     double line_current, 
                                                     double line_voltage) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!fault_detection_enabled_[static_cast<int>(HardwareFaultType::SHORT_CIRCUIT)]) {
        return false;
    }
    
    // Calculate effective resistance
    double resistance = (line_voltage > 0.0) ? (line_voltage / (line_current / 1000.0)) : 0.0;
    
    return resistance < SHORT_CIRCUIT_RESISTANCE_OHMS && line_current > config_.overcurrent_threshold_ma;
}

SensorHardwareFaultDetection::HardwareFaultType 
SensorHardwareFaultDetection::checkPowerSupply(const std::string& sensor_id,
                                              double supply_voltage,
                                              double supply_current) {
    if (supply_voltage > config_.overvoltage_threshold) {
        return HardwareFaultType::OVERVOLTAGE;
    }
    
    if (supply_voltage < config_.undervoltage_threshold) {
        return HardwareFaultType::UNDERVOLTAGE;
    }
    
    if (supply_current > config_.overcurrent_threshold_ma) {
        return HardwareFaultType::OVERCURRENT;
    }
    
    // Check if voltage is within tolerance but showing signs of instability
    double voltage_deviation = std::abs(supply_voltage - config_.nominal_voltage);
    if (voltage_deviation > config_.voltage_tolerance) {
        return HardwareFaultType::POWER_FAULT;
    }
    
    return HardwareFaultType::NO_FAULT;
}

bool SensorHardwareFaultDetection::detectCommunicationFault(const std::string& sensor_id,
                                                           int error_count,
                                                           double signal_quality) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!fault_detection_enabled_[static_cast<int>(HardwareFaultType::COMM_LINE_FAULT)]) {
        return false;
    }
    
    // Check error rate
    bool high_error_rate = error_count > config_.max_comm_errors_per_minute;
    
    // Check signal quality
    bool poor_signal = signal_quality < SIGNAL_QUALITY_THRESHOLD;
    
    return high_error_rate || poor_signal;
}

SensorHardwareFaultDetection::HardwareFaultStatus 
SensorHardwareFaultDetection::performBoardDiagnostics(const std::string& sensor_id,
                                                     uint32_t diagnostic_code) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    HardwareFaultStatus status;
    status.detection_time = std::chrono::steady_clock::now();
    
    // Interpret diagnostic code (bit field)
    // Bit 0: Power supply OK
    // Bit 1: Clock OK
    // Bit 2: Memory OK
    // Bit 3: Communication OK
    // Bit 4-7: Temperature sensor status
    // Bit 8-15: Self-test results
    
    if (!(diagnostic_code & 0x01)) {
        status.fault_detected = true;
        status.primary_fault = HardwareFaultType::POWER_FAULT;
        status.fault_description = "Board power supply fault";
        status.severity = FaultSeverity::CRITICAL;
    } else if (!(diagnostic_code & 0x02)) {
        status.fault_detected = true;
        status.primary_fault = HardwareFaultType::TIMING_VIOLATION;
        status.fault_description = "Board clock fault";
        status.severity = FaultSeverity::CRITICAL;
    } else if (!(diagnostic_code & 0x04)) {
        status.fault_detected = true;
        status.primary_fault = HardwareFaultType::BOARD_FAILURE;
        status.fault_description = "Board memory fault";
        status.severity = FaultSeverity::CRITICAL;
    } else if (!(diagnostic_code & 0x08)) {
        status.fault_detected = true;
        status.primary_fault = HardwareFaultType::COMM_LINE_FAULT;
        status.fault_description = "Board communication fault";
        status.severity = FaultSeverity::MAJOR;
    } else {
        status.fault_detected = false;
        status.primary_fault = HardwareFaultType::NO_FAULT;
        status.fault_description = "Board diagnostics passed";
        status.severity = FaultSeverity::NONE;
    }
    
    status.fault_confidence = status.fault_detected ? 0.95 : 0.0;
    
    return status;
}

bool SensorHardwareFaultDetection::detectIntermittentFault(const std::string& sensor_id) {
    auto& state = sensor_states_[sensor_id];
    
    if (state.fault_timestamps.size() < 3) {
        return false;  // Need at least 3 faults to detect pattern
    }
    
    // Remove old timestamps (older than 5 minutes)
    auto cutoff_time = std::chrono::steady_clock::now() - std::chrono::minutes(5);
    state.fault_timestamps.erase(
        std::remove_if(state.fault_timestamps.begin(), state.fault_timestamps.end(),
                      [cutoff_time](const auto& timestamp) { return timestamp < cutoff_time; }),
        state.fault_timestamps.end()
    );
    
    // Check for pattern: multiple faults in short time period
    if (state.fault_timestamps.size() >= 3) {
        auto time_span = std::chrono::duration_cast<std::chrono::seconds>(
            state.fault_timestamps.back() - state.fault_timestamps.front()
        ).count();
        
        // If 3+ faults in 60 seconds, consider it intermittent
        return time_span <= 60;
    }
    
    return false;
}

double SensorHardwareFaultDetection::predictTimeToFailure(const std::string& sensor_id) {
    auto& state = sensor_states_[sensor_id];
    
    // Simple degradation model based on fault frequency
    if (state.fault_history.size() < 10) {
        return 0.0;  // Not enough data
    }
    
    // Count faults in last hour
    auto one_hour_ago = std::chrono::steady_clock::now() - std::chrono::hours(1);
    int recent_faults = 0;
    
    for (const auto& fault : state.fault_history) {
        if (fault.detection_time > one_hour_ago && fault.fault_detected) {
            recent_faults++;
        }
    }
    
    // Simple linear prediction
    if (recent_faults > 0) {
        // Assume failure when fault rate exceeds 10 per hour
        double hours_to_failure = (10.0 - recent_faults) * 10.0;
        return std::max(0.0, hours_to_failure);
    }
    
    return 0.0;  // No prediction
}

std::vector<SensorHardwareFaultDetection::HardwareFaultStatus> 
SensorHardwareFaultDetection::getFaultHistory(const std::string& sensor_id, size_t max_entries) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = sensor_states_.find(sensor_id);
    if (it == sensor_states_.end()) {
        return {};
    }
    
    const auto& history = it->second.fault_history;
    size_t start_index = (history.size() > max_entries) ? history.size() - max_entries : 0;
    
    return std::vector<HardwareFaultStatus>(
        history.begin() + start_index, history.end()
    );
}

void SensorHardwareFaultDetection::clearFaultHistory(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = sensor_states_.find(sensor_id);
    if (it != sensor_states_.end()) {
        it->second.fault_history.clear();
        it->second.voltage_history.clear();
        it->second.current_history.clear();
        it->second.temperature_history.clear();
        it->second.fault_timestamps.clear();
        it->second.consecutive_fault_count = 0;
        it->second.intermittent_fault_count = 0;
    }
}

std::map<std::string, SensorHardwareFaultDetection::HardwareFaultStatus> 
SensorHardwareFaultDetection::getAllFaultStatuses() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::map<std::string, HardwareFaultStatus> all_statuses;
    for (const auto& [sensor_id, state] : sensor_states_) {
        all_statuses[sensor_id] = state.current_status;
    }
    
    return all_statuses;
}

void SensorHardwareFaultDetection::setFaultDetectionEnabled(HardwareFaultType fault_type, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    fault_detection_enabled_[static_cast<int>(fault_type)] = enable;
}

StatusCode SensorHardwareFaultDetection::performBuiltInHardwareTest(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::cout << "Performing built-in hardware test for sensor: " << sensor_id << std::endl;
    
    // Simulate hardware test sequence
    // 1. Power cycle test
    // 2. Communication loopback test
    // 3. Register read/write test
    // 4. Analog circuit test
    
    // For demonstration, return success
    // In real implementation, would perform actual hardware tests
    
    return StatusCode::OK;
}

SensorHardwareFaultDetection::HardwareFaultType 
SensorHardwareFaultDetection::analyzeVoltageFault(double voltage, const std::vector<double>& history) {
    if (voltage > config_.overvoltage_threshold) {
        return HardwareFaultType::OVERVOLTAGE;
    }
    
    if (voltage < config_.undervoltage_threshold) {
        return HardwareFaultType::UNDERVOLTAGE;
    }
    
    // Check for voltage instability
    if (history.size() >= 10) {
        double sum = std::accumulate(history.end() - 10, history.end(), 0.0);
        double mean = sum / 10.0;
        
        double variance = 0.0;
        for (auto it = history.end() - 10; it != history.end(); ++it) {
            variance += std::pow(*it - mean, 2);
        }
        variance /= 10.0;
        
        // High variance indicates power supply issues
        if (std::sqrt(variance) > 0.5) {
            return HardwareFaultType::POWER_FAULT;
        }
    }
    
    return HardwareFaultType::NO_FAULT;
}

SensorHardwareFaultDetection::HardwareFaultType 
SensorHardwareFaultDetection::analyzeCurrentFault(double current, const std::vector<double>& history) {
    if (current > config_.overcurrent_threshold_ma) {
        return HardwareFaultType::OVERCURRENT;
    }
    
    // Check for abnormally low current (possible open circuit)
    if (current < config_.quiescent_current_ma * 0.1) {
        return HardwareFaultType::OPEN_CIRCUIT;
    }
    
    return HardwareFaultType::NO_FAULT;
}

bool SensorHardwareFaultDetection::detectSignalIntegrityIssue(const std::vector<double>& signal_samples) {
    if (signal_samples.size() < 10) {
        return false;
    }
    
    // Check for excessive noise or distortion
    double sum = std::accumulate(signal_samples.begin(), signal_samples.end(), 0.0);
    double mean = sum / signal_samples.size();
    
    double variance = 0.0;
    for (const auto& sample : signal_samples) {
        variance += std::pow(sample - mean, 2);
    }
    variance /= signal_samples.size();
    
    // High variance indicates signal integrity issues
    return std::sqrt(variance) > mean * 0.2;  // 20% noise threshold
}

double SensorHardwareFaultDetection::calculateFaultConfidence(const std::map<std::string, double>& indicators) {
    double confidence = 0.0;
    
    // Simple weighted average of indicators
    for (const auto& [indicator, value] : indicators) {
        if (indicator == "voltage_deviation") {
            confidence += std::min(1.0, value / config_.voltage_tolerance) * 0.3;
        } else if (indicator == "current_deviation") {
            confidence += std::min(1.0, value / 100.0) * 0.3;
        } else if (indicator == "temperature_margin") {
            confidence += std::max(0.0, 1.0 - value / 20.0) * 0.4;
        }
    }
    
    return std::min(1.0, confidence);
}

void SensorHardwareFaultDetection::updateFaultStatistics(const std::string& sensor_id,
                                                        const HardwareFaultStatus& fault_status) {
    auto& state = sensor_states_[sensor_id];
    
    // Update degradation rate based on fault frequency
    if (state.fault_history.size() >= 2) {
        auto time_diff = std::chrono::duration_cast<std::chrono::hours>(
            fault_status.detection_time - state.fault_history[state.fault_history.size() - 2].detection_time
        ).count();
        
        if (time_diff > 0 && fault_status.fault_detected) {
            state.degradation_rate = 1.0 / time_diff;  // Faults per hour
        }
    }
}

} // namespace ap