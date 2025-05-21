#include "fault_detector.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <chrono>
#include <cmath>

namespace ap {

FaultDetector::FaultDetector()
    : highest_severity_(FaultSeverity::NONE),
      last_check_time_(std::chrono::steady_clock::now()) {
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Fault Detector created");
}

StatusCode FaultDetector::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Fault Detector");
    
    // Clear any existing faults
    faults_.clear();
    highest_severity_ = FaultSeverity::NONE;
    
    // Initialize timing variables
    last_check_time_ = std::chrono::steady_clock::now();
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Fault Detector initialized successfully");
    return StatusCode::OK;
}

bool FaultDetector::detectFaults(const SensorData& sensor_data, const ControlCommands& commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    bool faults_detected = false;
    
    // Record current time
    auto current_time = std::chrono::steady_clock::now();
    
    // Check for sensor faults
    if (detectSensorFaults(sensor_data)) {
        faults_detected = true;
    }
    
    // Check for control surface faults
    if (detectControlSurfaceFaults(commands)) {
        faults_detected = true;
    }
    
    // Check for timing faults
    if (detectTimingFaults()) {
        faults_detected = true;
    }
    
    // Update last check time
    last_check_time_ = current_time;
    
    return faults_detected;
}

std::vector<FaultStatus> FaultDetector::getActiveFaults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<FaultStatus> active_faults;
    
    for (const auto& fault_pair : faults_) {
        if (fault_pair.second.active) {
            active_faults.push_back(fault_pair.second);
        }
    }
    
    return active_faults;
}

bool FaultDetector::isFaultActive(int fault_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = faults_.find(fault_id);
    if (it != faults_.end()) {
        return it->second.active;
    }
    
    return false;
}

FaultSeverity FaultDetector::getHighestSeverity() const {
    return highest_severity_;
}

void FaultDetector::clearFaults() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    faults_.clear();
    highest_severity_ = FaultSeverity::NONE;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "All faults cleared");
}

bool FaultDetector::detectSensorFaults(const SensorData& sensor_data) {
    bool faults_detected = false;
    
    // Check for missing sensor data
    if (!sensor_data.airspeed_valid) {
        setFault(101, FaultSeverity::MAJOR, "Airspeed data invalid");
        faults_detected = true;
    } else {
        clearFault(101);
    }
    
    if (!sensor_data.altitude_valid) {
        setFault(102, FaultSeverity::MAJOR, "Altitude data invalid");
        faults_detected = true;
    } else {
        clearFault(102);
    }
    
    if (!sensor_data.attitude_valid) {
        setFault(103, FaultSeverity::CRITICAL, "Attitude data invalid");
        faults_detected = true;
    } else {
        clearFault(103);
    }
    
    if (!sensor_data.rates_valid) {
        setFault(104, FaultSeverity::MAJOR, "Rate data invalid");
        faults_detected = true;
    } else {
        clearFault(104);
    }
    
    // Check for sensor data within reasonable ranges
    const auto& state = sensor_data.state;
    
    // Airspeed range check
    if (sensor_data.airspeed_valid && (state.airspeed < 20.0 || state.airspeed > 600.0)) {
        setFault(111, FaultSeverity::MAJOR, "Airspeed out of range: " + std::to_string(state.airspeed) + " knots");
        faults_detected = true;
    } else {
        clearFault(111);
    }
    
    // Altitude range check
    if (sensor_data.altitude_valid && (state.altitude < -1000.0 || state.altitude > 50000.0)) {
        setFault(112, FaultSeverity::MAJOR, "Altitude out of range: " + std::to_string(state.altitude) + " feet");
        faults_detected = true;
    } else {
        clearFault(112);
    }
    
    // Pitch angle range check
    if (sensor_data.attitude_valid && std::abs(state.attitude.pitch) > 60.0) {
        setFault(113, FaultSeverity::MAJOR, "Pitch angle out of normal range: " + std::to_string(state.attitude.pitch) + " degrees");
        faults_detected = true;
    } else {
        clearFault(113);
    }
    
    // Extreme pitch angle (potential stall/dive)
    if (sensor_data.attitude_valid && std::abs(state.attitude.pitch) > 85.0) {
        setFault(114, FaultSeverity::CRITICAL, "Extreme pitch angle: " + std::to_string(state.attitude.pitch) + " degrees");
        faults_detected = true;
    }
    
    // Roll angle range check
    if (sensor_data.attitude_valid && std::abs(state.attitude.roll) > 60.0) {
        setFault(115, FaultSeverity::MAJOR, "Roll angle out of normal range: " + std::to_string(state.attitude.roll) + " degrees");
        faults_detected = true;
    } else {
        clearFault(115);
    }
    
    // Extreme roll angle
    if (sensor_data.attitude_valid && std::abs(state.attitude.roll) > 90.0) {
        setFault(116, FaultSeverity::CRITICAL, "Extreme roll angle: " + std::to_string(state.attitude.roll) + " degrees");
        faults_detected = true;
    }
    
    // Rate checks
    if (sensor_data.rates_valid) {
        if (std::abs(state.pitch_rate) > 25.0) {
            setFault(121, FaultSeverity::CAUTION, "High pitch rate: " + std::to_string(state.pitch_rate) + " deg/s");
            faults_detected = true;
        } else {
            clearFault(121);
        }
        
        if (std::abs(state.roll_rate) > 30.0) {
            setFault(122, FaultSeverity::CAUTION, "High roll rate: " + std::to_string(state.roll_rate) + " deg/s");
            faults_detected = true;
        } else {
            clearFault(122);
        }
        
        if (std::abs(state.yaw_rate) > 15.0) {
            setFault(123, FaultSeverity::CAUTION, "High yaw rate: " + std::to_string(state.yaw_rate) + " deg/s");
            faults_detected = true;
        } else {
            clearFault(123);
        }
    }
    
    return faults_detected;
}

bool FaultDetector::detectControlSurfaceFaults(const ControlCommands& commands) {
    bool faults_detected = false;
    
    // Check for NaN or infinity values
    if (std::isnan(commands.elevator) || std::isinf(commands.elevator)) {
        setFault(201, FaultSeverity::CRITICAL, "Invalid elevator command (NaN/Inf)");
        faults_detected = true;
    } else {
        clearFault(201);
    }
    
    if (std::isnan(commands.aileron) || std::isinf(commands.aileron)) {
        setFault(202, FaultSeverity::CRITICAL, "Invalid aileron command (NaN/Inf)");
        faults_detected = true;
    } else {
        clearFault(202);
    }
    
    if (std::isnan(commands.rudder) || std::isinf(commands.rudder)) {
        setFault(203, FaultSeverity::CRITICAL, "Invalid rudder command (NaN/Inf)");
        faults_detected = true;
    } else {
        clearFault(203);
    }
    
    if (std::isnan(commands.throttle) || std::isinf(commands.throttle)) {
        setFault(204, FaultSeverity::CRITICAL, "Invalid throttle command (NaN/Inf)");
        faults_detected = true;
    } else {
        clearFault(204);
    }
    
    // Check for out-of-range values
    if (std::abs(commands.elevator) > 1.0) {
        setFault(211, FaultSeverity::MAJOR, "Elevator command out of range: " + std::to_string(commands.elevator));
        faults_detected = true;
    } else {
        clearFault(211);
    }
    
    if (std::abs(commands.aileron) > 1.0) {
        setFault(212, FaultSeverity::MAJOR, "Aileron command out of range: " + std::to_string(commands.aileron));
        faults_detected = true;
    } else {
        clearFault(212);
    }
    
    if (std::abs(commands.rudder) > 1.0) {
        setFault(213, FaultSeverity::MAJOR, "Rudder command out of range: " + std::to_string(commands.rudder));
        faults_detected = true;
    } else {
        clearFault(213);
    }
    
    if (commands.throttle < 0.0 || commands.throttle > 1.0) {
        setFault(214, FaultSeverity::MAJOR, "Throttle command out of range: " + std::to_string(commands.throttle));
        faults_detected = true;
    } else {
        clearFault(214);
    }
    
    // Check for potentially dangerous control commands
    if (std::abs(commands.elevator) > 0.8) {
        setFault(221, FaultSeverity::CAUTION, "Large elevator command: " + std::to_string(commands.elevator));
        faults_detected = true;
    } else {
        clearFault(221);
    }
    
    if (std::abs(commands.aileron) > 0.8) {
        setFault(222, FaultSeverity::CAUTION, "Large aileron command: " + std::to_string(commands.aileron));
        faults_detected = true;
    } else {
        clearFault(222);
    }
    
    return faults_detected;
}

bool FaultDetector::detectTimingFaults() {
    bool faults_detected = false;
    
    auto current_time = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - last_check_time_);
    
    // Check if the time between fault detection cycles is too long (expected ~20ms)
    if (elapsed.count() > 100) {
        setFault(301, FaultSeverity::MAJOR, "Fault detection cycle time exceeded: " + 
                std::to_string(elapsed.count()) + " ms");
        faults_detected = true;
    } else {
        clearFault(301);
    }
    
    return faults_detected;
}

void FaultDetector::setFault(int fault_id, FaultSeverity severity, const std::string& description) {
    // Update or create the fault
    auto& fault = faults_[fault_id];
    
    // If this is a new fault or a previously inactive fault, log it
    if (!fault.active) {
        fault.active = true;
        fault.detection_time = std::chrono::steady_clock::now();
        
        // Log the fault based on severity
        switch (severity) {
            case FaultSeverity::WARNING:
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Fault detected [" + 
                              std::to_string(fault_id) + "]: " + description);
                break;
            case FaultSeverity::CAUTION:
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Caution fault detected [" + 
                              std::to_string(fault_id) + "]: " + description);
                break;
            case FaultSeverity::MAJOR:
                AP_FCC_ERROR(FCCErrors::FCC_MAJOR_FAULT,
                           "Major fault detected [" + std::to_string(fault_id) + "]: " + description);
                break;
            case FaultSeverity::CRITICAL:
                AP_FCC_CRITICAL(FCCErrors::FCC_CRITICAL_FAULT,
                              "CRITICAL fault detected [" + std::to_string(fault_id) + "]: " + description);
                break;
            default:
                AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Info fault detected [" + 
                           std::to_string(fault_id) + "]: " + description);
                break;
        }
    } else if (fault.severity != severity) {
        // Log change in severity
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Fault [" + std::to_string(fault_id) + 
                      "] severity changed from " + severityToString(fault.severity) + 
                      " to " + severityToString(severity));
    }
    
    // Update fault info
    fault.severity = severity;
    fault.description = description;
    
    // Update highest severity if needed
    updateHighestSeverity();
}

void FaultDetector::clearFault(int fault_id) {
    auto it = faults_.find(fault_id);
    if (it != faults_.end() && it->second.active) {
        it->second.active = false;
        
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL, "Fault [" + 
                    std::to_string(fault_id) + "] cleared");
        
        // Update highest severity
        updateHighestSeverity();
    }
}

void FaultDetector::updateHighestSeverity() {
    FaultSeverity highest = FaultSeverity::NONE;
    
    for (const auto& fault_pair : faults_) {
        if (fault_pair.second.active && fault_pair.second.severity > highest) {
            highest = fault_pair.second.severity;
        }
    }
    
    highest_severity_ = highest;
}

std::string FaultDetector::severityToString(FaultSeverity severity) const {
    switch (severity) {
        case FaultSeverity::NONE:
            return "NONE";
        case FaultSeverity::WARNING:
            return "WARNING";
        case FaultSeverity::CAUTION:
            return "CAUTION";
        case FaultSeverity::MAJOR:
            return "MAJOR";
        case FaultSeverity::CRITICAL:
            return "CRITICAL";
        default:
            return "UNKNOWN";
    }
}

} // namespace ap