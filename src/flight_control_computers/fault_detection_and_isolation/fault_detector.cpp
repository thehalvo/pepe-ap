#include "fault_detector.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>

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

bool FaultDetector::detectFaultsComprehensive(const std::vector<SensorData>& sensor_data_list,
                                            const std::vector<ControlCommands>& commands_list,
                                            Milliseconds cycle_time,
                                            double cpu_utilization) {
    auto start_time = std::chrono::steady_clock::now();
    bool faults_detected = false;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Use primary sensor data if available for single-channel checks
    if (!sensor_data_list.empty()) {
        const auto& primary_sensor_data = sensor_data_list[0];
        
        // Update sensor history for trend analysis
        sensor_history_.add(primary_sensor_data);
        
        // Perform comprehensive sensor fault detection
        if (detectSensorFaults(primary_sensor_data)) {
            faults_detected = true;
        }
        
        // Detect flight envelope violations
        if (detectEnvelopeViolations(primary_sensor_data)) {
            faults_detected = true;
        }
        
        // Detect sensor trend anomalies
        if (detectSensorTrends(primary_sensor_data)) {
            faults_detected = true;
        }
    }
    
    // Use primary control commands if available for single-channel checks
    if (!commands_list.empty()) {
        const auto& primary_commands = commands_list[0];
        
        if (detectControlSurfaceFaults(primary_commands)) {
            faults_detected = true;
        }
        
        // Detect control loop health issues
        if (!sensor_data_list.empty() && detectControlLoopHealth(sensor_data_list[0], primary_commands)) {
            faults_detected = true;
        }
    }
    
    // Cross-channel fault detection (requires multiple channels)
    if (sensor_data_list.size() > 1) {
        if (detectSensorDiscrepancies(sensor_data_list)) {
            faults_detected = true;
        }
    }
    
    if (commands_list.size() > 1) {
        if (detectControlDiscrepancies(commands_list)) {
            faults_detected = true;
        }
    }
    
    // Timing and performance fault detection
    if (detectTimingViolations(cycle_time, cpu_utilization)) {
        faults_detected = true;
    }
    
    // Update statistics
    auto end_time = std::chrono::steady_clock::now();
    auto detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    updateStatistics(static_cast<Milliseconds>(detection_time), faults_detected, highest_severity_);
    
    return faults_detected;
}

bool FaultDetector::detectTimingViolations(Milliseconds cycle_time, double cpu_utilization) {
    bool faults_detected = false;
    
    // Check cycle time constraint (20ms per DO-178C requirements)
    if (cycle_time > MAX_CYCLE_TIME) {
        setFault(400, FaultSeverity::MAJOR, 
                 "FCC cycle time exceeded limit: " + std::to_string(cycle_time) + 
                 " ms (limit: " + std::to_string(MAX_CYCLE_TIME) + " ms)");
        faults_detected = true;
    } else {
        clearFault(400);
    }
    
    // Check CPU utilization constraint (70% max per requirements)
    if (cpu_utilization > MAX_CPU_UTILIZATION) {
        setFault(401, FaultSeverity::MAJOR,
                 "CPU utilization exceeded threshold: " + std::to_string(cpu_utilization) + 
                 "% (limit: " + std::to_string(MAX_CPU_UTILIZATION) + "%)");
        faults_detected = true;
    } else {
        clearFault(401);
    }
    
    // Check for excessive CPU utilization (approaching critical)
    if (cpu_utilization > 85.0) {
        setFault(402, FaultSeverity::CRITICAL,
                 "CPU utilization critically high: " + std::to_string(cpu_utilization) + "%");
        faults_detected = true;
    } else {
        clearFault(402);
    }
    
    return faults_detected;
}

bool FaultDetector::detectSensorDiscrepancies(const std::vector<SensorData>& sensor_data_list) {
    bool faults_detected = false;
    
    if (sensor_data_list.size() < 2) {
        return false;
    }
    
    // Compare airspeed across channels
    for (size_t i = 1; i < sensor_data_list.size(); ++i) {
        if (sensor_data_list[0].airspeed_valid && sensor_data_list[i].airspeed_valid) {
            double diff = std::abs(sensor_data_list[0].state.airspeed - sensor_data_list[i].state.airspeed);
            if (diff > SENSOR_TOLERANCE_AIRSPEED) {
                setFault(500 + static_cast<int>(i), FaultSeverity::MAJOR,
                         "Airspeed discrepancy between channels: " + std::to_string(diff) + " knots");
                faults_detected = true;
            } else {
                clearFault(500 + static_cast<int>(i));
            }
        }
    }
    
    // Compare altitude across channels
    for (size_t i = 1; i < sensor_data_list.size(); ++i) {
        if (sensor_data_list[0].altitude_valid && sensor_data_list[i].altitude_valid) {
            double diff = std::abs(sensor_data_list[0].state.altitude - sensor_data_list[i].state.altitude);
            if (diff > SENSOR_TOLERANCE_ALTITUDE) {
                setFault(510 + static_cast<int>(i), FaultSeverity::MAJOR,
                         "Altitude discrepancy between channels: " + std::to_string(diff) + " feet");
                faults_detected = true;
            } else {
                clearFault(510 + static_cast<int>(i));
            }
        }
    }
    
    // Compare attitude across channels
    for (size_t i = 1; i < sensor_data_list.size(); ++i) {
        if (sensor_data_list[0].attitude_valid && sensor_data_list[i].attitude_valid) {
            const auto& att0 = sensor_data_list[0].state.attitude;
            const auto& att1 = sensor_data_list[i].state.attitude;
            
            double pitch_diff = std::abs(att0.pitch - att1.pitch);
            double roll_diff = std::abs(att0.roll - att1.roll);
            double yaw_diff = std::abs(att0.yaw - att1.yaw);
            
            if (pitch_diff > SENSOR_TOLERANCE_ATTITUDE) {
                setFault(520 + static_cast<int>(i), FaultSeverity::MAJOR,
                         "Pitch attitude discrepancy between channels: " + std::to_string(pitch_diff) + " degrees");
                faults_detected = true;
            } else {
                clearFault(520 + static_cast<int>(i));
            }
            
            if (roll_diff > SENSOR_TOLERANCE_ATTITUDE) {
                setFault(530 + static_cast<int>(i), FaultSeverity::MAJOR,
                         "Roll attitude discrepancy between channels: " + std::to_string(roll_diff) + " degrees");
                faults_detected = true;
            } else {
                clearFault(530 + static_cast<int>(i));
            }
            
            if (yaw_diff > SENSOR_TOLERANCE_ATTITUDE) {
                setFault(540 + static_cast<int>(i), FaultSeverity::MAJOR,
                         "Yaw attitude discrepancy between channels: " + std::to_string(yaw_diff) + " degrees");
                faults_detected = true;
            } else {
                clearFault(540 + static_cast<int>(i));
            }
        }
    }
    
    return faults_detected;
}

bool FaultDetector::detectControlDiscrepancies(const std::vector<ControlCommands>& commands_list) {
    bool faults_detected = false;
    
    if (commands_list.size() < 2) {
        return false;
    }
    
    // Compare control commands across channels
    for (size_t i = 1; i < commands_list.size(); ++i) {
        const auto& cmd0 = commands_list[0];
        const auto& cmd1 = commands_list[i];
        
        // Check elevator command discrepancy
        double elevator_diff = std::abs(cmd0.elevator - cmd1.elevator);
        if (elevator_diff > COMMAND_TOLERANCE) {
            setFault(600 + static_cast<int>(i), FaultSeverity::MAJOR,
                     "Elevator command discrepancy between channels: " + std::to_string(elevator_diff));
            faults_detected = true;
        } else {
            clearFault(600 + static_cast<int>(i));
        }
        
        // Check aileron command discrepancy
        double aileron_diff = std::abs(cmd0.aileron - cmd1.aileron);
        if (aileron_diff > COMMAND_TOLERANCE) {
            setFault(610 + static_cast<int>(i), FaultSeverity::MAJOR,
                     "Aileron command discrepancy between channels: " + std::to_string(aileron_diff));
            faults_detected = true;
        } else {
            clearFault(610 + static_cast<int>(i));
        }
        
        // Check rudder command discrepancy
        double rudder_diff = std::abs(cmd0.rudder - cmd1.rudder);
        if (rudder_diff > COMMAND_TOLERANCE) {
            setFault(620 + static_cast<int>(i), FaultSeverity::MAJOR,
                     "Rudder command discrepancy between channels: " + std::to_string(rudder_diff));
            faults_detected = true;
        } else {
            clearFault(620 + static_cast<int>(i));
        }
        
        // Check throttle command discrepancy
        double throttle_diff = std::abs(cmd0.throttle - cmd1.throttle);
        if (throttle_diff > COMMAND_TOLERANCE) {
            setFault(630 + static_cast<int>(i), FaultSeverity::MAJOR,
                     "Throttle command discrepancy between channels: " + std::to_string(throttle_diff));
            faults_detected = true;
        } else {
            clearFault(630 + static_cast<int>(i));
        }
    }
    
    return faults_detected;
}

bool FaultDetector::detectSensorTrends(const SensorData& sensor_data) {
    bool faults_detected = false;
    
    // Need sufficient history for trend analysis
    if (sensor_history_.count < 10) {
        return false;
    }
    
    // Analyze airspeed trends
    if (sensor_data.airspeed_valid) {
        auto airspeed_values = sensor_history_.getValues([](const SensorData& data) {
            return data.state.airspeed;
        });
        
        auto [mean, stddev] = calculateStatistics(airspeed_values);
        double current_airspeed = sensor_data.state.airspeed;
        
        // Check for airspeed anomaly (3-sigma rule)
        if (stddev > 0 && std::abs(current_airspeed - mean) > 3.0 * stddev) {
            setFault(700, FaultSeverity::CAUTION,
                     "Airspeed trending anomaly detected: " + std::to_string(current_airspeed) + 
                     " knots (expected: " + std::to_string(mean) + " ±" + std::to_string(3.0 * stddev) + ")");
            faults_detected = true;
        } else {
            clearFault(700);
        }
    }
    
    // Analyze altitude trends
    if (sensor_data.altitude_valid) {
        auto altitude_values = sensor_history_.getValues([](const SensorData& data) {
            return data.state.altitude;
        });
        
        auto [mean, stddev] = calculateStatistics(altitude_values);
        double current_altitude = sensor_data.state.altitude;
        
        // Check for altitude anomaly (3-sigma rule)
        if (stddev > 0 && std::abs(current_altitude - mean) > 3.0 * stddev) {
            setFault(701, FaultSeverity::CAUTION,
                     "Altitude trending anomaly detected: " + std::to_string(current_altitude) + 
                     " feet (expected: " + std::to_string(mean) + " ±" + std::to_string(3.0 * stddev) + ")");
            faults_detected = true;
        } else {
            clearFault(701);
        }
    }
    
    return faults_detected;
}

bool FaultDetector::detectEnvelopeViolations(const SensorData& sensor_data) {
    bool faults_detected = false;
    
    const auto& state = sensor_data.state;
    
    // Check airspeed envelope
    if (sensor_data.airspeed_valid) {
        if (state.airspeed < MIN_AIRSPEED) {
            setFault(800, FaultSeverity::CRITICAL,
                     "Airspeed below minimum safe speed: " + std::to_string(state.airspeed) + " knots");
            faults_detected = true;
        } else if (state.airspeed > MAX_AIRSPEED) {
            setFault(801, FaultSeverity::CRITICAL,
                     "Airspeed above maximum operating speed: " + std::to_string(state.airspeed) + " knots");
            faults_detected = true;
        } else {
            clearFault(800);
            clearFault(801);
        }
    }
    
    // Check altitude envelope
    if (sensor_data.altitude_valid) {
        if (state.altitude > MAX_ALTITUDE) {
            setFault(802, FaultSeverity::MAJOR,
                     "Altitude above maximum operating altitude: " + std::to_string(state.altitude) + " feet");
            faults_detected = true;
        } else {
            clearFault(802);
        }
    }
    
    // Check attitude envelope
    if (sensor_data.attitude_valid) {
        // Critical pitch angles
        if (std::abs(state.attitude.pitch) > CRITICAL_PITCH_ANGLE) {
            setFault(803, FaultSeverity::CRITICAL,
                     "Critical pitch angle exceeded: " + std::to_string(state.attitude.pitch) + " degrees");
            faults_detected = true;
        } else if (std::abs(state.attitude.pitch) > MAX_PITCH_ANGLE) {
            setFault(804, FaultSeverity::MAJOR,
                     "Pitch angle exceeded normal limits: " + std::to_string(state.attitude.pitch) + " degrees");
            faults_detected = true;
        } else {
            clearFault(803);
            clearFault(804);
        }
        
        // Critical roll angles
        if (std::abs(state.attitude.roll) > CRITICAL_ROLL_ANGLE) {
            setFault(805, FaultSeverity::CRITICAL,
                     "Critical roll angle exceeded: " + std::to_string(state.attitude.roll) + " degrees");
            faults_detected = true;
        } else if (std::abs(state.attitude.roll) > MAX_ROLL_ANGLE) {
            setFault(806, FaultSeverity::MAJOR,
                     "Roll angle exceeded normal limits: " + std::to_string(state.attitude.roll) + " degrees");
            faults_detected = true;
        } else {
            clearFault(805);
            clearFault(806);
        }
    }
    
    // Check angle of attack envelope
    if (sensor_data.aoa_valid) {
        if (state.angle_of_attack > CRITICAL_AOA) {
            setFault(807, FaultSeverity::CRITICAL,
                     "Critical angle of attack exceeded: " + std::to_string(state.angle_of_attack) + " degrees");
            faults_detected = true;
        } else if (state.angle_of_attack > MAX_AOA) {
            setFault(808, FaultSeverity::MAJOR,
                     "Angle of attack exceeded normal limits: " + std::to_string(state.angle_of_attack) + " degrees");
            faults_detected = true;
        } else {
            clearFault(807);
            clearFault(808);
        }
    }
    
    return faults_detected;
}

bool FaultDetector::detectControlLoopHealth(const SensorData& sensor_data, const ControlCommands& commands) {
    bool faults_detected = false;
    
    // Check for control command saturation
    if (std::abs(commands.elevator) > 0.95) {
        setFault(900, FaultSeverity::CAUTION,
                 "Elevator command near saturation: " + std::to_string(commands.elevator));
        faults_detected = true;
    } else {
        clearFault(900);
    }
    
    if (std::abs(commands.aileron) > 0.95) {
        setFault(901, FaultSeverity::CAUTION,
                 "Aileron command near saturation: " + std::to_string(commands.aileron));
        faults_detected = true;
    } else {
        clearFault(901);
    }
    
    if (std::abs(commands.rudder) > 0.95) {
        setFault(902, FaultSeverity::CAUTION,
                 "Rudder command near saturation: " + std::to_string(commands.rudder));
        faults_detected = true;
    } else {
        clearFault(902);
    }
    
    // Check for excessive control activity (potential oscillation)
    if (sensor_data.rates_valid) {
        const auto& state = sensor_data.state;
        
        // Check for high rates combined with large control commands
        if (std::abs(state.pitch_rate) > 10.0 && std::abs(commands.elevator) > 0.5) {
            setFault(910, FaultSeverity::CAUTION,
                     "Potential pitch oscillation detected: rate=" + std::to_string(state.pitch_rate) + 
                     " deg/s, command=" + std::to_string(commands.elevator));
            faults_detected = true;
        } else {
            clearFault(910);
        }
        
        if (std::abs(state.roll_rate) > 15.0 && std::abs(commands.aileron) > 0.5) {
            setFault(911, FaultSeverity::CAUTION,
                     "Potential roll oscillation detected: rate=" + std::to_string(state.roll_rate) + 
                     " deg/s, command=" + std::to_string(commands.aileron));
            faults_detected = true;
        } else {
            clearFault(911);
        }
    }
    
    return faults_detected;
}

std::pair<double, double> FaultDetector::calculateStatistics(const std::vector<double>& values) const {
    if (values.empty()) {
        return {0.0, 0.0};
    }
    
    // Calculate mean
    double mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
    
    // Calculate standard deviation
    double variance = 0.0;
    for (double value : values) {
        variance += (value - mean) * (value - mean);
    }
    variance /= values.size();
    double stddev = std::sqrt(variance);
    
    return {mean, stddev};
}

bool FaultDetector::isSensorDataReasonable(const SensorData& sensor_data) const {
    const auto& state = sensor_data.state;
    
    // Basic reasonableness checks
    if (sensor_data.airspeed_valid && (state.airspeed < 0.0 || state.airspeed > 1000.0)) {
        return false;
    }
    
    if (sensor_data.altitude_valid && (state.altitude < -5000.0 || state.altitude > 60000.0)) {
        return false;
    }
    
    if (sensor_data.attitude_valid) {
        if (std::abs(state.attitude.pitch) > 90.0 || 
            std::abs(state.attitude.roll) > 180.0 || 
            std::abs(state.attitude.yaw) > 360.0) {
            return false;
        }
    }
    
    if (sensor_data.aoa_valid && (state.angle_of_attack < -30.0 || state.angle_of_attack > 45.0)) {
        return false;
    }
    
    return true;
}

void FaultDetector::updateSensorHistory(const SensorData& sensor_data) {
    std::lock_guard<std::mutex> lock(mutex_);
    sensor_history_.add(sensor_data);
}

void FaultDetector::updateStatistics(Milliseconds detection_time, bool fault_detected, FaultSeverity severity) {
    statistics_.total_faults_detected += fault_detected ? 1 : 0;
    
    if (fault_detected) {
        switch (severity) {
            case FaultSeverity::CRITICAL:
                statistics_.critical_faults++;
                break;
            case FaultSeverity::MAJOR:
                statistics_.major_faults++;
                break;
            default:
                break;
        }
    }
    
    // Update timing statistics
    if (detection_time > statistics_.max_detection_time) {
        statistics_.max_detection_time = detection_time;
    }
    
    // Simple moving average for detection time
    const double alpha = 0.1;  // Smoothing factor
    statistics_.avg_detection_time = alpha * detection_time + (1.0 - alpha) * statistics_.avg_detection_time;
}

FaultDetector::FaultStatistics FaultDetector::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return statistics_;
}

} // namespace ap