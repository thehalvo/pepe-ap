#include "fault_detector.h"
#include "circular_angle_math.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>

namespace ap {

namespace {

constexpr uint64_t MAX_UINT64 = std::numeric_limits<uint64_t>::max();

void addSaturated(std::atomic<uint64_t>& target, uint64_t increment) noexcept {
    uint64_t current = target.load(std::memory_order_relaxed);
    while (true) {
        const uint64_t next = current > MAX_UINT64 - increment
            ? MAX_UINT64 : current + increment;
        if (target.compare_exchange_weak(current, next,
                                         std::memory_order_relaxed,
                                         std::memory_order_relaxed)) {
            return;
        }
    }
}

void updateMaximum(std::atomic<uint64_t>& target, uint64_t value) noexcept {
    uint64_t current = target.load(std::memory_order_relaxed);
    while (value > current &&
           !target.compare_exchange_weak(current, value,
                                         std::memory_order_relaxed,
                                         std::memory_order_relaxed)) {
    }
}

} // namespace

FaultDetector::FaultDetector()
    : highest_severity_(FaultSeverity::NONE),
      last_check_time_(std::chrono::steady_clock::now()) {
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Fault Detector created");
    
    // Initialize sensor redundancy mapping
    initializeSensorRedundancy();
}

StatusCode FaultDetector::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Fault Detector");
    
    // Clear any existing faults
    faults_.clear();
    highest_severity_ = FaultSeverity::NONE;
    isolated_sensors_.clear();
    sensor_value_history_.clear();
    last_sensor_update_.clear();
    frozen_value_count_.clear();
    drift_value_count_.clear();
    sensor_running_mean_.clear();
    sensor_running_variance_.clear();
    sensor_sample_count_.clear();
    statistics_ = FaultStatistics{};
    realtime_highest_severity_.store(FaultSeverity::NONE, std::memory_order_relaxed);
    realtime_fault_cycles_.store(0, std::memory_order_relaxed);
    realtime_critical_cycles_.store(0, std::memory_order_relaxed);
    realtime_major_cycles_.store(0, std::memory_order_relaxed);
    realtime_detection_samples_.store(0, std::memory_order_relaxed);
    realtime_detection_time_sum_ns_.store(0, std::memory_order_relaxed);
    realtime_max_detection_time_ns_.store(0, std::memory_order_relaxed);
    realtime_invalid_detection_samples_.store(0, std::memory_order_relaxed);
    realtime_evaluation_samples_.store(0, std::memory_order_relaxed);
    realtime_evaluation_time_sum_ns_.store(0, std::memory_order_relaxed);
    realtime_max_evaluation_time_ns_.store(0, std::memory_order_relaxed);
    realtime_active_sensor_fault_flags_.store(0, std::memory_order_relaxed);
    realtime_input_discrepancy_latched_.store(false, std::memory_order_relaxed);
    realtime_sensor_history_ = RealtimeSensorHistory{};
    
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
    const FaultSeverity diagnostic_severity =
        highest_severity_.load(std::memory_order_relaxed);
    const FaultSeverity realtime_severity =
        realtime_highest_severity_.load(std::memory_order_relaxed);
    const auto input_severity = realtime_input_discrepancy_latched_.load(
        std::memory_order_relaxed) ? FaultSeverity::MAJOR : FaultSeverity::NONE;
    return std::max({diagnostic_severity, realtime_severity, input_severity});
}

void FaultDetector::clearFaults() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    faults_.clear();
    highest_severity_ = FaultSeverity::NONE;
    realtime_highest_severity_.store(FaultSeverity::NONE, std::memory_order_relaxed);
    realtime_active_sensor_fault_flags_.store(0, std::memory_order_relaxed);
    realtime_input_discrepancy_latched_.store(false, std::memory_order_relaxed);
    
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
        setFault(301, FaultSeverity::WARNING, "Fault detection cycle time exceeded: " +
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
    double detection_time = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    updateStatistics(static_cast<Milliseconds>(detection_time), faults_detected, highest_severity_);
    
    return faults_detected;
}

bool FaultDetector::detectFaultsComprehensive(const SensorData& sensor_data,
                                              const ControlCommands& commands,
                                              Milliseconds cycle_time,
                                              double cpu_utilization) {
    const auto start_time = std::chrono::steady_clock::now();
    bool faults_detected = false;

    std::lock_guard<std::mutex> lock(mutex_);
    sensor_history_.add(sensor_data);

    if (detectSensorFaults(sensor_data)) {
        faults_detected = true;
    }
    if (detectEnvelopeViolations(sensor_data)) {
        faults_detected = true;
    }
    if (detectSensorTrends(sensor_data)) {
        faults_detected = true;
    }
    if (detectControlSurfaceFaults(commands)) {
        faults_detected = true;
    }
    if (detectControlLoopHealth(sensor_data, commands)) {
        faults_detected = true;
    }
    if (detectTimingViolations(cycle_time, cpu_utilization)) {
        faults_detected = true;
    }

    const auto end_time = std::chrono::steady_clock::now();
    const double detection_time = std::chrono::duration<double, std::milli>(
        end_time - start_time).count();
    updateStatistics(static_cast<Milliseconds>(detection_time),
                     faults_detected, highest_severity_);
    return faults_detected;
}

FaultDetector::RealtimeFaultReport FaultDetector::evaluateRealtime(
    const SensorData& sensor_data,
    const ControlCommands& commands,
    Milliseconds cycle_time,
    double cpu_utilization,
    TimePoint detection_time) noexcept {
    const auto start_time = std::chrono::steady_clock::now();
    RealtimeFaultReport report;
    const auto raise = [&report](uint8_t bit, FaultSeverity severity,
                                 bool envelope_excursion = false) noexcept {
        report.fault_flags |= uint64_t{1} << bit;
        // An observed envelope excursion calls for protection on a valid control path.
        if (severity == FaultSeverity::CRITICAL && !envelope_excursion) {
            report.critical_control_fault = true;
        }
        if (static_cast<int>(severity) >
            static_cast<int>(report.highest_severity)) {
            report.highest_severity = severity;
        }
    };

    const AircraftState& state = sensor_data.state;
    if (!sensor_data.airspeed_valid) {
        raise(0, FaultSeverity::MAJOR);
    }
    if (!sensor_data.altitude_valid) {
        raise(1, FaultSeverity::MAJOR);
    }
    if (!sensor_data.attitude_valid) {
        raise(2, FaultSeverity::CRITICAL);
    }
    if (!sensor_data.aoa_valid) {
        raise(3, FaultSeverity::MAJOR);
    }
    if (!sensor_data.rates_valid) {
        raise(4, FaultSeverity::MAJOR);
    }

    if ((sensor_data.airspeed_valid && !std::isfinite(state.airspeed)) ||
        (sensor_data.altitude_valid && !std::isfinite(state.altitude)) ||
        (sensor_data.attitude_valid &&
         (!std::isfinite(state.attitude.pitch) ||
          !std::isfinite(state.attitude.roll) ||
          !std::isfinite(state.attitude.yaw))) ||
        (sensor_data.aoa_valid && !std::isfinite(state.angle_of_attack)) ||
        (sensor_data.rates_valid &&
         (!std::isfinite(state.pitch_rate) ||
          !std::isfinite(state.roll_rate) ||
          !std::isfinite(state.yaw_rate)))) {
        raise(5, FaultSeverity::CRITICAL);
    }

    if (sensor_data.airspeed_valid) {
        if (state.airspeed < 20.0 || state.airspeed > MAX_AIRSPEED) {
            raise(6, FaultSeverity::MAJOR);
        }
        if (state.airspeed < MIN_AIRSPEED || state.airspeed > MAX_AIRSPEED) {
            raise(7, FaultSeverity::CRITICAL, true);
        }
    }
    if (sensor_data.altitude_valid &&
        (state.altitude < MIN_ALTITUDE || state.altitude > MAX_ALTITUDE)) {
        raise(8, FaultSeverity::MAJOR);
    }
    if (sensor_data.attitude_valid) {
        const double absolute_pitch = std::abs(state.attitude.pitch);
        const double absolute_roll = std::abs(state.attitude.roll);
        if (absolute_pitch > 30.0) {
            raise(9, FaultSeverity::MAJOR);
        }
        if (absolute_pitch > CRITICAL_PITCH_ANGLE) {
            raise(10, FaultSeverity::CRITICAL, true);
        }
        if (absolute_roll > MAX_ROLL_ANGLE) {
            raise(11, FaultSeverity::MAJOR);
        }
        if (absolute_roll > CRITICAL_ROLL_ANGLE) {
            raise(12, FaultSeverity::CRITICAL, true);
        }
    }
    if (sensor_data.aoa_valid) {
        if (state.angle_of_attack > MAX_AOA) {
            raise(13, FaultSeverity::MAJOR);
        }
        if (state.angle_of_attack > CRITICAL_AOA) {
            raise(14, FaultSeverity::CRITICAL, true);
        }
    }
    if (sensor_data.rates_valid) {
        if (std::abs(state.pitch_rate) > 25.0) {
            raise(15, FaultSeverity::CAUTION);
        }
        if (std::abs(state.roll_rate) > 30.0) {
            raise(16, FaultSeverity::CAUTION);
        }
        if (std::abs(state.yaw_rate) > 15.0) {
            raise(17, FaultSeverity::CAUTION);
        }
    }

    if (!std::isfinite(commands.elevator) ||
        !std::isfinite(commands.aileron) ||
        !std::isfinite(commands.rudder) ||
        !std::isfinite(commands.throttle)) {
        raise(18, FaultSeverity::CRITICAL);
    } else {
        if (std::abs(commands.elevator) > 1.0 ||
            std::abs(commands.aileron) > 1.0 ||
            std::abs(commands.rudder) > 1.0 ||
            commands.throttle < 0.0 || commands.throttle > 1.0) {
            raise(19, FaultSeverity::MAJOR);
        }
        if (std::abs(commands.elevator) > 0.8 ||
            std::abs(commands.aileron) > 0.8) {
            raise(20, FaultSeverity::CAUTION);
        }
        if (std::abs(commands.elevator) > 0.95 ||
            std::abs(commands.aileron) > 0.95 ||
            std::abs(commands.rudder) > 0.95) {
            raise(21, FaultSeverity::CAUTION);
        }
        if (sensor_data.rates_valid &&
            ((std::abs(state.pitch_rate) > 10.0 &&
              std::abs(commands.elevator) > 0.5) ||
             (std::abs(state.roll_rate) > 15.0 &&
              std::abs(commands.aileron) > 0.5))) {
            raise(22, FaultSeverity::CAUTION);
        }
    }

    if (cycle_time > MAX_CYCLE_TIME) {
        raise(23, FaultSeverity::WARNING);
    }
    if (cpu_utilization > MAX_CPU_UTILIZATION) {
        raise(24, FaultSeverity::WARNING);
    }
    if (cpu_utilization > 85.0) {
        raise(25, FaultSeverity::WARNING);
    }

    if (std::isfinite(state.airspeed) && std::isfinite(state.altitude)) {
        RealtimeSensorHistory& history = realtime_sensor_history_;
        history.airspeed[history.next] = state.airspeed;
        history.altitude[history.next] = state.altitude;
        history.next = (history.next + 1) % RealtimeSensorHistory::CAPACITY;
        if (history.count < RealtimeSensorHistory::CAPACITY) {
            ++history.count;
        }

        if (history.count >= MIN_SAMPLES_FOR_DETECTION) {
            double airspeed_sum = 0.0;
            double altitude_sum = 0.0;
            for (size_t index = 0; index < history.count; ++index) {
                airspeed_sum += history.airspeed[index];
                altitude_sum += history.altitude[index];
            }
            const double airspeed_mean = airspeed_sum / history.count;
            const double altitude_mean = altitude_sum / history.count;
            double airspeed_squared_error = 0.0;
            double altitude_squared_error = 0.0;
            for (size_t index = 0; index < history.count; ++index) {
                const double airspeed_delta = history.airspeed[index] - airspeed_mean;
                const double altitude_delta = history.altitude[index] - altitude_mean;
                airspeed_squared_error += airspeed_delta * airspeed_delta;
                altitude_squared_error += altitude_delta * altitude_delta;
            }
            const double airspeed_stddev = std::sqrt(
                airspeed_squared_error / history.count);
            const double altitude_stddev = std::sqrt(
                altitude_squared_error / history.count);
            if (sensor_data.airspeed_valid && airspeed_stddev > 0.0 &&
                std::abs(state.airspeed - airspeed_mean) > 3.0 * airspeed_stddev) {
                raise(26, FaultSeverity::CAUTION);
            }
            if (sensor_data.altitude_valid && altitude_stddev > 0.0 &&
                std::abs(state.altitude - altitude_mean) > 3.0 * altitude_stddev) {
                raise(27, FaultSeverity::CAUTION);
            }
        }
    }

    const auto evaluation_end = std::chrono::steady_clock::now();
    report.evaluation_time_ms = std::chrono::duration<double, std::milli>(
        evaluation_end - start_time).count();
    const TimePoint recognition_time = detection_time == TimePoint{}
        ? evaluation_end : detection_time;

    // Time sensor validity, range and statistical checks separately from
    // command faults, scheduling warnings and valid envelope excursions.
    constexpr uint64_t sensor_fault_mask = ((uint64_t{1} << 7) - 1U) |
        (uint64_t{1} << 8) | (uint64_t{1} << 26) | (uint64_t{1} << 27);
    const uint64_t active_sensor_fault_flags = report.fault_flags & sensor_fault_mask;
    const uint64_t previous_sensor_fault_flags = realtime_active_sensor_fault_flags_.exchange(
        active_sensor_fault_flags, std::memory_order_relaxed);
    const uint64_t newly_detected_sensor_fault_flags =
        active_sensor_fault_flags & ~previous_sensor_fault_flags;

    if (newly_detected_sensor_fault_flags != 0) {
        const TimePoint source_time = sensor_data.fault_occurrence_time.value_or(
            sensor_data.timestamp);
        recordDetectionLatency(report, source_time, recognition_time);
    }

    realtime_highest_severity_.store(
        report.highest_severity, std::memory_order_relaxed);

    const auto evaluation_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        evaluation_end - start_time).count();
    realtime_evaluation_samples_.fetch_add(1, std::memory_order_relaxed);
    addSaturated(realtime_evaluation_time_sum_ns_, evaluation_time_ns);
    updateMaximum(realtime_max_evaluation_time_ns_, evaluation_time_ns);

    if (report.hasFaults()) {
        realtime_fault_cycles_.fetch_add(1, std::memory_order_relaxed);
        if (report.highest_severity == FaultSeverity::CRITICAL) {
            realtime_critical_cycles_.fetch_add(1, std::memory_order_relaxed);
        } else if (report.highest_severity == FaultSeverity::MAJOR) {
            realtime_major_cycles_.fetch_add(1, std::memory_order_relaxed);
        }
    }
    return report;
}

FaultDetector::RealtimeFaultReport FaultDetector::recordInputDiscrepancy(
    TimePoint source_time, TimePoint detection_time) noexcept {
    RealtimeFaultReport report;
    report.fault_flags = uint64_t{1} << 63U;
    report.highest_severity = FaultSeverity::MAJOR;

    if (realtime_input_discrepancy_latched_.exchange(
            true, std::memory_order_relaxed)) {
        return report;
    }

    if (detection_time == TimePoint{}) {
        detection_time = std::chrono::steady_clock::now();
    }

    recordDetectionLatency(report, source_time, detection_time);
    realtime_fault_cycles_.fetch_add(1, std::memory_order_relaxed);
    realtime_major_cycles_.fetch_add(1, std::memory_order_relaxed);
    return report;
}

void FaultDetector::recordDetectionLatency(RealtimeFaultReport& report,
                                           TimePoint source_time,
                                           TimePoint detection_time) noexcept {
    if (source_time <= TimePoint{} || detection_time < source_time) {
        report.detection_time_valid = false;
        realtime_invalid_detection_samples_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    const auto elapsed = detection_time - source_time;
    const auto latency_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count();
    report.detection_time_ms = std::chrono::duration<double, std::milli>(elapsed).count();
    realtime_detection_samples_.fetch_add(1, std::memory_order_relaxed);
    addSaturated(realtime_detection_time_sum_ns_, latency_ns);
    updateMaximum(realtime_max_detection_time_ns_, latency_ns);
}

void FaultDetector::clearInputDiscrepancy() noexcept {
    realtime_input_discrepancy_latched_.store(false,
                                              std::memory_order_relaxed);
}

bool FaultDetector::detectTimingViolations(Milliseconds cycle_time, double cpu_utilization) {
    bool faults_detected = false;
    
    // Check cycle time constraint (20ms per DO-178C requirements)
    if (cycle_time > MAX_CYCLE_TIME) {
        setFault(400, FaultSeverity::WARNING,
                 "FCC cycle time exceeded limit: " + std::to_string(cycle_time) + 
                 " ms (limit: " + std::to_string(MAX_CYCLE_TIME) + " ms)");
        faults_detected = true;
    } else {
        clearFault(400);
    }
    
    // Check CPU utilization constraint (70% max per requirements)
    if (cpu_utilization > MAX_CPU_UTILIZATION) {
        setFault(401, FaultSeverity::WARNING,
                 "CPU utilization exceeded threshold: " + std::to_string(cpu_utilization) + 
                 "% (limit: " + std::to_string(MAX_CPU_UTILIZATION) + "%)");
        faults_detected = true;
    } else {
        clearFault(401);
    }
    
    // Check for excessive CPU utilization (approaching critical)
    if (cpu_utilization > 85.0) {
        setFault(402, FaultSeverity::WARNING,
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
            double yaw_diff = std::abs(circularDifferenceDegrees(att0.yaw, att1.yaw));
            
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
    if (values.size() > 1) {
        variance /= values.size() - 1;
    }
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
    
    if (detection_time > statistics_.max_evaluation_time) {
        statistics_.max_evaluation_time = detection_time;
    }
    
    const double alpha = 0.1;  // Smoothing factor
    statistics_.avg_evaluation_time = alpha * detection_time +
        (1.0 - alpha) * statistics_.avg_evaluation_time;
}

FaultDetector::FaultStatistics FaultDetector::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    FaultStatistics result = statistics_;
    const auto add_saturated = [](uint32_t base, uint64_t increment) noexcept {
        const uint64_t maximum = std::numeric_limits<uint32_t>::max();
        const uint64_t total = static_cast<uint64_t>(base) + increment;
        return static_cast<uint32_t>(std::min(total, maximum));
    };
    result.total_faults_detected = add_saturated(
        result.total_faults_detected,
        realtime_fault_cycles_.load(std::memory_order_relaxed));
    result.critical_faults = add_saturated(
        result.critical_faults,
        realtime_critical_cycles_.load(std::memory_order_relaxed));
    result.major_faults = add_saturated(
        result.major_faults,
        realtime_major_cycles_.load(std::memory_order_relaxed));

    const uint64_t maximum_detection_latency_ns =
        realtime_max_detection_time_ns_.load(std::memory_order_relaxed);
    result.max_detection_time = static_cast<double>(maximum_detection_latency_ns) /
        1000000.0;

    const uint64_t detection_samples =
        realtime_detection_samples_.load(std::memory_order_relaxed);
    const uint64_t invalid_detection_samples =
        realtime_invalid_detection_samples_.load(std::memory_order_relaxed);
    result.timed_discrepancies = detection_samples;
    result.untimed_discrepancies = invalid_detection_samples;
    if (detection_samples > 0) {
        const uint64_t total_detection_time_ns =
            realtime_detection_time_sum_ns_.load(std::memory_order_relaxed);
        result.avg_detection_time = static_cast<double>(total_detection_time_ns) /
            static_cast<double>(detection_samples) / 1000000.0;
    }

    const uint64_t maximum_evaluation_time_ns =
        realtime_max_evaluation_time_ns_.load(std::memory_order_relaxed);
    result.max_evaluation_time = std::max(
        result.max_evaluation_time,
        static_cast<double>(maximum_evaluation_time_ns) / 1000000.0);
    const uint64_t evaluation_samples =
        realtime_evaluation_samples_.load(std::memory_order_relaxed);
    if (evaluation_samples > 0) {
        const uint64_t total_evaluation_time_ns =
            realtime_evaluation_time_sum_ns_.load(std::memory_order_relaxed);
        result.avg_evaluation_time = static_cast<double>(total_evaluation_time_ns) /
            static_cast<double>(evaluation_samples) / 1000000.0;
    }
    const bool detection_latency_valid = invalid_detection_samples == 0;
    result.meets_200ms_requirement = detection_latency_valid &&
        result.max_detection_time <= FAULT_DETECTION_TIMEOUT;
    result.meets_100ms_requirement = detection_latency_valid &&
        result.max_detection_time <= MAX_SENSOR_DISCREPANCY_DETECTION_TIME_MS;
    return result;
}

bool FaultDetector::detectSensorFaultsAdvanced(const std::vector<SensorData>& sensor_data, 
                                              const std::vector<Eigen::VectorXd>& kalman_innovations) {
    auto start_time = std::chrono::steady_clock::now();
    bool faults_detected = false;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Process each sensor channel
    for (size_t channel = 0; channel < sensor_data.size(); ++channel) {
        const auto& data = sensor_data[channel];
        
        // Check airspeed sensor
        if (data.airspeed_valid) {
            std::string sensor_id = getSensorId("airspeed", static_cast<int>(channel));
            
            // Update running statistics
            updateRunningStatistics(sensor_id, data.state.airspeed);
            
            // Detect frozen values
            if (detectFrozenValue(sensor_id, data.state.airspeed)) {
                setFault(1000 + static_cast<int>(channel), FaultSeverity::MAJOR, 
                        "Airspeed sensor frozen: " + sensor_id);
                statistics_.frozen_faults++;
                faults_detected = true;
            }
            
            // Detect drift
            if (detectSensorDrift(sensor_id, data.state.airspeed)) {
                setFault(1010 + static_cast<int>(channel), FaultSeverity::MAJOR, 
                        "Airspeed sensor drift detected: " + sensor_id);
                statistics_.drift_faults++;
                faults_detected = true;
            }
            
            // Detect spikes
            if (detectSensorSpike(sensor_id, data.state.airspeed)) {
                setFault(1020 + static_cast<int>(channel), FaultSeverity::CAUTION, 
                        "Airspeed sensor spike detected: " + sensor_id);
                statistics_.spike_faults++;
                faults_detected = true;
            }
        }
        
        // Check altitude sensor
        if (data.altitude_valid) {
            std::string sensor_id = getSensorId("altitude", static_cast<int>(channel));
            
            updateRunningStatistics(sensor_id, data.state.altitude);
            
            if (detectFrozenValue(sensor_id, data.state.altitude)) {
                setFault(1030 + static_cast<int>(channel), FaultSeverity::MAJOR, 
                        "Altitude sensor frozen: " + sensor_id);
                statistics_.frozen_faults++;
                faults_detected = true;
            }
            
            if (detectSensorDrift(sensor_id, data.state.altitude)) {
                setFault(1040 + static_cast<int>(channel), FaultSeverity::MAJOR, 
                        "Altitude sensor drift detected: " + sensor_id);
                statistics_.drift_faults++;
                faults_detected = true;
            }
            
            if (detectSensorSpike(sensor_id, data.state.altitude)) {
                setFault(1050 + static_cast<int>(channel), FaultSeverity::CAUTION, 
                        "Altitude sensor spike detected: " + sensor_id);
                statistics_.spike_faults++;
                faults_detected = true;
            }
        }
        
        // Check attitude sensors
        if (data.attitude_valid) {
            std::string pitch_id = getSensorId("pitch", static_cast<int>(channel));
            std::string roll_id = getSensorId("roll", static_cast<int>(channel));
            std::string yaw_id = getSensorId("yaw", static_cast<int>(channel));
            
            // Process pitch
            updateRunningStatistics(pitch_id, data.state.attitude.pitch);
            if (detectFrozenValue(pitch_id, data.state.attitude.pitch)) {
                setFault(1060 + static_cast<int>(channel), FaultSeverity::CRITICAL, 
                        "Pitch sensor frozen: " + pitch_id);
                statistics_.frozen_faults++;
                faults_detected = true;
            }
            
            // Process roll
            updateRunningStatistics(roll_id, data.state.attitude.roll);
            if (detectFrozenValue(roll_id, data.state.attitude.roll)) {
                setFault(1070 + static_cast<int>(channel), FaultSeverity::CRITICAL, 
                        "Roll sensor frozen: " + roll_id);
                statistics_.frozen_faults++;
                faults_detected = true;
            }
            
            // Process yaw
            updateRunningStatistics(yaw_id, data.state.attitude.yaw);
            if (detectFrozenValue(yaw_id, data.state.attitude.yaw)) {
                setFault(1080 + static_cast<int>(channel), FaultSeverity::CRITICAL, 
                        "Yaw sensor frozen: " + yaw_id);
                statistics_.frozen_faults++;
                faults_detected = true;
            }
        }
    }
    
    // Cross-sensor validation
    if (sensor_data.size() > 1) {
        if (detectCrossSensorFaults(sensor_data)) {
            faults_detected = true;
        }
    }
    
    // Innovation-based fault detection
    if (!kalman_innovations.empty()) {
        if (detectInnovationFaults(kalman_innovations)) {
            faults_detected = true;
        }
    }
    
    // Check timing compliance
    auto end_time = std::chrono::steady_clock::now();
    auto detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    if (detection_time > FAULT_DETECTION_TIMEOUT) {
        setFault(1999, FaultSeverity::MAJOR, 
                "Advanced fault detection exceeded 200ms timing requirement: " + 
                std::to_string(detection_time) + " ms");
        statistics_.meets_200ms_requirement = false;
        faults_detected = true;
    }
    
    if (faults_detected) {
        statistics_.sensor_faults++;
    }

    updateStatistics(detection_time, faults_detected, highest_severity_);

    return faults_detected;
}

StatusCode FaultDetector::isolateSensor(const std::string& sensor_id, FaultSeverity fault_type) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (isolated_sensors_.find(sensor_id) != isolated_sensors_.end()) {
        return StatusCode::OK;
    }
    
    // Extract sensor type from sensor_id
    std::string sensor_type;
    if (sensor_id.find("airspeed") != std::string::npos) {
        sensor_type = "airspeed";
    } else if (sensor_id.find("altitude") != std::string::npos) {
        sensor_type = "altitude";
    } else if (sensor_id.find("pitch") != std::string::npos || 
               sensor_id.find("roll") != std::string::npos || 
               sensor_id.find("yaw") != std::string::npos) {
        sensor_type = "attitude";
    } else if (sensor_id.find("_ch") == std::string::npos) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Check if isolation is safe (redundancy available)
    bool known_sensor_type = sensor_redundancy_map_.find(sensor_type) != sensor_redundancy_map_.end();
    if (known_sensor_type && !checkRedundancyAfterIsolation(sensor_type, sensor_id)) {
        setFault(2000, FaultSeverity::CRITICAL, 
                "Cannot isolate sensor - insufficient redundancy: " + sensor_id);
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }
    
    // Isolate the sensor
    isolated_sensors_.insert(sensor_id);
    statistics_.isolation_events++;
    
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Sensor isolated: " + sensor_id + 
                  " (fault type: " + severityToString(fault_type) + ")");
    
    return StatusCode::OK;
}

std::vector<std::string> FaultDetector::getIsolatedSensors() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::vector<std::string>(isolated_sensors_.begin(), isolated_sensors_.end());
}

bool FaultDetector::hasRedundancy(const std::string& sensor_type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = sensor_redundancy_map_.find(sensor_type);
    if (it == sensor_redundancy_map_.end()) {
        return false;
    }
    
    // Count non-isolated sensors of this type
    int healthy_count = 0;
    for (const auto& sensor_id : it->second) {
        if (isolated_sensors_.find(sensor_id) == isolated_sensors_.end()) {
            healthy_count++;
        }
    }
    
    return healthy_count >= 2; // Need at least 2 healthy sensors for redundancy
}

FaultDetector::ValidationResult FaultDetector::validateSensorAdvanced(const SensorData& sensor_data, 
                                                                      const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    ValidationResult result;
    result.is_valid = true;
    result.confidence = 1.0;
    result.failure_reason = "";
    result.severity = FaultSeverity::NONE;
    
    // Check if sensor is isolated
    if (isolated_sensors_.find(sensor_id) != isolated_sensors_.end()) {
        result.is_valid = false;
        result.confidence = 0.0;
        result.failure_reason = "Sensor is isolated";
        result.severity = FaultSeverity::MAJOR;
        return result;
    }
    
    // Basic validation checks
    if (!isSensorDataReasonable(sensor_data)) {
        result.is_valid = false;
        result.confidence = 0.0;
        result.failure_reason = "Sensor data outside reasonable bounds";
        result.severity = FaultSeverity::MAJOR;
        return result;
    }
    
    // Statistical validation based on history
    std::string airspeed_id = sensor_id + "_airspeed";
    if (sensor_data.airspeed_valid && sensor_running_mean_.count(airspeed_id) > 0) {
        double mean = sensor_running_mean_.at(airspeed_id);
        double variance = sensor_running_variance_.at(airspeed_id);
        double stddev = std::sqrt(variance);
        
        if (stddev > 0) {
            double z_score = std::abs(sensor_data.state.airspeed - mean) / stddev;
            if (z_score > 4.0) {
                result.confidence *= 0.5; // Reduce confidence for outliers
            }
        }
    }
    
    return result;
}

StatusCode FaultDetector::runBuiltInTests() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running built-in self-tests");
    
    bool all_tests_passed = true;
    
    // Test sensor data structures
    if (sensor_value_history_.empty()) {
        setFault(3000, FaultSeverity::WARNING, "No sensor history available for testing");
        all_tests_passed = false;
    }
    
    // Test statistical computation components
    try {
        std::vector<double> test_data = {1.0, 2.0, 3.0, 4.0, 5.0};
        auto [mean, stddev] = calculateStatistics(test_data);
        if (std::abs(mean - 3.0) > 0.01 || std::abs(stddev - std::sqrt(2.5)) > 0.01) {
            setFault(3001, FaultSeverity::MAJOR, "Statistical computation test failed");
            all_tests_passed = false;
        }
    } catch (const std::exception& e) {
        setFault(3002, FaultSeverity::CRITICAL, "Exception in statistical computation: " + std::string(e.what()));
        all_tests_passed = false;
    }
    
    // Test redundancy mapping
    if (sensor_redundancy_map_.empty()) {
        setFault(3003, FaultSeverity::MAJOR, "Sensor redundancy mapping not initialized");
        all_tests_passed = false;
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, std::string("Built-in self-tests completed: ") +
               (all_tests_passed ? "PASSED" : "FAILED"));
    
    return all_tests_passed ? StatusCode::OK : StatusCode::ERROR_SELF_TEST_FAILURE;
}

bool FaultDetector::detectFrozenValue(const std::string& sensor_id, double current_value) {
    auto& history = sensor_value_history_[sensor_id];
    auto& frozen_count = frozen_value_count_[sensor_id];
    
    // Add current value to history
    history.push_back(current_value);
    if (history.size() > DETECTION_WINDOW_SIZE) {
        history.erase(history.begin());
    }
    
    // Need minimum samples
    if (history.size() < MIN_SAMPLES_FOR_DETECTION) {
        return false;
    }
    
    size_t consecutive_samples = 1;
    for (size_t index = history.size() - 1; index > 0; --index) {
        if (std::abs(history[index] - history[index - 1]) > FROZEN_VALUE_THRESHOLD) {
            break;
        }
        ++consecutive_samples;
        if (consecutive_samples >= static_cast<size_t>(MAX_FROZEN_SAMPLES)) {
            frozen_count = MAX_FROZEN_SAMPLES;
            return true;
        }
    }

    frozen_count = 0;
    return false;
}

bool FaultDetector::detectSensorDrift(const std::string& sensor_id, double current_value) {
    auto& sample_count = sensor_sample_count_[sensor_id];
    auto& drift_count = drift_value_count_[sensor_id];

    if (sample_count < MIN_SAMPLES_FOR_DETECTION) {
        return false;
    }

    const auto& history = sensor_value_history_[sensor_id];
    if (history.size() < 4) {
        return false;
    }

    const size_t prior_count = history.size() - 1;
    const size_t local_window = std::min(static_cast<size_t>(10), prior_count);
    std::vector<double> prior_values(history.end() - local_window - 1, history.end() - 1);
    auto [mean, stddev] = calculateStatistics(prior_values);

    const double first_delta = history[history.size() - 1] - history[history.size() - 2];
    const double second_delta = history[history.size() - 2] - history[history.size() - 3];
    const double trend_change = std::abs(history[history.size() - 1] - history[history.size() - 3]);
    const double minimum_trend = sensor_id.find("altitude") != std::string::npos ? 100.0 :
        (sensor_id.find("airspeed") != std::string::npos ? 10.0 : 2.0);
    const bool sustained_direction = std::abs(first_delta) > FROZEN_VALUE_THRESHOLD &&
        std::abs(second_delta) > FROZEN_VALUE_THRESHOLD &&
        first_delta * second_delta > 0.0;
    const bool outside_expected_range =
        (stddev > 0.0 && std::abs(current_value - mean) / stddev > DRIFT_DETECTION_THRESHOLD) ||
        (stddev == 0.0 && std::abs(current_value - mean) > minimum_trend);

    if (sustained_direction && outside_expected_range && trend_change > minimum_trend) {
        ++drift_count;
        return true;
    }

    drift_count = 0;
    return false;
}

bool FaultDetector::detectSensorSpike(const std::string& sensor_id, double current_value) {
    auto& history = sensor_value_history_[sensor_id];
    
    // Need sufficient history
    if (history.size() < 3) {
        return false;
    }
    
    // Calculate local statistics without including the current sample
    size_t prior_count = history.size() - 1;
    size_t local_window = std::min(static_cast<size_t>(10), prior_count);
    std::vector<double> recent_values(history.end() - local_window - 1, history.end() - 1);

    auto [mean, stddev] = calculateStatistics(recent_values);
    double minimum_deviation = 5.0;
    if (sensor_id.find("airspeed") != std::string::npos) {
        minimum_deviation = 10.0;
    } else if (sensor_id.find("altitude") != std::string::npos) {
        minimum_deviation = 100.0;
    }

    const double deviation = std::abs(current_value - mean);

    if (stddev > 0) {
        double z_score = deviation / stddev;
        return deviation > minimum_deviation && z_score > SPIKE_DETECTION_THRESHOLD;
    }

    return deviation > minimum_deviation;
}

bool FaultDetector::detectInnovationFaults(const std::vector<Eigen::VectorXd>& innovations) {
    bool faults_detected = false;
    
    for (size_t i = 0; i < innovations.size(); ++i) {
        const auto& innovation = innovations[i];
        
        // Check innovation magnitude
        double innovation_norm = innovation.norm();
        
        if (innovation_norm > INNOVATION_THRESHOLD) {
            setFault(1500 + static_cast<int>(i), FaultSeverity::MAJOR, 
                    "Kalman filter innovation fault detected: norm = " + std::to_string(innovation_norm));
            faults_detected = true;
        } else {
            clearFault(1500 + static_cast<int>(i));
        }
    }
    
    return faults_detected;
}

bool FaultDetector::detectCrossSensorFaults(const std::vector<SensorData>& sensor_data) {
    if (sensor_data.size() < 2) {
        return false;
    }

    bool faults_detected = false;
    auto compare_channels = [&](const std::string& label,
                                 int fault_base,
                                 double tolerance,
                                 const auto& is_valid,
                                 const auto& value) {
        std::vector<bool> discrepant(sensor_data.size(), false);

        for (size_t first = 0; first < sensor_data.size(); ++first) {
            if (!is_valid(sensor_data[first])) {
                continue;
            }
            for (size_t second = first + 1; second < sensor_data.size(); ++second) {
                if (!is_valid(sensor_data[second])) {
                    continue;
                }

                if (std::abs(value(sensor_data[first]) - value(sensor_data[second])) > tolerance) {
                    discrepant[first] = true;
                    discrepant[second] = true;
                    setFault(fault_base + static_cast<int>(first), FaultSeverity::MAJOR,
                             label + " cross validation failure for channel " + std::to_string(first));
                    setFault(fault_base + static_cast<int>(second), FaultSeverity::MAJOR,
                             label + " cross validation failure for channel " + std::to_string(second));
                    faults_detected = true;
                }
            }
        }

        for (size_t channel = 0; channel < sensor_data.size(); ++channel) {
            if (is_valid(sensor_data[channel]) && !discrepant[channel]) {
                clearFault(fault_base + static_cast<int>(channel));
            }
        }
    };

    compare_channels(
        "Airspeed", 1600, 10.0,
        [](const SensorData& data) { return data.airspeed_valid; },
        [](const SensorData& data) { return data.state.airspeed; });
    compare_channels(
        "Altitude", 1610, 200.0,
        [](const SensorData& data) { return data.altitude_valid; },
        [](const SensorData& data) { return data.state.altitude; });
    compare_channels(
        "Pitch", 1620, 5.0,
        [](const SensorData& data) { return data.attitude_valid; },
        [](const SensorData& data) { return data.state.attitude.pitch; });
    compare_channels(
        "Roll", 1630, 5.0,
        [](const SensorData& data) { return data.attitude_valid; },
        [](const SensorData& data) { return data.state.attitude.roll; });
    compare_channels(
        "Yaw", 1640, 10.0,
        [](const SensorData& data) { return data.attitude_valid; },
        [](const SensorData& data) { return data.state.attitude.yaw; });

    return faults_detected;
}

void FaultDetector::updateRunningStatistics(const std::string& sensor_id, double value) {
    auto& count = sensor_sample_count_[sensor_id];
    auto& mean = sensor_running_mean_[sensor_id];
    auto& variance = sensor_running_variance_[sensor_id];
    
    count++;
    
    if (count == 1) {
        mean = value;
        variance = 0.0;
    } else {
        double delta = value - mean;
        mean += delta / count;
        double delta2 = value - mean;
        double previous_m2 = variance * static_cast<double>(count - 2);
        double current_m2 = previous_m2 + delta * delta2;
        variance = current_m2 / static_cast<double>(count - 1);
    }
    
    // Update last sensor update time
    last_sensor_update_[sensor_id] = std::chrono::steady_clock::now();
}

std::string FaultDetector::getSensorId(const std::string& sensor_type, int channel_id) const {
    return sensor_type + "_ch" + std::to_string(channel_id);
}

void FaultDetector::initializeSensorRedundancy() {
    // Initialize redundancy mapping for different sensor types
    // Assuming standard dual-redundant configuration
    
    sensor_redundancy_map_["airspeed"] = {"airspeed_ch0", "airspeed_ch1"};
    sensor_redundancy_map_["altitude"] = {"altitude_ch0", "altitude_ch1"};
    sensor_redundancy_map_["attitude"] = {"pitch_ch0", "pitch_ch1", "roll_ch0", "roll_ch1", "yaw_ch0", "yaw_ch1"};
    sensor_redundancy_map_["rates"] = {"pitch_rate_ch0", "pitch_rate_ch1", "roll_rate_ch0", "roll_rate_ch1", "yaw_rate_ch0", "yaw_rate_ch1"};
    sensor_redundancy_map_["aoa"] = {"aoa_ch0", "aoa_ch1"};
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Sensor redundancy mapping initialized");
}

bool FaultDetector::checkRedundancyAfterIsolation(const std::string& sensor_type, const std::string& sensor_id) const {
    auto it = sensor_redundancy_map_.find(sensor_type);
    if (it == sensor_redundancy_map_.end()) {
        return false;
    }
    
    // Count healthy sensors after isolation
    int healthy_count = 0;
    for (const auto& id : it->second) {
        if (id != sensor_id && isolated_sensors_.find(id) == isolated_sensors_.end()) {
            healthy_count++;
        }
    }
    
    // Need at least 1 healthy sensor remaining for critical systems
    return healthy_count >= 1;
}

} // namespace ap
