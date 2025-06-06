#include "flight_control_computer.h"
#include "control_laws.h"
#include "redundancy_manager.h"
#include "fault_detector.h"
#include "performance_metrics.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "certification.h"
#include <chrono>
#include <iostream>
#include <thread>

namespace ap {

// Constructor
FlightControlComputer::FlightControlComputer(Hertz update_rate)
    : update_rate_(update_rate),
      cycle_time_ms_(1000.0 / update_rate),
      current_mode_(AutopilotMode::NONE),
      healthy_(true),
      running_(false),
      cpu_utilization_(0.0),
      last_cycle_time_(0.0),
      target_altitude_(0.0),
      target_heading_(0.0),
      target_vertical_speed_(0.0),
      current_altitude_error_(0.0),
      current_heading_error_(0.0),
      current_input_output_latency_(0.0) {
    // Create subcomponents
    control_law_ = std::make_unique<ControlLawManager>();
    redundancy_manager_ = std::make_unique<RedundancyManager>();
    fault_detector_ = std::make_unique<FaultDetector>();
}

// Destructor
FlightControlComputer::~FlightControlComputer() {
    // Ensure control loop is stopped before destruction
    if (running_) {
        stop();
    }
}

// Initialize the FCC
StatusCode FlightControlComputer::initialize() {
    AP_REQUIREMENT_TRACE("FCC-1.1", "Initialize real-time control algorithms for pitch/roll/yaw control");
    AP_REQUIREMENT_TRACE("FCC-3.1", "Initialize dual-redundant FCC channels with cross-check logic");
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Flight Control Computer");
    
    // Initialize the performance metrics manager
    auto& metrics_manager = PerformanceMetricsManager::getInstance();
    if (!metrics_manager.isEnabled()) {
        metrics_manager.setEnabled(true);
        metrics_manager.initialize();
    }
    
    // Initialize subcomponents
    // In a real implementation, we would initialize all subcomponents and check their status
    
    // Initialize the redundancy manager with triplex configuration
    StatusCode status = redundancy_manager_->initialize(3);
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_INITIALIZATION_FAILED, 
                    "Failed to initialize redundancy manager");
        return status;
    }
    
    // Initialize the fault detector
    status = fault_detector_->initialize();
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::FAULT_DETECTOR_INITIALIZATION_FAILED, 
                    "Failed to initialize fault detector");
        return status;
    }
    
    // Reset the control laws
    control_law_->resetAll();
    
    // Set initial mode
    current_mode_ = AutopilotMode::NONE;
    
    // Initialize health status
    healthy_ = true;
    
    // Reset metrics
    cpu_utilization_ = 0.0;
    last_cycle_time_ = 0.0;
    
    // Track this initialization operation
    {
        auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
            "initialize", "FlightControlComputer");
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Flight Control Computer initialized successfully");
    return StatusCode::OK;
}

// Start the FCC control loop
StatusCode FlightControlComputer::start() {
    if (running_) {
        return StatusCode::OK; // Already running
    }
    
    running_ = true;
    control_thread_ = std::make_unique<std::thread>(&FlightControlComputer::controlLoop, this);
    
    return StatusCode::OK;
}

// Stop the FCC control loop
StatusCode FlightControlComputer::stop() {
    if (!running_) {
        return StatusCode::OK; // Already stopped
    }
    
    running_ = false;
    
    if (control_thread_ && control_thread_->joinable()) {
        control_thread_->join();
    }
    
    return StatusCode::OK;
}

// Set the active autopilot mode
StatusCode FlightControlComputer::setMode(AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_mode_ = mode;
    return StatusCode::OK;
}

// Get the current autopilot mode
AutopilotMode FlightControlComputer::getMode() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_mode_;
}

// Update sensor data
StatusCode FlightControlComputer::updateSensorData(const SensorData& data) {
    // Start performance tracking
    auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
        "updateSensorData", "FlightControlComputer");
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Get the current time for timestamp if not provided
    SensorData data_copy = data;
    if (data_copy.timestamp == TimePoint()) {
        data_copy.timestamp = std::chrono::steady_clock::now();
    }
    
    current_sensor_data_ = data_copy;
    return StatusCode::OK;
}

// Get the current control commands
ControlCommands FlightControlComputer::getControlCommands() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return control_commands_;
}

// Get the FCC health status
bool FlightControlComputer::isHealthy() const {
    return healthy_;
}

// Get the current CPU utilization
double FlightControlComputer::getCpuUtilization() const {
    return cpu_utilization_;
}

// Get the last cycle execution time
Milliseconds FlightControlComputer::getLastCycleTime() const {
    return last_cycle_time_;
}

// Main control loop function
void FlightControlComputer::controlLoop() {
    AP_REQUIREMENT_TRACE("FCC-2.1", "Execute FCC iteration cycle within 20ms timing constraint");
    AP_REQUIREMENT_TRACE("FCC-1.2", "Process validated sensor inputs at nominal 50Hz update rate");
    
    using namespace std::chrono;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
                "Starting FCC control loop with cycle time: " + 
                std::to_string(cycle_time_ms_) + " ms");
    
    // Control loop timing variables
    auto cycle_duration = milliseconds(static_cast<long>(cycle_time_ms_));
    auto next_execution_time = steady_clock::now();
    
    // Initialize iteration counter
    uint64_t iteration_count = 0;
    
    // Initialize metrics tracking variables
    TimePoint sensor_data_timestamp;
    
    // Main control loop
    while (running_) {
        // Track the entire control loop cycle
        auto execution_tracker = PerformanceMetricsManager::getInstance().trackExecution(
            "controlLoop", "FlightControlComputer");
        
        // Record start time
        auto start_time = steady_clock::now();
        
        // Process sensor data
        SensorData sensor_data;
        AutopilotMode mode;
        
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            sensor_data = current_sensor_data_;
            mode = current_mode_;
            
            // Record sensor data timestamp for latency tracking
            sensor_data_timestamp = sensor_data.timestamp;
        }
        
        // Process sensor data with performance tracking
        {
            auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
                "processSensorData", "FlightControlComputer");
            StatusCode status = processSensorData(sensor_data);
        }
        
        // Check health status with performance tracking
        {
            auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
                "performHealthCheck", "FlightControlComputer");
            performHealthCheck();
        }
        
        // Perform comprehensive fault detection with cross-channel data
        {
            auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
                "comprehensiveFaultDetection", "FlightControlComputer");
            performComprehensiveFaultDetection(sensor_data, execution_time.count());
        }
        
        // Generate control commands if healthy
        ControlCommands commands;
        {
            auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
                "generateControlCommands", "FlightControlComputer");
            
            if (healthy_) {
                commands = generateControlCommands();
            } else {
                // If not healthy, generate safe commands (neutral controls)
                commands = ControlCommands{};
            }
        }
        
        // Store the generated commands
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            control_commands_ = commands;
        }
        
        // Calculate execution time
        auto end_time = steady_clock::now();
        auto execution_time = duration_cast<milliseconds>(end_time - start_time);
        last_cycle_time_ = static_cast<double>(execution_time.count());
        
        // Calculate CPU utilization
        cpu_utilization_ = (static_cast<double>(execution_time.count()) / cycle_time_ms_) * 100.0;
        
        // Record performance metrics
        PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
        
        // Record CPU utilization
        AP_RECORD_CPU_UTILIZATION(cpu_utilization_, "FlightControlComputer");
        
        // Record input-to-output latency
        if (sensor_data_timestamp != TimePoint()) {
            auto latency = duration_cast<milliseconds>(end_time - sensor_data_timestamp).count();
            current_input_output_latency_ = static_cast<Milliseconds>(latency);
            AP_RECORD_LATENCY(latency, "FlightControlComputer", "inputToOutput");
        }
        
        // Validate performance requirements and check compliance
        validatePerformanceRequirements();
        checkComplianceThresholds();
        
        // Record iteration count
        monitor.recordMetric(
            MetricType::ITERATION_COUNT, 
            ++iteration_count, 
            MetricUnit::COUNT, 
            "FlightControlComputer"
        );
        
        // Check if any performance thresholds have been breached
        monitor.checkThresholds();
        
        // Check if we're exceeding our timing budget
        if (execution_time > cycle_duration) {
            // Log warning about exceeding timing budget
            AP_FCC_WARNING(FCCErrors::CYCLE_TIME_BUDGET_EXCEEDED,
                          "FCC control loop exceeded timing budget: " + 
                          std::to_string(execution_time.count()) + 
                          " ms (budget: " + std::to_string(cycle_time_ms_) + " ms)");
            
            // Record the error
            monitor.recordMetric(
                MetricType::ERROR_COUNT, 
                1.0, 
                MetricUnit::COUNT, 
                "FlightControlComputer", 
                "timingBudgetExceeded"
            );
            
            // Set the next execution time to now + cycle_duration
            next_execution_time = steady_clock::now() + cycle_duration;
        } else {
            // Calculate remaining time in this cycle
            auto sleep_time = cycle_duration - execution_time;
            
            // Update next execution time
            next_execution_time += cycle_duration;
            
            // Sleep until next execution time
            std::this_thread::sleep_until(next_execution_time);
        }
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "FCC control loop stopped");
}

// Process sensor data and update internal state
StatusCode FlightControlComputer::processSensorData(const SensorData& sensor_data) {
    // Check for valid sensor data
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || !sensor_data.attitude_valid) {
        AP_FCC_ERROR(FCCErrors::INVALID_SENSOR_DATA,
                     "Invalid sensor data: airspeed=" + std::to_string(sensor_data.airspeed_valid) +
                     ", altitude=" + std::to_string(sensor_data.altitude_valid) +
                     ", attitude=" + std::to_string(sensor_data.attitude_valid));
        
        // Record error in performance metrics
        AP_RECORD_METRIC(MetricType::ERROR_COUNT, 1.0, MetricUnit::COUNT, 
                         "FlightControlComputer", "invalidSensorData");
        
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
    // In a real implementation, we would validate sensor data,
    // cross-check multiple sensor sources, apply filters, etc.
    
    // Simply update the current state
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_state_ = sensor_data.state;
    }
    
    return StatusCode::OK;
}

// Generate control commands based on current mode and state
ControlCommands FlightControlComputer::generateControlCommands() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // If no autopilot mode is active, return neutral controls
    if (current_mode_ == AutopilotMode::NONE) {
        return ControlCommands{};
    }
    
    // Track control law execution specifically
    auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
        "executeControlLaws", "FlightControlComputer");
    
    // Execute control laws based on current state and mode
    ControlCommands commands = control_law_->executeAll(current_state_, current_mode_);
    
    // Calculate and record tracking accuracy metrics
    recordAccuracyMetrics();
    
    return commands;
}

// Check for failures and update health status
void FlightControlComputer::performHealthCheck() {
    // In a real implementation, we would:
    // 1. Check sensor data validity
    // 2. Monitor internal hardware status
    // 3. Run built-in tests
    // 4. Check if timing requirements are met
    // 5. Monitor subcomponent health
    
    // For this example, we'll check CPU utilization and redundancy manager health
    bool cpu_healthy = (cpu_utilization_ <= 70.0);
    bool redundancy_healthy = redundancy_manager_->isNormal();
    
    // Check redundancy manager active channel count
    int active_channels = redundancy_manager_->getActiveChannelCount();
    AP_RECORD_METRIC(MetricType::COUNT, active_channels, MetricUnit::COUNT,
                    "FlightControlComputer", "activeChannels");
    
    // Record CPU utilization status
    if (!cpu_healthy) {
        AP_FCC_WARNING(FCCErrors::CPU_UTILIZATION_THRESHOLD_EXCEEDED,
                      "CPU utilization exceeded threshold: " + 
                      std::to_string(cpu_utilization_) + "%");
    }
    
    // Record redundancy manager status
    if (!redundancy_healthy) {
        AP_FCC_WARNING(FCCErrors::REDUNDANCY_SYSTEM_DEGRADED,
                      "Redundancy system is not in normal operation state, " +
                      std::to_string(active_channels) + " active channels");
    }
    
    // Update health status
    healthy_ = cpu_healthy && redundancy_healthy;
}

// Perform comprehensive fault detection with cross-channel analysis
void FlightControlComputer::performComprehensiveFaultDetection(const SensorData& sensor_data, Milliseconds cycle_time_ms) {
    AP_REQUIREMENT_TRACE("FCC-3.2", "Detect input data discrepancies within 100ms and switch to fallback mode");
    AP_REQUIREMENT_TRACE("FCC-3.3", "Ensure healthy channels continue operation without transient disruptions");
    
    // Collect sensor data from all channels via redundancy manager
    std::vector<SensorData> sensor_data_list;
    std::vector<ControlCommands> commands_list;
    
    // For single-channel operation, add the current sensor data
    sensor_data_list.push_back(sensor_data);
    
    // If we have redundancy manager, get data from all channels
    if (redundancy_manager_) {
        // In a real implementation, we would get sensor data from all channels
        // For now, we simulate by adding the same data multiple times
        // This would be replaced with actual cross-channel data collection
        for (int i = 0; i < redundancy_manager_->getActiveChannelCount(); ++i) {
            sensor_data_list.push_back(sensor_data);
        }
    }
    
    // Get current control commands
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        commands_list.push_back(control_commands_);
        
        // Add redundant channel commands if available
        if (redundancy_manager_) {
            for (int i = 0; i < redundancy_manager_->getActiveChannelCount(); ++i) {
                commands_list.push_back(control_commands_);
            }
        }
    }
    
    // Perform comprehensive fault detection
    bool faults_detected = fault_detector_->detectFaultsComprehensive(
        sensor_data_list,
        commands_list,
        cycle_time_ms,
        cpu_utilization_
    );
    
    // Update health status based on fault detection results
    if (faults_detected) {
        auto highest_severity = fault_detector_->getHighestSeverity();
        
        // If we have critical faults, mark system as unhealthy
        if (highest_severity == FaultSeverity::CRITICAL) {
            healthy_ = false;
            AP_FCC_CRITICAL(FCCErrors::FCC_CRITICAL_FAULT,
                           "Critical fault detected - FCC marked as unhealthy");
        }
        // For major faults, log warnings but keep system operational
        else if (highest_severity == FaultSeverity::MAJOR) {
            AP_FCC_WARNING(FCCErrors::FCC_MAJOR_FAULT,
                          "Major fault detected - system continues with degraded performance");
        }
        
        // Update performance metrics with fault information
        auto fault_stats = fault_detector_->getStatistics();
        AP_RECORD_METRIC(MetricType::ERROR_COUNT, fault_stats.total_faults_detected, 
                        MetricUnit::COUNT, "FlightControlComputer", "totalFaultsDetected");
        AP_RECORD_METRIC(MetricType::ERROR_COUNT, fault_stats.critical_faults, 
                        MetricUnit::COUNT, "FlightControlComputer", "criticalFaults");
        AP_RECORD_METRIC(MetricType::ERROR_COUNT, fault_stats.major_faults, 
                        MetricUnit::COUNT, "FlightControlComputer", "majorFaults");
        
        // Log fault detection timing performance
        AP_RECORD_METRIC(MetricType::LATENCY, fault_stats.max_detection_time, 
                        MetricUnit::MILLISECONDS, "FlightControlComputer", "maxFaultDetectionTime");
        AP_RECORD_METRIC(MetricType::LATENCY, fault_stats.avg_detection_time, 
                        MetricUnit::MILLISECONDS, "FlightControlComputer", "avgFaultDetectionTime");
    }
    
    // Check if fault detection itself is meeting DO-178C timing requirements
    if (fault_detector_->getStatistics().max_detection_time > 100.0) {
        AP_FCC_WARNING(FCCErrors::FAULT_DETECTOR_TIMEOUT,
                      "Fault detection exceeding 100ms requirement: " + 
                      std::to_string(fault_detector_->getStatistics().max_detection_time) + " ms");
    }
}

// Set target values for control laws
void FlightControlComputer::setTargets(Feet altitude, Degrees heading, double vertical_speed) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    target_altitude_ = altitude;
    target_heading_ = heading;
    target_vertical_speed_ = vertical_speed;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
                "Target values set: altitude=" + std::to_string(altitude) + 
                " ft, heading=" + std::to_string(heading) + 
                " deg, vertical_speed=" + std::to_string(vertical_speed) + " ft/min");
}

// Get altitude tracking accuracy
Feet FlightControlComputer::getAltitudeTrackingError() const {
    return current_altitude_error_.load();
}

// Get heading tracking accuracy
Degrees FlightControlComputer::getHeadingTrackingError() const {
    return current_heading_error_.load();
}

// Get input-to-output latency
Milliseconds FlightControlComputer::getInputToOutputLatency() const {
    return current_input_output_latency_.load();
}

// Validate altitude hold accuracy meets ±50 ft requirement
bool FlightControlComputer::validateAltitudeAccuracy() const {
    AP_REQUIREMENT_TRACE("FCC-2.2.1", "Altitude hold accuracy: ±50 ft of target altitude");
    
    if (current_mode_ != AutopilotMode::ALTITUDE_HOLD) {
        return true; // Not applicable if not in altitude hold mode
    }
    
    Feet altitude_error = std::abs(getAltitudeTrackingError());
    const Feet ALTITUDE_ACCURACY_REQUIREMENT = 50.0; // ±50 ft requirement
    
    bool within_spec = altitude_error <= ALTITUDE_ACCURACY_REQUIREMENT;
    
    if (!within_spec) {
        AP_FCC_WARNING(FCCErrors::ALTITUDE_ACCURACY_VIOLATED,
                      "Altitude tracking accuracy violated: " + 
                      std::to_string(altitude_error) + " ft (requirement: ±" + 
                      std::to_string(ALTITUDE_ACCURACY_REQUIREMENT) + " ft)");
    }
    
    return within_spec;
}

// Validate heading hold accuracy meets ±2° requirement
bool FlightControlComputer::validateHeadingAccuracy() const {
    AP_REQUIREMENT_TRACE("FCC-2.2.2", "Heading hold accuracy: ±2° in nominal flight envelope");
    
    if (current_mode_ != AutopilotMode::HEADING_HOLD) {
        return true; // Not applicable if not in heading hold mode
    }
    
    Degrees heading_error = std::abs(getHeadingTrackingError());
    const Degrees HEADING_ACCURACY_REQUIREMENT = 2.0; // ±2° requirement
    
    bool within_spec = heading_error <= HEADING_ACCURACY_REQUIREMENT;
    
    if (!within_spec) {
        AP_FCC_WARNING(FCCErrors::HEADING_ACCURACY_VIOLATED,
                      "Heading tracking accuracy violated: " + 
                      std::to_string(heading_error) + "° (requirement: ±" + 
                      std::to_string(HEADING_ACCURACY_REQUIREMENT) + "°)");
    }
    
    return within_spec;
}

// Validate input-to-output latency meets 40ms requirement
bool FlightControlComputer::validateLatencyRequirement() const {
    AP_REQUIREMENT_TRACE("FCC-2.1.2", "Total loop delay from sensor input to actuator command shall not exceed 40ms");
    
    Milliseconds latency = getInputToOutputLatency();
    const Milliseconds LATENCY_REQUIREMENT = 40.0; // 40ms requirement
    
    bool within_spec = latency <= LATENCY_REQUIREMENT;
    
    if (!within_spec) {
        AP_FCC_WARNING(FCCErrors::INPUT_OUTPUT_LATENCY_EXCEEDED,
                      "Input-to-output latency exceeded: " + 
                      std::to_string(latency) + " ms (requirement: " + 
                      std::to_string(LATENCY_REQUIREMENT) + " ms)");
    }
    
    return within_spec;
}

// Validate CPU utilization meets 70% threshold requirement
bool FlightControlComputer::validateCpuUtilization() const {
    AP_REQUIREMENT_TRACE("FCC-2.3", "FCC CPU utilization shall not exceed 70% of available processing power");
    
    double cpu_util = getCpuUtilization();
    const double CPU_UTILIZATION_THRESHOLD = 70.0; // 70% threshold requirement
    
    bool within_spec = cpu_util <= CPU_UTILIZATION_THRESHOLD;
    
    if (!within_spec) {
        AP_FCC_CRITICAL(FCCErrors::CPU_UTILIZATION_THRESHOLD_EXCEEDED,
                       "CPU utilization threshold exceeded: " + 
                       std::to_string(cpu_util) + "% (threshold: " + 
                       std::to_string(CPU_UTILIZATION_THRESHOLD) + "%)");
        
        // Mark system as unhealthy if CPU utilization is critically high
        if (cpu_util > 85.0) {
            const_cast<std::atomic<bool>&>(healthy_).store(false);
        }
    }
    
    return within_spec;
}

// Record tracking accuracy metrics
void FlightControlComputer::recordAccuracyMetrics() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Calculate altitude tracking error if in altitude hold mode
    if (current_mode_ == AutopilotMode::ALTITUDE_HOLD) {
        Feet altitude_error = std::abs(current_state_.altitude - target_altitude_);
        current_altitude_error_.store(altitude_error);
        
        AP_RECORD_METRIC(MetricType::TRACKING_ACCURACY, altitude_error, 
                         MetricUnit::FEET, "FlightControlComputer", "altitudeTracking");
        
        // Record target vs actual for detailed analysis
        AP_RECORD_METRIC(MetricType::TARGET_VALUE, target_altitude_, 
                         MetricUnit::FEET, "FlightControlComputer", "targetAltitude");
        AP_RECORD_METRIC(MetricType::ACTUAL_VALUE, current_state_.altitude, 
                         MetricUnit::FEET, "FlightControlComputer", "actualAltitude");
    }
    
    // Calculate heading tracking error if in heading hold mode
    if (current_mode_ == AutopilotMode::HEADING_HOLD) {
        // Handle heading wraparound (0°/360°)
        Degrees heading_diff = current_state_.attitude.yaw - target_heading_;
        
        // Normalize to [-180, 180]
        while (heading_diff > 180.0) heading_diff -= 360.0;
        while (heading_diff < -180.0) heading_diff += 360.0;
        
        Degrees heading_error = std::abs(heading_diff);
        current_heading_error_.store(heading_error);
        
        AP_RECORD_METRIC(MetricType::TRACKING_ACCURACY, heading_error, 
                         MetricUnit::DEGREES, "FlightControlComputer", "headingTracking");
        
        // Record target vs actual for detailed analysis
        AP_RECORD_METRIC(MetricType::TARGET_VALUE, target_heading_, 
                         MetricUnit::DEGREES, "FlightControlComputer", "targetHeading");
        AP_RECORD_METRIC(MetricType::ACTUAL_VALUE, current_state_.attitude.yaw, 
                         MetricUnit::DEGREES, "FlightControlComputer", "actualHeading");
    }
}

// Validate performance requirements
void FlightControlComputer::validatePerformanceRequirements() {
    // Validate all performance requirements
    bool altitude_ok = validateAltitudeAccuracy();
    bool heading_ok = validateHeadingAccuracy();
    bool latency_ok = validateLatencyRequirement();
    bool cpu_ok = validateCpuUtilization();
    
    // Record compliance status
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, altitude_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "altitudeAccuracyCompliance");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, heading_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "headingAccuracyCompliance");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, latency_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "latencyCompliance");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, cpu_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "cpuUtilizationCompliance");
}

// Check compliance thresholds and take corrective action
void FlightControlComputer::checkComplianceThresholds() {
    // Check if any critical thresholds are exceeded and take action
    if (!validateCpuUtilization()) {
        // If CPU utilization is too high, we may need to reduce update rate
        // or enter a degraded mode
        AP_FCC_WARNING(FCCErrors::PERFORMANCE_DEGRADATION_REQUIRED,
                      "Performance degradation may be required due to high CPU utilization");
    }
    
    if (!validateLatencyRequirement()) {
        // If latency is too high, we may have a systemic timing issue
        AP_FCC_WARNING(FCCErrors::TIMING_REQUIREMENT_VIOLATION,
                      "Timing requirement violation detected - system may need recalibration");
    }
    
    // Check tracking accuracy for control law adjustments
    if (current_mode_ == AutopilotMode::ALTITUDE_HOLD && !validateAltitudeAccuracy()) {
        AP_FCC_WARNING(FCCErrors::CONTROL_LAW_DEGRADATION,
                      "Altitude control law may need tuning - tracking accuracy degraded");
    }
    
    if (current_mode_ == AutopilotMode::HEADING_HOLD && !validateHeadingAccuracy()) {
        AP_FCC_WARNING(FCCErrors::CONTROL_LAW_DEGRADATION,
                      "Heading control law may need tuning - tracking accuracy degraded");
    }
}

} // namespace ap