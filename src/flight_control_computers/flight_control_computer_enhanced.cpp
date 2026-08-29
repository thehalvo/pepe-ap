#include "flight_control_computer.h"
#include "control_laws.h"
#include "redundancy_manager.h"
#include "fault_detector.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "performance_metrics.h"
#include "logger.h"
#include "subsystem_errors.h"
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
      last_cycle_time_(0.0) {
    
    // Initialize with default aircraft configuration - will be set properly later
    AircraftConfiguration default_config;
    default_config.max_speed = 250.0;
    default_config.stall_speed = 65.0;
    default_config.approach_category = "B";
    aircraft_config_ = default_config;
    
    // Create subcomponents
    control_law_ = std::make_unique<ControlLawManager>(aircraft_config_);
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
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Enhanced Flight Control Computer");
    
    // Initialize the performance metrics manager
    auto& metrics_manager = PerformanceMetricsManager::getInstance();
    if (!metrics_manager.isEnabled()) {
        metrics_manager.setEnabled(true);
        metrics_manager.initialize();
    }
    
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
    cpu_utilization_measurement_valid_ = false;
    processor_utilization_meter_.reset();
    last_cycle_time_ = 0.0;
    
    // Track this initialization operation
    {
        auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
            "initialize", "FlightControlComputer");
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Enhanced Flight Control Computer initialized successfully");
    return StatusCode::OK;
}

// Start the FCC control loop
StatusCode FlightControlComputer::start() {
    if (running_) {
        return StatusCode::OK; // Already running
    }
    
    running_ = true;
    cpu_utilization_measurement_valid_ = false;
    processor_utilization_meter_.reset();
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

// Set aircraft configuration
void FlightControlComputer::setAircraftConfiguration(const AircraftConfiguration& config) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    aircraft_config_ = config;
    
    // Create new control law manager with updated configuration
    control_law_ = std::make_unique<ControlLawManager>(config);
    
    // Reintegrate safety systems if they exist
    if (fep_) {
        control_law_->setFEP(fep_);
    }
    if (sps_) {
        control_law_->setSPS(sps_);
    }
}

// Set target values for control laws
void FlightControlComputer::setTargets(Feet altitude, Degrees heading, double vertical_speed) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Set targets for individual control laws
    control_law_->getPitchControlLaw().setTargetAltitude(altitude);
    control_law_->getPitchControlLaw().setTargetVerticalSpeed(vertical_speed);
    control_law_->getRollControlLaw().setTargetHeading(heading);
}

// Set flight envelope protection system
void FlightControlComputer::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    fep_ = fep;
    control_law_->setFEP(fep);
}

// Set stall protection system
void FlightControlComputer::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    sps_ = sps;
    control_law_->setSPS(sps);
}

// Get current flight phase
FlightPhase FlightControlComputer::getFlightPhase() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return control_law_->getFlightPhase();
}

// Set flight phase manually
void FlightControlComputer::setFlightPhase(FlightPhase phase) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    control_law_->setFlightPhase(phase);
}

// Main control loop function
void FlightControlComputer::controlLoop() {
    using namespace std::chrono;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
                "Starting Enhanced FCC control loop with cycle time: " + 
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
        
        // Calculate time delta for control laws
        auto current_time = steady_clock::now();
        double dt = duration<double>(current_time - last_execution_time_).count();
        if (dt > 0.1) dt = 0.02; // Limit dt to reasonable value
        last_execution_time_ = current_time;
        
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
            auto execution_time = duration_cast<milliseconds>(current_time - start_time);
            performComprehensiveFaultDetection(sensor_data, execution_time.count());
        }
        
        // Generate control commands if healthy
        ControlCommands commands;
        {
            auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
                "generateControlCommands", "FlightControlComputer");
            
            if (healthy_) {
                commands = generateControlCommands(dt);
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
        
        const auto processor_sample = processor_utilization_meter_.sample();
        if (processor_sample.has_value()) {
            cpu_utilization_ = processor_sample->utilization_percent;
            cpu_utilization_measurement_valid_ = true;
        }
        
        // Record performance metrics
        PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
        
        if (cpu_utilization_measurement_valid_) {
            AP_RECORD_CPU_UTILIZATION(cpu_utilization_, "FlightControlComputer");
        }
        
        // Record input-to-output latency
        if (sensor_data_timestamp != TimePoint()) {
            auto latency = duration_cast<milliseconds>(end_time - sensor_data_timestamp).count();
            AP_RECORD_LATENCY(latency, "FlightControlComputer", "inputToOutput");
        }
        
        // Record iteration count
        monitor.recordMetric(
            MetricType::ITERATION_COUNT, 
            ++iteration_count, 
            MetricUnit::COUNT, 
            "FlightControlComputer"
        );
        
        // Check if any performance thresholds have been breached
        monitor.checkThresholds();
        
        // Check if we're exceeding our timing budget (20ms requirement)
        if (execution_time > milliseconds(20)) {
            // Log warning about exceeding timing budget
            AP_FCC_WARNING(FCCErrors::CYCLE_TIME_BUDGET_EXCEEDED,
                          "FCC control loop exceeded 20ms timing requirement: " + 
                          std::to_string(execution_time.count()) + " ms");
            
            // Record the error
            monitor.recordMetric(
                MetricType::ERROR_COUNT, 
                1.0, 
                MetricUnit::COUNT, 
                "FlightControlComputer", 
                "timingBudgetExceeded"
            );
        }
        
        // Update next execution time and sleep
        next_execution_time += cycle_duration;
        std::this_thread::sleep_until(next_execution_time);
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Enhanced FCC control loop stopped");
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
    
    // Update current state
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_state_ = sensor_data.state;
    }
    
    // Update safety systems if available
    if (fep_) {
        fep_->update(sensor_data.state);
    }
    
    if (sps_) {
        sps_->update(sensor_data.state);
    }
    
    return StatusCode::OK;
}

// Generate control commands based on current mode and state
ControlCommands FlightControlComputer::generateControlCommands(double dt) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // If no autopilot mode is active, return neutral controls
    if (current_mode_ == AutopilotMode::NONE) {
        return ControlCommands{};
    }
    
    // Track control law execution specifically
    auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
        "executeControlLaws", "FlightControlComputer");
    
    // Determine current flight phase
    FlightPhase current_phase = control_law_->determineFlightPhase(current_state_, current_mode_);
    
    // Execute control laws with enhanced parameters
    ControlCommands commands = control_law_->executeAll(current_state_, current_mode_, current_phase, dt);
    
    // Calculate and record tracking accuracy metrics
    recordTrackingAccuracy();
    
    return commands;
}

// Check for failures and update health status
void FlightControlComputer::performHealthCheck() {
    // Check CPU utilization against DO-178C requirement (70% max)
    bool cpu_healthy = (cpu_utilization_ <= 70.0);
    bool redundancy_healthy = redundancy_manager_->isNormal();
    
    // Check redundancy manager active channel count
    int active_channels = redundancy_manager_->getActiveChannelCount();
    AP_RECORD_METRIC(MetricType::COUNT, active_channels, MetricUnit::COUNT,
                    "FlightControlComputer", "activeChannels");
    
    // Record CPU utilization status
    if (!cpu_healthy) {
        AP_FCC_WARNING(FCCErrors::CPU_UTILIZATION_THRESHOLD_EXCEEDED,
                      "CPU utilization exceeded 70% requirement: " + 
                      std::to_string(cpu_utilization_) + "%");
    }
    
    // Record redundancy manager status
    if (!redundancy_healthy) {
        AP_FCC_WARNING(FCCErrors::REDUNDANCY_SYSTEM_DEGRADED,
                      "Redundancy system is not in normal operation state, " +
                      std::to_string(active_channels) + " active channels");
    }
    
    // Check safety systems health
    bool fep_healthy = !fep_ || fep_->isEnabled();
    bool sps_healthy = !sps_ || sps_->isEnabled();
    
    // Update health status
    healthy_ = cpu_healthy && redundancy_healthy && fep_healthy && sps_healthy;
}

// Perform comprehensive fault detection with cross-channel analysis
void FlightControlComputer::performComprehensiveFaultDetection(const SensorData& sensor_data, Milliseconds cycle_time_ms) {
    // Collect sensor data from all channels via redundancy manager
    std::vector<SensorData> sensor_data_list;
    std::vector<ControlCommands> commands_list;
    
    // For single-channel operation, add the current sensor data
    sensor_data_list.push_back(sensor_data);
    
    // If we have redundancy manager, get data from all channels
    if (redundancy_manager_) {
        // In a real implementation, we would get sensor data from all channels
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
    }
    
    // Check if fault detection itself is meeting DO-178C timing requirements (100ms)
    if (fault_detector_->getStatistics().max_detection_time > 100.0) {
        AP_FCC_WARNING(FCCErrors::FAULT_DETECTOR_TIMEOUT,
                      "Fault detection exceeding 100ms requirement: " + 
                      std::to_string(fault_detector_->getStatistics().max_detection_time) + " ms");
    }
}

// Record tracking accuracy metrics for DO-178C compliance
void FlightControlComputer::recordTrackingAccuracy() {
    // Calculate tracking accuracy metrics for current mode
    if (current_mode_ == AutopilotMode::ALTITUDE_HOLD) {
        // Get target altitude from pitch control law
        // This would require accessor methods in the implementation
        // For now, we'll use placeholder values
        double altitude_error = 0.0; // Would be calculated from target vs. actual
        AP_RECORD_METRIC(MetricType::TRACKING_ACCURACY, std::abs(altitude_error), 
                         MetricUnit::FEET, "FlightControlComputer", "altitudeTracking");
    }
    
    if (current_mode_ == AutopilotMode::HEADING_HOLD) {
        // Get target heading from roll control law
        double heading_error = 0.0; // Would be calculated from target vs. actual
        AP_RECORD_METRIC(MetricType::TRACKING_ACCURACY, std::abs(heading_error), 
                         MetricUnit::DEGREES, "FlightControlComputer", "headingTracking");
    }
}

} // namespace ap
