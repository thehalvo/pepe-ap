#include "flight_control_computer.h"
#include "control_laws.h"
#include "redundancy_manager.h"
#include "fault_detector.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <iostream>
#include <thread>
#include <sstream>

namespace ap {

// Constructor
FlightControlComputer::FlightControlComputer(const AircraftConfiguration& config, Hertz update_rate)
    : update_rate_(update_rate),
      cycle_time_ms_(1000.0 / update_rate),
      current_mode_(AutopilotMode::NONE),
      healthy_(true),
      running_(false),
      cpu_utilization_(0.0),
      last_cycle_time_(0.0),
      aircraft_config_(config) {
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "Flight Control Computer created with update rate: " + 
               std::to_string(update_rate) + " Hz");
    
    // Create subcomponents
    control_law_ = std::make_unique<ControlLawManager>();
    redundancy_manager_ = std::make_unique<RedundancyManager>();
    fault_detector_ = std::make_unique<FaultDetector>();
}

// Destructor
FlightControlComputer::~FlightControlComputer() {
    // Ensure control loop is stopped before destruction
    if (running_) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Stopping FCC control loop during destruction");
        stop();
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Flight Control Computer destroyed");
}

// Initialize the FCC
StatusCode FlightControlComputer::initialize() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Flight Control Computer");
    
    // Initialize subcomponents
    StatusCode status;
    
    // Initialize control laws
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Initializing control laws");
    try {
        control_law_->resetAll();
    } catch (const std::exception& e) {
        AP_FCC_ERROR(FCCErrors::CONTROL_LAW_EXECUTION_ERROR,
                   "Exception during control law reset: " + std::string(e.what()));
        return StatusCode::ERROR_GENERAL;
    }
    
    // Initialize redundancy manager with triplex configuration
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Initializing triplex redundancy manager");
    status = redundancy_manager_->initialize(3); // Initialize with 3 channels for triplex redundancy
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::FCC_INITIALIZATION_FAILED,
                    "Failed to initialize redundancy manager");
        return status;
    }
    
    // Initialize fault detector
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Initializing fault detector");
    status = fault_detector_->initialize();
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::FCC_INITIALIZATION_FAILED,
                    "Failed to initialize fault detector");
        return status;
    }
    
    // Set initial mode
    current_mode_ = AutopilotMode::NONE;
    
    // Initialize health status
    healthy_ = true;
    
    // Reset metrics
    cpu_utilization_ = 0.0;
    cpu_utilization_measurement_valid_ = false;
    processor_utilization_meter_.reset();
    last_cycle_time_ = 0.0;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Flight Control Computer initialized successfully");
    return StatusCode::OK;
}

// Start the FCC control loop
StatusCode FlightControlComputer::start() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Starting FCC control loop");
    
    if (running_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "FCC control loop already running");
        return StatusCode::OK; // Already running
    }
    
    running_ = true;
    cpu_utilization_measurement_valid_ = false;
    processor_utilization_meter_.reset();
    try {
        control_thread_ = std::make_unique<std::thread>(&FlightControlComputer::controlLoop, this);
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "FCC control thread started");
    } catch (const std::exception& e) {
        running_ = false;
        AP_FCC_ERROR(FCCErrors::FCC_INITIALIZATION_FAILED,
                    "Failed to start control thread: " + std::string(e.what()));
        return StatusCode::ERROR_GENERAL;
    }
    
    return StatusCode::OK;
}

// Stop the FCC control loop
StatusCode FlightControlComputer::stop() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Stopping FCC control loop");
    
    if (!running_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "FCC control loop already stopped");
        return StatusCode::OK; // Already stopped
    }
    
    running_ = false;
    
    if (control_thread_ && control_thread_->joinable()) {
        AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Waiting for control thread to join");
        control_thread_->join();
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "FCC control loop stopped");
    return StatusCode::OK;
}

// Set the active autopilot mode
StatusCode FlightControlComputer::setMode(AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Log mode change
    std::string old_mode = autopilotModeToString(current_mode_);
    std::string new_mode = autopilotModeToString(mode);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "Changing autopilot mode: " + old_mode + " -> " + new_mode);
    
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
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Validate sensor data
    if (!data.airspeed_valid || !data.altitude_valid || !data.attitude_valid) {
        AP_FCC_WARNING(FCCErrors::CONTROL_LAW_EXECUTION_ERROR,
                     "Received invalid sensor data");
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
    AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                "Updating sensor data: airspeed=" + std::to_string(data.state.airspeed) +
                " knots, altitude=" + std::to_string(data.state.altitude) + " feet");
    
    current_sensor_data_ = data;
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
    using namespace std::chrono;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "FCC control loop started");
    
    // Create a thread-local context for control loop logs
    AP_LOG_WITH_CONTEXT("thread", "fcc_control_loop");
    
    // Control loop timing variables
    auto cycle_duration = milliseconds(static_cast<long>(cycle_time_ms_));
    auto next_execution_time = steady_clock::now();
    
    // Main control loop
    while (running_) {
        // Record start time
        auto start_time = steady_clock::now();
        
        // Log cycle start
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL, 
                    "Starting FCC cycle at: " + 
                    std::to_string(duration_cast<milliseconds>(start_time.time_since_epoch()).count()));
        
        // Process sensor data
        SensorData sensor_data;
        AutopilotMode mode;
        
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            sensor_data = current_sensor_data_;
            mode = current_mode_;
        }
        
        StatusCode status = processSensorData(sensor_data);
        if (status != StatusCode::OK) {
            AP_FCC_WARNING(FCCErrors::CONTROL_LAW_EXECUTION_ERROR,
                         "Failed to process sensor data");
        }
        
        // Check health status
        performHealthCheck();
        
        // Generate control commands if healthy
        ControlCommands commands;
        if (healthy_) {
            commands = generateControlCommands();
        } else {
            // If not healthy, generate safe commands (neutral controls)
            commands = ControlCommands{};
            AP_FCC_WARNING(FCCErrors::CONTROL_LAW_EXECUTION_ERROR,
                         "FCC not healthy, generating neutral control commands");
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
        
        // Log cycle timing information
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "FCC cycle completed: time=" + std::to_string(last_cycle_time_) + 
                    " ms, CPU=" + std::to_string(cpu_utilization_) + "%");
        
        // Check if we're exceeding our timing budget
        if (execution_time > cycle_duration) {
            // Log warning about exceeding timing budget
            AP_FCC_ERROR(FCCErrors::CONTROL_CYCLE_TIME_EXCEEDED,
                        "FCC control loop exceeded timing budget: " + 
                        std::to_string(execution_time.count()) + " ms (budget: " + 
                        std::to_string(cycle_time_ms_) + " ms)");
            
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
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "FCC control loop terminated");
}

// Process sensor data and update internal state
StatusCode FlightControlComputer::processSensorData(const SensorData& sensor_data) {
    // Check for valid sensor data
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || !sensor_data.attitude_valid) {
        AP_FCC_ERROR(FCCErrors::CONTROL_LAW_EXECUTION_ERROR,
                   "Invalid sensor data: missing valid flags");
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
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL, 
                    "No autopilot mode active, returning neutral controls");
        return ControlCommands{};
    }
    
    // Log the redundancy manager processing
    AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                "Processing sensor data through redundant channels for mode: " + 
                 autopilotModeToString(current_mode_));
    
    try {
        // Create a new sensor data object with current state
        SensorData sensor_data;
        sensor_data.state = current_state_;
        sensor_data.airspeed_valid = true;
        sensor_data.altitude_valid = true;
        sensor_data.attitude_valid = true;
        sensor_data.rates_valid = true;
        sensor_data.aoa_valid = true;
        
        // Process through redundancy manager to get voted commands
        ControlCommands commands = redundancy_manager_->process(sensor_data, current_mode_);
        
        // Check if the fault detector has identified any issues with the commands
        fault_detector_->detectFaults(sensor_data, commands);
        
        // Validate the commands are within safe ranges
        if (std::abs(commands.elevator) > 1.0 || 
            std::abs(commands.aileron) > 1.0 || 
            std::abs(commands.rudder) > 1.0 || 
            commands.throttle < 0.0 || 
            commands.throttle > 1.0) {
            
            AP_FCC_ERROR(FCCErrors::CONTROL_COMMAND_OUT_OF_RANGE,
                       "Control commands out of range: elevator=" + 
                       std::to_string(commands.elevator) + 
                       ", aileron=" + std::to_string(commands.aileron) + 
                       ", rudder=" + std::to_string(commands.rudder) + 
                       ", throttle=" + std::to_string(commands.throttle));
            
            // Clamp commands to valid ranges
            commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
            commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
            commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
            commands.throttle = std::max(0.0, std::min(1.0, commands.throttle));
        }
        
        return commands;
    } catch (const std::exception& e) {
        AP_FCC_CRITICAL(FCCErrors::CONTROL_LAW_EXECUTION_ERROR,
                      "Exception during redundant control command generation: " + 
                      std::string(e.what()));
        
        // Return neutral controls on error
        return ControlCommands{};
    }
}

// Check for failures and update health status
void FlightControlComputer::performHealthCheck() {
    // Check CPU utilization (critical for real-time performance)
    if (cpu_utilization_ > 70.0) {
        AP_FCC_ERROR(FCCErrors::CPU_UTILIZATION_LIMIT_EXCEEDED,
                   "CPU utilization above threshold: " + 
                   std::to_string(cpu_utilization_) + "%");
        healthy_ = false;
        return;
    }
    
    // Check cycle time
    if (last_cycle_time_ > 20.0) {
        AP_FCC_ERROR(FCCErrors::CONTROL_CYCLE_TIME_EXCEEDED,
                   "Control cycle time above threshold: " + 
                   std::to_string(last_cycle_time_) + " ms");
        healthy_ = false;
        return;
    }
    
    // Check for faults detected by the fault detector
    if (fault_detector_->getHighestSeverity() >= FaultSeverity::CRITICAL) {
        auto faults = fault_detector_->getActiveFaults();
        std::stringstream ss;
        ss << "Critical faults detected: ";
        for (const auto& fault : faults) {
            if (fault.severity >= FaultSeverity::CRITICAL) {
                ss << fault.description << "; ";
            }
        }
        
        AP_FCC_CRITICAL(FCCErrors::CONTROL_LAW_EXECUTION_ERROR, ss.str());
        healthy_ = false;
        return;
    }
    
    // Check redundancy manager status
    if (!redundancy_manager_->isNormal()) {
        int active_channels = redundancy_manager_->getActiveChannelCount();
        
        if (active_channels == 0) {
            AP_FCC_CRITICAL(FCCErrors::NO_ACTIVE_CHANNELS_REMAINING,
                          "No active redundant channels remaining");
            healthy_ = false;
            return;
        }
        else if (active_channels == 1) {
            AP_FCC_ERROR(FCCErrors::REDUNDANCY_REDUCED_TO_SINGLE_CHANNEL,
                        "Critical redundancy degradation: only 1 active channel remaining");
            healthy_ = false;
            return;
        }
        else if (active_channels == 2) {
            // For a triplex system, having 2 active channels is still acceptable
            // but we should log a warning
            AP_FCC_WARNING(FCCErrors::CHANNEL_SYNCHRONIZATION_ERROR,
                         "Redundancy manager in degraded state: 2 active channels, 1 failed/degraded");
            
            // We're still healthy with 2 channels (degraded but acceptable)
            healthy_ = true;
        }
    }
    else {
        // Redundancy manager is in normal state (all channels active)
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Redundancy status: NORMAL with " + 
                    std::to_string(redundancy_manager_->getActiveChannelCount()) + 
                    " active channels");
        
        // All checks passed, FCC is healthy
        healthy_ = true;
    }
}

// Helper function to convert autopilot mode to string
std::string FlightControlComputer::autopilotModeToString(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::NONE:
            return "NONE";
        case AutopilotMode::ALTITUDE_HOLD:
            return "ALTITUDE_HOLD";
        case AutopilotMode::HEADING_HOLD:
            return "HEADING_HOLD";
        case AutopilotMode::APPROACH:
            return "APPROACH";
        case AutopilotMode::GO_AROUND:
            return "GO_AROUND";
        case AutopilotMode::CLIMB:
            return "CLIMB";
        case AutopilotMode::DESCENT:
            return "DESCENT";
        default:
            return "UNKNOWN";
    }
}

} // namespace ap
