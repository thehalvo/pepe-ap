#include "flight_control_computer.h"
#include "control_laws.h"
#include "redundancy_manager.h"
#include "fault_detector.h"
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
    // Initialize subcomponents
    // In a real implementation, we would initialize all subcomponents and check their status
    
    // Reset the control laws
    control_law_->resetAll();
    
    // Set initial mode
    current_mode_ = AutopilotMode::NONE;
    
    // Initialize health status
    healthy_ = true;
    
    // Reset metrics
    cpu_utilization_ = 0.0;
    last_cycle_time_ = 0.0;
    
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
    std::lock_guard<std::mutex> lock(data_mutex_);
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
    
    // Control loop timing variables
    auto cycle_duration = milliseconds(static_cast<long>(cycle_time_ms_));
    auto next_execution_time = steady_clock::now();
    
    // Main control loop
    while (running_) {
        // Record start time
        auto start_time = steady_clock::now();
        
        // Process sensor data
        SensorData sensor_data;
        AutopilotMode mode;
        
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            sensor_data = current_sensor_data_;
            mode = current_mode_;
        }
        
        StatusCode status = processSensorData(sensor_data);
        
        // Check health status
        performHealthCheck();
        
        // Generate control commands if healthy
        ControlCommands commands;
        if (healthy_) {
            commands = generateControlCommands();
        } else {
            // If not healthy, generate safe commands (neutral controls)
            commands = ControlCommands{};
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
        
        // Check if we're exceeding our timing budget
        if (execution_time > cycle_duration) {
            // Log warning about exceeding timing budget
            std::cerr << "Warning: FCC control loop exceeded timing budget: " 
                      << execution_time.count() << " ms (budget: " << cycle_time_ms_ << " ms)\n";
            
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
}

// Process sensor data and update internal state
StatusCode FlightControlComputer::processSensorData(const SensorData& sensor_data) {
    // Check for valid sensor data
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || !sensor_data.attitude_valid) {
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
    
    // Execute control laws based on current state and mode
    return control_law_->executeAll(current_state_, current_mode_);
}

// Check for failures and update health status
void FlightControlComputer::performHealthCheck() {
    // In a real implementation, we would:
    // 1. Check sensor data validity
    // 2. Monitor internal hardware status
    // 3. Run built-in tests
    // 4. Check if timing requirements are met
    // 5. Monitor subcomponent health
    
    // For this example, just check if the CPU utilization is below the threshold
    if (cpu_utilization_ > 70.0) {
        healthy_ = false;
    } else {
        healthy_ = true;
    }
}

} // namespace ap