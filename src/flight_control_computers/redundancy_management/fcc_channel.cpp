#include "redundancy_manager.h"
#include "control_laws.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>

namespace ap {

FCCChannel::FCCChannel(int channel_id)
    : FCCChannel(channel_id, AircraftConfiguration{}) {
}

FCCChannel::FCCChannel(int channel_id, const AircraftConfiguration& config)
    : channel_id_(channel_id),
      status_(ChannelStatus::STANDBY),
      aircraft_config_(config) {
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "FCC Channel " + std::to_string(channel_id_) + " created");
}

StatusCode FCCChannel::initialize() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Initializing FCC Channel " + std::to_string(channel_id_));
    
    try {
        control_law_manager_ = std::make_unique<ControlLawManager>(aircraft_config_);
        
        // Reset all control laws
        control_law_manager_->resetAll();
        
        // Set channel to active state
        setStatus(ChannelStatus::ACTIVE);
        
        // Initialize channel health metrics
        health_percentage_ = 100.0;
        last_cycle_time_ = 0.0;

        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "FCC Channel " + std::to_string(channel_id_) + " initialized successfully");
        return StatusCode::OK;
    }
    catch (const std::exception& e) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_INITIALIZATION_FAILED,
                    "Failed to initialize FCC Channel " + std::to_string(channel_id_) + 
                    ": " + e.what());
        setStatus(ChannelStatus::FAILED);
        return StatusCode::ERROR_GENERAL;
    }
}

void FCCChannel::setAircraftConfiguration(const AircraftConfiguration& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    aircraft_config_ = config;
    if (control_law_manager_) {
        control_law_manager_->setAircraftConfiguration(config);
    }
}

AircraftConfiguration FCCChannel::getAircraftConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return aircraft_config_;
}

ControlCommands FCCChannel::process(const SensorData& sensor_data, AutopilotMode mode) {
    return process(sensor_data, mode, FMSGuidanceTargets{});
}

ControlCommands FCCChannel::process(const SensorData& sensor_data,
                                     AutopilotMode mode,
                                     const FMSGuidanceTargets& guidance) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check channel status
    if (status_ != ChannelStatus::ACTIVE && status_ != ChannelStatus::DEGRADED) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Skipping processing on inactive channel " + 
                      std::to_string(channel_id_));
        return ControlCommands{};
    }
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();

    // Validate sensor data
    if (!validateSensorData(sensor_data)) {
        AP_FCC_WARNING(FCCErrors::CHANNEL_SENSOR_VALIDATION_FAILED,
                      "Sensor validation failed on channel " + 
                      std::to_string(channel_id_));
        return last_commands_;
    }

    // Execute control laws
    try {
        control_law_manager_->setFMSGuidance(guidance);
        ControlLawFlightPhase phase = control_law_manager_->determineFlightPhase(sensor_data.state, mode);
        double dt = 0.02;
        ControlCommands commands = control_law_manager_->executeAll(sensor_data.state, mode, phase, dt);
        
        // Validate commands
        if (!validateCommands(commands)) {
            AP_FCC_WARNING(FCCErrors::CHANNEL_COMMAND_VALIDATION_FAILED,
                          "Command validation failed on channel " + 
                          std::to_string(channel_id_));
            degradeHealthUnlocked(10.0);
            return last_commands_;
        }
        
        // Update last commands
        last_commands_ = commands;
        
        // Calculate execution time
        auto end_time = std::chrono::steady_clock::now();
        last_cycle_time_ = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        // Update cross-channel data for comparison
        updateCrossChannelData(sensor_data, commands, start_time, end_time);
        
        // Improve health if processing was successful
        improveHealthUnlocked(1.0);
        
        return commands;
    }
    catch (const std::exception& e) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_PROCESSING_FAILED,
                    "Exception during channel " + std::to_string(channel_id_) + 
                    " processing: " + e.what());
        degradeHealthUnlocked(20.0);
        return last_commands_;
    }
}

void FCCChannel::setTargets(Feet altitude, Degrees heading, double vertical_speed) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!control_law_manager_) {
        return;
    }

    control_law_manager_->getPitchControlLaw().setTargetAltitude(altitude);
    control_law_manager_->getPitchControlLaw().setTargetVerticalSpeed(vertical_speed);
    control_law_manager_->getRollControlLaw().setTargetHeading(heading);
}

ChannelStatus FCCChannel::getStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

void FCCChannel::setStatus(ChannelStatus status) {
    std::lock_guard<std::mutex> lock(mutex_);
    setStatusUnlocked(status);
}

void FCCChannel::setStatusUnlocked(ChannelStatus status) {
    // Only log if status is changing
    if (status_ != status) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "FCC Channel " + std::to_string(channel_id_) + 
                   " status changed: " + channelStatusToString(status_ ) + 
                   " -> " + channelStatusToString(status));
        status_ = status;
    }
}

int FCCChannel::getChannelId() const {
    return channel_id_;
}

double FCCChannel::getHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return health_percentage_;
}

Milliseconds FCCChannel::getLastCycleTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_cycle_time_;
}

bool FCCChannel::validateSensorData(const SensorData& sensor_data) {
    // Check validity flags
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || 
        !sensor_data.attitude_valid || !sensor_data.rates_valid) {
        return false;
    }
    
    // Check reasonable ranges for key parameters
    const auto& state = sensor_data.state;
    
    // Airspeed reasonable range (20-600 knots)
    if (state.airspeed < 20.0 || state.airspeed > 600.0) {
        return false;
    }
    
    // Altitude reasonable range (-1000 to 50000 feet)
    if (state.altitude < -1000.0 || state.altitude > 50000.0) {
        return false;
    }
    
    // Attitude reasonable range with yaw represented as a heading
    if (std::abs(state.attitude.pitch) > 90.0 || 
        std::abs(state.attitude.roll) > 180.0 || 
        std::abs(state.attitude.yaw) > 360.0) {
        return false;
    }
    
    // Rate limits (100 deg/sec for all rates)
    if (std::abs(state.pitch_rate) > 100.0 || 
        std::abs(state.roll_rate) > 100.0 || 
        std::abs(state.yaw_rate) > 100.0) {
        return false;
    }
    
    return true;
}

bool FCCChannel::validateCommands(const ControlCommands& commands) {
    // Check control surface deflection limits
    if (std::abs(commands.elevator) > 1.0 || 
        std::abs(commands.aileron) > 1.0 || 
        std::abs(commands.rudder) > 1.0) {
        return false;
    }
    
    // Check throttle limits (0.0 to 1.0)
    if (commands.throttle < 0.0 || commands.throttle > 1.0) {
        return false;
    }
    
    // Check for NaN or infinity values
    if (std::isnan(commands.elevator) || std::isinf(commands.elevator) ||
        std::isnan(commands.aileron) || std::isinf(commands.aileron) ||
        std::isnan(commands.rudder) || std::isinf(commands.rudder) ||
        std::isnan(commands.throttle) || std::isinf(commands.throttle)) {
        return false;
    }
    
    return true;
}

CrossChannelData FCCChannel::getCrossChannelData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return cross_channel_data_;
}

void FCCChannel::setCrossChannelData(const CrossChannelData& data) {
    std::lock_guard<std::mutex> lock(mutex_);
    cross_channel_data_ = data;
}

void FCCChannel::updateCrossChannelData(const SensorData& sensor_data, 
                                       const ControlCommands& commands,
                                       const std::chrono::steady_clock::time_point& start_time,
                                       const std::chrono::steady_clock::time_point& end_time) {
    
    // Store control commands
    cross_channel_data_.commands = commands;
    
    // Calculate and store error signals (simplified for demonstration)
    // In real implementation, these would come from the control law manager
    const auto& state = sensor_data.state;
    
    // Pitch error (simplified example - assumes level flight target)
    cross_channel_data_.pitch_error = 0.0 - state.attitude.pitch;  // Target 0 degrees
    
    // Roll error (simplified example - assumes wings level target)
    cross_channel_data_.roll_error = 0.0 - state.attitude.roll;    // Target 0 degrees
    
    // Yaw error (simplified example - assumes no yaw target)
    cross_channel_data_.yaw_error = 0.0;
    
    // Altitude error (simplified example - assumes current altitude target)
    static double target_altitude = state.altitude;  // Static for demo
    cross_channel_data_.altitude_error = target_altitude - state.altitude;
    
    // Airspeed error (simplified example - assumes current airspeed target)
    static double target_airspeed = state.airspeed;  // Static for demo
    cross_channel_data_.airspeed_error = target_airspeed - state.airspeed;
    
    // Store integrator states (simplified - would normally come from control laws)
    // For demonstration, use accumulated error over time
    static double pitch_integrator_accum = 0.0;
    static double roll_integrator_accum = 0.0;
    static double altitude_integrator_accum = 0.0;
    
    // Simple integration (real implementation would be in control laws)
    double dt = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count() / 1000.0;  // Convert to seconds
    
    pitch_integrator_accum += cross_channel_data_.pitch_error * dt;
    roll_integrator_accum += cross_channel_data_.roll_error * dt;
    altitude_integrator_accum += cross_channel_data_.altitude_error * dt;
    
    // Apply integrator limits to prevent windup
    const double integrator_limit = 10.0;
    cross_channel_data_.integrator_pitch = std::max(-integrator_limit, 
        std::min(integrator_limit, pitch_integrator_accum));
    cross_channel_data_.integrator_roll = std::max(-integrator_limit,
        std::min(integrator_limit, roll_integrator_accum));
    cross_channel_data_.integrator_altitude = std::max(-integrator_limit,
        std::min(integrator_limit, altitude_integrator_accum));
    
    // Store processing metrics
    cross_channel_data_.computation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Calculate CPU load (simplified - in real implementation would use system calls)
    // For demonstration, base it on computation time vs target cycle time
    const double target_cycle_time_ms = 20.0;  // 20ms target cycle
    cross_channel_data_.cpu_load = (cross_channel_data_.computation_time / target_cycle_time_ms) * 100.0;
    
    // Update timestamp
    cross_channel_data_.timestamp = end_time;
    
    AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                "Channel " + std::to_string(channel_id_) + 
                " cross-channel data updated: comp_time=" + 
                std::to_string(cross_channel_data_.computation_time) + "ms, cpu_load=" +
                std::to_string(cross_channel_data_.cpu_load) + "%");
}

void FCCChannel::degradeHealth(double amount) {
    std::lock_guard<std::mutex> lock(mutex_);
    degradeHealthUnlocked(amount);
}

void FCCChannel::degradeHealthUnlocked(double amount) {
    health_percentage_ = std::max(0.0, health_percentage_ - amount);
    
    // If health drops below 50%, set to degraded state
    if (health_percentage_ < 50.0 && status_ == ChannelStatus::ACTIVE) {
        setStatusUnlocked(ChannelStatus::DEGRADED);
    }
    
    // If health drops to 0, set to failed state
    if (health_percentage_ <= 0.0) {
        setStatusUnlocked(ChannelStatus::FAILED);
    }
}

void FCCChannel::improveHealth(double amount) {
    std::lock_guard<std::mutex> lock(mutex_);
    improveHealthUnlocked(amount);
}

void FCCChannel::improveHealthUnlocked(double amount) {
    health_percentage_ = std::min(100.0, health_percentage_ + amount);
    
    // If health improves above 90% and currently degraded, switch back to active
    if (health_percentage_ > 90.0 && status_ == ChannelStatus::DEGRADED) {
        setStatusUnlocked(ChannelStatus::ACTIVE);
    }
}

std::string FCCChannel::channelStatusToString(ChannelStatus status) const {
    switch (status) {
        case ChannelStatus::ACTIVE:
            return "ACTIVE";
        case ChannelStatus::STANDBY:
            return "STANDBY";
        case ChannelStatus::FAILED:
            return "FAILED";
        case ChannelStatus::DEGRADED:
            return "DEGRADED";
        default:
            return "UNKNOWN";
    }
}

} // namespace ap
