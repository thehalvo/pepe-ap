#include "redundancy_manager.h"
#include "control_laws.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>

namespace ap {

FCCChannel::FCCChannel(int channel_id)
    : channel_id_(channel_id),
      status_(ChannelStatus::STANDBY) {
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "FCC Channel " + std::to_string(channel_id_) + " created");
}

StatusCode FCCChannel::initialize() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Initializing FCC Channel " + std::to_string(channel_id_));
    
    try {
        // Create control law manager for this channel
        control_law_manager_ = std::make_unique<ControlLawManager>();
        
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

ControlCommands FCCChannel::process(const SensorData& sensor_data, AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check channel status
    if (status_ != ChannelStatus::ACTIVE) {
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
        degradeHealth(10.0);
        return last_commands_;
    }

    // Execute control laws
    try {
        ControlCommands commands = control_law_manager_->executeAll(sensor_data.state, mode);
        
        // Validate commands
        if (!validateCommands(commands)) {
            AP_FCC_WARNING(FCCErrors::CHANNEL_COMMAND_VALIDATION_FAILED,
                          "Command validation failed on channel " + 
                          std::to_string(channel_id_));
            degradeHealth(10.0);
            return last_commands_;
        }
        
        // Update last commands
        last_commands_ = commands;
        
        // Calculate execution time
        auto end_time = std::chrono::steady_clock::now();
        last_cycle_time_ = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        // Improve health if processing was successful
        improveHealth(1.0);
        
        return commands;
    }
    catch (const std::exception& e) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_PROCESSING_FAILED,
                    "Exception during channel " + std::to_string(channel_id_) + 
                    " processing: " + e.what());
        degradeHealth(20.0);
        return last_commands_;
    }
}

ChannelStatus FCCChannel::getStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

void FCCChannel::setStatus(ChannelStatus status) {
    std::lock_guard<std::mutex> lock(mutex_);
    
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
    
    // Attitude reasonable range (-90 to 90 for pitch, -180 to 180 for roll and yaw)
    if (std::abs(state.attitude.pitch) > 90.0 || 
        std::abs(state.attitude.roll) > 180.0 || 
        std::abs(state.attitude.yaw) > 180.0) {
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

void FCCChannel::degradeHealth(double amount) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    health_percentage_ = std::max(0.0, health_percentage_ - amount);
    
    // If health drops below 50%, set to degraded state
    if (health_percentage_ < 50.0 && status_ == ChannelStatus::ACTIVE) {
        setStatus(ChannelStatus::DEGRADED);
    }
    
    // If health drops to 0, set to failed state
    if (health_percentage_ <= 0.0) {
        setStatus(ChannelStatus::FAILED);
    }
}

void FCCChannel::improveHealth(double amount) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    health_percentage_ = std::min(100.0, health_percentage_ + amount);
    
    // If health improves above 90% and currently degraded, switch back to active
    if (health_percentage_ > 90.0 && status_ == ChannelStatus::DEGRADED) {
        setStatus(ChannelStatus::ACTIVE);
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