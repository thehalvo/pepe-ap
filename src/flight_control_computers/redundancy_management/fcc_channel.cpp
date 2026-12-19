#include "redundancy_manager.h"
#include "control_laws.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace ap {

FCCChannel::FCCChannel(int channel_id)
    : FCCChannel(channel_id, AircraftConfiguration{}) {
}

FCCChannel::FCCChannel(int channel_id, const AircraftConfiguration& config)
    : FCCChannel(channel_id,
                 std::make_shared<const AircraftConfiguration>(config),
                 FCCPhysicalChannelConfiguration{}) {
}

FCCChannel::FCCChannel(int channel_id,
                       const AircraftConfiguration& config,
                       const FCCPhysicalChannelConfiguration& physical_config)
    : FCCChannel(channel_id,
                 std::make_shared<const AircraftConfiguration>(config),
                 physical_config) {
}

FCCChannel::FCCChannel(
    int channel_id,
    std::shared_ptr<const AircraftConfiguration> config)
    : FCCChannel(channel_id, std::move(config), FCCPhysicalChannelConfiguration{}) {
}

FCCChannel::FCCChannel(
    int channel_id,
    std::shared_ptr<const AircraftConfiguration> config,
    const FCCPhysicalChannelConfiguration& physical_config)
    : channel_id_(channel_id),
      status_(ChannelStatus::STANDBY),
      aircraft_config_(std::move(config)),
      physical_config_(physical_config) {

    if (!aircraft_config_) {
        throw std::invalid_argument("FCC channel configuration is required");
    }

    if (physical_config_.channel_id < 0) {
        physical_config_.channel_id = channel_id_;
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "FCC Channel " + std::to_string(channel_id_) + " created");
}

StatusCode FCCChannel::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Initializing FCC Channel " + std::to_string(channel_id_));
    
    try {
        // Keep selected targets when restoring a channel, but discard its old controller state.
        if (!control_law_manager_) {
            control_law_manager_storage_ =
                std::make_unique<FCCProtectedObjectMemory<ControlLawManager>>(aircraft_config_);
            control_law_manager_ = &control_law_manager_storage_->value;
        }
        control_law_manager_->resetAll();
        
        // Initialize channel health metrics
        health_percentage_ = 100.0;
        last_cycle_time_ = 0.0;
        last_sensor_data_ = SensorData{};
        last_input_sequence_ = 0;
        has_sensor_snapshot_ = false;
        has_target_airspeed_ = false;
        pitch_integrator_accum_ = 0.0;
        roll_integrator_accum_ = 0.0;
        altitude_integrator_accum_ = 0.0;
        active_mode_ = AutopilotMode::NONE;
        previous_mode_ = AutopilotMode::NONE;
        cross_channel_data_ = CrossChannelData{};
        cross_channel_data_.valid = false;
        setStatusUnlocked(ChannelStatus::ACTIVE);

        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "FCC Channel " + std::to_string(channel_id_) + " initialized successfully");
        return StatusCode::OK;
    }
    catch (const std::exception& e) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_INITIALIZATION_FAILED,
                    "Failed to initialize FCC Channel " + std::to_string(channel_id_) + 
                    ": " + e.what());
        setStatusUnlocked(ChannelStatus::FAILED);
        return StatusCode::ERROR_GENERAL;
    }
}

void FCCChannel::setAircraftConfiguration(const AircraftConfiguration& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    aircraft_config_ = std::make_shared<const AircraftConfiguration>(config);
    if (control_law_manager_) {
        control_law_manager_->setAircraftConfigurationShared(aircraft_config_);
    }
}

void FCCChannel::setAircraftConfigurationShared(
    std::shared_ptr<const AircraftConfiguration> config) {
    if (!config) return;
    std::lock_guard<std::mutex> lock(mutex_);
    aircraft_config_ = std::move(config);
    if (control_law_manager_) {
        control_law_manager_->setAircraftConfigurationShared(aircraft_config_);
    }
}

AircraftConfiguration FCCChannel::getAircraftConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return *aircraft_config_;
}

std::pair<const void*, size_t> FCCChannel::getControlLawStorageRange() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!control_law_manager_storage_) return {nullptr, 0};
    return {control_law_manager_storage_.get(),
            sizeof(*control_law_manager_storage_)};
}

ControlCommands FCCChannel::process(const SensorData& sensor_data, AutopilotMode mode) {
    return process(sensor_data, mode, FMSGuidanceTargets{});
}

ControlCommands FCCChannel::process(const SensorData& sensor_data,
                                     AutopilotMode mode,
                                     const FMSGuidanceTargets& guidance) {
    return process(sensor_data, mode, guidance, 0);
}

ControlCommands FCCChannel::process(const SensorData& sensor_data,
                                     AutopilotMode mode,
                                     const FMSGuidanceTargets& guidance,
                                     uint64_t input_sequence) {
    std::lock_guard<std::mutex> lock(mutex_);
    // A failed computation must never cast the previous cycle's vote.
    cross_channel_data_ = CrossChannelData{};
    cross_channel_data_.input_sequence = input_sequence;
    cross_channel_data_.valid = false;
    
    // Check channel status
    if (status_ != ChannelStatus::ACTIVE && status_ != ChannelStatus::DEGRADED) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Skipping processing on inactive channel " + 
                      std::to_string(channel_id_));
        return ControlCommands{};
    }

    SensorData channel_sensor_data = sensor_data;
    last_sensor_data_ = channel_sensor_data;
    last_input_sequence_ = input_sequence;
    has_sensor_snapshot_ = true;

    // Record start time
    auto start_time = std::chrono::steady_clock::now();

    // Validate sensor data
    if (!validateSensorData(channel_sensor_data)) {
        AP_FCC_WARNING(FCCErrors::CHANNEL_SENSOR_VALIDATION_FAILED,
                      "Sensor validation failed on channel " + 
                      std::to_string(channel_id_));
        return ControlCommands{};
    }

    // Execute control laws
    try {
        control_law_manager_->setFMSGuidance(guidance);
        Degrees bank = 0.0;
        if (mode == AutopilotMode::DESCENT && guidance.lateral_mode == AutopilotMode::NONE &&
            !guidance.lateral_valid && std::isfinite(guidance.emergency_descent_bank_deg)) {
            const double maximum = emergencyDescentBankLimit(*aircraft_config_);
            bank = std::clamp(guidance.emergency_descent_bank_deg, -maximum, maximum);
        }
        control_law_manager_->getRollControlLaw().setTargetBankAngle(bank);
        previous_mode_ = active_mode_;
        active_mode_ = mode;
        if (guidance.vertical_valid) {
            target_altitude_ = guidance.target_altitude_ft;
            target_vertical_speed_ = guidance.target_vertical_speed_fpm;
            has_target_altitude_ = true;
        }
        if (guidance.lateral_valid) {
            target_heading_ = guidance.target_heading_deg;
        }
        if (std::isfinite(guidance.target_airspeed_kts) && guidance.target_airspeed_kts > 0.0) {
            target_airspeed_ = guidance.target_airspeed_kts;
            has_target_airspeed_ = true;
        }

        ControlLawFlightPhase phase = control_law_manager_->determineFlightPhase(channel_sensor_data.state, mode);
        double dt = 0.02;
        ControlCommands commands = control_law_manager_->executeAll(
            channel_sensor_data.state, mode, phase, dt, guidance);
        
        // Validate commands
        if (!validateCommands(commands)) {
            AP_FCC_WARNING(FCCErrors::CHANNEL_COMMAND_VALIDATION_FAILED,
                          "Command validation failed on channel " + 
                          std::to_string(channel_id_));
            degradeHealthUnlocked(10.0);
            return ControlCommands{};
        }
        
        // Calculate execution time
        auto end_time = std::chrono::steady_clock::now();
        last_cycle_time_ = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        // Update cross-channel data for comparison
        updateCrossChannelData(channel_sensor_data, commands, start_time, end_time);
        
        // Improve health if processing was successful
        improveHealthUnlocked(1.0);
        
        return commands;
    }
    catch (const std::exception& e) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_PROCESSING_FAILED,
                    "Exception during channel " + std::to_string(channel_id_) + 
                    " processing: " + e.what());
        degradeHealthUnlocked(20.0);
        return ControlCommands{};
    }
}

void FCCChannel::setTargets(Feet altitude, Degrees heading, double vertical_speed) {
    std::lock_guard<std::mutex> lock(mutex_);

    target_altitude_ = altitude;
    target_heading_ = heading;
    target_vertical_speed_ = vertical_speed;
    has_target_altitude_ = true;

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
        if (status_ == ChannelStatus::FAILED || status_ == ChannelStatus::STANDBY) {
            cross_channel_data_ = CrossChannelData{};
            cross_channel_data_.valid = false;
            has_sensor_snapshot_ = false;
        }
    }
}

int FCCChannel::getChannelId() const {
    return channel_id_;
}

FCCPhysicalChannelConfiguration FCCChannel::getPhysicalConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return physical_config_;
}

bool FCCChannel::getLastSensorData(SensorData& sensor_data,
                                   uint64_t& input_sequence) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!has_sensor_snapshot_) {
        return false;
    }

    sensor_data = last_sensor_data_;
    input_sequence = last_input_sequence_;
    return true;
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
        !sensor_data.attitude_valid || !sensor_data.aoa_valid ||
        !sensor_data.rates_valid) {
        return false;
    }
    
    // Check reasonable ranges for key parameters
    const auto& state = sensor_data.state;

    if (!std::isfinite(state.airspeed) || !std::isfinite(state.altitude) ||
        !std::isfinite(state.angle_of_attack) ||
        !std::isfinite(state.attitude.pitch) ||
        !std::isfinite(state.attitude.roll) ||
        !std::isfinite(state.attitude.yaw) ||
        !std::isfinite(state.pitch_rate) ||
        !std::isfinite(state.roll_rate) ||
        !std::isfinite(state.yaw_rate)) {
        return false;
    }
    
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
    if (!commands.valid) {
        return false;
    }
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
    cross_channel_data_.input_sequence = last_input_sequence_;
    
    // Calculate and store error signals (simplified for demonstration)
    // In real implementation, these would come from the control law manager
    const auto& state = sensor_data.state;
    
    if (!has_target_altitude_) {
        target_altitude_ = state.altitude;
        has_target_altitude_ = true;
    }
    if (!has_target_airspeed_) {
        target_airspeed_ = state.airspeed;
        has_target_airspeed_ = true;
    }

    auto& mode_data = cross_channel_data_.mode_commands;
    mode_data.active_mode = active_mode_;
    mode_data.previous_mode = previous_mode_;
    mode_data.mode_transition_in_progress = active_mode_ != previous_mode_;
    mode_data.mode_command_sequence = static_cast<uint32_t>(last_input_sequence_);
    mode_data.target_heading_deg = target_heading_;
    mode_data.target_altitude_ft = target_altitude_;
    mode_data.target_vertical_speed_fpm = target_vertical_speed_;
    mode_data.target_airspeed_kts = target_airspeed_;
    mode_data.mode_data_valid = true;

    cross_channel_data_.pitch_error = commands.pitch_angle_command - state.attitude.pitch;
    
    // Roll error uses the channel target heading
    cross_channel_data_.roll_error = target_heading_ - state.attitude.yaw;
    
    // Yaw error (simplified example - assumes no yaw target)
    cross_channel_data_.yaw_error = 0.0;
    
    // Altitude error uses the channel target
    cross_channel_data_.altitude_error = target_altitude_ - state.altitude;
    
    // Airspeed error uses the channel reference captured from its own input
    cross_channel_data_.airspeed_error = target_airspeed_ - state.airspeed;
    
    const double dt = 0.02;

    pitch_integrator_accum_ += cross_channel_data_.pitch_error * dt;
    roll_integrator_accum_ += cross_channel_data_.roll_error * dt;
    altitude_integrator_accum_ += cross_channel_data_.altitude_error * dt;
    
    // Apply integrator limits to prevent windup
    const double integrator_limit = 10.0;
    cross_channel_data_.integrator_pitch = std::max(-integrator_limit,
        std::min(integrator_limit, pitch_integrator_accum_));
    cross_channel_data_.integrator_roll = std::max(-integrator_limit,
        std::min(integrator_limit, roll_integrator_accum_));
    cross_channel_data_.integrator_altitude = std::max(-integrator_limit,
        std::min(integrator_limit, altitude_integrator_accum_));
    
    // Store processing metrics
    cross_channel_data_.computation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Calculate CPU load (simplified - in real implementation would use system calls)
    // For demonstration, base it on computation time vs target cycle time
    const double target_cycle_time_ms = 20.0;  // 20ms target cycle
    cross_channel_data_.cpu_load = (cross_channel_data_.computation_time / target_cycle_time_ms) * 100.0;
    
    // Update timestamp
    cross_channel_data_.timestamp = end_time;
    cross_channel_data_.valid = true;
    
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
