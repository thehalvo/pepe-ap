#include "control_laws.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace ap {

ControlLawManager::ControlLawManager(const AircraftConfiguration& config)
    : aircraft_config_(std::make_shared<const AircraftConfiguration>(config)),
      pitch_control_law_(config),
      roll_control_law_(config),
      yaw_control_law_(config),
      current_phase_(FlightPhase::CRUISE),
      last_execution_time_(std::chrono::steady_clock::now()) {
    pitch_control_law_.setAircraftConfigurationShared(aircraft_config_);
    roll_control_law_.setAircraftConfigurationShared(aircraft_config_);
    yaw_control_law_.setAircraftConfigurationShared(aircraft_config_);
    
    // Initialize previous commands to neutral
    previous_commands_.elevator = 0.0;
    previous_commands_.aileron = 0.0;
    previous_commands_.rudder = 0.0;
    previous_commands_.throttle = 0.0;
}

ControlCommands ControlLawManager::executeAll(const AircraftState& state, AutopilotMode mode, 
                                             FlightPhase phase, double dt) {
    // Update current flight phase
    current_phase_ = phase;
    
    // Validate time delta
    if (dt <= 0.0 || dt > 0.1) {
        dt = 0.02; // Default to 50Hz
    }
    
    ControlCommands combined_commands;
    
    // Check validity of each control law
    bool pitch_valid = pitch_control_law_.isValid(state);
    bool roll_valid = roll_control_law_.isValid(state);
    bool yaw_valid = yaw_control_law_.isValid(state);
    
    // Execute pitch control law
    if (pitch_valid) {
        ControlCommands pitch_commands = pitch_control_law_.execute(state, mode, phase, dt);
        combined_commands.elevator = pitch_commands.elevator;
    } else {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                      "Pitch control law invalid - using neutral elevator");
        combined_commands.elevator = 0.0;
    }
    
    // Execute roll control law
    if (roll_valid) {
        ControlCommands roll_commands = roll_control_law_.execute(state, mode, phase, dt);
        combined_commands.aileron = roll_commands.aileron;
    } else {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                      "Roll control law invalid - using neutral aileron");
        combined_commands.aileron = 0.0;
    }
    
    // Execute yaw control law
    if (yaw_valid) {
        ControlCommands yaw_commands = yaw_control_law_.execute(state, mode, phase, dt);
        combined_commands.rudder = yaw_commands.rudder;
    } else {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                      "Yaw control law invalid - using neutral rudder");
        combined_commands.rudder = 0.0;
    }
    
    // Throttle is typically not controlled by the basic autopilot in this implementation
    // It would be handled by autothrottle system or manual pilot control
    combined_commands.throttle = 0.0;
    
    // Apply cross-channel coordination
    applyCrossChannelCoordination(combined_commands, state, phase);
    
    // Validate final commands
    combined_commands = validateCommands(combined_commands, state);
    
    // Store previous commands
    previous_commands_ = combined_commands;
    last_execution_time_ = std::chrono::steady_clock::now();
    
    return combined_commands;
}

void ControlLawManager::resetAll() {
    pitch_control_law_.reset();
    roll_control_law_.reset();
    yaw_control_law_.reset();
    
    // Reset internal state
    previous_commands_.elevator = 0.0;
    previous_commands_.aileron = 0.0;
    previous_commands_.rudder = 0.0;
    previous_commands_.throttle = 0.0;
    
    last_execution_time_ = std::chrono::steady_clock::now();
}

void ControlLawManager::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
    
    // Propagate to individual control laws
    pitch_control_law_.setFEP(fep);
    roll_control_law_.setFEP(fep);
    yaw_control_law_.setFEP(fep);
}

void ControlLawManager::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
    
    // Propagate to individual control laws
    pitch_control_law_.setSPS(sps);
    roll_control_law_.setSPS(sps);
    yaw_control_law_.setSPS(sps);
}

void ControlLawManager::setFlightPhase(FlightPhase phase) {
    current_phase_ = phase;
}

FlightPhase ControlLawManager::getFlightPhase() const {
    return current_phase_;
}

FlightPhase ControlLawManager::determineFlightPhase(const AircraftState& state, 
                                                   AutopilotMode mode) const {
    // Automatic flight phase detection based on aircraft state and mode
    
    // Check altitude and vertical speed for phase determination
    double altitude_agl = state.altitude; // Would need ground elevation for true AGL
    double vertical_speed = 0.0; // Would be calculated from altitude rate
    
    // Takeoff phase detection
    if (altitude_agl < 1000.0 && vertical_speed > 300.0) {
        return FlightPhase::TAKEOFF;
    }
    
    // Landing phase detection
    if (altitude_agl < 500.0 && vertical_speed < -200.0 && mode == AutopilotMode::APPROACH) {
        return FlightPhase::LANDING;
    }
    
    // Approach phase detection
    if (altitude_agl < 3000.0 && mode == AutopilotMode::APPROACH) {
        return FlightPhase::APPROACH;
    }
    
    // Go-around phase detection
    if (mode == AutopilotMode::GO_AROUND) {
        return FlightPhase::GO_AROUND;
    }
    
    // Climb phase detection
    if (vertical_speed > 500.0 && mode == AutopilotMode::CLIMB) {
        return FlightPhase::CLIMB;
    }
    
    // Descent phase detection
    if (vertical_speed < -300.0 && mode == AutopilotMode::DESCENT) {
        return FlightPhase::DESCENT;
    }
    
    // Default to cruise for level flight or unknown conditions
    return FlightPhase::CRUISE;
}

PitchControlLaw& ControlLawManager::getPitchControlLaw() {
    return pitch_control_law_;
}

RollControlLaw& ControlLawManager::getRollControlLaw() {
    return roll_control_law_;
}

YawControlLaw& ControlLawManager::getYawControlLaw() {
    return yaw_control_law_;
}

ControlCommands ControlLawManager::validateCommands(const ControlCommands& commands, 
                                                   const AircraftState& state) {
    ControlCommands validated_commands = commands;
    
    // Check for NaN or infinite values
    if (!std::isfinite(validated_commands.elevator)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Invalid elevator command detected");
        validated_commands.elevator = 0.0;
    }
    
    if (!std::isfinite(validated_commands.aileron)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Invalid aileron command detected");
        validated_commands.aileron = 0.0;
    }
    
    if (!std::isfinite(validated_commands.rudder)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Invalid rudder command detected");
        validated_commands.rudder = 0.0;
    }
    
    // Apply hard limits
    validated_commands.elevator = std::max(-1.0, std::min(1.0, validated_commands.elevator));
    validated_commands.aileron = std::max(-1.0, std::min(1.0, validated_commands.aileron));
    validated_commands.rudder = std::max(-1.0, std::min(1.0, validated_commands.rudder));
    validated_commands.throttle = std::max(0.0, std::min(1.0, validated_commands.throttle));
    
    // Check for saturation
    if (checkSaturation(validated_commands)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Control surface saturation detected");
    }
    
    // Apply additional safety checks based on flight conditions
    if (state.airspeed < aircraft_config_->stall_speed * 1.1) {
        // Near stall - limit pitch up commands
        if (validated_commands.elevator < -0.5) {
            validated_commands.elevator = -0.5;
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                          "Limiting pitch up command near stall speed");
        }
    }
    
    if (state.airspeed > aircraft_config_->max_speed * 0.9) {
        // Near overspeed - limit pitch down commands
        if (validated_commands.elevator > 0.5) {
            validated_commands.elevator = 0.5;
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                          "Limiting pitch down command near maximum speed");
        }
    }
    
    return validated_commands;
}

void ControlLawManager::applyCrossChannelCoordination(ControlCommands& commands, 
                                                     const AircraftState& state, 
                                                     FlightPhase phase) {
    // Cross-channel coordination to improve handling characteristics
    
    // Pitch-Roll coordination: Reduce bank angle limits during aggressive pitch maneuvers
    if (std::abs(commands.elevator) > 0.7) {
        double pitch_factor = 1.0 - 0.3 * std::abs(commands.elevator);
        commands.aileron *= pitch_factor;
    }
    
    // Roll-Yaw coordination: Additional coordination for specific phases
    if (phase == FlightPhase::APPROACH || phase == FlightPhase::LANDING) {
        // Enhanced coordination for precision flight
        if (std::abs(commands.aileron) > 0.3) {
            double additional_rudder = 0.2 * commands.aileron;
            commands.rudder += additional_rudder;
            
            // Ensure rudder doesn't exceed limits
            commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
        }
    }
    
    // Pitch-Yaw coordination: Reduce yaw authority during extreme pitch attitudes
    if (std::abs(state.attitude.pitch) > 20.0) {
        double pitch_attitude_factor = 1.0 - 0.2 * (std::abs(state.attitude.pitch) - 20.0) / 10.0;
        pitch_attitude_factor = std::max(0.5, pitch_attitude_factor);
        commands.rudder *= pitch_attitude_factor;
    }
    
    // Speed-dependent coordination adjustments
    if (state.airspeed < aircraft_config_->stall_speed * 1.5) {
        // Reduce control authority at low speeds
        double speed_factor = state.airspeed / (aircraft_config_->stall_speed * 1.5);
        speed_factor = std::max(0.6, speed_factor);
        
        commands.elevator *= speed_factor;
        commands.aileron *= speed_factor;
        commands.rudder *= speed_factor;
    }
}

bool ControlLawManager::checkSaturation(const ControlCommands& commands) const {
    const double saturation_threshold = 0.95;
    
    return (std::abs(commands.elevator) > saturation_threshold ||
            std::abs(commands.aileron) > saturation_threshold ||
            std::abs(commands.rudder) > saturation_threshold);
}

} // namespace ap
