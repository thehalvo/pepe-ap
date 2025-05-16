#include "control_laws.h"
#include <iostream>
#include <limits>

namespace ap {

ControlLawManager::ControlLawManager()
    : pitch_control_law_(std::make_unique<PitchControlLaw>()),
      roll_control_law_(std::make_unique<RollControlLaw>()),
      yaw_control_law_(std::make_unique<YawControlLaw>()) {
}

ControlCommands ControlLawManager::executeAll(const AircraftState& state, AutopilotMode mode) {
    // Check validity of the aircraft state
    bool pitch_valid = pitch_control_law_->isValid(state);
    bool roll_valid = roll_control_law_->isValid(state);
    bool yaw_valid = yaw_control_law_->isValid(state);
    
    // Execute each control law to get individual commands
    ControlCommands pitch_commands;
    ControlCommands roll_commands;
    ControlCommands yaw_commands;
    
    // Reset commands
    ControlCommands combined_commands;
    
    // Execute pitch control law if valid
    if (pitch_valid) {
        pitch_commands = pitch_control_law_->execute(state, mode);
        combined_commands.elevator = pitch_commands.elevator;
    } else {
        // Log warning about invalid pitch control law
        std::cerr << "Warning: Pitch control law invalid for current state\n";
        combined_commands.elevator = 0.0; // Neutral elevator
    }
    
    // Execute roll control law if valid
    if (roll_valid) {
        roll_commands = roll_control_law_->execute(state, mode);
        combined_commands.aileron = roll_commands.aileron;
    } else {
        // Log warning about invalid roll control law
        std::cerr << "Warning: Roll control law invalid for current state\n";
        combined_commands.aileron = 0.0; // Neutral aileron
    }
    
    // Execute yaw control law if valid
    if (yaw_valid) {
        yaw_commands = yaw_control_law_->execute(state, mode);
        combined_commands.rudder = yaw_commands.rudder;
    } else {
        // Log warning about invalid yaw control law
        std::cerr << "Warning: Yaw control law invalid for current state\n";
        combined_commands.rudder = 0.0; // Neutral rudder
    }
    
    // For now, throttle is not controlled by the autopilot
    combined_commands.throttle = 0.0;
    
    return combined_commands;
}

void ControlLawManager::resetAll() {
    pitch_control_law_->reset();
    roll_control_law_->reset();
    yaw_control_law_->reset();
}

PitchControlLaw& ControlLawManager::getPitchControlLaw() {
    return *pitch_control_law_;
}

RollControlLaw& ControlLawManager::getRollControlLaw() {
    return *roll_control_law_;
}

YawControlLaw& ControlLawManager::getYawControlLaw() {
    return *yaw_control_law_;
}

} // namespace ap