#include "control_laws.h"
#include <chrono>
#include <cmath>
#include <iostream>

namespace ap {

PitchControlLaw::PitchControlLaw()
    : proportional_gain_(1.5),
      integral_gain_(0.1),
      derivative_gain_(0.5),
      target_altitude_(0.0),
      target_vertical_speed_(0.0),
      previous_error_(0.0),
      error_integral_(0.0),
      last_execution_time_(std::chrono::steady_clock::now()) {
}

ControlCommands PitchControlLaw::execute(const AircraftState& state, AutopilotMode mode) {
    // Calculate current time and delta time
    auto current_time = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(current_time - last_execution_time_).count();
    last_execution_time_ = current_time;
    
    // Limit dt to a reasonable value
    if (dt > 0.1) {
        dt = 0.1; // Cap at 100ms
    } else if (dt < 0.001) {
        dt = 0.001; // At least 1ms
    }
    
    // Initialize commands
    ControlCommands commands;
    
    // Calculate error based on the current mode
    double error = 0.0;
    double target_pitch = 0.0;
    
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD:
            // Calculate error from target altitude
            error = target_altitude_ - state.altitude;
            
            // Convert altitude error to pitch command
            // Positive error means we're below target altitude, so pitch up
            target_pitch = 0.1 * error; // Simple proportional control
            
            // Limit target pitch to a reasonable range
            target_pitch = std::max(-10.0, std::min(10.0, target_pitch));
            
            // Now calculate pitch error
            error = target_pitch - state.attitude.pitch;
            break;
            
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
            // For climb/descent, use vertical speed control
            // TODO: Implement vertical speed estimator
            double current_vertical_speed = 0.0; // This should be calculated from altitude change over time
            
            // Calculate error from target vertical speed
            error = target_vertical_speed_ - current_vertical_speed;
            
            // Convert vertical speed error to pitch command
            target_pitch = 0.05 * error; // Simple proportional control
            
            // Limit target pitch to a reasonable range
            if (mode == AutopilotMode::CLIMB) {
                target_pitch = std::max(0.0, std::min(15.0, target_pitch)); // Climb: 0 to 15 degrees
            } else {
                target_pitch = std::max(-10.0, std::min(0.0, target_pitch)); // Descent: -10 to 0 degrees
            }
            
            // Now calculate pitch error
            error = target_pitch - state.attitude.pitch;
            break;
            
        case AutopilotMode::APPROACH:
            // For approach, we use a fixed pitch or a glide slope
            target_pitch = -3.0; // 3 degrees down for standard ILS approach
            error = target_pitch - state.attitude.pitch;
            break;
            
        case AutopilotMode::GO_AROUND:
            // For go-around, we need positive pitch for climb
            target_pitch = 10.0; // 10 degrees up for go-around
            error = target_pitch - state.attitude.pitch;
            break;
            
        case AutopilotMode::HEADING_HOLD:
        case AutopilotMode::NONE:
        default:
            // For modes that don't control pitch, try to maintain level flight
            target_pitch = 0.0;
            error = target_pitch - state.attitude.pitch;
            break;
    }
    
    // Implement PID control
    // P-term
    double p_term = proportional_gain_ * error;
    
    // I-term (with anti-windup)
    error_integral_ += error * dt;
    error_integral_ = std::max(-10.0, std::min(10.0, error_integral_)); // Anti-windup
    double i_term = integral_gain_ * error_integral_;
    
    // D-term
    double error_derivative = (error - previous_error_) / dt;
    double d_term = derivative_gain_ * error_derivative;
    previous_error_ = error;
    
    // Calculate elevator command (negative for pitch up, positive for pitch down)
    commands.elevator = -(p_term + i_term + d_term);
    
    // Limit elevator command to valid range [-1.0, 1.0]
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    return commands;
}

void PitchControlLaw::reset() {
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    last_execution_time_ = std::chrono::steady_clock::now();
}

bool PitchControlLaw::isValid(const AircraftState& state) const {
    // Check if the aircraft state is valid for pitch control
    
    // In a real implementation, we would check for:
    // - Valid airspeed (not too slow, not too fast)
    // - Valid altitude (not too low)
    // - Valid attitude (not extreme pitch angles)
    // - Valid sensor data
    
    // For this example, just check for a few basic constraints
    if (state.airspeed < 60.0) {
        // Too slow for safe control
        return false;
    }
    
    if (std::abs(state.attitude.pitch) > 30.0) {
        // Pitch angle too extreme
        return false;
    }
    
    // All checks passed
    return true;
}

void PitchControlLaw::setTargetAltitude(Feet altitude) {
    target_altitude_ = altitude;
}

void PitchControlLaw::setTargetVerticalSpeed(double vertical_speed) {
    target_vertical_speed_ = vertical_speed;
}

} // namespace ap