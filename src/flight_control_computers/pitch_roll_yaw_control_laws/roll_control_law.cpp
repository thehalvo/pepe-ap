#include "control_laws.h"
#include <chrono>
#include <cmath>
#include <iostream>

namespace ap {

RollControlLaw::RollControlLaw()
    : proportional_gain_(2.0),
      integral_gain_(0.1),
      derivative_gain_(0.5),
      target_heading_(0.0),
      target_bank_angle_(0.0),
      previous_error_(0.0),
      error_integral_(0.0),
      last_execution_time_(std::chrono::steady_clock::now()) {
}

ControlCommands RollControlLaw::execute(const AircraftState& state, AutopilotMode mode) {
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
    double target_roll = 0.0;
    
    switch (mode) {
        case AutopilotMode::HEADING_HOLD:
            // Calculate heading error (handling wrap-around at 360 degrees)
            double heading_error = target_heading_ - state.attitude.yaw;
            
            // Normalize to [-180, 180] range
            if (heading_error > 180.0) {
                heading_error -= 360.0;
            } else if (heading_error < -180.0) {
                heading_error += 360.0;
            }
            
            // Convert heading error to bank angle command
            // Positive heading error means we need to turn right (positive bank)
            target_roll = 0.5 * heading_error; // Simple proportional control
            
            // Limit bank angle to a reasonable range
            target_roll = std::max(-25.0, std::min(25.0, target_roll));
            
            // Now calculate roll error
            error = target_roll - state.attitude.roll;
            break;
            
        case AutopilotMode::APPROACH:
            // For approach, we may need more gentle bank angles
            // Calculate heading error (handling wrap-around at 360 degrees)
            heading_error = target_heading_ - state.attitude.yaw;
            
            // Normalize to [-180, 180] range
            if (heading_error > 180.0) {
                heading_error -= 360.0;
            } else if (heading_error < -180.0) {
                heading_error += 360.0;
            }
            
            // Convert heading error to bank angle command with more gentle response
            target_roll = 0.3 * heading_error;
            
            // Limit bank angle to a smaller range for approach
            target_roll = std::max(-15.0, std::min(15.0, target_roll));
            
            // Now calculate roll error
            error = target_roll - state.attitude.roll;
            break;
            
        case AutopilotMode::GO_AROUND:
            // For go-around, initially we want wings level
            target_roll = 0.0;
            error = target_roll - state.attitude.roll;
            break;
            
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
            // For altitude-oriented modes, use target bank angle directly
            target_roll = target_bank_angle_;
            error = target_roll - state.attitude.roll;
            break;
            
        case AutopilotMode::NONE:
        default:
            // For modes that don't control roll, try to maintain wings level
            target_roll = 0.0;
            error = target_roll - state.attitude.roll;
            break;
    }
    
    // Implement PID control
    // P-term
    double p_term = proportional_gain_ * error;
    
    // I-term (with anti-windup)
    error_integral_ += error * dt;
    error_integral_ = std::max(-5.0, std::min(5.0, error_integral_)); // Anti-windup
    double i_term = integral_gain_ * error_integral_;
    
    // D-term
    double error_derivative = (error - previous_error_) / dt;
    double d_term = derivative_gain_ * error_derivative;
    previous_error_ = error;
    
    // Calculate aileron command
    commands.aileron = p_term + i_term + d_term;
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    return commands;
}

void RollControlLaw::reset() {
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    last_execution_time_ = std::chrono::steady_clock::now();
}

bool RollControlLaw::isValid(const AircraftState& state) const {
    // Check if the aircraft state is valid for roll control
    
    // In a real implementation, we would check for:
    // - Valid airspeed (not too slow, not too fast)
    // - Valid attitude (not extreme roll angles)
    // - Valid sensor data
    
    // For this example, just check for a few basic constraints
    if (state.airspeed < 60.0) {
        // Too slow for safe control
        return false;
    }
    
    if (std::abs(state.attitude.roll) > 60.0) {
        // Roll angle too extreme
        return false;
    }
    
    // All checks passed
    return true;
}

void RollControlLaw::setTargetHeading(Degrees heading) {
    // Normalize heading to [0, 360) range
    while (heading >= 360.0) {
        heading -= 360.0;
    }
    while (heading < 0.0) {
        heading += 360.0;
    }
    
    target_heading_ = heading;
}

void RollControlLaw::setTargetBankAngle(Degrees bank_angle) {
    // Limit bank angle to a reasonable range
    bank_angle = std::max(-30.0, std::min(30.0, bank_angle));
    
    target_bank_angle_ = bank_angle;
}

} // namespace ap