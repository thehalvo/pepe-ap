#include "control_laws.h"
#include <chrono>
#include <cmath>
#include <iostream>

namespace ap {

YawControlLaw::YawControlLaw()
    : proportional_gain_(1.0),
      integral_gain_(0.05),
      derivative_gain_(0.3),
      target_sideslip_(0.0),
      previous_error_(0.0),
      error_integral_(0.0),
      last_execution_time_(std::chrono::steady_clock::now()) {
}

ControlCommands YawControlLaw::execute(const AircraftState& state, AutopilotMode mode) {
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
    
    // For yaw control, we typically want to maintain zero sideslip
    // Positive sideslip error means nose is to the left of airflow, we need right rudder
    double error = target_sideslip_ - state.sideslip_angle;
    
    // Implement turn coordination in some modes
    if (mode == AutopilotMode::HEADING_HOLD || 
        mode == AutopilotMode::ALTITUDE_HOLD ||
        mode == AutopilotMode::CLIMB ||
        mode == AutopilotMode::DESCENT) {
        // Add turn coordination component
        // In a coordinated turn, we need some opposite rudder to counter adverse yaw
        double roll_rate = state.roll_rate;
        double adverse_yaw_compensation = 0.1 * roll_rate; // Simple proportional compensation
        
        // Combine with sideslip error
        error += adverse_yaw_compensation;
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
    
    // Calculate rudder command
    commands.rudder = p_term + i_term + d_term;
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    return commands;
}

void YawControlLaw::reset() {
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    last_execution_time_ = std::chrono::steady_clock::now();
}

bool YawControlLaw::isValid(const AircraftState& state) const {
    // Check if the aircraft state is valid for yaw control
    
    // In a real implementation, we would check for:
    // - Valid airspeed (not too slow, not too fast)
    // - Valid sideslip angle (not extreme)
    // - Valid sensor data
    
    // For this example, just check for a few basic constraints
    if (state.airspeed < 60.0) {
        // Too slow for safe control
        return false;
    }
    
    if (std::abs(state.sideslip_angle) > 20.0) {
        // Sideslip angle too extreme
        return false;
    }
    
    // All checks passed
    return true;
}

void YawControlLaw::setTargetSideslip(Degrees sideslip) {
    // Limit sideslip to a reasonable range
    sideslip = std::max(-10.0, std::min(10.0, sideslip));
    
    target_sideslip_ = sideslip;
}

} // namespace ap