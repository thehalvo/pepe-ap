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
      last_execution_time_(std::chrono::steady_clock::now()),
      previous_altitude_(0.0),
      filtered_vertical_speed_(0.0),
      vertical_speed_estimator_initialized_(false) {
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
        case AutopilotMode::DESCENT: {
            // Estimate vertical speed from altitude change over time
            // Per FR-FCC-02: Process validated sensor inputs including altitude
            // Per PR-SIF-01: Process sensor data at minimum 40 Hz rate
            double current_vertical_speed = 0.0;

            if (vertical_speed_estimator_initialized_) {
                // Calculate instantaneous vertical speed from altitude derivative
                // Altitude is in feet, dt is in seconds, convert to feet per minute
                double raw_vertical_speed = (state.altitude - previous_altitude_) / dt * 60.0;

                // Apply first order low pass filter to reduce sensor noise
                // Per DR-SIF-01: Implement input data validation including rate of change checks
                // Filter coefficient of 0.2 provides ~5 sample smoothing at 50 Hz update rate
                constexpr double FILTER_ALPHA = 0.2;
                filtered_vertical_speed_ = FILTER_ALPHA * raw_vertical_speed +
                                          (1.0 - FILTER_ALPHA) * filtered_vertical_speed_;

                // Clamp filtered value to physically reasonable limits
                // Maximum climb rate approximately 6000 fpm, descent 8000 fpm for transport aircraft
                constexpr double MAX_CLIMB_RATE_FPM = 6000.0;
                constexpr double MAX_DESCENT_RATE_FPM = -8000.0;
                filtered_vertical_speed_ = std::max(MAX_DESCENT_RATE_FPM,
                                                   std::min(MAX_CLIMB_RATE_FPM, filtered_vertical_speed_));

                current_vertical_speed = filtered_vertical_speed_;
            } else {
                // First iteration: use state provided vertical speed if available, otherwise zero
                // Per FR-SIF-08: Provide fused state estimates to flight control system
                filtered_vertical_speed_ = state.vertical_speed;
                current_vertical_speed = filtered_vertical_speed_;
                vertical_speed_estimator_initialized_ = true;
            }

            // Store current altitude for next iteration
            previous_altitude_ = state.altitude;

            // Calculate error from target vertical speed
            error = target_vertical_speed_ - current_vertical_speed;

            // Convert vertical speed error to pitch command
            // 1 degree pitch per 500 fpm error provides stable control response
            target_pitch = 0.002 * error;

            // Limit target pitch to safe values based on climb or descent
            if (mode == AutopilotMode::CLIMB) {
                target_pitch = std::max(0.0, std::min(15.0, target_pitch)); // Climb: 0 to 15 degrees
            } else {
                target_pitch = std::max(-10.0, std::min(0.0, target_pitch)); // Descent: negative 10 to 0 degrees
            }

            // Calculate pitch error for inner loop control
            error = target_pitch - state.attitude.pitch;
            break;
        }
            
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
    previous_altitude_ = 0.0;
    filtered_vertical_speed_ = 0.0;
    vertical_speed_estimator_initialized_ = false;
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

double PitchControlLaw::getEstimatedVerticalSpeed() const {
    return filtered_vertical_speed_;
}

double PitchControlLaw::getTargetVerticalSpeed() const {
    return target_vertical_speed_;
}

bool PitchControlLaw::isVerticalSpeedEstimatorInitialized() const {
    return vertical_speed_estimator_initialized_;
}

} // namespace ap