#include "control_laws.h"
#include "wind_compensation.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace ap {

YawControlLaw::YawControlLaw(const AircraftConfiguration& config)
    : aircraft_config_(config),
      target_sideslip_(0.0),
      turn_coordination_enabled_(true),
      previous_error_(0.0),
      error_integral_(0.0),
      previous_command_(0.0),
      previous_roll_rate_(0.0),
      last_execution_time_(std::chrono::steady_clock::now()),
      filtered_sideslip_(0.0),
      filtered_roll_rate_(0.0),
      runway_heading_(0.0),
      current_wind_yaw_compensation_(0.0),
      wind_compensation_active_(false) {
    
    // Initialize control limits
    limits_.max_command = 1.0;
    limits_.min_command = -1.0;
    limits_.max_rate = 2.5;  // Maximum 2.5 units/second rate of change
    limits_.max_integral = 5.0; // Smaller integral limit for yaw
    
    // Initialize phase-specific gains
    // TAKEOFF: Strong response for directional control on runway
    phase_gains_[static_cast<size_t>(FlightPhase::TAKEOFF)] = {
        .proportional = 1.5, .integral = 0.1, .derivative = 0.4, .feed_forward = 0.05
    };
    
    // CLIMB: Moderate response for turn coordination
    phase_gains_[static_cast<size_t>(FlightPhase::CLIMB)] = {
        .proportional = 1.2, .integral = 0.08, .derivative = 0.3, .feed_forward = 0.03
    };
    
    // CRUISE: Gentle response for passenger comfort
    phase_gains_[static_cast<size_t>(FlightPhase::CRUISE)] = {
        .proportional = 1.0, .integral = 0.05, .derivative = 0.25, .feed_forward = 0.02
    };
    
    // DESCENT: Moderate response for coordinated turns
    phase_gains_[static_cast<size_t>(FlightPhase::DESCENT)] = {
        .proportional = 1.1, .integral = 0.06, .derivative = 0.28, .feed_forward = 0.025
    };
    
    // APPROACH: Precise response for final approach coordination
    phase_gains_[static_cast<size_t>(FlightPhase::APPROACH)] = {
        .proportional = 1.4, .integral = 0.12, .derivative = 0.5, .feed_forward = 0.08
    };
    
    // LANDING: Very precise response for landing coordination
    phase_gains_[static_cast<size_t>(FlightPhase::LANDING)] = {
        .proportional = 1.6, .integral = 0.15, .derivative = 0.6, .feed_forward = 0.1
    };
    
    // GO_AROUND: Strong response for go-around maneuver
    phase_gains_[static_cast<size_t>(FlightPhase::GO_AROUND)] = {
        .proportional = 1.8, .integral = 0.18, .derivative = 0.7, .feed_forward = 0.12
    };
}

ControlCommands YawControlLaw::execute(const AircraftState& state, AutopilotMode mode, 
                                      FlightPhase phase, double dt) {
    // Validate inputs
    if (dt <= 0.0 || dt > 0.1) {
        dt = 0.02; // Default to 50Hz if invalid
    }
    
    ControlCommands commands;
    
    // Check if the control law is valid for current state
    if (!isValid(state)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                      "Yaw control law invalid for current state - returning neutral command");
        commands.rudder = 0.0;
        return commands;
    }
    
    double rudder_command = 0.0;
    
    // Primary function: sideslip control and turn coordination
    double sideslip_command = calculateSideslipCommand(state, phase, dt);
    double coordination_command = 0.0;
    
    if (turn_coordination_enabled_) {
        coordination_command = calculateTurnCoordinationCommand(state, phase, dt);
    }
    
    // Combine commands based on flight phase and mode
    switch (mode) {
        case AutopilotMode::HEADING_HOLD:
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
            // Emphasize turn coordination during turns
            rudder_command = 0.3 * sideslip_command + 0.7 * coordination_command;
            break;
            
        case AutopilotMode::APPROACH:
            // Balance between sideslip control and coordination for precision
            rudder_command = 0.6 * sideslip_command + 0.4 * coordination_command;
            break;
            
        case AutopilotMode::GO_AROUND:
            // Strong directional control for go-around
            rudder_command = 0.8 * sideslip_command + 0.2 * coordination_command;
            break;
            
        case AutopilotMode::NONE:
        default:
            // Pure sideslip control when autopilot is off
            rudder_command = sideslip_command;
            break;
    }
    
    // Additional considerations for specific flight phases
    if (phase == FlightPhase::TAKEOFF) {
        // Emphasize directional control during takeoff
        rudder_command = 0.9 * sideslip_command + 0.1 * coordination_command;
    } else if (phase == FlightPhase::LANDING) {
        // Precise control for landing
        rudder_command = 0.7 * sideslip_command + 0.3 * coordination_command;
    }
    
    // Apply rate limiting for smooth control
    rudder_command = applyRateLimiting(rudder_command, dt);
    
    // Apply safety limits
    rudder_command = std::max(limits_.min_command, 
                             std::min(limits_.max_command, rudder_command));
    
    // Apply flight envelope protection if available
    if (fep_) {
        ControlCommands temp_commands;
        temp_commands.rudder = rudder_command;
        temp_commands = fep_->protectCommands(temp_commands);
        rudder_command = temp_commands.rudder;
    }
    
    // Apply stall protection if available
    if (sps_) {
        ControlCommands temp_commands;
        temp_commands.rudder = rudder_command;
        temp_commands = sps_->protectCommands(temp_commands);
        rudder_command = temp_commands.rudder;
    }
    
    // Store for next iteration
    previous_command_ = rudder_command;
    
    commands.rudder = rudder_command;
    return commands;
}

void YawControlLaw::reset() {
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    previous_command_ = 0.0;
    previous_roll_rate_ = 0.0;
    filtered_sideslip_ = 0.0;
    filtered_roll_rate_ = 0.0;
    last_execution_time_ = std::chrono::steady_clock::now();
    current_wind_yaw_compensation_ = 0.0;
    wind_compensation_active_ = false;
}

bool YawControlLaw::isValid(const AircraftState& state) const {
    // Check for valid airspeed
    if (state.airspeed < aircraft_config_.stall_speed * 1.3) {
        return false; // Too close to stall speed
    }
    
    if (state.airspeed > aircraft_config_.max_speed * 0.95) {
        return false; // Too close to maximum speed
    }
    
    // Check for extreme sideslip angles
    if (std::abs(state.sideslip_angle) > 25.0) {
        return false; // Sideslip angle too extreme
    }
    
    // Check for excessive yaw rate
    if (std::abs(state.yaw_rate) > 20.0) {
        return false; // Yaw rate too high
    }
    
    return true;
}

void YawControlLaw::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void YawControlLaw::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void YawControlLaw::setTargetSideslip(Degrees sideslip) {
    // Limit sideslip to reasonable values
    target_sideslip_ = std::max(-10.0, std::min(10.0, sideslip));
}

void YawControlLaw::setTurnCoordination(bool enabled) {
    turn_coordination_enabled_ = enabled;
}

ControlGains YawControlLaw::getGainsForPhase(FlightPhase phase) const {
    size_t phase_index = static_cast<size_t>(phase);
    if (phase_index >= phase_gains_.size()) {
        return phase_gains_[static_cast<size_t>(FlightPhase::CRUISE)];
    }
    return phase_gains_[phase_index];
}

double YawControlLaw::applyRateLimiting(double command, double dt) {
    double max_change = limits_.max_rate * dt;
    double change = command - previous_command_;
    
    if (change > max_change) {
        return previous_command_ + max_change;
    } else if (change < -max_change) {
        return previous_command_ - max_change;
    }
    
    return command;
}

double YawControlLaw::calculateTurnCoordinationCommand(const AircraftState& state, 
                                                      FlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);
    
    // Apply filtering to roll rate
    double filter_alpha = 0.3; // Higher filter for roll rate
    filtered_roll_rate_ = filter_alpha * state.roll_rate + 
                         (1.0 - filter_alpha) * filtered_roll_rate_;
    
    // Calculate required rudder for coordinated turn
    // This is based on the aircraft's characteristics and current flight conditions
    double coordination_factor = 0.15; // Base coordination factor
    
    // Adjust coordination factor based on airspeed and flight phase
    double airspeed_factor = std::min(1.5, 120.0 / std::max(80.0, state.airspeed));
    coordination_factor *= airspeed_factor;
    
    // Reduce coordination in approach phases for precision
    if (phase == FlightPhase::APPROACH || phase == FlightPhase::LANDING) {
        coordination_factor *= 0.8;
    }
    
    // Calculate coordination command
    double coord_command = coordination_factor * filtered_roll_rate_;
    
    // Add adverse yaw compensation for roll inputs
    double roll_acceleration = (state.roll_rate - previous_roll_rate_) / dt;
    double adverse_yaw_compensation = 0.05 * roll_acceleration;
    
    previous_roll_rate_ = state.roll_rate;
    
    return coord_command + adverse_yaw_compensation;
}

double YawControlLaw::calculateSideslipCommand(const AircraftState& state, 
                                              FlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);
    
    // Apply filtering to sideslip angle
    double filter_alpha = 0.2;
    filtered_sideslip_ = filter_alpha * state.sideslip_angle + 
                        (1.0 - filter_alpha) * filtered_sideslip_;
    
    // Calculate sideslip error
    double sideslip_error = target_sideslip_ - filtered_sideslip_;
    
    // Implement PID control for sideslip
    double p_term = gains.proportional * sideslip_error;
    
    // Integral term with anti-windup (smaller for yaw control)
    error_integral_ += sideslip_error * dt;
    error_integral_ = std::max(-limits_.max_integral, 
                              std::min(limits_.max_integral, error_integral_));
    double i_term = gains.integral * error_integral_;
    
    // Derivative term
    double error_derivative = (sideslip_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative;
    
    // Add yaw rate damping
    double yaw_rate_damping = -0.1 * state.yaw_rate;

    // Feed forward term for crosswind compensation via WindCompensationSystem integration
    // Per FR-FCC-01: Real time control algorithm adjustment based on environmental conditions
    // Per PR-FCC-04: Maintains heading hold accuracy within plus or minus 2 degrees
    double ff_term = 0.0;
    wind_compensation_active_ = false;
    current_wind_yaw_compensation_ = 0.0;

    if (wind_compensation_ && wind_compensation_->isCompensationEnabled()) {
        // Apply crosswind compensation during APPROACH and LANDING phases
        // These phases require precise directional control for runway alignment
        if (phase == FlightPhase::APPROACH || phase == FlightPhase::LANDING) {
            WindCompensationOutput crosswind_comp = wind_compensation_->calculateCrosswindCompensation(
                state, runway_heading_, phase);

            if (crosswind_comp.compensation_active) {
                // Apply feed forward gain from control law gains
                // Scale the wind compensation yaw command by the control law feed forward gain
                ff_term = crosswind_comp.yaw_compensation * gains.feed_forward;

                // Store wind compensation state for external monitoring
                current_wind_yaw_compensation_ = crosswind_comp.yaw_compensation;
                wind_compensation_active_ = true;

                AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                            "Yaw wind compensation active: yaw_comp=" +
                            std::to_string(crosswind_comp.yaw_compensation) +
                            " ff_term=" + std::to_string(ff_term) +
                            " runway_hdg=" + std::to_string(runway_heading_));
            }
        } else if (phase == FlightPhase::TAKEOFF) {
            // During takeoff, apply crosswind compensation for runway alignment
            WindCompensationOutput crosswind_comp = wind_compensation_->calculateCrosswindCompensation(
                state, runway_heading_, phase);

            if (crosswind_comp.compensation_active) {
                // Stronger compensation during takeoff for directional control
                ff_term = crosswind_comp.yaw_compensation * gains.feed_forward * 1.2;
                current_wind_yaw_compensation_ = crosswind_comp.yaw_compensation;
                wind_compensation_active_ = true;
            }
        }
    }

    previous_error_ = sideslip_error;

    return p_term + i_term + d_term + yaw_rate_damping + ff_term;
}

void YawControlLaw::setWindCompensationSystem(std::shared_ptr<WindCompensationSystem> wind_compensation) {
    wind_compensation_ = wind_compensation;
    if (wind_compensation_) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "Wind compensation system integrated with yaw control law");
    }
}

void YawControlLaw::setRunwayHeading(Degrees heading) {
    // Normalize runway heading to 0 to 360 range
    while (heading < 0.0) heading += 360.0;
    while (heading >= 360.0) heading -= 360.0;
    runway_heading_ = heading;
}

bool YawControlLaw::isWindCompensationActive() const {
    return wind_compensation_active_;
}

double YawControlLaw::getWindCompensationYawCommand() const {
    return current_wind_yaw_compensation_;
}

} // namespace ap