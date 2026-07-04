#include "control_laws.h"
#include "control_law_wcet_instrumentation.h"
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
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::TAKEOFF)] = {
        .proportional = 1.5, .integral = 0.1, .derivative = 0.4, .feed_forward = 0.05
    };
    
    // CLIMB: Moderate response for turn coordination
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CLIMB)] = {
        .proportional = 1.2, .integral = 0.08, .derivative = 0.3, .feed_forward = 0.03
    };
    
    // CRUISE: Gentle response for passenger comfort
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)] = {
        .proportional = 1.0, .integral = 0.05, .derivative = 0.25, .feed_forward = 0.02
    };
    
    // DESCENT: Moderate response for coordinated turns
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::DESCENT)] = {
        .proportional = 1.1, .integral = 0.06, .derivative = 0.28, .feed_forward = 0.025
    };
    
    // APPROACH: Precise response for final approach coordination
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::APPROACH)] = {
        .proportional = 1.4, .integral = 0.12, .derivative = 0.5, .feed_forward = 0.08
    };
    
    // LANDING: Very precise response for landing coordination
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::LANDING)] = {
        .proportional = 1.6, .integral = 0.15, .derivative = 0.6, .feed_forward = 0.1
    };
    
    // GO_AROUND: Strong response for go-around maneuver
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::GO_AROUND)] = {
        .proportional = 1.8, .integral = 0.18, .derivative = 0.7, .feed_forward = 0.12
    };
}

ControlCommands YawControlLaw::execute(const AircraftState& state, AutopilotMode mode,
                                      ControlLawFlightPhase phase, double dt) {
    // DR-FCC-04: WCET instrumentation for yaw control law execution
    // Per CR-PT-05: Worst case execution time analysis for time critical functions
    CONTROL_LAW_WCET_YAW(mode, phase);

    // Validate inputs
    bool dt_invalid = (dt <= 0.0 || dt > 0.1);
    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "dt_validation", dt_invalid,
                            "dt <= 0.0 || dt > 0.1");
    if (dt_invalid) {
        dt = 0.02;
    }

    ControlCommands commands;

    // Check if the control law is valid for current state
    bool state_invalid = !isValid(state);
    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "state_validation", state_invalid,
                            "!isValid(state)");
    if (state_invalid) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Yaw control law invalid for current state - returning neutral command");
        commands.rudder = 0.0;
        return commands;
    }

    double rudder_command = 0.0;

    // Primary function: sideslip control and turn coordination with timing instrumentation
    double sideslip_command = 0.0;
    double coordination_command = 0.0;

    {
        auto pid_scope = ControlLawWCETInstrumentation::getInstance()
            .startPIDComputationScope("YawControlLaw", mode, phase);

        sideslip_command = calculateSideslipCommand(state, phase, dt);

        bool turn_coord_active = turn_coordination_enabled_;
        CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "turn_coordination_enabled",
                                turn_coord_active, "turn_coordination_enabled_");
        if (turn_coord_active) {
            coordination_command = calculateTurnCoordinationCommand(state, phase, dt);
        }
    }

    // Combine commands based on flight phase and mode
    // Branch tracking for MC/DC coverage per CR-SW-01
    bool is_standard_mode = (mode == AutopilotMode::HEADING_HOLD ||
                            mode == AutopilotMode::ALTITUDE_HOLD ||
                            mode == AutopilotMode::CLIMB ||
                            mode == AutopilotMode::DESCENT);
    bool is_approach = (mode == AutopilotMode::APPROACH);
    bool is_go_around = (mode == AutopilotMode::GO_AROUND);

    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "mode_standard", is_standard_mode,
                            "mode in [HDG_HOLD, ALT_HOLD, CLIMB, DESCENT]");
    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "mode_approach", is_approach,
                            "mode == APPROACH");
    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "mode_go_around", is_go_around,
                            "mode == GO_AROUND");

    switch (mode) {
        case AutopilotMode::HEADING_HOLD:
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
            rudder_command = 0.3 * sideslip_command + 0.7 * coordination_command;
            break;

        case AutopilotMode::APPROACH:
            rudder_command = 0.6 * sideslip_command + 0.4 * coordination_command;
            break;

        case AutopilotMode::GO_AROUND:
            rudder_command = 0.8 * sideslip_command + 0.2 * coordination_command;
            break;

        case AutopilotMode::NONE:
        default:
            rudder_command = sideslip_command;
            break;
    }

    // Additional considerations for specific flight phases
    bool is_takeoff = (phase == ControlLawFlightPhase::TAKEOFF);
    bool is_landing = (phase == ControlLawFlightPhase::LANDING);

    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "phase_takeoff", is_takeoff,
                            "phase == TAKEOFF");
    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "phase_landing", is_landing,
                            "phase == LANDING");

    if (is_takeoff) {
        rudder_command = 0.9 * sideslip_command + 0.1 * coordination_command;
    } else if (is_landing) {
        rudder_command = 0.7 * sideslip_command + 0.3 * coordination_command;
    }

    // Apply rate limiting for smooth control with timing instrumentation
    {
        auto rate_scope = ControlLawWCETInstrumentation::getInstance()
            .startRateLimitingScope("YawControlLaw", mode, phase);
        rudder_command = applyRateLimiting(rudder_command, dt);
    }

    // Apply safety limits
    rudder_command = std::max(limits_.min_command,
                             std::min(limits_.max_command, rudder_command));

    // Apply flight envelope protection if available with timing instrumentation
    bool has_fep = (fep_ != nullptr);
    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "fep_available", has_fep, "fep_ != nullptr");
    if (has_fep) {
        auto fep_scope = ControlLawWCETInstrumentation::getInstance()
            .startFEPCoordinationScope(mode, phase);
        ControlCommands temp_commands;
        temp_commands.rudder = rudder_command;
        temp_commands = fep_->protectCommands(temp_commands);
        rudder_command = temp_commands.rudder;
    }

    // Apply stall protection if available with timing instrumentation
    bool has_sps = (sps_ != nullptr);
    CONTROL_LAW_BRANCH_EXPR("YawControlLaw::execute", "sps_available", has_sps, "sps_ != nullptr");
    if (has_sps) {
        auto sps_scope = ControlLawWCETInstrumentation::getInstance()
            .startSPSCoordinationScope(mode, phase);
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

ControlGains YawControlLaw::getGainsForPhase(ControlLawFlightPhase phase) const {
    size_t phase_index = static_cast<size_t>(phase);
    if (phase_index >= phase_gains_.size()) {
        return phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)];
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
                                                      ControlLawFlightPhase phase, double dt) {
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
    if (phase == ControlLawFlightPhase::APPROACH || phase == ControlLawFlightPhase::LANDING) {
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
                                              ControlLawFlightPhase phase, double dt) {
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
        if (phase == ControlLawFlightPhase::APPROACH || phase == ControlLawFlightPhase::LANDING) {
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
        } else if (phase == ControlLawFlightPhase::TAKEOFF) {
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