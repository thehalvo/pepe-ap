#include "control_laws.h"
#include "control_law_wcet_instrumentation.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace ap {

RollControlLaw::RollControlLaw(const AircraftConfiguration& config)
    : aircraft_config_(config),
      target_heading_(0.0),
      target_bank_angle_(0.0),
      target_track_(0.0),
      localizer_deviation_(0.0),
      previous_error_(0.0),
      error_integral_(0.0),
      previous_command_(0.0),
      previous_heading_(0.0),
      last_execution_time_(std::chrono::steady_clock::now()),
      filtered_heading_error_(0.0),
      filtered_bank_angle_(0.0) {
    
    // Initialize control limits
    limits_.max_command = 1.0;
    limits_.min_command = -1.0;
    limits_.max_rate = 3.0;  // Maximum 3 units/second rate of change
    limits_.max_integral = 8.0;
    
    // Initialize phase-specific gains
    // TAKEOFF: Moderate response to maintain runway heading
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::TAKEOFF)] = {
        .proportional = 1.8, .integral = 0.12, .derivative = 0.6, .feed_forward = 0.05
    };
    
    // CLIMB: Gentle response for efficient climb
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CLIMB)] = {
        .proportional = 1.5, .integral = 0.08, .derivative = 0.4, .feed_forward = 0.02
    };
    
    // CRUISE: Smooth response for passenger comfort
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)] = {
        .proportional = 1.2, .integral = 0.06, .derivative = 0.3, .feed_forward = 0.01
    };
    
    // DESCENT: Moderate response for controlled turns
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::DESCENT)] = {
        .proportional = 1.4, .integral = 0.07, .derivative = 0.35, .feed_forward = 0.015
    };
    
    // APPROACH: Precise response for localizer tracking
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::APPROACH)] = {
        .proportional = 2.2, .integral = 0.15, .derivative = 0.8, .feed_forward = 0.08
    };
    
    // LANDING: Very precise response for final approach
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::LANDING)] = {
        .proportional = 2.8, .integral = 0.2, .derivative = 1.0, .feed_forward = 0.12
    };
    
    // GO_AROUND: Quick response for go-around maneuver
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::GO_AROUND)] = {
        .proportional = 2.5, .integral = 0.18, .derivative = 0.9, .feed_forward = 0.1
    };
}

ControlCommands RollControlLaw::execute(const AircraftState& state, AutopilotMode mode,
                                       ControlLawFlightPhase phase, double dt) {
    // DR-FCC-04: WCET instrumentation for roll control law execution
    // Per CR-PT-05: Worst case execution time analysis for time critical functions
    CONTROL_LAW_WCET_ROLL(mode, phase);

    // Validate inputs
    bool dt_invalid = (dt <= 0.0 || dt > 0.1);
    CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "dt_validation", dt_invalid,
                            "dt <= 0.0 || dt > 0.1");
    if (dt_invalid) {
        dt = 0.02;
    }

    ControlCommands commands;

    // Check if the control law is valid for current state
    bool state_invalid = !isValid(state);
    CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "state_validation", state_invalid,
                            "!isValid(state)");
    if (state_invalid) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Roll control law invalid for current state - returning neutral command");
        commands.aileron = 0.0;
        return commands;
    }

    double aileron_command = 0.0;

    // Calculate control command based on autopilot mode
    // Branch tracking for MC/DC coverage per CR-SW-01
    bool is_heading_hold = (mode == AutopilotMode::HEADING_HOLD);
    bool is_approach = (mode == AutopilotMode::APPROACH);
    bool is_go_around = (mode == AutopilotMode::GO_AROUND);
    bool is_altitude_mode = (mode == AutopilotMode::ALTITUDE_HOLD ||
                            mode == AutopilotMode::CLIMB ||
                            mode == AutopilotMode::DESCENT);

    CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "mode_heading_hold", is_heading_hold,
                            "mode == HEADING_HOLD");
    CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "mode_approach", is_approach,
                            "mode == APPROACH");
    CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "mode_go_around", is_go_around,
                            "mode == GO_AROUND");
    CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "mode_altitude", is_altitude_mode,
                            "mode == ALTITUDE_HOLD || CLIMB || DESCENT");

    // PID computation with timing instrumentation
    {
        auto pid_scope = ControlLawWCETInstrumentation::getInstance()
            .startPIDComputationScope("RollControlLaw", mode, phase);

        switch (mode) {
            case AutopilotMode::HEADING_HOLD:
                aileron_command = calculateHeadingHoldCommand(state, phase, dt);
                break;

            case AutopilotMode::APPROACH: {
                bool has_localizer = std::abs(localizer_deviation_) > 0.01;
                CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "localizer_available",
                                        has_localizer, "abs(localizer_deviation_) > 0.01");
                if (has_localizer) {
                    aileron_command = calculateLocalizerCommand(state, phase, dt);
                } else {
                    aileron_command = calculateHeadingHoldCommand(state, phase, dt);
                }
                break;
            }

            case AutopilotMode::GO_AROUND: {
                bool excessive_roll = std::abs(state.attitude.roll) > 5.0;
                CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "go_around_roll_check",
                                        excessive_roll, "abs(roll) > 5.0");
                if (excessive_roll) {
                    setTargetBankAngle(0.0);
                    aileron_command = calculateBankAttitudeCommand(state, phase, dt);
                } else {
                    aileron_command = calculateHeadingHoldCommand(state, phase, dt);
                }
                break;
            }

            case AutopilotMode::ALTITUDE_HOLD:
            case AutopilotMode::CLIMB:
            case AutopilotMode::DESCENT: {
                bool has_target_bank = std::abs(target_bank_angle_) > 0.5;
                CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "target_bank_check",
                                        has_target_bank, "abs(target_bank_angle_) > 0.5");
                if (has_target_bank) {
                    aileron_command = calculateBankAttitudeCommand(state, phase, dt);
                } else {
                    setTargetBankAngle(0.0);
                    aileron_command = calculateBankAttitudeCommand(state, phase, dt);
                }
                break;
            }

            case AutopilotMode::NONE:
            default:
                setTargetBankAngle(state.attitude.roll);
                aileron_command = calculateBankAttitudeCommand(state, phase, dt);
                break;
        }
    }

    // Apply rate limiting for smooth control with timing instrumentation
    {
        auto rate_scope = ControlLawWCETInstrumentation::getInstance()
            .startRateLimitingScope("RollControlLaw", mode, phase);
        aileron_command = applyRateLimiting(aileron_command, dt);
    }

    // Apply safety limits
    aileron_command = std::max(limits_.min_command,
                              std::min(limits_.max_command, aileron_command));

    // Apply flight envelope protection if available with timing instrumentation
    bool has_fep = (fep_ != nullptr);
    CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "fep_available", has_fep, "fep_ != nullptr");
    if (has_fep) {
        auto fep_scope = ControlLawWCETInstrumentation::getInstance()
            .startFEPCoordinationScope(mode, phase);
        ControlCommands temp_commands;
        temp_commands.aileron = aileron_command;
        temp_commands = fep_->protectCommands(temp_commands);
        aileron_command = temp_commands.aileron;
    }

    // Apply stall protection if available with timing instrumentation
    bool has_sps = (sps_ != nullptr);
    CONTROL_LAW_BRANCH_EXPR("RollControlLaw::execute", "sps_available", has_sps, "sps_ != nullptr");
    if (has_sps) {
        auto sps_scope = ControlLawWCETInstrumentation::getInstance()
            .startSPSCoordinationScope(mode, phase);
        ControlCommands temp_commands;
        temp_commands.aileron = aileron_command;
        temp_commands = sps_->protectCommands(temp_commands);
        aileron_command = temp_commands.aileron;
    }

    // Store for next iteration
    previous_command_ = aileron_command;

    commands.aileron = aileron_command;
    return commands;
}

void RollControlLaw::reset() {
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    previous_command_ = 0.0;
    previous_heading_ = 0.0;
    filtered_heading_error_ = 0.0;
    filtered_bank_angle_ = 0.0;
    last_execution_time_ = std::chrono::steady_clock::now();
}

bool RollControlLaw::isValid(const AircraftState& state) const {
    // Check for valid airspeed
    if (state.airspeed < aircraft_config_.stall_speed * 1.3) {
        return false; // Too close to stall speed
    }
    
    if (state.airspeed > aircraft_config_.max_speed * 0.95) {
        return false; // Too close to maximum speed
    }
    
    // Check for extreme roll angles
    if (std::abs(state.attitude.roll) > 70.0) {
        return false; // Roll angle too extreme for normal autopilot operation
    }
    
    // Check for excessive roll rate
    if (std::abs(state.roll_rate) > 30.0) {
        return false; // Roll rate too high
    }
    
    return true;
}

void RollControlLaw::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void RollControlLaw::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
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
    // Limit bank angle to safe values based on flight phase
    double max_bank = 30.0; // Default maximum bank angle
    
    // Adjust based on current flight conditions
    if (aircraft_config_.approach_category == "A") {
        max_bank = 25.0; // More conservative for smaller aircraft
    }
    
    target_bank_angle_ = std::max(-max_bank, std::min(max_bank, bank_angle));
}

void RollControlLaw::setTargetTrack(Degrees track) {
    // Normalize track to [0, 360) range
    while (track >= 360.0) {
        track -= 360.0;
    }
    while (track < 0.0) {
        track += 360.0;
    }
    target_track_ = track;
}

void RollControlLaw::setLocalizerDeviation(Degrees deviation) {
    // Limit localizer deviation to reasonable values
    localizer_deviation_ = std::max(-10.0, std::min(10.0, deviation));
}

ControlGains RollControlLaw::getGainsForPhase(ControlLawFlightPhase phase) const {
    size_t phase_index = static_cast<size_t>(phase);
    if (phase_index >= phase_gains_.size()) {
        return phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)];
    }
    return phase_gains_[phase_index];
}

double RollControlLaw::applyRateLimiting(double command, double dt) {
    double max_change = limits_.max_rate * dt;
    double change = command - previous_command_;
    
    if (change > max_change) {
        return previous_command_ + max_change;
    } else if (change < -max_change) {
        return previous_command_ - max_change;
    }
    
    return command;
}

double RollControlLaw::calculateHeadingHoldCommand(const AircraftState& state, 
                                                  ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);
    
    // Calculate heading error with proper wrap-around handling
    double heading_error = target_heading_ - state.attitude.yaw;
    
    // Normalize to [-180, 180] range
    if (heading_error > 180.0) {
        heading_error -= 360.0;
    } else if (heading_error < -180.0) {
        heading_error += 360.0;
    }
    
    // Apply filtering to reduce noise
    double filter_alpha = 0.1;
    filtered_heading_error_ = filter_alpha * heading_error + 
                             (1.0 - filter_alpha) * filtered_heading_error_;
    
    // Convert heading error to target bank angle (outer loop)
    double heading_to_bank_gain = 0.5; // 1 degree bank per 2 degrees heading error
    
    // Limit bank angle based on flight phase
    double max_bank = 25.0; // Default
    if (phase == ControlLawFlightPhase::APPROACH || phase == ControlLawFlightPhase::LANDING) {
        max_bank = 15.0; // More conservative for approach
    } else if (phase == ControlLawFlightPhase::TAKEOFF) {
        max_bank = 10.0; // Very conservative for takeoff
    }
    
    double target_bank = std::max(-max_bank, std::min(max_bank, 
                        heading_to_bank_gain * filtered_heading_error_));
    
    // Calculate bank error (inner loop)
    double bank_error = target_bank - state.attitude.roll;
    
    // Implement PID control
    double p_term = gains.proportional * bank_error;
    
    // Integral term with anti-windup
    error_integral_ += bank_error * dt;
    error_integral_ = std::max(-limits_.max_integral, 
                              std::min(limits_.max_integral, error_integral_));
    double i_term = gains.integral * error_integral_;
    
    // Derivative term
    double error_derivative = (bank_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative;
    
    // Feed-forward term based on heading rate
    double heading_rate = (state.attitude.yaw - previous_heading_) / dt;
    double ff_term = gains.feed_forward * heading_rate * 0.1; // Scale factor
    
    previous_error_ = bank_error;
    previous_heading_ = state.attitude.yaw;
    
    return p_term + i_term + d_term + ff_term;
}

double RollControlLaw::calculateBankAttitudeCommand(const AircraftState& state, 
                                                   ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);
    
    // Direct bank attitude control
    double bank_error = target_bank_angle_ - state.attitude.roll;
    
    // Apply filtering
    double filter_alpha = 0.15;
    filtered_bank_angle_ = filter_alpha * bank_error + 
                          (1.0 - filter_alpha) * filtered_bank_angle_;
    
    // Implement PID control
    double p_term = gains.proportional * filtered_bank_angle_;
    
    error_integral_ += filtered_bank_angle_ * dt;
    error_integral_ = std::max(-limits_.max_integral, 
                              std::min(limits_.max_integral, error_integral_));
    double i_term = gains.integral * error_integral_;
    
    double error_derivative = (filtered_bank_angle_ - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative;
    
    // Add damping based on roll rate
    double roll_rate_damping = -0.2 * state.roll_rate; // Degrees per second
    
    previous_error_ = filtered_bank_angle_;
    
    return p_term + i_term + d_term + roll_rate_damping;
}

double RollControlLaw::calculateLocalizerCommand(const AircraftState& state, 
                                                ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);
    
    // Scale gains for localizer tracking (more sensitive)
    gains.proportional *= 1.5;
    gains.integral *= 1.2;
    gains.derivative *= 1.3;
    
    // Convert localizer deviation to target bank angle
    double loc_to_bank_gain = 2.0; // 2 degrees bank per degree localizer deviation
    double max_bank_approach = 15.0; // Conservative bank limit for approach
    
    double target_bank = std::max(-max_bank_approach, std::min(max_bank_approach, 
                        loc_to_bank_gain * (-localizer_deviation_))); // Negative for correct direction
    
    // Calculate bank error
    double bank_error = target_bank - state.attitude.roll;
    
    // Implement PID control with tighter tolerances
    double p_term = gains.proportional * bank_error;
    
    error_integral_ += bank_error * dt;
    error_integral_ = std::max(-limits_.max_integral * 0.5, 
                              std::min(limits_.max_integral * 0.5, error_integral_));
    double i_term = gains.integral * error_integral_;
    
    double error_derivative = (bank_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative;
    
    // Additional damping for precision approach
    double roll_rate_damping = -0.3 * state.roll_rate;
    
    previous_error_ = bank_error;
    
    return p_term + i_term + d_term + roll_rate_damping;
}

} // namespace ap