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

PitchControlLaw::PitchControlLaw(const AircraftConfiguration& config)
    : aircraft_config_(config),
      target_altitude_(0.0),
      target_vertical_speed_(0.0),
      target_pitch_(0.0),
      glide_slope_(-3.0),
      previous_error_(0.0),
      error_integral_(0.0),
      previous_command_(0.0),
      previous_altitude_(0.0),
      last_execution_time_(std::chrono::steady_clock::now()),
      filtered_altitude_error_(0.0),
      filtered_vertical_speed_(0.0),
      vertical_speed_estimator_initialized_(false) {
    
    // Initialize control limits based on aircraft configuration
    limits_.max_command = 1.0;
    limits_.min_command = -1.0;
    limits_.max_rate = 2.0;  // Maximum 2 units/second rate of change
    limits_.max_integral = 10.0;
    
    // Initialize phase-specific gains
    // TAKEOFF: Aggressive response for quick attitude control
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::TAKEOFF)] = {
        .proportional = 2.5, .integral = 0.2, .derivative = 0.8, .feed_forward = 0.1
    };
    
    // CLIMB: Moderate response for sustained climb
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CLIMB)] = {
        .proportional = 2.0, .integral = 0.15, .derivative = 0.6, .feed_forward = 0.05
    };
    
    // CRUISE: Gentle response for comfort and efficiency
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)] = {
        .proportional = 1.5, .integral = 0.1, .derivative = 0.5, .feed_forward = 0.02
    };
    
    // DESCENT: Moderate response for controlled descent
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::DESCENT)] = {
        .proportional = 1.8, .integral = 0.12, .derivative = 0.55, .feed_forward = 0.03
    };
    
    // APPROACH: Precise response for accurate tracking
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::APPROACH)] = {
        .proportional = 2.2, .integral = 0.18, .derivative = 0.7, .feed_forward = 0.08
    };
    
    // LANDING: Very precise response for final approach
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::LANDING)] = {
        .proportional = 2.8, .integral = 0.25, .derivative = 0.9, .feed_forward = 0.12
    };
    
    // GO_AROUND: Aggressive response for emergency climb
    phase_gains_[static_cast<size_t>(ControlLawFlightPhase::GO_AROUND)] = {
        .proportional = 3.0, .integral = 0.3, .derivative = 1.0, .feed_forward = 0.15
    };
}

ControlCommands PitchControlLaw::execute(const AircraftState& state, AutopilotMode mode,
                                        ControlLawFlightPhase phase, double dt) {
    // DR-FCC-04: WCET instrumentation for pitch control law execution
    // Per CR-PT-05: Worst case execution time analysis for time critical functions
    CONTROL_LAW_WCET_PITCH(mode, phase);

    // Validate inputs
    bool dt_invalid = (dt <= 0.0 || dt > 0.1);
    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "dt_validation", dt_invalid,
                            "dt <= 0.0 || dt > 0.1");
    if (dt_invalid) {
        dt = 0.02;
    }

    ControlCommands commands;

    // Check if the control law is valid for current state
    bool state_invalid = !isValid(state);
    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "state_validation", state_invalid,
                            "!isValid(state)");
    if (state_invalid) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Pitch control law invalid for current state - returning neutral command");
        commands.elevator = 0.0;
        return commands;
    }

    // Get gains for current flight phase with timing instrumentation
    ControlGains gains;
    {
        auto gain_scope = ControlLawWCETInstrumentation::getInstance()
            .startGainLookupScope("PitchControlLaw", mode, phase);
        gains = getGainsForPhase(phase);
    }

    double elevator_command = 0.0;

    // Calculate control command based on autopilot mode
    // Branch tracking for MC/DC coverage per CR-SW-01
    bool is_altitude_hold = (mode == AutopilotMode::ALTITUDE_HOLD);
    bool is_climb_descent = (mode == AutopilotMode::CLIMB || mode == AutopilotMode::DESCENT);
    bool is_approach = (mode == AutopilotMode::APPROACH);
    bool is_go_around = (mode == AutopilotMode::GO_AROUND);
    bool is_heading_hold = (mode == AutopilotMode::HEADING_HOLD);

    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "mode_altitude_hold", is_altitude_hold,
                            "mode == ALTITUDE_HOLD");
    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "mode_climb_descent", is_climb_descent,
                            "mode == CLIMB || mode == DESCENT");
    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "mode_approach", is_approach,
                            "mode == APPROACH");
    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "mode_go_around", is_go_around,
                            "mode == GO_AROUND");
    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "mode_heading_hold", is_heading_hold,
                            "mode == HEADING_HOLD");

    // PID computation with timing instrumentation
    {
        auto pid_scope = ControlLawWCETInstrumentation::getInstance()
            .startPIDComputationScope("PitchControlLaw", mode, phase);

        switch (mode) {
            case AutopilotMode::ALTITUDE_HOLD:
                elevator_command = calculateAltitudeHoldCommand(state, phase, dt);
                break;

            case AutopilotMode::CLIMB:
            case AutopilotMode::DESCENT:
                elevator_command = calculateVerticalSpeedCommand(state, phase, dt);
                break;

            case AutopilotMode::APPROACH: {
                elevator_command = calculateAltitudeHoldCommand(state, phase, dt);
                bool has_glide_slope = std::abs(glide_slope_) > 0.1;
                CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "glide_slope_active",
                                        has_glide_slope, "abs(glide_slope_) > 0.1");
                if (has_glide_slope) {
                    double glide_slope_command = calculatePitchAttitudeCommand(state, phase, dt);
                    elevator_command = 0.7 * elevator_command + 0.3 * glide_slope_command;
                }
                break;
            }

            case AutopilotMode::GO_AROUND:
                setTargetPitch(10.0);
                elevator_command = calculatePitchAttitudeCommand(state, phase, dt);
                break;

            case AutopilotMode::HEADING_HOLD:
                setTargetPitch(0.0);
                elevator_command = calculatePitchAttitudeCommand(state, phase, dt);
                break;

            case AutopilotMode::NONE:
            default:
                setTargetPitch(state.attitude.pitch);
                elevator_command = calculatePitchAttitudeCommand(state, phase, dt);
                break;
        }
    }

    // Apply rate limiting for smooth control with timing instrumentation
    {
        auto rate_scope = ControlLawWCETInstrumentation::getInstance()
            .startRateLimitingScope("PitchControlLaw", mode, phase);
        elevator_command = applyRateLimiting(elevator_command, dt);
    }

    // Apply safety limits
    elevator_command = std::max(limits_.min_command,
                               std::min(limits_.max_command, elevator_command));

    // Apply flight envelope protection if available with timing instrumentation
    bool has_fep = (fep_ != nullptr);
    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "fep_available", has_fep, "fep_ != nullptr");
    if (has_fep) {
        auto fep_scope = ControlLawWCETInstrumentation::getInstance()
            .startFEPCoordinationScope(mode, phase);
        ControlCommands temp_commands;
        temp_commands.elevator = elevator_command;
        temp_commands = fep_->protectCommands(temp_commands);
        elevator_command = temp_commands.elevator;
    }

    // Apply stall protection if available with timing instrumentation
    bool has_sps = (sps_ != nullptr);
    CONTROL_LAW_BRANCH_EXPR("PitchControlLaw::execute", "sps_available", has_sps, "sps_ != nullptr");
    if (has_sps) {
        auto sps_scope = ControlLawWCETInstrumentation::getInstance()
            .startSPSCoordinationScope(mode, phase);
        ControlCommands temp_commands;
        temp_commands.elevator = elevator_command;
        temp_commands = sps_->protectCommands(temp_commands);
        elevator_command = temp_commands.elevator;
    }

    // Store for next iteration
    previous_command_ = elevator_command;

    commands.elevator = elevator_command;
    return commands;
}

void PitchControlLaw::reset() {
    previous_error_ = 0.0;
    error_integral_ = 0.0;
    previous_command_ = 0.0;
    previous_altitude_ = 0.0;
    filtered_altitude_error_ = 0.0;
    filtered_vertical_speed_ = 0.0;
    vertical_speed_estimator_initialized_ = false;
    last_execution_time_ = std::chrono::steady_clock::now();
}

bool PitchControlLaw::isValid(const AircraftState& state) const {
    // Check for valid airspeed (stall protection)
    if (state.airspeed < aircraft_config_.stall_speed * 1.3) {
        return false; // Too close to stall speed
    }
    
    // Check for valid airspeed (overspeed protection) 
    if (state.airspeed > aircraft_config_.max_speed * 0.95) {
        return false; // Too close to maximum speed
    }
    
    // Check for extreme pitch angles
    if (std::abs(state.attitude.pitch) > 35.0) {
        return false; // Pitch angle too extreme for normal autopilot operation
    }
    
    // Check for excessive angle of attack
    if (std::abs(state.angle_of_attack) > 20.0) {
        return false; // AoA too high for safe operation
    }
    
    // Check for reasonable altitude (not negative, not too high)
    if (state.altitude < -1000.0 || state.altitude > 50000.0) {
        return false; // Altitude out of reasonable range
    }
    
    return true;
}

void PitchControlLaw::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void PitchControlLaw::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void PitchControlLaw::setTargetAltitude(Feet altitude) {
    target_altitude_ = altitude;
}

void PitchControlLaw::setTargetVerticalSpeed(double vertical_speed) {
    // Limit vertical speed to reasonable values
    target_vertical_speed_ = std::max(-3000.0, std::min(3000.0, vertical_speed));
}

void PitchControlLaw::setTargetPitch(Degrees pitch) {
    // Limit pitch to safe values
    target_pitch_ = std::max(-15.0, std::min(20.0, pitch));
}

void PitchControlLaw::setGlideSlope(Degrees glide_slope) {
    // Typical glide slopes are between -1 and -7 degrees
    glide_slope_ = std::max(-10.0, std::min(0.0, glide_slope));
}

ControlGains PitchControlLaw::getGainsForPhase(ControlLawFlightPhase phase) const {
    size_t phase_index = static_cast<size_t>(phase);
    if (phase_index >= phase_gains_.size()) {
        // Default to cruise gains if invalid phase
        return phase_gains_[static_cast<size_t>(ControlLawFlightPhase::CRUISE)];
    }
    return phase_gains_[phase_index];
}

double PitchControlLaw::applyRateLimiting(double command, double dt) {
    double max_change = limits_.max_rate * dt;
    double change = command - previous_command_;
    
    if (change > max_change) {
        return previous_command_ + max_change;
    } else if (change < -max_change) {
        return previous_command_ - max_change;
    }
    
    return command;
}

double PitchControlLaw::calculateAltitudeHoldCommand(const AircraftState& state, 
                                                    ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);
    
    // Calculate altitude error
    double altitude_error = target_altitude_ - state.altitude;
    
    // Apply filtering to reduce noise
    double filter_alpha = 0.1; // Low-pass filter coefficient
    filtered_altitude_error_ = filter_alpha * altitude_error + 
                              (1.0 - filter_alpha) * filtered_altitude_error_;
    
    // Convert altitude error to target pitch (outer loop)
    double altitude_to_pitch_gain = 0.05; // 1 degree pitch per 20 feet error
    double target_pitch_from_alt = std::max(-10.0, std::min(15.0, 
                                   altitude_to_pitch_gain * filtered_altitude_error_));
    
    // Calculate pitch error (inner loop)
    double pitch_error = target_pitch_from_alt - state.attitude.pitch;
    
    // Implement PID control
    double p_term = gains.proportional * pitch_error;
    
    // Integral term with anti-windup
    error_integral_ += pitch_error * dt;
    error_integral_ = std::max(-limits_.max_integral, 
                              std::min(limits_.max_integral, error_integral_));
    double i_term = gains.integral * error_integral_;
    
    // Derivative term
    double error_derivative = (pitch_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative;
    
    // Feed-forward term based on altitude rate
    double altitude_rate = (state.altitude - previous_altitude_) / dt;
    double ff_term = gains.feed_forward * altitude_rate * 0.01; // Scale factor
    
    previous_error_ = pitch_error;
    previous_altitude_ = state.altitude;
    
    // Calculate total command (negative for pitch up)
    return -(p_term + i_term + d_term + ff_term);
}

double PitchControlLaw::calculateVerticalSpeedCommand(const AircraftState& state,
                                                     ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);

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
        constexpr double FILTER_ALPHA = 0.2;
        filtered_vertical_speed_ = FILTER_ALPHA * raw_vertical_speed +
                                  (1.0 - FILTER_ALPHA) * filtered_vertical_speed_;

        // Clamp filtered value to physically reasonable limits
        constexpr double MAX_CLIMB_RATE_FPM = 6000.0;
        constexpr double MAX_DESCENT_RATE_FPM = -8000.0;
        filtered_vertical_speed_ = std::max(MAX_DESCENT_RATE_FPM,
                                           std::min(MAX_CLIMB_RATE_FPM, filtered_vertical_speed_));

        current_vertical_speed = filtered_vertical_speed_;
    } else {
        // First iteration: use state provided vertical speed if available
        // Per FR-SIF-08: Provide fused state estimates to flight control system
        filtered_vertical_speed_ = state.vertical_speed;
        current_vertical_speed = filtered_vertical_speed_;
        vertical_speed_estimator_initialized_ = true;
    }

    // Store current altitude for next iteration
    previous_altitude_ = state.altitude;

    // Calculate vertical speed error
    double vs_error = target_vertical_speed_ - current_vertical_speed;

    // Convert vertical speed error to target pitch
    double vs_to_pitch_gain = 0.002;
    double target_pitch_from_vs = std::max(-15.0, std::min(15.0,
                                 vs_to_pitch_gain * vs_error));

    // Calculate pitch error
    double pitch_error = target_pitch_from_vs - state.attitude.pitch;

    // Implement PID control
    double p_term = gains.proportional * pitch_error;

    error_integral_ += pitch_error * dt;
    error_integral_ = std::max(-limits_.max_integral,
                              std::min(limits_.max_integral, error_integral_));
    double i_term = gains.integral * error_integral_;

    double error_derivative = (pitch_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative;

    previous_error_ = pitch_error;

    return -(p_term + i_term + d_term);
}

double PitchControlLaw::calculatePitchAttitudeCommand(const AircraftState& state, 
                                                     ControlLawFlightPhase phase, double dt) {
    ControlGains gains = getGainsForPhase(phase);
    
    // Direct pitch attitude control
    double pitch_error = target_pitch_ - state.attitude.pitch;
    
    // Implement PID control
    double p_term = gains.proportional * pitch_error;
    
    error_integral_ += pitch_error * dt;
    error_integral_ = std::max(-limits_.max_integral, 
                              std::min(limits_.max_integral, error_integral_));
    double i_term = gains.integral * error_integral_;
    
    double error_derivative = (pitch_error - previous_error_) / dt;
    double d_term = gains.derivative * error_derivative;
    
    // Add damping based on pitch rate
    double pitch_rate_damping = -0.1 * state.pitch_rate; // Degrees per second
    
    previous_error_ = pitch_error;

    return -(p_term + i_term + d_term) + pitch_rate_damping;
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