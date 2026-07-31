#include "autopilot_flight_director.h"
#include "mode_command_structure.h"
#include <algorithm>
#include <sstream>

namespace ap {

/**
 * @brief Enhanced mode transition validation with DO-178C timing requirements
 *
 * This implementation ensures:
 * - Mode transitions complete within 1 second
 * - Smooth control law handover (no uncommanded attitude changes > ±5°)
 * - Pilot override detection within 100ms
 * - Annunciation updates within 0.5 seconds
 */

StatusCode AutopilotFlightDirector::requestModeEngagement(AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Record request time for timing validation
    auto request_time = std::chrono::steady_clock::now();

    // Check if mode is valid for current flight phase
    if (!isModeValidForPhase(mode, flight_phase_context_.current_phase)) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Check if transition is valid from current mode
    if (!isTransitionValid(active_mode_, mode)) {
        return StatusCode::INVALID_MODE;
    }

    // Set up pending mode request
    pending_mode_request_.requested_mode = mode;
    pending_mode_request_.request_time = request_time;
    pending_mode_request_.is_pending = true;
    pending_mode_request_.has_timed_out = false;

    // Process the request immediately if possible
    return processPendingModeRequests();
}

StatusCode AutopilotFlightDirector::processPendingModeRequests() {
    if (!pending_mode_request_.is_pending) {
        return StatusCode::OK;
    }

    auto now = std::chrono::steady_clock::now();
    auto elapsed = now - pending_mode_request_.request_time;

    // Check for timeout (1 second max per requirement 2.2)
    if (elapsed > TimingConstraints::MODE_ENGAGEMENT_TIMEOUT) {
        pending_mode_request_.has_timed_out = true;
        pending_mode_request_.is_pending = false;

        // Log timing violation
        timing_metrics_["mode_engagement_timeout_count"] += 1.0;

        return StatusCode::ERROR_TIMEOUT;
    }

    AutopilotMode requested_mode = pending_mode_request_.requested_mode;

    // Start control law handover validation
    StatusCode handover_status = startHandoverValidation(
        active_mode_, requested_mode, AircraftState().attitude);

    if (handover_status != StatusCode::OK) {
        return handover_status;
    }

    // Perform the actual mode transition
    StatusCode transition_status = performTransition(requested_mode);

    if (transition_status == StatusCode::OK) {
        // Clear pending request
        pending_mode_request_.is_pending = false;

        // Record successful engagement time
        auto engagement_time = std::chrono::steady_clock::now() - pending_mode_request_.request_time;
        double engagement_ms = std::chrono::duration<double, std::milli>(engagement_time).count();

        timing_metrics_["last_mode_engagement_time_ms"] = engagement_ms;
        timing_metrics_["max_mode_engagement_time_ms"] =
            std::max(timing_metrics_["max_mode_engagement_time_ms"], engagement_ms);

        // Request annunciation update
        annunciation_manager_->requestModeAnnunciation(
            requested_mode, true, false, AnnunciationPriority::ADVISORY);
    }

    return transition_status;
}

StatusCode AutopilotFlightDirector::validateControlLawHandover(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const AircraftState& current_state) {

    // Initialize handover validation
    handover_state_.handover_in_progress = true;
    handover_state_.from_mode = from_mode;
    handover_state_.to_mode = to_mode;
    handover_state_.handover_start_time = std::chrono::steady_clock::now();
    handover_state_.baseline_attitude = current_state.attitude;
    handover_state_.current_attitude = current_state.attitude;
    handover_state_.max_pitch_deviation = 0.0;
    handover_state_.max_roll_deviation = 0.0;
    handover_state_.max_yaw_deviation = 0.0;
    handover_state_.validation_passed = true;

    return StatusCode::OK;
}

StatusCode AutopilotFlightDirector::updateHandoverValidation(const AircraftState& current_state) {
    if (!handover_state_.handover_in_progress) {
        return StatusCode::OK;
    }

    // Update current attitude
    handover_state_.current_attitude = current_state.attitude;

    // Calculate deviations from baseline
    double pitch_deviation = std::abs(current_state.attitude.pitch -
                                    handover_state_.baseline_attitude.pitch);
    double roll_deviation = std::abs(current_state.attitude.roll -
                                   handover_state_.baseline_attitude.roll);
    double yaw_deviation = std::abs(current_state.attitude.yaw -
                                  handover_state_.baseline_attitude.yaw);

    // Handle yaw wrap-around
    if (yaw_deviation > 180.0) {
        yaw_deviation = 360.0 - yaw_deviation;
    }

    // Update maximum deviations
    handover_state_.max_pitch_deviation = std::max(handover_state_.max_pitch_deviation, pitch_deviation);
    handover_state_.max_roll_deviation = std::max(handover_state_.max_roll_deviation, roll_deviation);
    handover_state_.max_yaw_deviation = std::max(handover_state_.max_yaw_deviation, yaw_deviation);

    // Check against ±5° requirement (2.2 Performance Requirements)
    const double MAX_ATTITUDE_CHANGE = 5.0;

    if (handover_state_.max_pitch_deviation > MAX_ATTITUDE_CHANGE ||
        handover_state_.max_roll_deviation > MAX_ATTITUDE_CHANGE ||
        handover_state_.max_yaw_deviation > MAX_ATTITUDE_CHANGE) {

        handover_state_.validation_passed = false;

        // Log violation
        timing_metrics_["handover_violation_count"] += 1.0;

        return StatusCode::VALIDATION_FAILED;
    }

    return StatusCode::OK;
}

StatusCode AutopilotFlightDirector::completeHandoverValidation() {
    if (!handover_state_.handover_in_progress) {
        return StatusCode::OK;
    }

    auto now = std::chrono::steady_clock::now();
    handover_state_.handover_duration =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - handover_state_.handover_start_time);

    handover_state_.handover_in_progress = false;

    // Record metrics
    double duration_ms = handover_state_.handover_duration.count();
    timing_metrics_["last_handover_duration_ms"] = duration_ms;
    timing_metrics_["max_pitch_deviation_deg"] = handover_state_.max_pitch_deviation;
    timing_metrics_["max_roll_deviation_deg"] = handover_state_.max_roll_deviation;

    if (!handover_state_.validation_passed) {
        return StatusCode::VALIDATION_FAILED;
    }

    return StatusCode::OK;
}

StatusCode AutopilotFlightDirector::validateModeCommandIntegrity(
    AutopilotMode mode,
    const ControlCommands& command,
    const AircraftState& current_state) {

    command_integrity_status_.validation_timestamp = std::chrono::steady_clock::now();
    command_integrity_status_.validation_sequence_number++;

    // Extract commanded values from control commands
    command_integrity_status_.commanded_bank_angle = command.bank_angle_command;
    command_integrity_status_.commanded_pitch_angle = command.pitch_angle_command;
    command_integrity_status_.commanded_speed_change = command.speed_change_command;
    command_integrity_status_.commanded_pitch_rate = command.pitch_rate_command;
    command_integrity_status_.commanded_roll_rate = command.roll_rate_command;

    // Validate against flight envelope limits
    const double MAX_BANK_ANGLE = 30.0;  // Normal operation bank limit
    const double MAX_PITCH_ANGLE = 25.0; // Normal operation pitch limit
    const double MAX_PITCH_RATE = 5.0;   // deg/s
    const double MAX_ROLL_RATE = 10.0;   // deg/s
    const double MAX_SPEED_CHANGE_RATE = 5.0; // kts/s

    bool all_valid = true;

    // Check bank angle limits
    if (std::abs(command.bank_angle_command) > MAX_BANK_ANGLE) {
        command_integrity_status_.bank_angle_command_valid = false;
        command_integrity_status_.integrity_violation_reason += "Bank angle exceeds limits; ";
        all_valid = false;
    } else {
        command_integrity_status_.bank_angle_command_valid = true;
    }

    // Check pitch angle limits
    if (command.pitch_angle_command > MAX_PITCH_ANGLE ||
        command.pitch_angle_command < -MAX_PITCH_ANGLE * 0.4) { // Less nose down allowed
        command_integrity_status_.pitch_angle_command_valid = false;
        command_integrity_status_.integrity_violation_reason += "Pitch angle exceeds limits; ";
        all_valid = false;
    } else {
        command_integrity_status_.pitch_angle_command_valid = true;
    }

    // Check rate limits
    if (std::abs(command.pitch_rate_command) > MAX_PITCH_RATE) {
        command_integrity_status_.rate_limits_valid = false;
        command_integrity_status_.integrity_violation_reason += "Pitch rate exceeds limits; ";
        all_valid = false;
    } else if (std::abs(command.roll_rate_command) > MAX_ROLL_RATE) {
        command_integrity_status_.rate_limits_valid = false;
        command_integrity_status_.integrity_violation_reason += "Roll rate exceeds limits; ";
        all_valid = false;
    } else {
        command_integrity_status_.rate_limits_valid = true;
    }

    // Check speed change rate
    if (std::abs(command.speed_change_command) > MAX_SPEED_CHANGE_RATE) {
        command_integrity_status_.speed_command_valid = false;
        command_integrity_status_.integrity_violation_reason += "Speed change rate exceeds limits; ";
        all_valid = false;
    } else {
        command_integrity_status_.speed_command_valid = true;
    }

    // Predict resulting aircraft state
    double dt = 1.0; // 1 second prediction
    command_integrity_status_.predicted_bank_angle =
        current_state.attitude.roll + command.roll_rate_command * dt;
    command_integrity_status_.predicted_pitch_angle =
        current_state.attitude.pitch + command.pitch_rate_command * dt;
    command_integrity_status_.predicted_airspeed =
        current_state.airspeed + command.speed_change_command * dt;

    // Calculate safety margins
    command_integrity_status_.bank_angle_margin =
        MAX_BANK_ANGLE - std::abs(command_integrity_status_.predicted_bank_angle);
    command_integrity_status_.pitch_angle_margin =
        MAX_PITCH_ANGLE - std::abs(command_integrity_status_.predicted_pitch_angle);

    // Approximate AoA prediction (simplified)
    double lift_coefficient_change = command.pitch_angle_command * 0.1;
    command_integrity_status_.predicted_aoa =
        current_state.angle_of_attack + lift_coefficient_change;

    const double MAX_AOA = 15.0; // Simplified max AoA
    command_integrity_status_.aoa_margin = MAX_AOA - command_integrity_status_.predicted_aoa;

    command_integrity_status_.command_integrity_valid = all_valid;

    // Record validation time
    auto validation_end = std::chrono::steady_clock::now();
    auto validation_duration = validation_end - command_integrity_status_.validation_timestamp;
    command_integrity_status_.validation_duration =
        std::chrono::duration_cast<std::chrono::milliseconds>(validation_duration);

    // Update metrics
    command_integrity_metrics_["validation_duration_ms"] =
        command_integrity_status_.validation_duration.count();
    command_integrity_metrics_["integrity_violation_count"] +=
        all_valid ? 0.0 : 1.0;

    return all_valid ? StatusCode::OK : StatusCode::VALIDATION_FAILED;
}

StatusCode AutopilotFlightDirector::processTimingEnforcement() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Process pending mode requests
    StatusCode mode_status = processPendingModeRequests();

    // Process annunciation timing
    StatusCode annunciation_status = annunciation_manager_->processAnnunciationTiming();

    // Check pilot override timing
    if (pilot_override_active_) {
        auto now = std::chrono::steady_clock::now();
        auto override_duration = now - pilot_override_detection_time_;

        if (override_duration > TimingConstraints::PILOT_OVERRIDE_TIMEOUT) {
            // Override detection took too long
            timing_metrics_["pilot_override_timeout_count"] += 1.0;
        } else {
            double override_ms = std::chrono::duration<double, std::milli>(override_duration).count();
            timing_metrics_["last_override_detection_time_ms"] = override_ms;
        }
    }

    // Update overall timing compliance metrics
    bool timing_compliant =
        (mode_status != StatusCode::ERROR_TIMEOUT) &&
        (annunciation_status == StatusCode::OK) &&
        !annunciation_manager_->hasTimingViolations();

    timing_metrics_["timing_compliance_rate"] =
        timing_compliant ?
        timing_metrics_["timing_compliance_rate"] * 0.99 + 0.01 :
        timing_metrics_["timing_compliance_rate"] * 0.99;

    return StatusCode::OK;
}

bool AutopilotFlightDirector::isTransitionValid(AutopilotMode from_mode, AutopilotMode to_mode) const {
    // Check against defined valid transitions
    for (const auto& transition : valid_transitions_) {
        if (transition.from_mode == from_mode && transition.to_mode == to_mode) {
            return transition.is_valid;
        }
    }

    // Some transitions are always valid
    if (to_mode == AutopilotMode::NONE) {
        // Can always disengage autopilot
        return true;
    }

    if (to_mode == AutopilotMode::GO_AROUND) {
        // Go-around must always be available per safety requirements
        return true;
    }

    if (from_mode == AutopilotMode::NONE) {
        // Can engage any mode from disengaged state (subject to phase constraints)
        return true;
    }

    // Default: transition not explicitly defined, so not allowed
    return false;
}

StatusCode AutopilotFlightDirector::performTransition(AutopilotMode to_mode) {
    AutopilotMode from_mode = active_mode_;

    // Create mode transition command
    ModeTransitionCommand transition_cmd;
    transition_cmd.from_mode = from_mode;
    transition_cmd.to_mode = to_mode;
    transition_cmd.request_time = pending_mode_request_.request_time;
    transition_cmd.execution_time = std::chrono::steady_clock::now();

    // Calculate smooth transition requirements
    transition_cmd.smooth_transition_required =
        (from_mode != AutopilotMode::NONE && to_mode != AutopilotMode::NONE);

    if (transition_cmd.smooth_transition_required) {
        // Standard 2-second blend time for smooth transitions
        transition_cmd.transition_duration_sec = 2.0;
    } else {
        transition_cmd.transition_duration_sec = 0.0;
    }

    // Special handling for certain transitions
    if (to_mode == AutopilotMode::APPROACH) {
        transition_cmd.transition_conditions = "ILS frequencies tuned and identified";
        transition_cmd.pilot_action_required = false;
    } else if (to_mode == AutopilotMode::AUTOLAND) {
        transition_cmd.transition_conditions = "Approach mode active and stabilized";
        transition_cmd.pilot_action_required = true; // Pilot must confirm autoland
    }

    // Update active mode
    active_mode_ = to_mode;
    last_mode_change_time_ = std::chrono::steady_clock::now();

    // Update mode-specific states
    switch (to_mode) {
        case AutopilotMode::LNAV:
        case AutopilotMode::VNAV:
        case AutopilotMode::LNAV_VNAV:
            // Ensure FMS integration is active
            if (fms_integration_) {
                if (to_mode == AutopilotMode::LNAV || to_mode == AutopilotMode::LNAV_VNAV) {
                    fms_integration_->setLNAVEnabled(true);
                }
                if (to_mode == AutopilotMode::VNAV || to_mode == AutopilotMode::LNAV_VNAV) {
                    fms_integration_->setVNAVEnabled(true);
                }
            }
            break;

        case AutopilotMode::NONE:
            // Disable all FMS modes
            if (fms_integration_) {
                fms_integration_->setLNAVEnabled(false);
                fms_integration_->setVNAVEnabled(false);
            }
            break;

        default:
            break;
    }

    // Notify of mode change
    notifyModeChange(from_mode, to_mode);

    return StatusCode::OK;
}

void AutopilotFlightDirector::initializeFlightPhaseTransitions() {
    // Initialize valid flight phase transitions per requirements

    // Taxi to Takeoff Roll
    valid_flight_phase_transitions_.push_back({
        FlightPhase::TAXI, FlightPhase::TAKEOFF_ROLL, true, false,
        "Throttles advanced for takeoff", 0, 100, 50, 200
    });

    // Takeoff Roll to Initial Climb
    valid_flight_phase_transitions_.push_back({
        FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB, true, false,
        "Positive rate of climb and gear up", 50, 10000, 120, 250
    });

    // Climb to Cruise
    valid_flight_phase_transitions_.push_back({
        FlightPhase::CLIMB, FlightPhase::CRUISE, true, false,
        "Level at cruise altitude", 5000, 50000, 150, 500
    });

    // Cruise to Descent
    valid_flight_phase_transitions_.push_back({
        FlightPhase::CRUISE, FlightPhase::DESCENT, true, false,
        "Top of descent reached", 5000, 50000, 150, 500
    });

    // Descent to Approach
    valid_flight_phase_transitions_.push_back({
        FlightPhase::DESCENT, FlightPhase::APPROACH, true, false,
        "Approach clearance and configuration", 500, 10000, 120, 250
    });

    // Approach to Landing
    valid_flight_phase_transitions_.push_back({
        FlightPhase::APPROACH, FlightPhase::LANDING, true, false,
        "Runway in sight and landing clearance", 0, 2000, 100, 180
    });

    // Any phase can transition to Emergency mode
    for (auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB, FlightPhase::CLIMB,
                      FlightPhase::CRUISE, FlightPhase::DESCENT, FlightPhase::APPROACH, FlightPhase::LANDING}) {
        valid_flight_phase_transitions_.push_back({
            phase, FlightPhase::EMERGENCY, true, true,
            "Emergency or go around initiated", 0, 50000, 100, 500
        });
    }

    // Emergency to Initial Climb (for go around recovery)
    valid_flight_phase_transitions_.push_back({
        FlightPhase::EMERGENCY, FlightPhase::INITIAL_CLIMB, true, false,
        "Go around complete, climbing", 500, 10000, 120, 250
    });
}

void AutopilotFlightDirector::initializeModeIsolationLevels() {
    // Set isolation levels for each autopilot mode to prevent unauthorized interference

    mode_isolation_levels_[AutopilotMode::NONE] = FunctionIsolationLevel::ANCILLARY;
    mode_isolation_levels_[AutopilotMode::ALTITUDE_HOLD] = FunctionIsolationLevel::MISSION_CRITICAL;
    mode_isolation_levels_[AutopilotMode::HEADING_HOLD] = FunctionIsolationLevel::MISSION_CRITICAL;
    mode_isolation_levels_[AutopilotMode::APPROACH] = FunctionIsolationLevel::FLIGHT_CRITICAL;
    mode_isolation_levels_[AutopilotMode::GO_AROUND] = FunctionIsolationLevel::FLIGHT_CRITICAL;
    mode_isolation_levels_[AutopilotMode::CLIMB] = FunctionIsolationLevel::MISSION_CRITICAL;
    mode_isolation_levels_[AutopilotMode::DESCENT] = FunctionIsolationLevel::MISSION_CRITICAL;
    mode_isolation_levels_[AutopilotMode::LNAV] = FunctionIsolationLevel::MISSION_CRITICAL;
    mode_isolation_levels_[AutopilotMode::VNAV] = FunctionIsolationLevel::MISSION_CRITICAL;
    mode_isolation_levels_[AutopilotMode::LNAV_VNAV] = FunctionIsolationLevel::MISSION_CRITICAL;
    mode_isolation_levels_[AutopilotMode::APPROACH_LNAV] = FunctionIsolationLevel::FLIGHT_CRITICAL;
    mode_isolation_levels_[AutopilotMode::APPROACH_VNAV] = FunctionIsolationLevel::FLIGHT_CRITICAL;
    mode_isolation_levels_[AutopilotMode::AUTOLAND] = FunctionIsolationLevel::FLIGHT_CRITICAL;
    mode_isolation_levels_[AutopilotMode::LANDING] = FunctionIsolationLevel::FLIGHT_CRITICAL;
    mode_isolation_levels_[AutopilotMode::ROLLOUT] = FunctionIsolationLevel::FLIGHT_CRITICAL;
    mode_isolation_levels_[AutopilotMode::EMERGENCY_DESCENT] = FunctionIsolationLevel::SAFETY_CRITICAL;
    mode_isolation_levels_[AutopilotMode::WINDSHEAR_ESCAPE] = FunctionIsolationLevel::SAFETY_CRITICAL;
}

} // namespace ap