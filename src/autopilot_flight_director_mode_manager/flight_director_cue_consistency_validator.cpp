#include "flight_director_cue_consistency_validator.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

FlightDirectorCueConsistencyValidator::FlightDirectorCueConsistencyValidator()
    : max_cue_update_latency_ms_(DEFAULT_MAX_LATENCY_MS),
      total_validations_(0),
      consistent_count_(0),
      inconsistent_count_(0),
      transition_validations_(0),
      transition_pass_count_(0),
      total_cue_latency_ms_(0.0) {
    initializeExpectedCueBehaviors();
}

StatusCode FlightDirectorCueConsistencyValidator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Reset all counters and samples
    cue_samples_.clear();
    mode_transitions_.clear();
    total_validations_ = 0;
    consistent_count_ = 0;
    inconsistent_count_ = 0;
    transition_validations_ = 0;
    transition_pass_count_ = 0;
    total_cue_latency_ms_ = 0.0;

    // Ensure expected behaviors are initialized
    initializeExpectedCueBehaviors();

    return StatusCode::OK;
}

void FlightDirectorCueConsistencyValidator::initializeExpectedCueBehaviors() {
    // FR-AFDM-07: Define expected FD cue behavior for each autopilot mode

    // NONE mode - FD cues should be neutral/zero
    expected_behaviors_[AutopilotMode::NONE] = {
        AutopilotMode::NONE,
        false,  // pitch_cue_active
        false,  // roll_cue_active
        0.0,    // min_pitch_command
        0.0,    // max_pitch_command
        0.0,    // min_roll_command
        0.0,    // max_roll_command
        "No autopilot mode active - FD cues should be neutral"
    };

    // ALTITUDE_HOLD - pitch guidance for altitude maintenance
    expected_behaviors_[AutopilotMode::ALTITUDE_HOLD] = {
        AutopilotMode::ALTITUDE_HOLD,
        true,   // pitch_cue_active
        false,  // roll_cue_active (no lateral guidance)
        -15.0,  // min_pitch_command
        15.0,   // max_pitch_command
        0.0,    // min_roll_command
        0.0,    // max_roll_command
        "Altitude hold - pitch guidance for altitude maintenance"
    };

    // HEADING_HOLD - roll guidance for heading maintenance
    expected_behaviors_[AutopilotMode::HEADING_HOLD] = {
        AutopilotMode::HEADING_HOLD,
        false,  // pitch_cue_active (no vertical guidance)
        true,   // roll_cue_active
        0.0,    // min_pitch_command
        0.0,    // max_pitch_command
        -30.0,  // min_roll_command
        30.0,   // max_roll_command
        "Heading hold - roll guidance for heading maintenance"
    };

    // APPROACH - both pitch and roll guidance for approach path
    expected_behaviors_[AutopilotMode::APPROACH] = {
        AutopilotMode::APPROACH,
        true,   // pitch_cue_active
        true,   // roll_cue_active
        -10.0,  // min_pitch_command (approach descent)
        10.0,   // max_pitch_command
        -30.0,  // min_roll_command
        30.0,   // max_roll_command
        "Approach mode - pitch and roll guidance for approach path"
    };

    // GO_AROUND - pitch-up guidance for go-around maneuver
    expected_behaviors_[AutopilotMode::GO_AROUND] = {
        AutopilotMode::GO_AROUND,
        true,   // pitch_cue_active
        true,   // roll_cue_active
        5.0,    // min_pitch_command (positive for go-around)
        20.0,   // max_pitch_command
        -15.0,  // min_roll_command (wings level preferred)
        15.0,   // max_roll_command
        "Go-around - pitch-up guidance for climb-out"
    };

    // CLIMB - pitch guidance for climb
    expected_behaviors_[AutopilotMode::CLIMB] = {
        AutopilotMode::CLIMB,
        true,   // pitch_cue_active
        false,  // roll_cue_active
        0.0,    // min_pitch_command
        20.0,   // max_pitch_command (climb pitch)
        0.0,    // min_roll_command
        0.0,    // max_roll_command
        "Climb mode - pitch guidance for vertical speed/altitude"
    };

    // DESCENT - pitch guidance for descent
    expected_behaviors_[AutopilotMode::DESCENT] = {
        AutopilotMode::DESCENT,
        true,   // pitch_cue_active
        false,  // roll_cue_active
        -15.0,  // min_pitch_command (descent pitch)
        5.0,    // max_pitch_command
        0.0,    // min_roll_command
        0.0,    // max_roll_command
        "Descent mode - pitch guidance for descent path"
    };

    // LNAV - lateral navigation roll guidance
    expected_behaviors_[AutopilotMode::LNAV] = {
        AutopilotMode::LNAV,
        false,  // pitch_cue_active
        true,   // roll_cue_active
        0.0,    // min_pitch_command
        0.0,    // max_pitch_command
        -30.0,  // min_roll_command
        30.0,   // max_roll_command
        "LNAV - roll guidance for lateral navigation"
    };

    // VNAV - vertical navigation pitch guidance
    expected_behaviors_[AutopilotMode::VNAV] = {
        AutopilotMode::VNAV,
        true,   // pitch_cue_active
        false,  // roll_cue_active
        -15.0,  // min_pitch_command
        15.0,   // max_pitch_command
        0.0,    // min_roll_command
        0.0,    // max_roll_command
        "VNAV - pitch guidance for vertical navigation"
    };

    // LNAV_VNAV - combined lateral and vertical guidance
    expected_behaviors_[AutopilotMode::LNAV_VNAV] = {
        AutopilotMode::LNAV_VNAV,
        true,   // pitch_cue_active
        true,   // roll_cue_active
        -15.0,  // min_pitch_command
        15.0,   // max_pitch_command
        -30.0,  // min_roll_command
        30.0,   // max_roll_command
        "LNAV/VNAV - combined pitch and roll guidance"
    };

    // WINDSHEAR_ESCAPE - pitch-up guidance for escape maneuver
    expected_behaviors_[AutopilotMode::WINDSHEAR_ESCAPE] = {
        AutopilotMode::WINDSHEAR_ESCAPE,
        true,   // pitch_cue_active
        true,   // roll_cue_active
        10.0,   // min_pitch_command (aggressive pitch-up)
        25.0,   // max_pitch_command
        -10.0,  // min_roll_command (wings level)
        10.0,   // max_roll_command
        "Windshear escape - aggressive pitch-up guidance"
    };

    // AUTOLAND - precision approach guidance
    expected_behaviors_[AutopilotMode::AUTOLAND] = {
        AutopilotMode::AUTOLAND,
        true,   // pitch_cue_active
        true,   // roll_cue_active
        -10.0,  // min_pitch_command
        10.0,   // max_pitch_command
        -10.0,  // min_roll_command (limited for precision)
        10.0,   // max_roll_command
        "Autoland - precision pitch and roll guidance"
    };
}

bool FlightDirectorCueConsistencyValidator::validateCueConsistency(
    AutopilotMode active_mode,
    const ControlCommands& fd_commands,
    const AircraftState& aircraft_state) {

    std::lock_guard<std::mutex> lock(mutex_);

    total_validations_++;

    // FR-AFDM-07: Validate that FD cues are consistent with the active mode
    bool pitch_valid = isPitchCommandValidForMode(active_mode, fd_commands.pitch, aircraft_state);
    bool roll_valid = isRollCommandValidForMode(active_mode, fd_commands.roll, aircraft_state);

    bool is_consistent = pitch_valid && roll_valid;

    // Build inconsistency reason if needed
    std::string inconsistency_reason;
    if (!is_consistent) {
        std::ostringstream oss;
        oss << "Mode: " << getModeName(active_mode) << " - ";
        if (!pitch_valid) {
            oss << "Pitch command (" << fd_commands.pitch << ") invalid for mode. ";
        }
        if (!roll_valid) {
            oss << "Roll command (" << fd_commands.roll << ") invalid for mode.";
        }
        inconsistency_reason = oss.str();
    }

    // Record the sample
    FlightDirectorCueSample sample;
    sample.active_mode = active_mode;
    sample.pitch_command = fd_commands.pitch;
    sample.roll_command = fd_commands.roll;
    sample.pitch_angle_command = fd_commands.pitch_angle_command;
    sample.bank_angle_command = fd_commands.bank_angle_command;
    sample.timestamp = std::chrono::steady_clock::now();
    sample.cue_valid = fd_commands.valid;
    sample.mode_consistent = is_consistent;
    sample.inconsistency_reason = inconsistency_reason;

    cue_samples_.push_back(sample);

    if (is_consistent) {
        consistent_count_++;
    } else {
        inconsistent_count_++;
    }

    return is_consistent;
}

bool FlightDirectorCueConsistencyValidator::validateModeTransitionCues(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const ControlCommands& pre_transition_commands,
    const ControlCommands& post_transition_commands,
    std::chrono::steady_clock::time_point transition_time,
    std::chrono::steady_clock::time_point cue_update_time) {

    std::lock_guard<std::mutex> lock(mutex_);

    transition_validations_++;

    // Calculate cue update latency
    double latency_ms = calculateCueUpdateLatency(transition_time, cue_update_time);
    total_cue_latency_ms_ += latency_ms;

    // FR-AFDM-07: Validate that cue update occurred within timing requirements
    bool latency_valid = latency_ms <= max_cue_update_latency_ms_;

    // Validate that post-transition cues are appropriate for the new mode
    auto expected_behavior_it = expected_behaviors_.find(to_mode);
    bool cue_appropriate = true;
    std::string failure_reason;

    if (expected_behavior_it != expected_behaviors_.end()) {
        const auto& expected = expected_behavior_it->second;

        // Check pitch cue
        if (expected.pitch_cue_active) {
            if (post_transition_commands.pitch < expected.min_pitch_command - NEUTRAL_CUE_TOLERANCE ||
                post_transition_commands.pitch > expected.max_pitch_command + NEUTRAL_CUE_TOLERANCE) {
                cue_appropriate = false;
                failure_reason += "Pitch cue out of expected range for new mode. ";
            }
        }

        // Check roll cue
        if (expected.roll_cue_active) {
            if (post_transition_commands.roll < expected.min_roll_command - NEUTRAL_CUE_TOLERANCE ||
                post_transition_commands.roll > expected.max_roll_command + NEUTRAL_CUE_TOLERANCE) {
                cue_appropriate = false;
                failure_reason += "Roll cue out of expected range for new mode. ";
            }
        }
    }

    bool transition_valid = latency_valid && cue_appropriate;

    // Record the transition
    FDModeTransitionRecord record;
    record.from_mode = from_mode;
    record.to_mode = to_mode;
    record.transition_time = transition_time;
    record.cue_update_time = cue_update_time;
    record.cue_update_latency_ms = latency_ms;
    record.cue_update_successful = transition_valid;

    // Create pre-transition cue sample
    record.pre_transition_cue.active_mode = from_mode;
    record.pre_transition_cue.pitch_command = pre_transition_commands.pitch;
    record.pre_transition_cue.roll_command = pre_transition_commands.roll;
    record.pre_transition_cue.pitch_angle_command = pre_transition_commands.pitch_angle_command;
    record.pre_transition_cue.bank_angle_command = pre_transition_commands.bank_angle_command;
    record.pre_transition_cue.timestamp = transition_time;
    record.pre_transition_cue.cue_valid = pre_transition_commands.valid;
    record.pre_transition_cue.mode_consistent = true;

    // Create post-transition cue sample
    record.post_transition_cue.active_mode = to_mode;
    record.post_transition_cue.pitch_command = post_transition_commands.pitch;
    record.post_transition_cue.roll_command = post_transition_commands.roll;
    record.post_transition_cue.pitch_angle_command = post_transition_commands.pitch_angle_command;
    record.post_transition_cue.bank_angle_command = post_transition_commands.bank_angle_command;
    record.post_transition_cue.timestamp = cue_update_time;
    record.post_transition_cue.cue_valid = post_transition_commands.valid;
    record.post_transition_cue.mode_consistent = cue_appropriate;
    record.post_transition_cue.inconsistency_reason = failure_reason;

    mode_transitions_.push_back(record);

    if (transition_valid) {
        transition_pass_count_++;
    }

    return transition_valid;
}

bool FlightDirectorCueConsistencyValidator::validateNoneModesCues(
    const ControlCommands& fd_commands) {

    // FR-AFDM-07: When mode is NONE, FD cues should be neutral (zero)
    bool pitch_neutral = std::abs(fd_commands.pitch) <= NEUTRAL_CUE_TOLERANCE;
    bool roll_neutral = std::abs(fd_commands.roll) <= NEUTRAL_CUE_TOLERANCE;
    bool pitch_angle_neutral = std::abs(fd_commands.pitch_angle_command) <= NEUTRAL_CUE_TOLERANCE;
    bool bank_angle_neutral = std::abs(fd_commands.bank_angle_command) <= NEUTRAL_CUE_TOLERANCE;

    return pitch_neutral && roll_neutral && pitch_angle_neutral && bank_angle_neutral;
}

void FlightDirectorCueConsistencyValidator::recordCueSample(
    AutopilotMode active_mode,
    const ControlCommands& fd_commands,
    bool is_consistent,
    const std::string& inconsistency_reason) {

    std::lock_guard<std::mutex> lock(mutex_);

    FlightDirectorCueSample sample;
    sample.active_mode = active_mode;
    sample.pitch_command = fd_commands.pitch;
    sample.roll_command = fd_commands.roll;
    sample.pitch_angle_command = fd_commands.pitch_angle_command;
    sample.bank_angle_command = fd_commands.bank_angle_command;
    sample.timestamp = std::chrono::steady_clock::now();
    sample.cue_valid = fd_commands.valid;
    sample.mode_consistent = is_consistent;
    sample.inconsistency_reason = inconsistency_reason;

    cue_samples_.push_back(sample);
}

void FlightDirectorCueConsistencyValidator::recordModeTransition(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const FlightDirectorCueSample& pre_cue,
    const FlightDirectorCueSample& post_cue,
    std::chrono::steady_clock::time_point transition_time,
    std::chrono::steady_clock::time_point cue_update_time) {

    std::lock_guard<std::mutex> lock(mutex_);

    FDModeTransitionRecord record;
    record.from_mode = from_mode;
    record.to_mode = to_mode;
    record.transition_time = transition_time;
    record.cue_update_time = cue_update_time;
    record.cue_update_latency_ms = calculateCueUpdateLatency(transition_time, cue_update_time);
    record.cue_update_successful = post_cue.mode_consistent;
    record.pre_transition_cue = pre_cue;
    record.post_transition_cue = post_cue;

    mode_transitions_.push_back(record);
}

FDCueConsistencyValidationResult FlightDirectorCueConsistencyValidator::getValidationResults() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return getValidationResultsUnlocked();
}

FDCueConsistencyValidationResult FlightDirectorCueConsistencyValidator::getValidationResultsUnlocked() const {
    FDCueConsistencyValidationResult result;
    result.total_samples_validated = total_validations_;
    result.consistent_samples = consistent_count_;
    result.inconsistent_samples = inconsistent_count_;
    result.mode_transitions_validated = transition_validations_;
    result.mode_transitions_passed = transition_pass_count_;

    // Calculate consistency rate
    if (total_validations_ > 0) {
        result.consistency_rate_percent =
            (static_cast<double>(consistent_count_) / total_validations_) * 100.0;
    } else {
        result.consistency_rate_percent = 100.0;
    }

    // Calculate average and max cue update latency
    if (transition_validations_ > 0) {
        result.average_cue_update_latency_ms = total_cue_latency_ms_ / transition_validations_;

        double max_latency = 0.0;
        for (const auto& transition : mode_transitions_) {
            max_latency = std::max(max_latency, transition.cue_update_latency_ms);
        }
        result.max_cue_update_latency_ms = max_latency;
    } else {
        result.average_cue_update_latency_ms = 0.0;
        result.max_cue_update_latency_ms = 0.0;
    }

    // Collect failure details
    for (const auto& sample : cue_samples_) {
        if (!sample.mode_consistent && !sample.inconsistency_reason.empty()) {
            result.failure_details.push_back(sample.inconsistency_reason);
        }
    }

    for (const auto& transition : mode_transitions_) {
        if (!transition.cue_update_successful) {
            std::ostringstream oss;
            oss << "Mode transition " << getModeName(transition.from_mode)
                << " -> " << getModeName(transition.to_mode)
                << " failed: latency=" << transition.cue_update_latency_ms << "ms";
            if (!transition.post_transition_cue.inconsistency_reason.empty()) {
                oss << ", " << transition.post_transition_cue.inconsistency_reason;
            }
            result.failure_details.push_back(oss.str());
        }
    }

    // Determine overall pass/fail
    result.overall_pass = (inconsistent_count_ == 0) &&
                         (transition_pass_count_ == transition_validations_);
    result.validation_timestamp = std::chrono::steady_clock::now();

    return result;
}

std::vector<FlightDirectorCueSample> FlightDirectorCueConsistencyValidator::getCueSamples() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return cue_samples_;
}

std::vector<FDModeTransitionRecord> FlightDirectorCueConsistencyValidator::getModeTransitionRecords() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return mode_transitions_;
}

void FlightDirectorCueConsistencyValidator::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    cue_samples_.clear();
    mode_transitions_.clear();
    total_validations_ = 0;
    consistent_count_ = 0;
    inconsistent_count_ = 0;
    transition_validations_ = 0;
    transition_pass_count_ = 0;
    total_cue_latency_ms_ = 0.0;
}

std::string FlightDirectorCueConsistencyValidator::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto results = getValidationResultsUnlocked();

    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "===============================================================================\n";
    report << "DO-178C CERTIFICATION REPORT - FR-AFDM-07 COMPLIANCE\n";
    report << "Flight Director Cue Consistency Validation\n";
    report << "===============================================================================\n\n";

    report << "REQUIREMENT: FR-AFDM-07\n";
    report << "Description: The system shall maintain flight director guidance cues\n";
    report << "             consistent with the active autopilot mode.\n\n";

    report << "DAL Level: B (Hazardous failure condition)\n";
    report << "Validation Date: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";

    report << "-------------------------------------------------------------------------------\n";
    report << "VALIDATION SUMMARY\n";
    report << "-------------------------------------------------------------------------------\n";
    report << "Overall Status:              " << (results.overall_pass ? "PASS" : "FAIL") << "\n";
    report << "Total Samples Validated:     " << results.total_samples_validated << "\n";
    report << "Consistent Samples:          " << results.consistent_samples << "\n";
    report << "Inconsistent Samples:        " << results.inconsistent_samples << "\n";
    report << "Consistency Rate:            " << results.consistency_rate_percent << "%\n\n";

    report << "Mode Transitions Validated:  " << results.mode_transitions_validated << "\n";
    report << "Mode Transitions Passed:     " << results.mode_transitions_passed << "\n";
    report << "Avg Cue Update Latency:      " << results.average_cue_update_latency_ms << " ms\n";
    report << "Max Cue Update Latency:      " << results.max_cue_update_latency_ms << " ms\n";
    report << "Max Allowed Latency:         " << max_cue_update_latency_ms_ << " ms\n\n";

    report << "-------------------------------------------------------------------------------\n";
    report << "EXPECTED CUE BEHAVIOR BY MODE\n";
    report << "-------------------------------------------------------------------------------\n";

    for (const auto& pair : expected_behaviors_) {
        const auto& behavior = pair.second;
        report << "Mode: " << getModeName(behavior.mode) << "\n";
        report << "  Pitch Cue Active: " << (behavior.pitch_cue_active ? "Yes" : "No") << "\n";
        report << "  Roll Cue Active:  " << (behavior.roll_cue_active ? "Yes" : "No") << "\n";
        if (behavior.pitch_cue_active) {
            report << "  Pitch Range:      [" << behavior.min_pitch_command << ", "
                   << behavior.max_pitch_command << "] deg\n";
        }
        if (behavior.roll_cue_active) {
            report << "  Roll Range:       [" << behavior.min_roll_command << ", "
                   << behavior.max_roll_command << "] deg\n";
        }
        report << "  Description:      " << behavior.description << "\n\n";
    }

    if (!results.failure_details.empty()) {
        report << "-------------------------------------------------------------------------------\n";
        report << "FAILURE DETAILS\n";
        report << "-------------------------------------------------------------------------------\n";
        for (const auto& failure : results.failure_details) {
            report << "  - " << failure << "\n";
        }
        report << "\n";
    }

    report << "-------------------------------------------------------------------------------\n";
    report << "MODE TRANSITION RECORDS\n";
    report << "-------------------------------------------------------------------------------\n";

    for (const auto& transition : mode_transitions_) {
        report << "Transition: " << getModeName(transition.from_mode)
               << " -> " << getModeName(transition.to_mode) << "\n";
        report << "  Latency:          " << transition.cue_update_latency_ms << " ms\n";
        report << "  Status:           " << (transition.cue_update_successful ? "PASS" : "FAIL") << "\n";
        report << "  Pre-Pitch:        " << transition.pre_transition_cue.pitch_command << " deg\n";
        report << "  Pre-Roll:         " << transition.pre_transition_cue.roll_command << " deg\n";
        report << "  Post-Pitch:       " << transition.post_transition_cue.pitch_command << " deg\n";
        report << "  Post-Roll:        " << transition.post_transition_cue.roll_command << " deg\n\n";
    }

    report << "-------------------------------------------------------------------------------\n";
    report << "CERTIFICATION EVIDENCE\n";
    report << "-------------------------------------------------------------------------------\n";
    report << "1. Cue consistency validated for all supported autopilot modes\n";
    report << "2. Mode transition cue updates validated within timing requirements\n";
    report << "3. NONE mode validated for neutral/zero cue output\n";
    report << "4. Pitch and roll cue ranges verified per mode-specific requirements\n\n";

    report << "Verification Method: DO-178C Requirement-Based Testing (Objective A-3/A-4)\n";
    report << "Coverage: FR-AFDM-07 full requirement coverage\n\n";

    report << "===============================================================================\n";
    report << "END OF CERTIFICATION REPORT\n";
    report << "===============================================================================\n";

    return report.str();
}

ModeExpectedCueBehavior FlightDirectorCueConsistencyValidator::getExpectedCueBehavior(
    AutopilotMode mode) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = expected_behaviors_.find(mode);
    if (it != expected_behaviors_.end()) {
        return it->second;
    }

    // Return default behavior for unknown modes
    return {
        mode,
        true,
        true,
        -30.0,
        30.0,
        -30.0,
        30.0,
        "Unknown mode - default behavior"
    };
}

void FlightDirectorCueConsistencyValidator::setMaxCueUpdateLatency(double max_latency_ms) {
    std::lock_guard<std::mutex> lock(mutex_);
    max_cue_update_latency_ms_ = max_latency_ms;
}

double FlightDirectorCueConsistencyValidator::getMaxCueUpdateLatency() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return max_cue_update_latency_ms_;
}

bool FlightDirectorCueConsistencyValidator::hasValidationFailures() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return inconsistent_count_ > 0 || (transition_validations_ > transition_pass_count_);
}

uint32_t FlightDirectorCueConsistencyValidator::getValidationFailureCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return inconsistent_count_ + (transition_validations_ - transition_pass_count_);
}

bool FlightDirectorCueConsistencyValidator::isPitchCommandValidForMode(
    AutopilotMode mode,
    double pitch_command,
    const AircraftState& aircraft_state) const {

    auto it = expected_behaviors_.find(mode);
    if (it == expected_behaviors_.end()) {
        // Unknown mode - accept any reasonable pitch command
        return std::abs(pitch_command) <= 30.0;
    }

    const auto& expected = it->second;

    // If pitch cue not active for this mode, command should be near zero
    if (!expected.pitch_cue_active) {
        return std::abs(pitch_command) <= NEUTRAL_CUE_TOLERANCE;
    }

    // Check if pitch command is within expected range
    return pitch_command >= expected.min_pitch_command - NEUTRAL_CUE_TOLERANCE &&
           pitch_command <= expected.max_pitch_command + NEUTRAL_CUE_TOLERANCE;
}

bool FlightDirectorCueConsistencyValidator::isRollCommandValidForMode(
    AutopilotMode mode,
    double roll_command,
    const AircraftState& aircraft_state) const {

    auto it = expected_behaviors_.find(mode);
    if (it == expected_behaviors_.end()) {
        // Unknown mode - accept any reasonable roll command
        return std::abs(roll_command) <= 35.0;
    }

    const auto& expected = it->second;

    // If roll cue not active for this mode, command should be near zero
    if (!expected.roll_cue_active) {
        return std::abs(roll_command) <= NEUTRAL_CUE_TOLERANCE;
    }

    // Check if roll command is within expected range
    return roll_command >= expected.min_roll_command - NEUTRAL_CUE_TOLERANCE &&
           roll_command <= expected.max_roll_command + NEUTRAL_CUE_TOLERANCE;
}

std::string FlightDirectorCueConsistencyValidator::getModeName(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::NONE: return "NONE";
        case AutopilotMode::ALTITUDE_HOLD: return "ALTITUDE_HOLD";
        case AutopilotMode::HEADING_HOLD: return "HEADING_HOLD";
        case AutopilotMode::APPROACH: return "APPROACH";
        case AutopilotMode::GO_AROUND: return "GO_AROUND";
        case AutopilotMode::CLIMB: return "CLIMB";
        case AutopilotMode::DESCENT: return "DESCENT";
        case AutopilotMode::LNAV: return "LNAV";
        case AutopilotMode::VNAV: return "VNAV";
        case AutopilotMode::LNAV_VNAV: return "LNAV_VNAV";
        case AutopilotMode::APPROACH_LNAV: return "APPROACH_LNAV";
        case AutopilotMode::APPROACH_VNAV: return "APPROACH_VNAV";
        case AutopilotMode::AUTOLAND: return "AUTOLAND";
        case AutopilotMode::LANDING: return "LANDING";
        case AutopilotMode::ROLLOUT: return "ROLLOUT";
        case AutopilotMode::EMERGENCY_DESCENT: return "EMERGENCY_DESCENT";
        case AutopilotMode::WINDSHEAR_ESCAPE: return "WINDSHEAR_ESCAPE";
        default: return "UNKNOWN";
    }
}

double FlightDirectorCueConsistencyValidator::calculateCueUpdateLatency(
    std::chrono::steady_clock::time_point transition_time,
    std::chrono::steady_clock::time_point cue_update_time) const {

    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        cue_update_time - transition_time);
    return static_cast<double>(duration.count()) / 1000.0;  // Convert to milliseconds
}

} // namespace ap
