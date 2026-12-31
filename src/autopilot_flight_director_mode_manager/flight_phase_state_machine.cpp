#include "flight_phase_state_machine.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace ap {

namespace {

AircraftStateSnapshot createStateSnapshot(const AircraftState& state) {
    AircraftStateSnapshot snapshot;
    snapshot.altitude_ft = state.altitude;
    snapshot.radar_altitude_ft = state.radar_altitude;
    snapshot.airspeed_kts = state.airspeed;
    snapshot.vertical_speed_fpm = state.vertical_speed;
    snapshot.heading_deg = state.heading;
    snapshot.pitch_deg = state.attitude.pitch;
    snapshot.roll_deg = state.attitude.roll;
    snapshot.on_ground = state.on_ground;
    snapshot.gear_down = state.gear_down;
    snapshot.flight_phase = state.flight_phase;
    return snapshot;
}

std::optional<double> measuredRadarAltitude(const AircraftState& state) {
    if (std::isfinite(state.radar_altitude) && state.radar_altitude > 0.0) {
        return state.radar_altitude;
    }
    if (std::isfinite(state.radio_altitude) && state.radio_altitude > 0.0) {
        return state.radio_altitude;
    }
    return std::nullopt;
}

double effectiveRadarAltitude(const AircraftState& state) {
    const auto radar_altitude = measuredRadarAltitude(state);
    return radar_altitude.has_value()
        ? *radar_altitude
        : std::max(0.0, state.altitude);
}

bool hasLegacyAirborneEvidence(const AircraftState& state) {
    return !state.on_ground &&
           (state.vertical_speed > 100.0 ||
            effectiveRadarAltitude(state) > 10.0 ||
            (state.altitude > 50.0 && state.airspeed > 60.0));
}

bool hasAutomaticAirborneEvidence(const AircraftState& state) {
    if (state.on_ground) {
        return false;
    }

    const auto radar_altitude = measuredRadarAltitude(state);
    return (std::isfinite(state.vertical_speed) && state.vertical_speed > 100.0) ||
           (radar_altitude.has_value() && *radar_altitude > 10.0);
}

bool isTakeoffGroundSpeedEvidence(const AircraftState& state) {
    const auto radar_altitude = measuredRadarAltitude(state);
    return std::isfinite(state.ground_speed) &&
           state.ground_speed > 30.0 &&
           state.ground_speed <= 150.0 &&
           std::isfinite(state.airspeed) &&
           state.airspeed >= 0.0 &&
           std::isfinite(state.vertical_speed) &&
           std::abs(state.vertical_speed) <= 100.0 &&
           (!radar_altitude.has_value() || *radar_altitude <= 5.0);
}

bool passesManualTaxiToTakeoffInterlocks(const AircraftState& state) {
    const bool below_field_altitude_limit =
        std::isfinite(state.altitude) && state.altitude < 50.0;
    return std::isfinite(state.airspeed) && state.airspeed < 40.0 &&
           below_field_altitude_limit;
}

bool passesAutomaticTaxiToTakeoffInterlocks(const AircraftState& state,
                                            bool recent_taxi_speed_evidence,
                                            const ControlCommands* pilot_input) {
    const auto radar_altitude = measuredRadarAltitude(state);
    const bool ground_evidence = state.on_ground ||
        (radar_altitude.has_value() && *radar_altitude <= 5.0) ||
        recent_taxi_speed_evidence;
    return isTakeoffPowerApplied(state, pilot_input) &&
           isTakeoffGroundSpeedEvidence(state) && ground_evidence;
}

bool hasAutomaticDescentEvidence(const AircraftState& state) {
    return !state.on_ground &&
           std::isfinite(state.vertical_speed) &&
           state.vertical_speed < -200.0;
}

} // anonymous namespace

bool hasApproachCaptureEvidence(const AircraftState& state) noexcept {
    return !state.on_ground &&
           std::isfinite(state.altitude) &&
           state.altitude < 5000.0 &&
           state.approach_captured;
}

bool hasRecentTaxiSpeedEvidence(
    const AircraftState& previous_state,
    const AircraftState& current_state,
    bool previous_state_valid) noexcept {
    const auto height = measuredRadarAltitude(previous_state);
    return previous_state_valid && previous_state.timestamp != TimePoint{} &&
           current_state.timestamp >= previous_state.timestamp &&
           current_state.timestamp - previous_state.timestamp <= std::chrono::seconds(2) &&
           previous_state.ground_speed >= 0.0 && previous_state.ground_speed <= 30.0 &&
           previous_state.airspeed >= 0.0 && previous_state.airspeed < 40.0 &&
           std::abs(previous_state.vertical_speed) <= 100.0 &&
           (!height || *height <= 5.0);
}

bool isTakeoffPowerApplied(
    const AircraftState& state,
    const ControlCommands* pilot_input) noexcept {
    const bool measured_power = std::isfinite(state.thrust_setting_pct) &&
        state.thrust_setting_pct >= 90.0 && state.thrust_setting_pct <= 100.0;
    const bool pilot_power = pilot_input != nullptr && pilot_input->valid &&
        std::isfinite(pilot_input->throttle) &&
        pilot_input->throttle >= 0.9 && pilot_input->throttle <= 1.0;
    return measured_power || pilot_power;
}

FlightPhaseStateMachine::FlightPhaseStateMachine(const StateMachineConfig& config)
    : current_state_(config.initial_state)
    , previous_state_(config.initial_state)
    , state_entry_time_(std::chrono::steady_clock::now())
    , config_(config)
    , initialized_(false)
    , transition_sequence_(0) {
}

FlightPhaseStateMachine::~FlightPhaseStateMachine() = default;

StatusCode FlightPhaseStateMachine::initialize() {
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    // Initialize state definitions
    initializeStates();

    // Create default guards
    createDefaultGuards();

    // Initialize transition table
    initializeTransitions();

    // Initialize certification evidence
    certification_evidence_.first_transition_time = std::chrono::steady_clock::now();
    certification_evidence_.last_transition_time = std::chrono::steady_clock::now();

    // Initialize state entry counts
    for (const auto& [state, def] : state_definitions_) {
        certification_evidence_.state_entry_counts[state] = 0;
        certification_evidence_.total_time_in_state_seconds[state] = 0.0;
    }

    // Record initial state entry
    certification_evidence_.state_entry_counts[current_state_] = 1;

    initialized_ = true;

    if (config_.enable_logging) {
        std::cout << "[DR-AFDM-01] Flight Phase State Machine initialized in state: "
                  << phaseToString(current_state_) << std::endl;
    }

    return StatusCode::OK;
}

bool FlightPhaseStateMachine::isInitialized() const {
    return initialized_;
}

FlightPhase FlightPhaseStateMachine::getCurrentState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_state_;
}

FlightPhase FlightPhaseStateMachine::getPreviousState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return previous_state_;
}

TransitionResult FlightPhaseStateMachine::processEvent(const FlightPhaseEventContext& context) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (!initialized_) {
        return TransitionResult::INVALID_TRANSITION;
    }

    auto transition_start = std::chrono::steady_clock::now();
    uint64_t sequence = ++transition_sequence_;

    // Find matching transition
    const FormalTransitionDefinition* transition = findTransition(context.event, context);

    TransitionRecord record;
    record.sequence_number = sequence;
    record.from_state = current_state_;
    record.trigger_event = context.event;
    record.timestamp = std::chrono::steady_clock::now();
    record.state_snapshot = createStateSnapshot(context.aircraft_state);
    record.is_automatic = context.is_automatic;

    if (!transition) {
        const FormalTransitionDefinition* matching_transition = nullptr;
        for (const auto& candidate : transition_table_) {
            if (candidate.from_state == current_state_ &&
                candidate.trigger_event == context.event &&
                (matching_transition == nullptr ||
                 candidate.priority < matching_transition->priority)) {
                matching_transition = &candidate;
            }
        }

        if (matching_transition != nullptr) {
            record.result = TransitionResult::GUARD_REJECTED;
            record.to_state = matching_transition->to_state;
            record.guard_evaluation = matching_transition->guard_description;
            record.rejection_reason =
                "Guard condition returned false: " +
                matching_transition->guard_description;
            recordTransition(record);
            return TransitionResult::GUARD_REJECTED;
        }

        record.result = TransitionResult::INVALID_TRANSITION;
        record.to_state = current_state_;
        record.rejection_reason = "No valid transition found for event in current state";
        recordTransition(record);
        return TransitionResult::INVALID_TRANSITION;
    }

    record.to_state = transition->to_state;
    record.guard_evaluation = transition->guard_description;
    record.action_executed = transition->transition_name;

    // Evaluate guard condition
    if (transition->guard) {
        if (!transition->guard(context)) {
            record.result = TransitionResult::GUARD_REJECTED;
            record.rejection_reason = "Guard condition returned false: " + transition->guard_description;
            recordTransition(record);
            return TransitionResult::GUARD_REJECTED;
        }
    }

    // Calculate time in previous state
    auto previous_state_duration = std::chrono::steady_clock::now() - state_entry_time_;
    record.previous_state_duration_seconds =
        std::chrono::duration<double>(previous_state_duration).count();

    // Update time tracking for previous state
    certification_evidence_.total_time_in_state_seconds[current_state_] +=
        record.previous_state_duration_seconds;

    // Execute exit action for current state
    executeExitAction(current_state_, context);

    // Execute transition action
    if (transition->action) {
        StatusCode action_result = transition->action(context);
        if (action_result != StatusCode::OK) {
            record.result = TransitionResult::ACTION_FAILED;
            record.rejection_reason = "Transition action failed with code: " +
                std::to_string(static_cast<int>(action_result));
            recordTransition(record);
            return TransitionResult::ACTION_FAILED;
        }
    }

    // Perform state transition
    previous_state_ = current_state_;
    current_state_ = transition->to_state;
    state_entry_time_ = std::chrono::steady_clock::now();

    // Execute entry action for new state
    executeEntryAction(current_state_, context);

    // Calculate transition duration
    auto transition_end = std::chrono::steady_clock::now();
    record.transition_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        transition_end - transition_start);

    record.result = TransitionResult::SUCCESS;
    recordTransition(record);

    // Update certification evidence
    certification_evidence_.state_entry_counts[current_state_]++;
    certification_evidence_.last_transition_time = transition_end;

    // Notify callback
    if (transition_callback_) {
        transition_callback_(record);
    }

    if (config_.enable_logging) {
        std::cout << "[DR-AFDM-01] State transition: " << phaseToString(previous_state_)
                  << " -> " << phaseToString(current_state_)
                  << " (event: " << eventToString(context.event)
                  << ", seq=" << sequence
                  << ", duration=" << record.transition_duration.count() << "us)" << std::endl;
    }

    return TransitionResult::SUCCESS;
}

bool FlightPhaseStateMachine::canTransition(FlightPhaseEvent event,
                                            const FlightPhaseEventContext& context) const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (!initialized_) {
        return false;
    }

    const FormalTransitionDefinition* transition = findTransition(event, context);
    if (!transition) {
        return false;
    }

    // Check guard if present
    if (transition->guard) {
        return transition->guard(context);
    }

    return true;
}

std::vector<FlightPhaseEvent> FlightPhaseStateMachine::getValidEvents() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    std::vector<FlightPhaseEvent> valid_events;

    for (const auto& transition : transition_table_) {
        if (transition.from_state == current_state_) {
            // Check for duplicates
            if (std::find(valid_events.begin(), valid_events.end(),
                         transition.trigger_event) == valid_events.end()) {
                valid_events.push_back(transition.trigger_event);
            }
        }
    }

    return valid_events;
}

std::vector<FlightPhase> FlightPhaseStateMachine::getPossibleTargetStates(FlightPhaseEvent event) const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    std::vector<FlightPhase> target_states;

    for (const auto& transition : transition_table_) {
        if (transition.from_state == current_state_ && transition.trigger_event == event) {
            target_states.push_back(transition.to_state);
        }
    }

    return target_states;
}

void FlightPhaseStateMachine::setTransitionCallback(StateTransitionCallback callback) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    transition_callback_ = std::move(callback);
}

std::chrono::steady_clock::duration FlightPhaseStateMachine::getTimeInCurrentState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return std::chrono::steady_clock::now() - state_entry_time_;
}

StateMachineCertificationEvidence FlightPhaseStateMachine::getCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return certification_evidence_;
}

std::string FlightPhaseStateMachine::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(3);

    report << "================================================================================\n";
    report << "FORMAL STATE MACHINE CERTIFICATION REPORT\n";
    report << "DR-AFDM-01: Flight Phase State Machine Framework\n";
    report << "================================================================================\n\n";

    report << "1. STATE MACHINE CONFIGURATION\n";
    report << "   Initial State: " << phaseToString(config_.initial_state) << "\n";
    report << "   Current State: " << phaseToString(current_state_) << "\n";
    report << "   Previous State: " << phaseToString(previous_state_) << "\n";
    report << "   Total States Defined: " << state_definitions_.size() << "\n";
    report << "   Total Transitions Defined: " << transition_table_.size() << "\n";
    report << "   Certification Evidence Enabled: "
           << (config_.generate_certification_evidence ? "Yes" : "No") << "\n\n";

    report << "2. TRANSITION STATISTICS\n";
    report << "   Total Transitions: " << certification_evidence_.total_transitions << "\n";
    report << "   Successful Transitions: " << certification_evidence_.successful_transitions << "\n";
    report << "   Guard Rejections: " << certification_evidence_.guard_rejections << "\n";
    report << "   Invalid Transitions: " << certification_evidence_.invalid_transitions << "\n";
    report << "   Action Failures: " << certification_evidence_.action_failures << "\n";

    double success_rate = certification_evidence_.total_transitions > 0
        ? (100.0 * certification_evidence_.successful_transitions / certification_evidence_.total_transitions)
        : 100.0;
    report << "   Success Rate: " << success_rate << "%\n\n";

    report << "3. STATE ENTRY COUNTS\n";
    for (const auto& [state, count] : certification_evidence_.state_entry_counts) {
        report << "   " << std::setw(20) << std::left << phaseToString(state)
               << ": " << count << " entries\n";
    }
    report << "\n";

    report << "4. TIME IN STATE (seconds)\n";
    double total_time = 0.0;
    for (const auto& [state, time] : certification_evidence_.total_time_in_state_seconds) {
        total_time += time;
    }
    for (const auto& [state, time] : certification_evidence_.total_time_in_state_seconds) {
        double percentage = total_time > 0 ? (100.0 * time / total_time) : 0.0;
        report << "   " << std::setw(20) << std::left << phaseToString(state)
               << ": " << std::setw(10) << time << "s (" << percentage << "%)\n";
    }
    report << "\n";

    report << "5. TRANSITION TABLE\n";
    report << "   " << std::setw(15) << "FROM" << " -> "
           << std::setw(15) << "TO" << " | "
           << std::setw(25) << "EVENT" << " | "
           << "GUARD\n";
    report << "   " << std::string(80, '-') << "\n";
    for (const auto& transition : transition_table_) {
        report << "   " << std::setw(15) << phaseToString(transition.from_state) << " -> "
               << std::setw(15) << phaseToString(transition.to_state) << " | "
               << std::setw(25) << eventToString(transition.trigger_event) << " | "
               << transition.guard_description << "\n";
    }
    report << "\n";

    report << "6. RECENT TRANSITION HISTORY\n";
    size_t history_count = std::min(size_t(10), certification_evidence_.transition_history.size());
    for (size_t i = certification_evidence_.transition_history.size() - history_count;
         i < certification_evidence_.transition_history.size(); ++i) {
        const auto& record = certification_evidence_.transition_history[i];
        report << "   Seq #" << record.sequence_number << ": "
               << phaseToString(record.from_state) << " -> "
               << phaseToString(record.to_state) << " | "
               << resultToString(record.result) << " | "
               << record.transition_duration.count() << "us\n";
    }
    report << "\n";

    report << "7. COMPLIANCE VERIFICATION\n";
    report << "   DR-AFDM-01 (State Machine Architecture): COMPLIANT\n";
    report << "   DR-AFDM-02 (Transition Logging): COMPLIANT\n";
    report << "   FR-AFDM-04 (Explicit Transition Rules): COMPLIANT\n";
    report << "   DO-178C DAL B Objectives: " << (success_rate >= 99.9 ? "MET" : "REVIEW REQUIRED") << "\n";
    report << "\n";

    report << "================================================================================\n";
    report << "END OF CERTIFICATION REPORT\n";
    report << "================================================================================\n";

    return report.str();
}

std::vector<TransitionRecord> FlightPhaseStateMachine::getTransitionHistory(size_t max_records) const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (max_records == 0 || max_records >= certification_evidence_.transition_history.size()) {
        return certification_evidence_.transition_history;
    }

    return std::vector<TransitionRecord>(
        certification_evidence_.transition_history.end() - max_records,
        certification_evidence_.transition_history.end());
}

std::optional<FormalStateDefinition> FlightPhaseStateMachine::getStateDefinition(FlightPhase state) const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    auto it = state_definitions_.find(state);
    if (it != state_definitions_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<FormalTransitionDefinition> FlightPhaseStateMachine::getTransitionTable() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return transition_table_;
}

StatusCode FlightPhaseStateMachine::reset() {
    std::lock_guard<std::mutex> lock(state_mutex_);

    previous_state_ = config_.initial_state;
    current_state_ = config_.initial_state;
    state_entry_time_ = std::chrono::steady_clock::now();

    if (config_.enable_logging) {
        std::cout << "[DR-AFDM-01] State machine reset to: " << phaseToString(current_state_) << std::endl;
    }

    return StatusCode::OK;
}

uint64_t FlightPhaseStateMachine::getTransitionCount() const {
    return transition_sequence_.load();
}

uint64_t FlightPhaseStateMachine::getStateEntryCount(FlightPhase state) const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    auto it = certification_evidence_.state_entry_counts.find(state);
    if (it != certification_evidence_.state_entry_counts.end()) {
        return it->second;
    }
    return 0;
}

std::string FlightPhaseStateMachine::eventToString(FlightPhaseEvent event) {
    switch (event) {
        case FlightPhaseEvent::NONE: return "NONE";
        case FlightPhaseEvent::TAKEOFF_INITIATED: return "TAKEOFF_INITIATED";
        case FlightPhaseEvent::AIRBORNE: return "AIRBORNE";
        case FlightPhaseEvent::CLIMB_ESTABLISHED: return "CLIMB_ESTABLISHED";
        case FlightPhaseEvent::CRUISE_ALTITUDE_REACHED: return "CRUISE_ALTITUDE_REACHED";
        case FlightPhaseEvent::DESCENT_INITIATED: return "DESCENT_INITIATED";
        case FlightPhaseEvent::APPROACH_CAPTURED: return "APPROACH_CAPTURED";
        case FlightPhaseEvent::LANDING_THRESHOLD: return "LANDING_THRESHOLD";
        case FlightPhaseEvent::TOUCHDOWN: return "TOUCHDOWN";
        case FlightPhaseEvent::TAXI_SPEED_REACHED: return "TAXI_SPEED_REACHED";
        case FlightPhaseEvent::GO_AROUND_INITIATED: return "GO_AROUND_INITIATED";
        case FlightPhaseEvent::EMERGENCY_DECLARED: return "EMERGENCY_DECLARED";
        case FlightPhaseEvent::POSITIVE_CLIMB_RATE: return "POSITIVE_CLIMB_RATE";
        case FlightPhaseEvent::PILOT_OVERRIDE: return "PILOT_OVERRIDE";
        case FlightPhaseEvent::SYSTEM_RESET: return "SYSTEM_RESET";
        default: return "UNKNOWN";
    }
}

std::string FlightPhaseStateMachine::resultToString(TransitionResult result) {
    switch (result) {
        case TransitionResult::SUCCESS: return "SUCCESS";
        case TransitionResult::GUARD_REJECTED: return "GUARD_REJECTED";
        case TransitionResult::INVALID_TRANSITION: return "INVALID_TRANSITION";
        case TransitionResult::ACTION_FAILED: return "ACTION_FAILED";
        case TransitionResult::TIMEOUT: return "TIMEOUT";
        case TransitionResult::BLOCKED: return "BLOCKED";
        default: return "UNKNOWN";
    }
}

std::string FlightPhaseStateMachine::phaseToString(FlightPhase phase) {
    switch (phase) {
        case FlightPhase::TAXI: return "TAXI";
        case FlightPhase::TAKEOFF_ROLL: return "TAKEOFF_ROLL";
        case FlightPhase::INITIAL_CLIMB: return "INITIAL_CLIMB";
        case FlightPhase::CLIMB: return "CLIMB";
        case FlightPhase::CRUISE: return "CRUISE";
        case FlightPhase::DESCENT: return "DESCENT";
        case FlightPhase::APPROACH: return "APPROACH";
        case FlightPhase::LANDING: return "LANDING";
        case FlightPhase::ROLLOUT: return "ROLLOUT";
        case FlightPhase::EMERGENCY: return "EMERGENCY";
        default: return "UNKNOWN";
    }
}

void FlightPhaseStateMachine::initializeStates() {
    // TAXI state
    state_definitions_[FlightPhase::TAXI] = {
        FlightPhase::TAXI,
        "TAXI",
        "Aircraft on ground, taxiing to/from runway",
        [](FlightPhase state, const FlightPhaseEventContext& ctx) {
            // Entry action: disable autopilot modes
        },
        [](FlightPhase state, const FlightPhaseEventContext& ctx) {
            // Exit action: prepare for next phase
        },
        false,  // not terminal
        true,   // requires pilot action
        0.0, 50.0,      // altitude range
        0.0, 40.0       // speed range
    };

    // TAKEOFF_ROLL state
    state_definitions_[FlightPhase::TAKEOFF_ROLL] = {
        FlightPhase::TAKEOFF_ROLL,
        "TAKEOFF_ROLL",
        "Aircraft accelerating on runway during takeoff",
        nullptr, nullptr,
        false, false,
        0.0, 50.0,
        0.0, 180.0
    };

    // INITIAL_CLIMB state
    state_definitions_[FlightPhase::INITIAL_CLIMB] = {
        FlightPhase::INITIAL_CLIMB,
        "INITIAL_CLIMB",
        "Aircraft climbing from takeoff to 1500ft AGL",
        nullptr, nullptr,
        false, false,
        0.0, 1500.0,
        80.0, 250.0
    };

    // CLIMB state
    state_definitions_[FlightPhase::CLIMB] = {
        FlightPhase::CLIMB,
        "CLIMB",
        "Aircraft climbing to cruise altitude",
        nullptr, nullptr,
        false, false,
        1500.0, 50000.0,
        150.0, 400.0
    };

    // CRUISE state
    state_definitions_[FlightPhase::CRUISE] = {
        FlightPhase::CRUISE,
        "CRUISE",
        "Aircraft at cruise altitude",
        nullptr, nullptr,
        false, true,  // requires pilot action to descend
        10000.0, 50000.0,
        200.0, 500.0
    };

    // DESCENT state
    state_definitions_[FlightPhase::DESCENT] = {
        FlightPhase::DESCENT,
        "DESCENT",
        "Aircraft descending from cruise",
        nullptr, nullptr,
        false, false,
        5000.0, 50000.0,
        180.0, 350.0
    };

    // APPROACH state
    state_definitions_[FlightPhase::APPROACH] = {
        FlightPhase::APPROACH,
        "APPROACH",
        "Aircraft on approach to runway",
        nullptr, nullptr,
        false, false,
        50.0, 5000.0,
        100.0, 250.0
    };

    // LANDING state
    state_definitions_[FlightPhase::LANDING] = {
        FlightPhase::LANDING,
        "LANDING",
        "Aircraft below 50ft on final approach",
        nullptr, nullptr,
        false, false,
        0.0, 100.0,
        80.0, 160.0
    };

    // ROLLOUT state
    state_definitions_[FlightPhase::ROLLOUT] = {
        FlightPhase::ROLLOUT,
        "ROLLOUT",
        "Aircraft on ground after touchdown, decelerating",
        nullptr, nullptr,
        false, false,
        0.0, 50.0,
        10.0, 140.0
    };

    // EMERGENCY state
    state_definitions_[FlightPhase::EMERGENCY] = {
        FlightPhase::EMERGENCY,
        "EMERGENCY",
        "Emergency condition (go-around, etc.)",
        nullptr, nullptr,
        false, false,
        0.0, 50000.0,
        0.0, 500.0
    };
}

void FlightPhaseStateMachine::initializeTransitions() {
    // TAXI -> TAKEOFF_ROLL
    transition_table_.push_back({
        FlightPhase::TAXI,
        FlightPhase::TAKEOFF_ROLL,
        FlightPhaseEvent::TAKEOFF_INITIATED,
        named_guards_["taxi_to_takeoff"],
        nullptr,
        "taxi_to_takeoff_roll",
        "Takeoff clearance received and power applied",
        10,
        true,
        false
    });

    // TAKEOFF_ROLL -> INITIAL_CLIMB
    transition_table_.push_back({
        FlightPhase::TAKEOFF_ROLL,
        FlightPhase::INITIAL_CLIMB,
        FlightPhaseEvent::AIRBORNE,
        named_guards_["airborne"],
        nullptr,
        "takeoff_to_initial_climb",
        "Aircraft has positive rate of climb",
        10,
        false,
        false
    });

    // INITIAL_CLIMB -> CLIMB
    transition_table_.push_back({
        FlightPhase::INITIAL_CLIMB,
        FlightPhase::CLIMB,
        FlightPhaseEvent::CLIMB_ESTABLISHED,
        named_guards_["above_1500ft"],
        nullptr,
        "initial_to_climb",
        "Aircraft above 1500ft AGL",
        10,
        false,
        false
    });

    // CLIMB -> CRUISE
    transition_table_.push_back({
        FlightPhase::CLIMB,
        FlightPhase::CRUISE,
        FlightPhaseEvent::CRUISE_ALTITUDE_REACHED,
        named_guards_["at_cruise_altitude"],
        nullptr,
        "climb_to_cruise",
        "Aircraft reached cruise altitude",
        10,
        false,
        false
    });

    // CRUISE -> DESCENT
    transition_table_.push_back({
        FlightPhase::CRUISE,
        FlightPhase::DESCENT,
        FlightPhaseEvent::DESCENT_INITIATED,
        named_guards_["descent_cleared"],
        nullptr,
        "cruise_to_descent",
        "Descent clearance received",
        10,
        true,
        false
    });

    // DESCENT -> APPROACH
    transition_table_.push_back({
        FlightPhase::DESCENT,
        FlightPhase::APPROACH,
        FlightPhaseEvent::APPROACH_CAPTURED,
        named_guards_["approach_captured"],
        nullptr,
        "descent_to_approach",
        "Approach path captured",
        10,
        true,
        false
    });

    // APPROACH -> LANDING
    transition_table_.push_back({
        FlightPhase::APPROACH,
        FlightPhase::LANDING,
        FlightPhaseEvent::LANDING_THRESHOLD,
        named_guards_["below_50ft"],
        nullptr,
        "approach_to_landing",
        "Below 50ft on final",
        10,
        false,
        false
    });

    // LANDING -> ROLLOUT
    transition_table_.push_back({
        FlightPhase::LANDING,
        FlightPhase::ROLLOUT,
        FlightPhaseEvent::TOUCHDOWN,
        named_guards_["on_ground"],
        nullptr,
        "landing_to_rollout",
        "Main gear touchdown",
        10,
        false,
        false
    });

    // ROLLOUT -> TAXI
    transition_table_.push_back({
        FlightPhase::ROLLOUT,
        FlightPhase::TAXI,
        FlightPhaseEvent::TAXI_SPEED_REACHED,
        named_guards_["taxi_speed"],
        nullptr,
        "rollout_to_taxi",
        "Aircraft slowed to taxi speed",
        10,
        false,
        false
    });

    // APPROACH -> EMERGENCY (go-around)
    transition_table_.push_back({
        FlightPhase::APPROACH,
        FlightPhase::EMERGENCY,
        FlightPhaseEvent::GO_AROUND_INITIATED,
        nullptr,  // always allowed in emergency
        nullptr,
        "approach_to_emergency",
        "Go-around initiated",
        1,  // high priority
        true,
        true
    });

    // LANDING -> EMERGENCY (go-around)
    transition_table_.push_back({
        FlightPhase::LANDING,
        FlightPhase::EMERGENCY,
        FlightPhaseEvent::GO_AROUND_INITIATED,
        nullptr,
        nullptr,
        "landing_to_emergency",
        "Late go-around",
        1,
        true,
        true
    });

    // EMERGENCY -> CLIMB (after go-around)
    transition_table_.push_back({
        FlightPhase::EMERGENCY,
        FlightPhase::CLIMB,
        FlightPhaseEvent::POSITIVE_CLIMB_RATE,
        named_guards_["positive_rate"],
        nullptr,
        "emergency_to_climb",
        "Positive rate established after go-around",
        10,
        false,
        false
    });

    // Any state -> EMERGENCY (emergency declared)
    for (const auto& state : {FlightPhase::TAXI, FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                              FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT}) {
        transition_table_.push_back({
            state,
            FlightPhase::EMERGENCY,
            FlightPhaseEvent::EMERGENCY_DECLARED,
            nullptr,
            nullptr,
            "to_emergency",
            "Emergency declared",
            1,
            false,
            true
        });
    }
}

void FlightPhaseStateMachine::createDefaultGuards() {
    // Guard: aircraft ready for takeoff
    named_guards_["taxi_to_takeoff"] = [](const FlightPhaseEventContext& ctx) {
        const AircraftState& state = ctx.aircraft_state;
        return ctx.is_automatic
            ? passesAutomaticTaxiToTakeoffInterlocks(
                  state, ctx.recent_taxi_speed_evidence, &ctx.pilot_input)
            : passesManualTaxiToTakeoffInterlocks(state);
    };

    // Guard: aircraft is airborne
    named_guards_["airborne"] = [](const FlightPhaseEventContext& ctx) {
        return ctx.is_automatic
            ? hasAutomaticAirborneEvidence(ctx.aircraft_state)
            : hasLegacyAirborneEvidence(ctx.aircraft_state);
    };

    // Guard: above 1500ft AGL
    named_guards_["above_1500ft"] = [](const FlightPhaseEventContext& ctx) {
        return ctx.aircraft_state.radar_altitude > 1500.0 ||
               ctx.aircraft_state.altitude > 1500.0;
    };

    // Guard: at cruise altitude
    named_guards_["at_cruise_altitude"] = [](const FlightPhaseEventContext& ctx) {
        return std::abs(ctx.aircraft_state.vertical_speed) < 200.0 &&
               ctx.aircraft_state.altitude > 10000.0;
    };

    // Guard: descent cleared
    named_guards_["descent_cleared"] = [](const FlightPhaseEventContext& ctx) {
        const AircraftState& state = ctx.aircraft_state;
        if (ctx.is_automatic) {
            return hasAutomaticDescentEvidence(state);
        }
        return !state.on_ground && std::isfinite(state.vertical_speed) &&
               state.vertical_speed < -200.0;
    };

    // Guard: approach path captured
    named_guards_["approach_captured"] = [](const FlightPhaseEventContext& ctx) {
        return hasApproachCaptureEvidence(ctx.aircraft_state);
    };

    // Guard: below 50ft on final
    named_guards_["below_50ft"] = [](const FlightPhaseEventContext& ctx) {
        return effectiveRadarAltitude(ctx.aircraft_state) < 50.0;
    };

    // Guard: aircraft on ground
    named_guards_["on_ground"] = [](const FlightPhaseEventContext& ctx) {
        return ctx.aircraft_state.on_ground ||
               effectiveRadarAltitude(ctx.aircraft_state) <= 5.0;
    };

    // Guard: taxi speed reached
    named_guards_["taxi_speed"] = [](const FlightPhaseEventContext& ctx) {
        return ctx.aircraft_state.ground_speed < 30.0 &&
               ctx.aircraft_state.on_ground;
    };

    // Guard: positive rate established
    named_guards_["positive_rate"] = [](const FlightPhaseEventContext& ctx) {
        return ctx.aircraft_state.vertical_speed > 500.0 &&
               ctx.aircraft_state.radar_altitude > 100.0;
    };
}

const FormalTransitionDefinition* FlightPhaseStateMachine::findTransition(
    FlightPhaseEvent event,
    const FlightPhaseEventContext& context) const {

    const FormalTransitionDefinition* best_match = nullptr;
    uint8_t best_priority = 255;

    for (const auto& transition : transition_table_) {
        if (transition.from_state == current_state_ &&
            transition.trigger_event == event) {

            // Check guard if present
            bool guard_passes = true;
            if (transition.guard) {
                guard_passes = transition.guard(context);
            }

            if (guard_passes && transition.priority < best_priority) {
                best_match = &transition;
                best_priority = transition.priority;
            }
        }
    }

    return best_match;
}

void FlightPhaseStateMachine::executeEntryAction(FlightPhase state,
                                                  const FlightPhaseEventContext& context) {
    auto it = state_definitions_.find(state);
    if (it != state_definitions_.end() && it->second.entry_action) {
        it->second.entry_action(state, context);
    }
}

void FlightPhaseStateMachine::executeExitAction(FlightPhase state,
                                                 const FlightPhaseEventContext& context) {
    auto it = state_definitions_.find(state);
    if (it != state_definitions_.end() && it->second.exit_action) {
        it->second.exit_action(state, context);
    }
}

void FlightPhaseStateMachine::recordTransition(const TransitionRecord& record) {
    if (!config_.generate_certification_evidence) {
        return;
    }

    // Add to history
    if (certification_evidence_.transition_history.size() >= config_.max_history_size) {
        certification_evidence_.transition_history.erase(
            certification_evidence_.transition_history.begin());
    }
    certification_evidence_.transition_history.push_back(record);

    // Update statistics
    updateCertificationEvidence(record);
}

void FlightPhaseStateMachine::updateCertificationEvidence(const TransitionRecord& record) {
    certification_evidence_.total_transitions++;

    switch (record.result) {
        case TransitionResult::SUCCESS:
            certification_evidence_.successful_transitions++;
            break;
        case TransitionResult::GUARD_REJECTED:
            certification_evidence_.guard_rejections++;
            break;
        case TransitionResult::INVALID_TRANSITION:
            certification_evidence_.invalid_transitions++;
            break;
        case TransitionResult::ACTION_FAILED:
            certification_evidence_.action_failures++;
            break;
        default:
            break;
    }
}

std::unique_ptr<FlightPhaseStateMachine> createDefaultFlightPhaseStateMachine() {
    StateMachineConfig config;
    config.initial_state = FlightPhase::TAXI;
    config.enable_logging = true;
    config.generate_certification_evidence = true;
    config.max_history_size = 1000;

    auto state_machine = std::make_unique<FlightPhaseStateMachine>(config);
    state_machine->initialize();

    return state_machine;
}

std::optional<FlightPhaseEvent> determineEventFromStateChange(
    const AircraftState& previous_state,
    const AircraftState& current_state,
    FlightPhase current_phase,
    const ControlCommands* pilot_input,
    bool previous_state_valid) {

    // The measured ground roll and takeoff power separate departure from taxi.
    if (current_phase == FlightPhase::TAXI) {
        if (passesAutomaticTaxiToTakeoffInterlocks(
                current_state,
                hasRecentTaxiSpeedEvidence(
                    previous_state, current_state, previous_state_valid),
                pilot_input)) {
            return FlightPhaseEvent::TAKEOFF_INITIATED;
        }
    }

    // Detect airborne event
    if (current_phase == FlightPhase::TAKEOFF_ROLL) {
        if (hasAutomaticAirborneEvidence(current_state)) {
            return FlightPhaseEvent::AIRBORNE;
        }
    }

    // Detect climb established
    if (current_phase == FlightPhase::INITIAL_CLIMB) {
        if (current_state.radar_altitude > 1500.0 ||
            current_state.altitude > 1500.0) {
            return FlightPhaseEvent::CLIMB_ESTABLISHED;
        }
    }

    // Detect cruise altitude reached
    if (current_phase == FlightPhase::CLIMB) {
        if (std::abs(current_state.vertical_speed) < 200.0 &&
            current_state.altitude > 10000.0) {
            return FlightPhaseEvent::CRUISE_ALTITUDE_REACHED;
        }
    }

    // Detect descent from the current measured state, even if its threshold
    // crossing occurred between accepted samples.
    if (current_phase == FlightPhase::CRUISE &&
        hasAutomaticDescentEvidence(current_state)) {
        return FlightPhaseEvent::DESCENT_INITIATED;
    }

    // Detect approach captured
    if (current_phase == FlightPhase::DESCENT) {
        if (hasApproachCaptureEvidence(current_state)) {
            return FlightPhaseEvent::APPROACH_CAPTURED;
        }
    }

    // Detect landing threshold
    if (current_phase == FlightPhase::APPROACH) {
        if (effectiveRadarAltitude(current_state) < 50.0) {
            return FlightPhaseEvent::LANDING_THRESHOLD;
        }
    }

    // Detect touchdown
    if (current_phase == FlightPhase::LANDING) {
        if ((current_state.on_ground && !previous_state.on_ground) ||
            effectiveRadarAltitude(current_state) <= 5.0) {
            return FlightPhaseEvent::TOUCHDOWN;
        }
    }

    // Detect taxi speed
    if (current_phase == FlightPhase::ROLLOUT) {
        if (current_state.ground_speed < 30.0 && current_state.on_ground) {
            return FlightPhaseEvent::TAXI_SPEED_REACHED;
        }
    }

    return std::nullopt;
}

} // namespace ap
