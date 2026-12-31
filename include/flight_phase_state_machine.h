#ifndef FLIGHT_PHASE_STATE_MACHINE_H
#define FLIGHT_PHASE_STATE_MACHINE_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

namespace ap {

/**
 * @brief DR-AFDM-01: Formal State Machine Framework for Flight Phase Management
 *
 * This module implements a formal state machine architecture per DO-178C DAL B
 * requirements. The framework provides:
 *   1. Compile time state and transition verification
 *   2. Formal transition tables with guards and actions
 *   3. Entry and exit actions for each state
 *   4. Event driven architecture with typed events
 *   5. Certification evidence generation for all state transitions
 *   6. Thread safe state management
 *
 * The design follows Boost.MSM concepts while being tailored for avionic
 * safety requirements per DO-178C and ARP4754A.
 *
 * @requirement DR-AFDM-01 State machine architecture with defined states and transitions
 * @requirement DR-AFDM-02 Log all mode transitions with timestamps
 * @requirement FR-AFDM-04 Explicit transition rules between modes
 */

/**
 * @brief State machine event types for flight phase transitions
 *
 * Events are the triggers that cause state transitions in the formal
 * state machine. Each event carries context data needed for guard
 * evaluation and action execution.
 */
enum class FlightPhaseEvent : uint8_t {
    NONE = 0,
    TAKEOFF_INITIATED,       // Takeoff clearance received, power applied
    AIRBORNE,                // Aircraft has left the ground
    CLIMB_ESTABLISHED,       // Positive rate of climb above 1500ft AGL
    CRUISE_ALTITUDE_REACHED, // Target cruise altitude reached
    DESCENT_INITIATED,       // Descent clearance received
    APPROACH_CAPTURED,       // Approach path captured (ILS, RNAV, etc.)
    LANDING_THRESHOLD,       // Below 50ft on final approach
    TOUCHDOWN,               // Main gear touchdown detected
    TAXI_SPEED_REACHED,      // Aircraft slowed to taxi speed
    GO_AROUND_INITIATED,     // Go around maneuver initiated
    EMERGENCY_DECLARED,      // Emergency condition declared
    POSITIVE_CLIMB_RATE,     // Positive rate of climb established after go around
    PILOT_OVERRIDE,          // Pilot has taken manual control
    SYSTEM_RESET             // System reset to initial state
};

/**
 * @brief Event context data for state machine processing
 *
 * Contains all information needed by guards and actions to evaluate
 * and execute state transitions properly.
 */
struct FlightPhaseEventContext {
    FlightPhaseEvent event{FlightPhaseEvent::NONE};
    AircraftState aircraft_state{};
    std::chrono::steady_clock::time_point event_time{std::chrono::steady_clock::now()};
    std::string event_source{"unknown"};
    bool is_automatic{false};
    ControlCommands pilot_input{};
    bool recent_taxi_speed_evidence{false};
    uint64_t sequence_number{0};

    FlightPhaseEventContext() = default;
    explicit FlightPhaseEventContext(FlightPhaseEvent evt) : event(evt) {}
    FlightPhaseEventContext(FlightPhaseEvent evt, const AircraftState& state)
        : event(evt), aircraft_state(state) {}
};

/**
 * @brief State transition result for formal tracking
 */
enum class TransitionResult : uint8_t {
    SUCCESS,           // Transition completed successfully
    GUARD_REJECTED,    // Guard condition returned false
    INVALID_TRANSITION,// Transition not defined for current state
    ACTION_FAILED,     // Transition action failed
    TIMEOUT,           // Transition timed out
    BLOCKED            // Transition blocked by safety interlock
};

/**
 * @brief Snapshot of key aircraft state data for transition logging
 *
 * This structure captures only the essential aircraft state values
 * needed for certification evidence, avoiding issues with non-copyable
 * fields in the full AircraftState structure.
 */
struct AircraftStateSnapshot {
    double altitude_ft{0.0};
    double radar_altitude_ft{0.0};
    double airspeed_kts{0.0};
    double vertical_speed_fpm{0.0};
    double heading_deg{0.0};
    double pitch_deg{0.0};
    double roll_deg{0.0};
    bool on_ground{true};
    bool gear_down{true};
    FlightPhase flight_phase{FlightPhase::TAXI};
};

/**
 * @brief Detailed transition record for certification evidence
 *
 * @requirement DR-AFDM-02 Log all transitions with timestamps
 */
struct TransitionRecord {
    uint64_t sequence_number{0};
    FlightPhase from_state{FlightPhase::TAXI};
    FlightPhase to_state{FlightPhase::TAXI};
    FlightPhaseEvent trigger_event{FlightPhaseEvent::NONE};
    TransitionResult result{TransitionResult::SUCCESS};
    std::chrono::steady_clock::time_point timestamp{std::chrono::steady_clock::now()};
    std::chrono::microseconds transition_duration{0};
    std::string guard_evaluation{"none"};
    std::string action_executed{"none"};
    std::string rejection_reason{""};
    double previous_state_duration_seconds{0.0};
    AircraftStateSnapshot state_snapshot{};
    bool is_automatic{false};
};

/**
 * @brief Guard function type for transition evaluation
 *
 * Guards are predicates that must return true for a transition to occur.
 * They receive the current event context and return whether the transition
 * should proceed.
 */
using TransitionGuard = std::function<bool(const FlightPhaseEventContext&)>;

/**
 * @brief Action function type for state entry, exit, and transitions
 *
 * Actions are side effects executed during state transitions. They
 * receive the event context and return a status code indicating success.
 */
using TransitionAction = std::function<StatusCode(const FlightPhaseEventContext&)>;

/**
 * @brief State entry action function type
 */
using StateEntryAction = std::function<void(FlightPhase, const FlightPhaseEventContext&)>;

/**
 * @brief State exit action function type
 */
using StateExitAction = std::function<void(FlightPhase, const FlightPhaseEventContext&)>;

/**
 * @brief Formal state definition with entry and exit actions
 *
 * Each state in the formal state machine has associated actions that
 * execute on state entry and exit. This enables proper resource
 * management and state initialization per DO-178C requirements.
 */
struct FormalStateDefinition {
    FlightPhase state{FlightPhase::TAXI};
    std::string name{"UNKNOWN"};
    std::string description{"Unknown state"};
    StateEntryAction entry_action{nullptr};
    StateExitAction exit_action{nullptr};
    bool is_terminal{false};
    bool requires_pilot_action_to_exit{false};
    double min_altitude_ft{0.0};
    double max_altitude_ft{100000.0};
    double min_airspeed_kts{0.0};
    double max_airspeed_kts{1000.0};
};

/**
 * @brief Formal transition definition with guard and action
 *
 * Transitions define the valid state changes in the state machine.
 * Each transition has:
 *   1. Source and target states
 *   2. Triggering event
 *   3. Guard condition (optional)
 *   4. Transition action (optional)
 *   5. Priority for deterministic resolution
 *
 * @requirement FR-AFDM-04 Explicit transition rules between modes
 */
struct FormalTransitionDefinition {
    FlightPhase from_state{FlightPhase::TAXI};
    FlightPhase to_state{FlightPhase::TAXI};
    FlightPhaseEvent trigger_event{FlightPhaseEvent::NONE};
    TransitionGuard guard{nullptr};
    TransitionAction action{nullptr};
    std::string transition_name{"unnamed"};
    std::string guard_description{"none"};
    uint8_t priority{128};  // Lower values have higher priority
    bool requires_pilot_action{false};
    bool is_emergency_transition{false};
};

/**
 * @brief State machine configuration for customization
 */
struct StateMachineConfig {
    FlightPhase initial_state{FlightPhase::TAXI};
    bool enable_logging{true};
    bool generate_certification_evidence{true};
    size_t max_history_size{1000};
    std::chrono::milliseconds transition_timeout{std::chrono::milliseconds(100)};
    bool allow_self_transitions{false};
};

/**
 * @brief Certification evidence for formal verification
 */
struct StateMachineCertificationEvidence {
    uint64_t total_transitions{0};
    uint64_t successful_transitions{0};
    uint64_t guard_rejections{0};
    uint64_t invalid_transitions{0};
    uint64_t action_failures{0};
    std::map<FlightPhase, uint64_t> state_entry_counts{};
    std::map<FlightPhase, double> total_time_in_state_seconds{};
    std::chrono::steady_clock::time_point first_transition_time{};
    std::chrono::steady_clock::time_point last_transition_time{};
    std::vector<TransitionRecord> transition_history{};
};

/**
 * @brief Callback for state transition notifications
 */
using StateTransitionCallback = std::function<void(const TransitionRecord&)>;

/**
 * @brief DR-AFDM-01: Formal Flight Phase State Machine
 *
 * This class implements a formal state machine for flight phase management.
 * It replaces the manual state tracking in AutopilotFlightDirector with
 * a formally verifiable state machine architecture.
 *
 * Key features:
 *   1. Declarative transition table for all valid state changes
 *   2. Guard conditions evaluated before each transition
 *   3. Entry and exit actions for each state
 *   4. Complete certification evidence trail
 *   5. Thread safe operation
 *
 * The state machine follows a strict event driven model where all state
 * changes are triggered by events rather than direct state assignments.
 *
 * DAL: B (hazardous failure condition)
 *
 * @requirement DR-AFDM-01 State machine architecture for mode management
 * @requirement DR-AFDM-02 Log all mode transitions with timestamps
 * @requirement FR-AFDM-04 Explicit transition rules between modes
 * @requirement VR-AFDM-01 Requirement based testing per DO-178C
 */
class FlightPhaseStateMachine {
public:
    /**
     * @brief Construct a new Flight Phase State Machine
     * @param config State machine configuration
     */
    explicit FlightPhaseStateMachine(const StateMachineConfig& config = StateMachineConfig{});

    /**
     * @brief Destroy the Flight Phase State Machine
     */
    ~FlightPhaseStateMachine();

    /**
     * @brief Initialize the state machine with all states and transitions
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Check if state machine is initialized
     * @return true if initialized
     */
    bool isInitialized() const;

    /**
     * @brief Get the current state
     * @return Current flight phase state
     */
    FlightPhase getCurrentState() const;

    /**
     * @brief Get the previous state
     * @return Previous flight phase state
     */
    FlightPhase getPreviousState() const;

    /**
     * @brief Process an event through the state machine
     *
     * This is the primary interface for triggering state transitions.
     * The event is processed against the transition table and guards
     * are evaluated to determine if the transition should occur.
     *
     * @param context Event context with all transition data
     * @return TransitionResult indicating outcome
     */
    TransitionResult processEvent(const FlightPhaseEventContext& context);

    /**
     * @brief Check if a transition is valid from current state
     * @param event Event to check
     * @param context Optional event context for guard evaluation
     * @return true if transition is valid and guards pass
     */
    bool canTransition(FlightPhaseEvent event,
                      const FlightPhaseEventContext& context = FlightPhaseEventContext{}) const;

    /**
     * @brief Get all valid events for current state
     * @return Vector of valid events
     */
    std::vector<FlightPhaseEvent> getValidEvents() const;

    /**
     * @brief Get the possible target states for an event
     * @param event Event to query
     * @return Vector of possible target states
     */
    std::vector<FlightPhase> getPossibleTargetStates(FlightPhaseEvent event) const;

    /**
     * @brief Register callback for state transition notifications
     * @param callback Function to call on each transition
     */
    void setTransitionCallback(StateTransitionCallback callback);

    /**
     * @brief Get time spent in current state
     * @return Duration in current state
     */
    std::chrono::steady_clock::duration getTimeInCurrentState() const;

    /**
     * @brief Get certification evidence for formal verification
     * @return Certification evidence structure
     */
    StateMachineCertificationEvidence getCertificationEvidence() const;

    /**
     * @brief Generate DO-178C compliant certification report
     * @return Formatted certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Get transition history for analysis
     * @param max_records Maximum records to return (0 for all)
     * @return Vector of transition records
     */
    std::vector<TransitionRecord> getTransitionHistory(size_t max_records = 0) const;

    /**
     * @brief Get state definition for a specific state
     * @param state State to query
     * @return Optional state definition (empty if not found)
     */
    std::optional<FormalStateDefinition> getStateDefinition(FlightPhase state) const;

    /**
     * @brief Get all transition definitions
     * @return Vector of all transition definitions
     */
    std::vector<FormalTransitionDefinition> getTransitionTable() const;

    /**
     * @brief Reset state machine to initial state
     * @return StatusCode indicating success or failure
     */
    StatusCode reset();

    /**
     * @brief Get total transition count since initialization
     * @return Number of transitions
     */
    uint64_t getTransitionCount() const;

    /**
     * @brief Get count of transitions to a specific state
     * @param state Target state to count
     * @return Number of transitions to that state
     */
    uint64_t getStateEntryCount(FlightPhase state) const;

    /**
     * @brief Convert event to string for logging
     * @param event Event to convert
     * @return String representation
     */
    static std::string eventToString(FlightPhaseEvent event);

    /**
     * @brief Convert result to string for logging
     * @param result Transition result to convert
     * @return String representation
     */
    static std::string resultToString(TransitionResult result);

    /**
     * @brief Convert flight phase to string for logging
     * @param phase Flight phase to convert
     * @return String representation
     */
    static std::string phaseToString(FlightPhase phase);

private:
    /**
     * @brief Initialize all state definitions
     */
    void initializeStates();

    /**
     * @brief Initialize transition table
     */
    void initializeTransitions();

    /**
     * @brief Create default guards for transitions
     */
    void createDefaultGuards();

    /**
     * @brief Find matching transition for event
     * @param event Event to match
     * @param context Event context for guard evaluation
     * @return Pointer to matching transition or nullptr
     */
    const FormalTransitionDefinition* findTransition(
        FlightPhaseEvent event,
        const FlightPhaseEventContext& context) const;

    /**
     * @brief Execute state entry action
     * @param state State being entered
     * @param context Event context
     */
    void executeEntryAction(FlightPhase state, const FlightPhaseEventContext& context);

    /**
     * @brief Execute state exit action
     * @param state State being exited
     * @param context Event context
     */
    void executeExitAction(FlightPhase state, const FlightPhaseEventContext& context);

    /**
     * @brief Record transition for certification
     * @param record Transition record to store
     */
    void recordTransition(const TransitionRecord& record);

    /**
     * @brief Update certification evidence after transition
     * @param record Transition record
     */
    void updateCertificationEvidence(const TransitionRecord& record);

    // State machine state
    FlightPhase current_state_{FlightPhase::TAXI};
    FlightPhase previous_state_{FlightPhase::TAXI};
    std::chrono::steady_clock::time_point state_entry_time_{std::chrono::steady_clock::now()};

    // Configuration
    StateMachineConfig config_{};
    std::atomic<bool> initialized_{false};

    // State and transition definitions
    std::map<FlightPhase, FormalStateDefinition> state_definitions_{};
    std::vector<FormalTransitionDefinition> transition_table_{};

    // Guard functions (separate from transitions for reuse)
    std::map<std::string, TransitionGuard> named_guards_{};

    // Certification tracking
    mutable StateMachineCertificationEvidence certification_evidence_{};
    std::atomic<uint64_t> transition_sequence_{0};

    // Callbacks
    StateTransitionCallback transition_callback_{nullptr};

    // Thread safety
    mutable std::mutex state_mutex_{};
};

/**
 * @brief Factory function to create default flight phase state machine
 * @return Unique pointer to configured state machine
 */
std::unique_ptr<FlightPhaseStateMachine> createDefaultFlightPhaseStateMachine();

/** Return whether validated measured thrust or fresh pilot input indicates takeoff power. */
bool isTakeoffPowerApplied(
    const AircraftState& state,
    const ControlCommands* pilot_input = nullptr) noexcept;

bool hasApproachCaptureEvidence(const AircraftState& state) noexcept;

bool hasRecentTaxiSpeedEvidence(
    const AircraftState& previous_state,
    const AircraftState& current_state,
    bool previous_state_valid) noexcept;

/**
 * @brief Utility function to determine event from aircraft state changes
 *
 * This function analyzes the current and previous aircraft state to
 * determine what event, if any, should be generated for the state machine.
 *
 * @param previous_state Previous aircraft state
 * @param current_state Current aircraft state
 * @param current_phase Current flight phase
 * @return Optional event to process
 */
std::optional<FlightPhaseEvent> determineEventFromStateChange(
    const AircraftState& previous_state,
    const AircraftState& current_state,
    FlightPhase current_phase,
    const ControlCommands* pilot_input = nullptr,
    bool previous_state_valid = true);

} // namespace ap

#endif // FLIGHT_PHASE_STATE_MACHINE_H
