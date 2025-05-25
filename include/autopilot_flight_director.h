#ifndef AUTOPILOT_FLIGHT_DIRECTOR_H
#define AUTOPILOT_FLIGHT_DIRECTOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "pilot_override_manager.h"
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Flight phase transition struct defining valid transitions between phases
 */
struct FlightPhaseTransition {
    FlightPhase from_phase;
    FlightPhase to_phase;
    bool is_valid;
    bool requires_pilot_action;
    std::string condition_description;
    double min_altitude;        // Minimum altitude for transition (feet)
    double max_altitude;        // Maximum altitude for transition (feet)
    double min_airspeed;        // Minimum airspeed for transition (knots)
    double max_airspeed;        // Maximum airspeed for transition (knots)
};

/**
 * @brief Mode transition struct defining a valid transition between modes
 */
struct ModeTransition {
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    bool is_valid;
    std::string condition_description;
    FlightPhase valid_phase;    // Flight phase where this transition is valid
};

/**
 * @brief Mode engagement request tracking for timing enforcement
 */
struct ModeEngagementRequest {
    AutopilotMode requested_mode;
    std::chrono::steady_clock::time_point request_time;
    bool is_pending;
    bool has_timed_out;
};

/**
 * @brief Timing configuration constants for mode manager
 */
struct TimingConstraints {
    static constexpr auto MODE_ENGAGEMENT_TIMEOUT = std::chrono::milliseconds(1000);    // 1 second max for mode engagement
    static constexpr auto PILOT_OVERRIDE_TIMEOUT = std::chrono::milliseconds(100);      // 100ms max for pilot override recognition
    static constexpr auto ANNUNCIATION_TIMEOUT = std::chrono::milliseconds(500);       // 0.5 seconds max for annunciation updates
    static constexpr auto MODE_TRANSITION_DELAY = std::chrono::milliseconds(50);       // Minimum delay between mode transitions
};

/**
 * @brief Flight Director Mode annunciation status
 */
struct ModeAnnunciation {
    AutopilotMode mode;
    bool active;
    bool armed;
    std::chrono::steady_clock::time_point activation_time;
    std::chrono::steady_clock::time_point deactivation_time;
    std::chrono::steady_clock::time_point annunciation_update_time;
    bool annunciation_pending;
};

/**
 * @brief Flight phase state machine context
 */
struct FlightPhaseContext {
    FlightPhase current_phase;
    FlightPhase previous_phase;
    std::chrono::steady_clock::time_point phase_entry_time;
    std::chrono::steady_clock::time_point last_transition_time;
    bool transition_in_progress;
    std::string transition_reason;
    double phase_duration_seconds;
};

/**
 * @brief Autopilot Flight Director and Mode Manager with Flight Phase State Machine
 * 
 * Manages autopilot modes, flight phase transitions, and pilot interface
 * Meets requirements from section 2.1 to 2.4 of the specification.
 * Implements complete state machine for flight phases per DO-178C DAL B requirements.
 * 
 * DO-178C DAL B Compliance Features:
 * - Complete flight phase state machine with defined transitions
 * - Mode engagement timing enforcement (≤ 1 second)
 * - Pilot override detection and response (≤ 100ms) 
 * - Mode annunciation timing (≤ 0.5 seconds)
 * - Thread-safe operations with mutex protection
 * - Comprehensive timing metrics for certification
 * - Mode-phase validity matrix enforcement
 * - Automatic mode disengagement on invalid phase transitions
 * 
 * Safety Features:
 * - Partition isolation through class encapsulation
 * - Input validation for all mode requests
 * - Graceful degradation on timing violations
 * - Emergency mode transitions (go-around) always available
 * - No unauthorized interference between modes and phases
 * 
 * DAL: B (hazardous failure condition)
 */
class AutopilotFlightDirector {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit AutopilotFlightDirector(const AircraftConfiguration& config);
    
    ~AutopilotFlightDirector();
    
    /**
     * @brief Initialize the autopilot flight director
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process pilot inputs and current state to update modes
     * @param state Current aircraft state
     * @param pilot_input Any pilot control inputs
     * @return Status code indicating success or failure
     */
    StatusCode processInputs(const AircraftState& state, const ControlCommands& pilot_input);
    
    /**
     * @brief Get the current active mode
     * @return Current active autopilot mode
     */
    AutopilotMode getActiveMode() const;
    
    /**
     * @brief Attempt to engage a specific mode with timing enforcement
     * @param mode Mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode engageMode(AutopilotMode mode);
    
    /**
     * @brief Request mode engagement - initiates timing-controlled process
     * @param mode Mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode requestModeEngagement(AutopilotMode mode);
    
    /**
     * @brief Arm a specific mode for future engagement
     * @param mode Mode to arm
     * @return Status code indicating success or failure
     */
    StatusCode armMode(AutopilotMode mode);
    
    /**
     * @brief Disengage all autopilot modes
     * @return Status code indicating success or failure
     */
    StatusCode disengageAll();
    
    /**
     * @brief Check if a specific mode is active
     * @param mode Mode to check
     * @return true if the mode is active, false otherwise
     */
    bool isModeActive(AutopilotMode mode) const;
    
    /**
     * @brief Check if a specific mode is armed
     * @param mode Mode to check
     * @return true if the mode is armed, false otherwise
     */
    bool isModeArmed(AutopilotMode mode) const;
    
    /**
     * @brief Get all active and armed mode annunciations
     * @return Vector of mode annunciations
     */
    std::vector<ModeAnnunciation> getModeAnnunciations() const;
    
    /**
     * @brief Process pilot override of autopilot with advanced detection and graceful transitions
     * @param pilot_input Current pilot control inputs
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processAdvancedPilotOverride(const ControlCommands& pilot_input, 
                                           const AircraftState& aircraft_state);
    
    /**
     * @brief Process pilot override of autopilot (legacy method - maintained for compatibility)
     * @param override_active true if pilot is overriding, false otherwise
     * @return Status code indicating success or failure
     */
    StatusCode processPilotOverride(bool override_active);
    
    /**
     * @brief Set target values for various modes
     * @param mode Mode to set target for
     * @param target_value Target value (interpreted based on mode)
     * @return Status code indicating success or failure
     */
    StatusCode setModeTarget(AutopilotMode mode, double target_value);
    
    /**
     * @brief Get the current target value for a mode
     * @param mode Mode to get target for
     * @return Target value (returns 0.0 if mode is not active)
     */
    double getModeTarget(AutopilotMode mode) const;
    
    /**
     * @brief Process timing enforcement for mode engagement and annunciations
     * @return Status code indicating success or failure
     */
    StatusCode processTimingEnforcement();
    
    /**
     * @brief Check if pilot override timing requirements are met
     * @param override_time Time when override was detected
     * @return true if timing is within requirements, false otherwise
     */
    bool validatePilotOverrideTiming(const std::chrono::steady_clock::time_point& override_time) const;
    
    /**
     * @brief Get timing performance metrics for certification
     * @return Map of timing metrics for validation
     */
    std::map<std::string, double> getTimingMetrics() const;
    
    /**
     * @brief Generate autopilot control commands with graceful override handling
     * @param state Current aircraft state
     * @param pilot_input Current pilot inputs
     * @return Control commands (blended if in transition, pure AP or manual otherwise)
     */
    ControlCommands generateControlCommands(const AircraftState& state, 
                                          const ControlCommands& pilot_input);
    
    /**
     * @brief Configure advanced pilot override detection and transition behavior
     * @param detection_config Override detection configuration
     * @param transition_config Graceful transition configuration
     * @return Status code indicating success or failure
     */
    StatusCode configureOverrideHandling(const OverrideDetectionConfig& detection_config,
                                        const OverrideTransitionConfig& transition_config);
    
    /**
     * @brief Check if pilot override is currently active
     * @return true if override is active, false otherwise
     */
    bool isPilotOverrideActive() const;
    
    /**
     * @brief Check if graceful transition is in progress
     * @return true if transition is in progress, false otherwise
     */
    bool isGracefulTransitionInProgress() const;
    
    /**
     * @brief Get pilot override performance metrics
     * @return Map of override-related performance metrics
     */
    std::map<std::string, double> getOverrideMetrics() const;

    // Flight Phase State Machine Methods
    
    /**
     * @brief Get the current flight phase
     * @return Current flight phase
     */
    FlightPhase getCurrentFlightPhase() const;
    
    /**
     * @brief Process flight phase state machine and automatic transitions
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processFlightPhaseStateMachine(const AircraftState& state);
    
    /**
     * @brief Request flight phase transition (pilot initiated)
     * @param target_phase Target flight phase
     * @return Status code indicating success or failure
     */
    StatusCode requestFlightPhaseTransition(FlightPhase target_phase);
    
    /**
     * @brief Get flight phase context for analysis and certification
     * @return Flight phase context information
     */
    FlightPhaseContext getFlightPhaseContext() const;
    
    /**
     * @brief Get valid autopilot modes for current flight phase
     * @return Vector of valid modes for current phase
     */
    std::vector<AutopilotMode> getValidModesForCurrentPhase() const;
    
    /**
     * @brief Check if flight phase transition is valid
     * @param state Current aircraft state
     * @param target_phase Target flight phase
     * @return true if transition is valid, false otherwise
     */
    bool isFlightPhaseTransitionValid(const AircraftState& state, FlightPhase target_phase) const;

private:
    /**
     * @brief Check if a mode transition is valid
     * @param from_mode Current mode
     * @param to_mode Target mode
     * @return true if transition is valid, false otherwise
     */
    bool isTransitionValid(AutopilotMode from_mode, AutopilotMode to_mode) const;
    
    /**
     * @brief Perform a mode transition
     * @param to_mode Target mode
     * @return Status code indicating success or failure
     */
    StatusCode performTransition(AutopilotMode to_mode);
    
    /**
     * @brief Notify of mode change
     * @param old_mode Previous mode
     * @param new_mode New mode
     */
    void notifyModeChange(AutopilotMode old_mode, AutopilotMode new_mode);
    
    /**
     * @brief Update mode annunciations
     * @param mode Mode to update
     * @param active true if mode is active, false otherwise
     * @param armed true if mode is armed, false otherwise
     */
    void updateModeAnnunciation(AutopilotMode mode, bool active, bool armed);
    
    /**
     * @brief Process pending mode engagement requests with timing validation
     * @return Status code indicating success or failure
     */
    StatusCode processPendingModeRequests();
    
    /**
     * @brief Process pending annunciation updates with timing validation
     * @return Status code indicating success or failure
     */
    StatusCode processPendingAnnunciations();
    
    /**
     * @brief Validate mode engagement timing constraint
     * @param request_time Time when mode was requested
     * @return true if within timing constraint, false otherwise
     */
    bool isEngagementTimingValid(const std::chrono::steady_clock::time_point& request_time) const;

    // Flight Phase State Machine Private Methods
    
    /**
     * @brief Initialize flight phase transitions matrix
     */
    void initializeFlightPhaseTransitions();
    
    /**
     * @brief Perform flight phase transition
     * @param target_phase Target flight phase
     * @param reason Reason for transition
     * @return Status code indicating success or failure
     */
    StatusCode performFlightPhaseTransition(FlightPhase target_phase, const std::string& reason);
    
    /**
     * @brief Evaluate automatic flight phase transitions based on aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode evaluateAutomaticFlightPhaseTransitions(const AircraftState& state);
    
    /**
     * @brief Check if aircraft state meets transition criteria
     * @param state Current aircraft state
     * @param transition Flight phase transition to validate
     * @return true if criteria are met, false otherwise
     */
    bool meetsTransitionCriteria(const AircraftState& state, const FlightPhaseTransition& transition) const;
    
    /**
     * @brief Update autopilot mode availability based on flight phase
     * @param phase Current flight phase
     */
    void updateModeAvailabilityForPhase(FlightPhase phase);
    
    /**
     * @brief Check if autopilot mode is valid for given flight phase
     * @param mode Autopilot mode to check
     * @param phase Flight phase to check against
     * @return true if mode is valid for phase, false otherwise
     */
    bool isModeValidForPhase(AutopilotMode mode, FlightPhase phase) const;
    
    /**
     * @brief Generate autopilot control commands based on current mode and state
     * @param state Current aircraft state
     * @return Control commands for current autopilot mode
     */
    ControlCommands generateAutopilotCommands(const AircraftState& state);
    
    /**
     * @brief Handle override state changes from the override manager
     * @param state New override state
     */
    void handleOverrideStateChange(const OverrideState& state);

    // Current mode state
    AutopilotMode active_mode_;
    std::map<AutopilotMode, bool> armed_modes_;
    
    // Mode targets
    std::map<AutopilotMode, double> mode_targets_;
    
    // Mode annunciations
    std::map<AutopilotMode, ModeAnnunciation> mode_annunciations_;
    
    // Valid mode transitions
    std::vector<ModeTransition> valid_transitions_;
    
    // Flight Phase State Machine
    FlightPhaseContext flight_phase_context_;
    std::vector<FlightPhaseTransition> valid_flight_phase_transitions_;
    std::map<FlightPhase, std::vector<AutopilotMode>> phase_mode_matrix_;
    
    // Timing
    std::chrono::steady_clock::time_point last_mode_change_time_;
    
    // Mode engagement timing enforcement
    ModeEngagementRequest pending_mode_request_;
    std::chrono::steady_clock::time_point pilot_override_detection_time_;
    
    // Pilot override state
    bool pilot_override_active_;
    
    // Advanced pilot override manager
    std::unique_ptr<PilotOverrideManager> override_manager_;
    
    // Timing metrics for certification
    mutable std::map<std::string, double> timing_metrics_;
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Flight Director Mode Logic
 * 
 * Implements the high-level mode logic for the autopilot
 * 
 * DAL: B (hazardous failure condition)
 */
class ModeLogic {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit ModeLogic(const AircraftConfiguration& config);
    
    ~ModeLogic() = default;
    
    /**
     * @brief Initialize the mode logic
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process the current state and mode to generate target values
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param target_value Target value for the mode
     * @return AutopilotCommands structure with target values for FCC
     */
    ControlCommands generateCommands(const AircraftState& state, AutopilotMode mode, double target_value);
    
    /**
     * @brief Check if the current state is valid for a specific mode
     * @param state Current aircraft state
     * @param mode Mode to check
     * @return true if valid, false otherwise
     */
    bool isStateValidForMode(const AircraftState& state, AutopilotMode mode) const;

private:
    // Specific mode logic functions
    ControlCommands generateAltitudeHoldCommands(const AircraftState& state, double target_altitude);
    ControlCommands generateHeadingHoldCommands(const AircraftState& state, double target_heading);
    ControlCommands generateApproachCommands(const AircraftState& state, double target_value);
    ControlCommands generateGoAroundCommands(const AircraftState& state, double target_value);
    ControlCommands generateClimbCommands(const AircraftState& state, double target_vertical_speed);
    ControlCommands generateDescentCommands(const AircraftState& state, double target_vertical_speed);
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
};

} // namespace ap

#endif // AUTOPILOT_FLIGHT_DIRECTOR_H