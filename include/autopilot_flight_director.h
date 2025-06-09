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
 * @brief Control law handover validation tracking for smooth transitions
 */
struct ControlLawHandoverState {
    bool handover_in_progress;
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    std::chrono::steady_clock::time_point handover_start_time;
    Attitude baseline_attitude;         // Attitude at start of handover
    Attitude current_attitude;          // Current attitude during handover
    double max_pitch_deviation;        // Maximum pitch deviation during handover
    double max_roll_deviation;          // Maximum roll deviation during handover
    double max_yaw_deviation;           // Maximum yaw deviation during handover
    bool validation_passed;             // True if handover met ±5° requirement
    std::chrono::milliseconds handover_duration;
};

/**
 * @brief Flight envelope constraint validation for mode commands
 */
struct EnvelopeConstraintValidation {
    bool altitude_constraint_valid;
    bool airspeed_constraint_valid;
    bool bank_angle_constraint_valid;
    bool pitch_angle_constraint_valid;
    bool aoa_constraint_valid;
    std::string constraint_violation_reason;
    double min_allowed_altitude;
    double max_allowed_altitude;
    double min_allowed_airspeed;
    double max_allowed_airspeed;
    double max_allowed_bank_angle;
    double max_allowed_pitch_angle;
    double max_allowed_aoa;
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
 * @brief Annunciation type for different display types
 */
enum class AnnunciationType {
    VISUAL_DISPLAY,      // Cockpit display annunciation
    AURAL_ALERT,         // Audio alert/chime
    STATUS_LIGHT,        // Status indicator light
    TEXT_MESSAGE         // Text message on display
};

/**
 * @brief Priority levels for annunciations following DO-178C guidelines
 */
enum class AnnunciationPriority {
    CRITICAL,            // Critical safety alerts (immediate display required)
    WARNING,             // Warning level (high priority)
    CAUTION,             // Caution level (medium priority)
    ADVISORY,            // Advisory/informational (low priority)
    STATUS              // Status information (lowest priority)
};

/**
 * @brief Mode-specific annunciation configuration
 */
struct ModeAnnunciationConfig {
    AutopilotMode mode;
    AnnunciationType type;
    AnnunciationPriority priority;
    std::chrono::milliseconds max_update_time;  // Mode-specific timing requirement
    bool requires_pilot_acknowledgment;
    std::string display_text;
    std::string audio_message;
};

/**
 * @brief Enhanced Flight Director Mode annunciation status with timing compliance
 */
struct ModeAnnunciation {
    AutopilotMode mode;
    bool active;
    bool armed;
    AnnunciationType type;
    AnnunciationPriority priority;
    std::chrono::steady_clock::time_point activation_time;
    std::chrono::steady_clock::time_point deactivation_time;
    std::chrono::steady_clock::time_point annunciation_request_time;
    std::chrono::steady_clock::time_point annunciation_display_time;
    std::chrono::steady_clock::time_point last_update_time;
    bool annunciation_pending;
    bool timing_compliant;              // True if within 0.5s requirement
    double actual_display_time_ms;      // Actual time taken for display update
    bool pilot_acknowledged;            // Pilot acknowledgment status
    uint32_t update_sequence_number;    // Sequence number for tracking updates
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
     * @brief Get the mode annunciation manager for direct access
     * @return Reference to the annunciation manager
     */
    ModeAnnunciationManager& getAnnunciationManager();
    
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

    /**
     * @brief Validate smooth control law handover (no uncommanded attitude changes > ±5°)
     * @param from_mode Source autopilot mode
     * @param to_mode Target autopilot mode
     * @param current_state Current aircraft state
     * @return Status code indicating validation result
     */
    StatusCode validateControlLawHandover(AutopilotMode from_mode, AutopilotMode to_mode, const AircraftState& current_state);

    /**
     * @brief Start control law handover validation tracking
     * @param from_mode Source autopilot mode
     * @param to_mode Target autopilot mode
     * @param baseline_attitude Aircraft attitude at handover start
     * @return Status code indicating success or failure
     */
    StatusCode startHandoverValidation(AutopilotMode from_mode, AutopilotMode to_mode, const Attitude& baseline_attitude);

    /**
     * @brief Update handover validation with current aircraft state
     * @param current_state Current aircraft state
     * @return Status code indicating validation status
     */
    StatusCode updateHandoverValidation(const AircraftState& current_state);

    /**
     * @brief Complete handover validation and check compliance
     * @return Status code indicating final validation result
     */
    StatusCode completeHandoverValidation();

    /**
     * @brief Get current handover validation state
     * @return Control law handover state information
     */
    ControlLawHandoverState getHandoverState() const;

    /**
     * @brief Validate flight envelope constraints during mode commands
     * @param mode Target autopilot mode
     * @param current_state Current aircraft state
     * @param target_value Target value for the mode (altitude, heading, etc.)
     * @return Status code indicating constraint validation result
     */
    StatusCode validateEnvelopeConstraints(AutopilotMode mode, const AircraftState& current_state, double target_value);

    /**
     * @brief Get current envelope constraint validation status
     * @return Envelope constraint validation information
     */
    EnvelopeConstraintValidation getEnvelopeConstraintStatus() const;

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
    
    // Mode annunciation manager
    std::unique_ptr<ModeAnnunciationManager> annunciation_manager_;
    
    // Timing metrics for certification
    mutable std::map<std::string, double> timing_metrics_;
    
    // Control law handover validation
    ControlLawHandoverState handover_state_;
    
    // Flight envelope constraint validation
    EnvelopeConstraintValidation envelope_constraint_status_;
    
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

/**
 * @brief Mode-specific annunciation timing manager
 * 
 * Manages mode annunciations with strict timing compliance per DO-178C requirements.
 * Ensures all annunciations are displayed within 0.5 seconds as required.
 * 
 * DAL: B (hazardous failure condition) - annunciation failures could lead to pilot confusion
 */
class ModeAnnunciationManager {
public:
    /**
     * @brief Constructor
     */
    ModeAnnunciationManager();
    
    ~ModeAnnunciationManager() = default;
    
    /**
     * @brief Initialize the annunciation manager with mode-specific configurations
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process annunciation timing and update displays
     * @return Status code indicating success or failure
     */
    StatusCode processAnnunciationTiming();
    
    /**
     * @brief Request mode annunciation with priority and timing requirements
     * @param mode Mode to annunciate
     * @param active True if mode is active, false if deactivated
     * @param armed True if mode is armed
     * @param priority Annunciation priority level
     * @return Status code indicating success or failure
     */
    StatusCode requestModeAnnunciation(AutopilotMode mode, bool active, bool armed, 
                                     AnnunciationPriority priority = AnnunciationPriority::STATUS);
    
    /**
     * @brief Get current annunciation status for a mode
     * @param mode Mode to query
     * @return Current annunciation status
     */
    ModeAnnunciation getModeAnnunciation(AutopilotMode mode) const;
    
    /**
     * @brief Get all active annunciations
     * @return Vector of active annunciations
     */
    std::vector<ModeAnnunciation> getActiveAnnunciations() const;
    
    /**
     * @brief Acknowledge annunciation (for modes requiring pilot acknowledgment)
     * @param mode Mode to acknowledge
     * @param sequence_number Sequence number for acknowledgment validation
     * @return Status code indicating success or failure
     */
    StatusCode acknowledgeModeAnnunciation(AutopilotMode mode, uint32_t sequence_number);
    
    /**
     * @brief Get timing performance metrics for certification
     * @return Map of timing metrics
     */
    std::map<std::string, double> getTimingMetrics() const;
    
    /**
     * @brief Configure mode-specific annunciation parameters
     * @param config Vector of mode-specific configurations
     * @return Status code indicating success or failure
     */
    StatusCode configureModeAnnunciations(const std::vector<ModeAnnunciationConfig>& config);
    
    /**
     * @brief Check if any annunciations have violated timing requirements
     * @return True if timing violations detected, false otherwise
     */
    bool hasTimingViolations() const;
    
    /**
     * @brief Get detailed timing violation report for certification analysis
     * @return Vector of timing violation details
     */
    std::vector<std::string> getTimingViolationReport() const;

private:
    /**
     * @brief Initialize default mode annunciation configurations
     */
    void initializeDefaultConfigurations();
    
    /**
     * @brief Process pending annunciation updates with timing validation
     * @return Status code indicating success or failure
     */
    StatusCode processPendingUpdates();
    
    /**
     * @brief Update display for specific annunciation type
     * @param annunciation Annunciation to display
     * @return Status code indicating success or failure
     */
    StatusCode updateDisplay(ModeAnnunciation& annunciation);
    
    /**
     * @brief Validate annunciation timing against requirements
     * @param annunciation Annunciation to validate
     * @return True if timing is compliant, false otherwise
     */
    bool validateAnnunciationTiming(const ModeAnnunciation& annunciation) const;
    
    /**
     * @brief Get priority-based timeout for annunciation type
     * @param priority Annunciation priority
     * @return Maximum allowed update time
     */
    std::chrono::milliseconds getPriorityTimeout(AnnunciationPriority priority) const;
    
    /**
     * @brief Generate timing violation report entry
     * @param annunciation Annunciation with timing violation
     * @return Formatted violation report string
     */
    std::string generateViolationReport(const ModeAnnunciation& annunciation) const;
    
    /**
     * @brief Calculate compliance rate for specific annunciation type
     * @param type Annunciation type to calculate compliance for
     * @return Compliance rate as percentage (0.0-100.0)
     */
    double calculateTypeComplianceRate(AnnunciationType type) const;
    
    /**
     * @brief Calculate compliance rate for specific annunciation priority
     * @param priority Annunciation priority to calculate compliance for
     * @return Compliance rate as percentage (0.0-100.0)
     */
    double calculatePriorityComplianceRate(AnnunciationPriority priority) const;

    // Annunciation state
    std::map<AutopilotMode, ModeAnnunciation> mode_annunciations_;
    std::map<AutopilotMode, ModeAnnunciationConfig> mode_configs_;
    
    // Timing tracking
    std::map<std::string, double> timing_metrics_;
    std::vector<std::string> timing_violations_;
    uint32_t sequence_counter_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // AUTOPILOT_FLIGHT_DIRECTOR_H