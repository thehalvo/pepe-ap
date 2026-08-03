#ifndef FEP_AFD_COORDINATION_H
#define FEP_AFD_COORDINATION_H

#include "ap_types.h"
#include "autopilot_flight_director.h"
#include "flight_envelope_protection.h"
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief FEP intervention level indicating the severity of protection action
 */
enum class FEPInterventionLevel {
    NONE,           // No intervention required
    WARNING,        // Warning level - alert pilot but no control override
    ADVISORY,       // Advisory level - suggest control changes
    LIMITING,       // Limiting level - restrict control authority
    OVERRIDE        // Full override - FEP takes control
};

/**
 * @brief FEP intervention type based on specific envelope limit
 */
enum class FEPInterventionType {
    AIRSPEED_LOW,      // Minimum airspeed protection
    AIRSPEED_HIGH,     // Maximum airspeed protection
    AOA_HIGH,          // Maximum angle of attack protection
    AOA_LOW,           // Minimum angle of attack protection
    BANK_ANGLE_HIGH,   // Maximum bank angle protection
    PITCH_UP_HIGH,     // Maximum pitch up protection
    PITCH_DOWN_HIGH,   // Maximum pitch down protection
    LOAD_FACTOR_HIGH,  // Maximum load factor protection
    LOAD_FACTOR_LOW    // Minimum load factor protection
};

/**
 * @brief Mode-specific FEP configuration for different autopilot modes
 */
struct ModeSpecificFEPConfig {
    AutopilotMode mode;
    
    // Mode-specific envelope limits (adjustable based on mode requirements)
    double max_bank_angle_degrees = 30.0;     // Maximum bank angle for this mode
    double max_pitch_up_degrees = 15.0;       // Maximum pitch up for this mode
    double max_pitch_down_degrees = -10.0;    // Maximum pitch down for this mode
    double min_airspeed_knots = 60.0;         // Minimum airspeed for this mode
    double max_airspeed_knots = 250.0;        // Maximum airspeed for this mode
    double max_aoa_degrees = 12.0;            // Maximum AoA for this mode
    
    // Mode-specific intervention thresholds
    double warning_margin_percent = 15.0;     // Warning threshold as % of limit
    double limiting_margin_percent = 5.0;     // Limiting threshold as % of limit
    
    // Mode-specific response characteristics
    bool allow_full_override = true;          // Allow FEP full override in this mode
    bool gradual_intervention = true;         // Use gradual intervention vs. immediate
    double intervention_time_constant_ms = 500.0; // Time constant for gradual intervention
};

/**
 * @brief FEP intervention event for coordination with AFD
 */
struct FEPInterventionEvent {
    uint64_t event_id;                        // Unique event identifier
    FEPInterventionType intervention_type;    // Type of intervention
    FEPInterventionLevel intervention_level;  // Level of intervention
    AutopilotMode affected_mode;              // AFD mode affected by intervention
    std::chrono::steady_clock::time_point start_time; // When intervention started
    std::chrono::steady_clock::time_point end_time;   // When intervention ended (if completed)
    bool is_active;                           // Whether intervention is currently active
    double limit_value;                       // The limit that was violated
    double current_value;                     // Current value that triggered intervention
    double protection_margin;                 // Safety margin applied
    ControlCommands original_commands;        // Original autopilot commands
    ControlCommands protected_commands;       // FEP-modified commands
    std::string description;                  // Human-readable description
};

/**
 * @brief AFD mode coordination response to FEP intervention
 */
enum class AFDCoordinationResponse {
    MAINTAIN_MODE,      // Continue current mode with FEP protection
    DEGRADE_GRACEFULLY, // Transition to a more conservative mode
    DISENGAGE,          // Disengage autopilot completely
    EMERGENCY_MODE      // Activate emergency mode (e.g., go-around)
};

/**
 * @brief AFD mode degradation plan when FEP intervenes
 */
struct AFDModeDegradation {
    AutopilotMode current_mode;               // Current mode being degraded
    AutopilotMode fallback_mode;              // Fallback mode to transition to
    AFDCoordinationResponse response_type;    // Type of coordination response
    bool requires_pilot_confirmation;         // Whether pilot confirmation is needed
    std::chrono::milliseconds max_transition_time; // Maximum time for transition
    double new_mode_target;                   // New target value for fallback mode
    std::string degradation_reason;           // Reason for degradation
};

/**
 * @brief Mode transition state for coordination during transitions
 */
struct ModeTransitionState {
    AutopilotMode from_mode;                 // Source mode
    AutopilotMode to_mode;                   // Target mode
    std::chrono::steady_clock::time_point transition_start_time; // When transition started
    std::chrono::steady_clock::time_point transition_end_time;   // When transition completed (if done)
    bool transition_complete;                // Whether transition is complete
    double completion_percentage;            // Transition completion percentage (0-100%)
    std::string transition_reason;           // Reason for the transition
    bool requires_enhanced_protection;       // Whether this transition needs enhanced protection
};

/**
 * @brief Callback function type for FEP intervention notifications
 */
using FEPInterventionCallback = std::function<void(const FEPInterventionEvent&)>;

/**
 * @brief Callback function type for AFD coordination responses
 */
using AFDCoordinationCallback = std::function<AFDCoordinationResponse(const FEPInterventionEvent&)>;

/**
 * @brief Deep integration interface between Flight Envelope Protection and Autopilot Flight Director
 * 
 * This class provides coordinated protection that considers the current autopilot mode
 * and ensures smooth transitions when FEP intervention is required.
 * 
 * Key Features:
 * - Mode-aware envelope protection with different limits per autopilot mode
 * - Graceful AFD mode degradation when FEP intervenes
 * - Coordinated timing to meet DO-178C requirements (200ms FEP, <1s AFD transitions)
 * - Emergency coordination for go-around scenarios
 * - Performance metrics for certification compliance
 * - Mode transition coordination to maintain envelope protection during unstable phases
 * 
 * DAL: A (catastrophic failure condition) - combines DAL A FEP with DAL B AFD
 */
class FEPAFDCoordinator {
public:
    /**
     * @brief Constructor
     * @param fep Flight envelope protection instance
     * @param afd Autopilot flight director instance
     */
    explicit FEPAFDCoordinator(std::shared_ptr<FlightEnvelopeProtection> fep,
                               std::shared_ptr<AutopilotFlightDirector> afd);
    
    ~FEPAFDCoordinator() = default;
    
    /**
     * @brief Initialize the coordination system
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Update coordination system with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state);
    
    /**
     * @brief Apply coordinated protection to control commands
     * @param commands Original autopilot commands
     * @param current_mode Current autopilot mode
     * @param pilot_input Current pilot inputs for coordination
     * @return Protected and coordinated control commands
     */
    ControlCommands applyCoordinatedProtection(const ControlCommands& commands,
                                             AutopilotMode current_mode,
                                             const ControlCommands& pilot_input);
    
    /**
     * @brief Configure mode-specific FEP parameters
     * @param configs Vector of mode-specific configurations
     * @return Status code indicating success or failure
     */
    StatusCode configureModeSpecificFEP(const std::vector<ModeSpecificFEPConfig>& configs);
    
    /**
     * @brief Set callback for FEP intervention notifications
     * @param callback Callback function to call when FEP intervenes
     */
    void setFEPInterventionCallback(FEPInterventionCallback callback);
    
    /**
     * @brief Set callback for AFD coordination responses
     * @param callback Callback function to determine AFD response to FEP intervention
     */
    void setAFDCoordinationCallback(AFDCoordinationCallback callback);
    
    /**
     * @brief Check if FEP is currently intervening
     * @return true if FEP intervention is active, false otherwise
     */
    bool isFEPInterventionActive() const;
    
    /**
     * @brief Get current FEP intervention event (if active)
     * @return Current intervention event, or empty event if none active
     */
    FEPInterventionEvent getCurrentIntervention() const;
    
    /**
     * @brief Get all FEP intervention events in the current session
     * @return Vector of all intervention events
     */
    std::vector<FEPInterventionEvent> getAllInterventions() const;
    
    /**
     * @brief Force AFD mode degradation due to FEP intervention
     * @param degradation Mode degradation specification
     * @return Status code indicating success or failure
     */
    StatusCode executeModeDegradation(const AFDModeDegradation& degradation);
    
    /**
     * @brief Get performance metrics for certification compliance
     * @return Map of coordination performance metrics
     */
    std::map<std::string, double> getCoordinationMetrics() const;

    std::map<std::string, double> getCoordinationMetricsUnlocked() const;
    
    /**
     * @brief Check if coordination system meets all timing requirements
     * @return true if all timing requirements are met, false otherwise
     */
    bool meetsTimingRequirements() const;
    
    /**
     * @brief Generate comprehensive coordination report for certification
     * @return String containing detailed coordination report
     */
    std::string generateCoordinationReport() const;
    
    /**
     * @brief Enable or disable coordination (for testing or emergency)
     * @param enabled true to enable coordination, false to disable
     */
    void setCoordinationEnabled(bool enabled);
    
    /**
     * @brief Check if coordination is enabled
     * @return true if coordination is enabled, false otherwise
     */
    bool isCoordinationEnabled() const;
    
    /**
     * @brief Notify coordinator of mode transition
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param reason Reason for transition
     * @return Status code indicating success or failure
     */
    StatusCode notifyModeTransition(AutopilotMode from_mode, AutopilotMode to_mode, const std::string& reason);
    
    /**
     * @brief Check if mode transition is currently in progress
     * @return true if transition is in progress, false otherwise
     */
    bool isModeTransitionInProgress() const;
    
    /**
     * @brief Get current mode transition state
     * @return Current transition state, or empty state if no transition active
     */
    ModeTransitionState getCurrentModeTransition() const;
    
    /**
     * @brief Complete current mode transition
     * @return Status code indicating success or failure
     */
    StatusCode completeModeTransition();

private:
    /**
     * @brief Get mode-specific FEP configuration for current mode
     * @param mode Current autopilot mode
     * @return Mode-specific configuration
     */
    ModeSpecificFEPConfig getModeSpecificConfig(AutopilotMode mode) const;
    
    /**
     * @brief Apply mode-specific envelope limits to FEP
     * @param mode Current autopilot mode
     */
    void applyModeSpecificLimits(AutopilotMode mode);

    void applyModeSpecificFEPConfiguration(const ModeSpecificFEPConfig& config);
    
    /**
     * @brief Detect if FEP intervention is needed
     * @param state Current aircraft state
     * @param commands Current control commands
     * @param mode Current autopilot mode
     * @return Intervention event if intervention needed, nullptr otherwise
     */
    std::unique_ptr<FEPInterventionEvent> detectInterventionNeeded(
        const AircraftState& state,
        const ControlCommands& commands,
        AutopilotMode mode);
    
    /**
     * @brief Start FEP intervention
     * @param intervention Intervention event to start
     * @return Status code indicating success or failure
     */
    StatusCode startIntervention(const FEPInterventionEvent& intervention);
    
    /**
     * @brief End FEP intervention
     * @param intervention_id ID of intervention to end
     * @return Status code indicating success or failure
     */
    StatusCode endIntervention(uint64_t intervention_id);
    
    /**
     * @brief Coordinate AFD response to FEP intervention
     * @param intervention Current intervention event
     * @return Coordination response from AFD
     */
    AFDCoordinationResponse coordinateAFDResponse(const FEPInterventionEvent& intervention);
    
    /**
     * @brief Calculate intervention commands based on type and level
     * @param original_commands Original commands
     * @param intervention Intervention event
     * @param state Current aircraft state
     * @return Protected commands
     */
    ControlCommands calculateInterventionCommands(
        const ControlCommands& original_commands,
        const FEPInterventionEvent& intervention,
        const AircraftState& state);
    
    /**
     * @brief Update coordination timing metrics
     * @param intervention Current intervention
     */
    void updateTimingMetrics(const FEPInterventionEvent& intervention);
    
    /**
     * @brief Validate timing compliance for intervention
     * @param intervention Intervention to validate
     * @return true if timing is compliant, false otherwise
     */
    bool validateInterventionTiming(const FEPInterventionEvent& intervention) const;
    
    /**
     * @brief Generate unique intervention event ID
     * @return Unique event ID
     */
    uint64_t generateEventId();
    
    /**
     * @brief Handle mode transition coordination
     * @param state Current aircraft state
     * @param current_transition Current mode transition state
     */
    void handleModeTransition(const AircraftState& state, const ModeTransitionState& current_transition);

    StatusCode completeModeTransitionUnlocked();
    
    /**
     * @brief Calculate interpolated envelope limits during mode transitions
     * @param from_config Source mode configuration
     * @param to_config Target mode configuration
     * @param completion_percentage Transition completion percentage (0-100%)
     * @return Interpolated configuration
     */
    ModeSpecificFEPConfig calculateTransitionEnvelopeLimits(
        const ModeSpecificFEPConfig& from_config,
        const ModeSpecificFEPConfig& to_config,
        double completion_percentage);
    
    /**
     * @brief Update mode transition progress
     * @param transition_state Transition state to update
     * @return Updated transition completion percentage
     */
    double updateTransitionProgress(ModeTransitionState& transition_state);
    
    /**
     * @brief Apply enhanced protection during critical mode transitions
     * @param commands Original control commands
     * @param state Current aircraft state
     * @param transition Current transition state
     * @return Protected commands
     */
    ControlCommands applyTransitionProtection(
        const ControlCommands& commands,
        const AircraftState& state,
        const ModeTransitionState& transition);

    // Core components
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    
    // Configuration
    std::map<AutopilotMode, ModeSpecificFEPConfig> mode_configs_;
    bool coordination_enabled_;
    
    // Current state
    FEPInterventionEvent current_intervention_;
    bool intervention_active_;
    std::vector<FEPInterventionEvent> intervention_history_;
    uint64_t next_event_id_;
    AircraftState current_state_;
    
    // Callbacks
    FEPInterventionCallback fep_intervention_callback_;
    AFDCoordinationCallback afd_coordination_callback_;
    
    // Timing and performance metrics
    std::map<std::string, double> coordination_metrics_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Mode transition state
    ModeTransitionState current_transition_;
    bool transition_in_progress_;
    std::vector<ModeTransitionState> transition_history_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create FEP-AFD coordinator
 * @param fep Flight envelope protection instance
 * @param afd Autopilot flight director instance
 * @return Unique pointer to coordinator instance
 */
std::unique_ptr<FEPAFDCoordinator> createFEPAFDCoordinator(
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<AutopilotFlightDirector> afd);

/**
 * @brief Create default mode-specific FEP configurations
 * @return Vector of default configurations for all autopilot modes
 */
std::vector<ModeSpecificFEPConfig> createDefaultModeConfigurations();

/**
 * @brief Create approach-specific FEP configuration with tighter limits
 * @return Configuration optimized for approach phase
 */
ModeSpecificFEPConfig createApproachFEPConfiguration();

/**
 * @brief Create go-around specific FEP configuration for emergency scenarios
 * @return Configuration optimized for go-around emergency procedures
 */
ModeSpecificFEPConfig createGoAroundFEPConfiguration();

} // namespace ap

#endif // FEP_AFD_COORDINATION_H
