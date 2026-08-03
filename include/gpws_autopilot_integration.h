/*
 * GPWS Autopilot Integration
 *
 * This file defines the production interface for integrating the Ground Proximity
 * Warning System with the Autopilot Flight Director and Flight Control Computer.
 * Provides terrain avoidance mode transitions and command blending capabilities.
 *
 * DO-178C DAL A compliance required for safety critical terrain avoidance functions.
 *
 * @file gpws_autopilot_integration.h
 * @version 1.0
 */

#ifndef GPWS_AUTOPILOT_INTEGRATION_H
#define GPWS_AUTOPILOT_INTEGRATION_H

#include "ap_types.h"
#include "gpws_system.h"
#include "gpws_modes.h"
#include "taws_integration.h"
#include "mode_transition_handler.h"
#include "mode_reversion_manager.h"
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

// Forward declarations
class AutopilotFlightDirector;
class FlightControlComputer;
class FlightEnvelopeProtection;
class WarningSystem;

/**
 * @brief GPWS intervention type based on specific mode alert
 */
enum class GPWSInterventionType : uint8_t {
    NONE = 0,
    EXCESSIVE_DESCENT_RATE,       // Mode 1
    TERRAIN_CLOSURE,              // Mode 2
    ALTITUDE_LOSS_AFTER_TAKEOFF,  // Mode 3
    UNSAFE_TERRAIN_CLEARANCE,     // Mode 4
    GLIDESLOPE_DEVIATION,         // Mode 5
    ALTITUDE_CALLOUT,             // Mode 6
    TAWS_TERRAIN_AHEAD,           // Mode 7 / TAWS
    TAWS_PULL_UP,                 // TAWS Pull Up
    WINDSHEAR_ESCAPE              // Windshear escape guidance
};

/**
 * @brief GPWS intervention level indicating severity of protection action
 */
enum class GPWSInterventionLevel : uint8_t {
    NONE = 0,           // No intervention required
    ADVISORY = 1,       // Advisory level with callout only
    CAUTION = 2,        // Caution level with visual/aural alert
    WARNING = 3,        // Warning level with control assistance
    ESCAPE_MANEUVER = 4 // Full escape maneuver required
};

/**
 * @brief Terrain avoidance mode for autopilot coordination
 */
enum class TerrainAvoidanceMode : uint8_t {
    NORMAL = 0,                 // Normal flight operations
    ENHANCED_AWARENESS,         // Increased terrain monitoring
    TERRAIN_AVOIDANCE_ACTIVE,   // Active terrain avoidance maneuvering
    ESCAPE_GUIDANCE,            // Escape guidance provided
    PULL_UP_MANEUVER,           // Full pull up escape maneuver
    WINDSHEAR_ESCAPE            // Windshear escape maneuver
};

/**
 * @brief Configuration for GPWS autopilot integration
 */
struct GPWSAutopilotConfig {
    // Timing requirements per DO-178C DAL A
    std::chrono::milliseconds max_intervention_latency{200};   // PR-FEP-01
    std::chrono::milliseconds max_mode_transition_time{1000};  // PR-AFDM-01
    std::chrono::milliseconds command_update_interval{20};     // 50 Hz per FR-FCC-03

    // Intervention thresholds
    double terrain_avoidance_pitch_command_deg{15.0};          // Maximum pitch up command
    double terrain_avoidance_bank_limit_deg{30.0};             // Maximum bank during avoidance
    double escape_maneuver_pitch_rate_deg_s{5.0};              // Pitch rate for escape
    double glideslope_correction_gain{2.0};                    // Gain for GS correction

    // Command blending parameters
    double alert_blend_time_sec{0.5};                          // Time to blend in alert commands
    double recovery_blend_time_sec{1.0};                       // Time to blend back to normal
    double max_blend_rate_per_sec{2.0};                        // Maximum blend rate change

    // Mode transition parameters
    bool allow_terrain_avoidance_mode{true};                   // Enable terrain avoidance mode
    bool allow_escape_maneuver{true};                          // Enable escape maneuver commands
    bool coordinate_with_fep{true};                            // Coordinate with FEP system
    bool coordinate_with_sps{true};                            // Coordinate with stall protection

    // Certification parameters
    bool log_all_interventions{true};                          // Log all interventions
    bool generate_certification_evidence{true};                // Generate DO-178C evidence
};

/**
 * @brief GPWS autopilot intervention event for logging and coordination
 */
struct GPWSAutopilotInterventionEvent {
    uint64_t event_id;
    autopilot::gpws::GPWSMode gpws_mode;
    GPWSInterventionType intervention_type;
    GPWSInterventionLevel intervention_level;
    TerrainAvoidanceMode terrain_mode;
    AutopilotMode affected_autopilot_mode;
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point end_time;
    bool is_active;
    double current_altitude_agl_ft;
    double current_descent_rate_fpm;
    double terrain_closure_rate_fpm;
    ControlCommands original_commands;
    ControlCommands intervention_commands;
    std::string description;
    std::string aural_message;
    bool requires_pilot_notification;
    bool escape_maneuver_commanded;
};

/**
 * @brief Command blending state for smooth GPWS intervention
 */
struct GPWSCommandBlendingState {
    double blend_factor;                   // 0.0 = normal, 1.0 = full GPWS control
    ControlCommands normal_commands;       // Commands from autopilot
    ControlCommands gpws_commands;         // Commands from GPWS intervention
    ControlCommands blended_commands;      // Final blended commands
    bool blending_active;
    std::chrono::steady_clock::time_point blend_start_time;
    GPWSInterventionLevel target_level;
};

/**
 * @brief Terrain avoidance command structure
 */
struct TerrainAvoidanceCommand {
    double pitch_command_deg;              // Pitch command in degrees
    double pitch_rate_command_deg_s;       // Pitch rate command in deg/s
    double bank_limit_deg;                 // Bank angle limit in degrees
    double thrust_command;                 // Thrust command (0.0 to 1.0)
    bool wings_level_required;             // Wings level required for escape
    bool max_thrust_required;              // Maximum thrust required
    bool disable_altitude_capture;         // Disable altitude capture modes
    bool disable_speed_intervention;       // Disable speed intervention
    std::chrono::milliseconds time_to_impact_estimate;
    std::string escape_guidance_message;
};

/**
 * @brief Certification metrics for GPWS autopilot integration
 */
struct GPWSAutopilotCertificationMetrics {
    uint64_t total_updates;
    uint64_t total_interventions;
    uint64_t mode_1_interventions;
    uint64_t mode_2_interventions;
    uint64_t mode_3_interventions;
    uint64_t mode_4_interventions;
    uint64_t mode_5_interventions;
    uint64_t mode_6_callouts;
    uint64_t taws_interventions;
    uint64_t escape_maneuvers_commanded;
    uint64_t successful_terrain_avoidances;
    double max_intervention_latency_ms;
    double avg_intervention_latency_ms;
    double max_command_blend_time_ms;
    uint64_t timing_violations;
    uint64_t mode_transition_count;
    std::chrono::steady_clock::time_point first_update_time;
    std::chrono::steady_clock::time_point last_update_time;
};

/**
 * @brief Callback type for GPWS intervention notifications
 */
using GPWSInterventionCallback = std::function<void(const GPWSAutopilotInterventionEvent&)>;

/**
 * @brief Callback type for terrain avoidance mode changes
 */
using TerrainAvoidanceModeCallback = std::function<void(TerrainAvoidanceMode, TerrainAvoidanceMode)>;

/**
 * @brief Production GPWS Autopilot Integration class
 *
 * Provides coordinated integration between the Ground Proximity Warning System
 * and the autopilot system. Implements terrain avoidance mode transitions,
 * command blending for GPWS interventions, and escape maneuver guidance.
 *
 * Key Features:
 *   Terrain avoidance mode management with automatic transitions
 *   Command blending for smooth GPWS intervention
 *   Escape maneuver command generation for pull up scenarios
 *   Integration with AFD mode management system
 *   Integration with FEP and stall protection coordination
 *   DO-178C DAL A certification evidence generation
 *   Real time timing compliance monitoring
 *
 * Requirements Compliance:
 *   FR-FEP-05: Intervene when aircraft approaches unsafe limits
 *   PR-FEP-01: Initiate override commands within 200 ms
 *   FR-AFDM-08: Support automatic mode reversions
 *   PR-AFDM-01: Engage new mode within 1 second
 *   PR-AFDM-02: Smooth handover with no uncommanded changes exceeding 5 degrees
 *
 * DAL: A (catastrophic failure condition due to terrain avoidance criticality)
 */
class GPWSAutopilotIntegration {
public:
    /**
     * @brief Constructor
     */
    GPWSAutopilotIntegration();

    /**
     * @brief Destructor
     */
    ~GPWSAutopilotIntegration();

    /**
     * @brief Initialize the GPWS autopilot integration system
     * @param gpws_system GPWS system instance
     * @param afd Autopilot flight director instance
     * @param fcc Flight control computer instance
     * @param config Integration configuration
     * @return Status code indicating success or failure
     *
     * @requirement FR-FCC-05 Accept mode commands from AFD/Mode Manager
     */
    StatusCode initialize(
        std::shared_ptr<autopilot::gpws::GPWSSystem> gpws_system,
        std::shared_ptr<AutopilotFlightDirector> afd,
        std::shared_ptr<FlightControlComputer> fcc,
        const GPWSAutopilotConfig& config = GPWSAutopilotConfig{});

    /**
     * @brief Update integration with current aircraft state and GPWS alerts
     * @param state Current aircraft state
     * @param dt Time step in seconds
     * @return Status code indicating success or failure
     *
     * @requirement FR-FCC-03 Generate commands at 50 Hz nominal rate
     */
    StatusCode update(const AircraftState& state, double dt);

    /**
     * @brief Process GPWS alert and determine required intervention
     * @param alert GPWS alert to process
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     *
     * @requirement PR-FEP-01 Initiate override within 200 ms
     */
    StatusCode processGPWSAlert(
        const autopilot::gpws::GPWSAlert& alert,
        const AircraftState& state);

    /**
     * @brief Apply GPWS protection to control commands
     * @param commands Original autopilot commands
     * @param state Current aircraft state
     * @return Protected and blended control commands
     *
     * @requirement PR-AFDM-02 Smooth handover within 5 degree limit
     */
    ControlCommands applyGPWSProtection(
        const ControlCommands& commands,
        const AircraftState& state);

    /**
     * @brief Get current terrain avoidance mode
     * @return Current terrain avoidance mode
     */
    TerrainAvoidanceMode getTerrainAvoidanceMode() const;

    /**
     * @brief Get current GPWS intervention level
     * @return Current intervention level
     */
    GPWSInterventionLevel getInterventionLevel() const;

    /**
     * @brief Check if GPWS intervention is currently active
     * @return true if intervention is active
     */
    bool isInterventionActive() const;

    /**
     * @brief Get current intervention event if active
     * @return Current intervention event
     */
    GPWSAutopilotInterventionEvent getCurrentIntervention() const;

    /**
     * @brief Get command blending state
     * @return Current command blending state
     */
    GPWSCommandBlendingState getBlendingState() const;

    /**
     * @brief Get terrain avoidance command
     * @return Current terrain avoidance command
     */
    TerrainAvoidanceCommand getTerrainAvoidanceCommand() const;

    /**
     * @brief Set callback for GPWS intervention notifications
     * @param callback Callback function for intervention events
     */
    void setInterventionCallback(GPWSInterventionCallback callback);

    /**
     * @brief Set callback for terrain avoidance mode changes
     * @param callback Callback function for mode changes
     */
    void setTerrainAvoidanceModeCallback(TerrainAvoidanceModeCallback callback);

    /**
     * @brief Set flight envelope protection system for coordination
     * @param fep Flight envelope protection system
     *
     * @requirement SR-SP-03 Coordinate with broader envelope protection
     */
    void setFlightEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep);

    /**
     * @brief Set warning system for alert coordination
     * @param warning_system Warning system instance
     */
    void setWarningSystem(std::shared_ptr<WarningSystem> warning_system);

    /**
     * @brief Set mode reversion manager for automatic reversions
     * @param reversion_manager Mode reversion manager instance
     *
     * @requirement FR-AFDM-08 Support automatic mode reversions
     */
    void setModeReversionManager(std::shared_ptr<ModeReversionManager> reversion_manager);

    /**
     * @brief Request terrain avoidance mode transition
     * @param mode Target terrain avoidance mode
     * @param reason Reason for mode change
     * @return Status code indicating success or failure
     *
     * @requirement PR-AFDM-01 Engage mode within 1 second
     */
    StatusCode requestTerrainAvoidanceMode(
        TerrainAvoidanceMode mode,
        const std::string& reason);

    /**
     * @brief Cancel active GPWS intervention
     * @param reason Reason for cancellation
     * @return Status code indicating success or failure
     */
    StatusCode cancelIntervention(const std::string& reason);

    /**
     * @brief Get certification metrics
     * @return Certification metrics structure
     */
    GPWSAutopilotCertificationMetrics getCertificationMetrics() const;

    /**
     * @brief Get intervention history
     * @param max_events Maximum number of events to return
     * @return Vector of intervention events
     */
    std::vector<GPWSAutopilotInterventionEvent> getInterventionHistory(
        size_t max_events = 100) const;

    /**
     * @brief Generate certification compliance report
     * @return DO-178C compliance report string
     *
     * @requirement CR-DEL-01 Requirements traceability
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Check if timing requirements are met
     * @return true if all timing requirements are satisfied
     *
     * @requirement CR-PT-01 Cycle time constraints
     */
    bool meetsTimingRequirements() const;

    /**
     * @brief Get performance metrics map
     * @return Map of performance metric names to values
     */
    std::map<std::string, double> getPerformanceMetrics() const;

    /**
     * @brief Enable or disable GPWS autopilot integration
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);

    /**
     * @brief Check if integration is enabled
     * @return true if enabled
     */
    bool isEnabled() const;

    /**
     * @brief Update configuration
     * @param config New configuration
     * @return Status code indicating success or failure
     */
    StatusCode updateConfiguration(const GPWSAutopilotConfig& config);

    /**
     * @brief Get current configuration
     * @return Current configuration
     */
    GPWSAutopilotConfig getConfiguration() const;

    /**
     * @brief Run built in self tests
     * @return Status code indicating test results
     *
     * @requirement DR-FCC-06 Built in test capabilities
     */
    StatusCode runBuiltInTests();

    /**
     * @brief Reset integration state
     */
    void reset();

private:
    StatusCode processGPWSAlertUnlocked(
        const autopilot::gpws::GPWSAlert& alert,
        const AircraftState& state);

    StatusCode endInterventionUnlocked(const std::string& reason);

    StatusCode requestTerrainAvoidanceModeUnlocked(
        TerrainAvoidanceMode mode,
        const std::string& reason);

    /**
     * @brief Determine intervention type from GPWS mode
     * @param mode GPWS mode
     * @return Intervention type
     */
    GPWSInterventionType determineInterventionType(autopilot::gpws::GPWSMode mode) const;

    /**
     * @brief Determine intervention level from alert severity
     * @param severity Alert severity
     * @param mode GPWS mode
     * @return Intervention level
     */
    GPWSInterventionLevel determineInterventionLevel(
        autopilot::gpws::AlertSeverity severity,
        autopilot::gpws::GPWSMode mode) const;

    /**
     * @brief Determine required terrain avoidance mode
     * @param intervention_level Current intervention level
     * @param state Current aircraft state
     * @return Required terrain avoidance mode
     */
    TerrainAvoidanceMode determineTerrainAvoidanceMode(
        GPWSInterventionLevel intervention_level,
        const AircraftState& state) const;

    /**
     * @brief Start new GPWS intervention
     * @param alert GPWS alert triggering intervention
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode startIntervention(
        const autopilot::gpws::GPWSAlert& alert,
        const AircraftState& state);

    /**
     * @brief End active GPWS intervention
     * @param reason Reason for ending intervention
     * @return Status code indicating success or failure
     */
    StatusCode endIntervention(const std::string& reason);

    /**
     * @brief Calculate terrain avoidance commands
     * @param state Current aircraft state
     * @param intervention_level Current intervention level
     * @return Terrain avoidance command
     */
    TerrainAvoidanceCommand calculateTerrainAvoidanceCommand(
        const AircraftState& state,
        GPWSInterventionLevel intervention_level) const;

    /**
     * @brief Convert terrain avoidance command to control commands
     * @param ta_command Terrain avoidance command
     * @param state Current aircraft state
     * @return Control commands
     */
    ControlCommands convertToControlCommands(
        const TerrainAvoidanceCommand& ta_command,
        const AircraftState& state) const;

    /**
     * @brief Update command blending
     * @param normal_commands Normal autopilot commands
     * @param gpws_commands GPWS intervention commands
     * @param dt Time step in seconds
     */
    void updateCommandBlending(
        const ControlCommands& normal_commands,
        const ControlCommands& gpws_commands,
        double dt);

    /**
     * @brief Blend control commands
     * @param commands_a First set of commands
     * @param commands_b Second set of commands
     * @param blend_factor Blend factor (0.0 = commands_a, 1.0 = commands_b)
     * @return Blended commands
     */
    ControlCommands blendCommands(
        const ControlCommands& commands_a,
        const ControlCommands& commands_b,
        double blend_factor) const;

    /**
     * @brief Execute terrain avoidance mode transition
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param reason Reason for transition
     * @return Status code indicating success or failure
     */
    StatusCode executeTerrainAvoidanceModeTransition(
        TerrainAvoidanceMode from_mode,
        TerrainAvoidanceMode to_mode,
        const std::string& reason);

    /**
     * @brief Request autopilot mode reversion for terrain avoidance
     * @param state Current aircraft state
     * @param reason Reason for reversion
     * @return Status code indicating success or failure
     */
    StatusCode requestAutopilotModeReversion(
        const AircraftState& state,
        const std::string& reason);

    /**
     * @brief Notify AFD of terrain avoidance requirements
     * @param terrain_mode Current terrain avoidance mode
     * @return Status code indicating success or failure
     */
    StatusCode notifyAFDTerrainAvoidance(TerrainAvoidanceMode terrain_mode);

    /**
     * @brief Coordinate with flight envelope protection
     * @param state Current aircraft state
     * @param ta_command Terrain avoidance command
     * @return Coordinated control commands
     */
    ControlCommands coordinateWithFEP(
        const AircraftState& state,
        const TerrainAvoidanceCommand& ta_command) const;

    /**
     * @brief Update certification metrics
     * @param intervention_type Type of intervention if any
     * @param latency_ms Latency of intervention in milliseconds
     */
    void updateCertificationMetrics(
        GPWSInterventionType intervention_type,
        double latency_ms);

    /**
     * @brief Log intervention event
     * @param event Intervention event to log
     */
    void logInterventionEvent(const GPWSAutopilotInterventionEvent& event);

    /**
     * @brief Generate unique event ID
     * @return Unique event ID
     */
    uint64_t generateEventId();

    /**
     * @brief Convert intervention type to string
     * @param type Intervention type
     * @return String representation
     */
    std::string interventionTypeToString(GPWSInterventionType type) const;

    /**
     * @brief Convert intervention level to string
     * @param level Intervention level
     * @return String representation
     */
    std::string interventionLevelToString(GPWSInterventionLevel level) const;

    /**
     * @brief Convert terrain avoidance mode to string
     * @param mode Terrain avoidance mode
     * @return String representation
     */
    std::string terrainAvoidanceModeToString(TerrainAvoidanceMode mode) const;

    // Core system references
    std::shared_ptr<autopilot::gpws::GPWSSystem> gpws_system_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<WarningSystem> warning_system_;
    std::shared_ptr<ModeReversionManager> reversion_manager_;

    // Configuration
    GPWSAutopilotConfig config_;
    std::atomic<bool> enabled_;
    std::atomic<bool> initialized_;

    // Current state
    TerrainAvoidanceMode current_terrain_mode_;
    GPWSInterventionLevel current_intervention_level_;
    GPWSAutopilotInterventionEvent current_intervention_;
    GPWSCommandBlendingState blending_state_;
    TerrainAvoidanceCommand current_ta_command_;
    std::atomic<bool> intervention_active_;

    // Timing tracking
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point intervention_start_time_;

    // Certification metrics
    GPWSAutopilotCertificationMetrics certification_metrics_;

    // Intervention history
    std::vector<GPWSAutopilotInterventionEvent> intervention_history_;
    mutable std::mutex history_mutex_;

    // Event ID generation
    std::atomic<uint64_t> next_event_id_;

    // Callbacks
    GPWSInterventionCallback intervention_callback_;
    TerrainAvoidanceModeCallback terrain_mode_callback_;

    // Thread safety
    mutable std::mutex state_mutex_;
};

/**
 * @brief Factory function to create GPWS autopilot integration
 * @param gpws_system GPWS system instance
 * @param afd Autopilot flight director instance
 * @param fcc Flight control computer instance
 * @param config Configuration parameters
 * @return Unique pointer to GPWSAutopilotIntegration instance
 */
std::unique_ptr<GPWSAutopilotIntegration> createGPWSAutopilotIntegration(
    std::shared_ptr<autopilot::gpws::GPWSSystem> gpws_system,
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<FlightControlComputer> fcc,
    const GPWSAutopilotConfig& config = GPWSAutopilotConfig{});

/**
 * @brief Create default GPWS autopilot configuration
 * @return Default configuration for standard aircraft
 */
GPWSAutopilotConfig createDefaultGPWSAutopilotConfig();

/**
 * @brief Create terrain avoidance specific configuration
 * @return Configuration optimized for terrain avoidance operations
 */
GPWSAutopilotConfig createTerrainAvoidanceConfig();

} // namespace ap

#endif // GPWS_AUTOPILOT_INTEGRATION_H
