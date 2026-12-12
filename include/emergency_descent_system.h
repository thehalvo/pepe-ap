#ifndef EMERGENCY_DESCENT_SYSTEM_H
#define EMERGENCY_DESCENT_SYSTEM_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "cabin_pressure_interface.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <chrono>
#include <vector>
#include <map>
#include <string>

namespace ap {

// Forward declarations for external types
struct TerrainData {
    double max_elevation_ft;
    double min_safe_altitude_ft;
    double terrain_clearance_ft;
};

struct EmergencyDescentHealth {
    double overall_health;
    std::map<std::string, double> subsystem_health;
    std::vector<std::string> active_failures;
};

/**
 * @brief Emergency descent trigger conditions
 */
enum class EmergencyDescentTrigger : uint8_t {
    NONE = 0,
    CABIN_PRESSURE_LOSS = 1,      // Rapid decompression detected
    PILOT_INCAPACITATION = 2,     // No pilot input for extended period
    STRUCTURAL_FAILURE = 3,       // Structural damage detected
    FIRE_SMOKE = 4,              // Fire or smoke in cabin/cockpit
    MANUAL_ACTIVATION = 5,        // Pilot manual activation
    OXYGEN_DEPLETION = 6,        // Low oxygen levels
    CRITICAL_SYSTEM_FAILURE = 7   // Multiple critical systems failed
};

/**
 * @brief Emergency descent phase enumeration
 */
enum class EmergencyDescentPhase : uint8_t {
    INACTIVE = 0,
    ARMED = 1,
    INITIATING = 2,
    TURNING = 3,                  // Initial turn away from airway
    DESCENDING = 4,              // Rapid descent phase
    LEVELING = 5,                // Leveling at safe altitude
    STABILIZED = 6,              // Maintaining safe altitude
    RECOVERY = 7,                // Transitioning to normal flight
    COMPLETE = 8
};

/**
 * @brief Emergency descent configuration parameters
 */
struct EmergencyDescentConfig {
    // Activation thresholds
    double cabin_altitude_threshold_ft;      // Typically 10,000 ft
    double pressure_loss_rate_threshold_fpm; // Rapid decompression rate
    double pilot_inactivity_timeout_s;       // No input timeout
    
    // Descent parameters
    double target_altitude_ft;               // Typically 10,000 or 14,000 ft
    double max_descent_rate_fpm;            // Maximum safe descent rate
    double emergency_descent_speed_kts;      // Target descent speed (Vmo/Mmo)
    double initial_turn_angle_deg;          // Turn away from airway (45-90°)
    double max_bank_angle_deg;              // Maximum bank during turn
    
    // Safety parameters
    double terrain_clearance_ft;            // Minimum terrain clearance
    double level_off_altitude_buffer_ft;    // Buffer above target altitude
    double max_g_load;                      // Maximum G-force during maneuver
    double min_oxygen_altitude_ft;          // Altitude for oxygen masks
    
    // System behavior
    bool auto_deploy_oxygen_masks;          // Deploy masks automatically
    bool auto_transponder_squawk;           // Set emergency squawk (7700)
    bool auto_notify_atc;                   // Send emergency notification
    bool enable_terrain_avoidance;          // Use TAWS during descent
    
    // Timing parameters
    std::chrono::milliseconds detection_delay_ms;    // Confirmation delay
    std::chrono::milliseconds response_time_ms;      // Max response time
    std::chrono::milliseconds status_update_rate_ms; // Update frequency
};

/**
 * @brief Emergency descent status information
 */
struct EmergencyDescentStatus {
    EmergencyDescentPhase current_phase;
    EmergencyDescentTrigger trigger_reason;
    bool descent_active;
    bool oxygen_masks_deployed;
    bool emergency_squawk_set;
    bool atc_notified;
    
    // Current parameters
    double current_altitude_ft;
    double target_altitude_ft;
    double descent_rate_fpm;
    double airspeed_kts;
    double time_to_target_s;
    double distance_descended_ft;
    
    // Safety status
    bool terrain_clear;
    bool within_envelope;
    bool systems_nominal;
    std::vector<std::string> active_warnings;
    
    // Timing
    std::chrono::steady_clock::time_point activation_time;
    std::chrono::steady_clock::time_point phase_start_time;
    double elapsed_time_s;
};

/**
 * @brief Emergency descent performance metrics
 */
struct EmergencyDescentMetrics {
    double max_descent_rate_achieved_fpm;
    double average_descent_rate_fpm;
    double total_descent_time_s;
    double altitude_loss_ft;
    double max_g_force_experienced;
    double max_bank_angle_used_deg;
    double response_time_ms;
    bool performance_within_limits;
    std::string performance_assessment;
};

/**
 * @brief Cabin pressure monitoring data
 */
struct CabinPressureMonitoring {
    double cabin_altitude_ft;
    double cabin_pressure_psi;
    double pressure_rate_of_change_fpm;
    bool rapid_decompression_detected;
    bool pressure_within_limits;
    double time_of_useful_consciousness_s;
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief Pilot monitoring data
 */
struct PilotMonitoring {
    double time_since_last_input_s;
    bool pilot_responsive;
    bool autopilot_engaged;
    bool manual_override_detected;
    std::chrono::steady_clock::time_point last_input_time;
    std::vector<std::string> recent_inputs;
};

/**
 * @brief Emergency Descent System
 * 
 * Provides automatic emergency descent capability for various emergency scenarios
 * Integrates with cabin pressure, pilot monitoring, and terrain avoidance systems
 * 
 * Key Features:
 * - Automatic detection of emergency conditions
 * - Rapid descent to safe altitude
 * - Terrain avoidance during descent
 * - Oxygen system coordination
 * - ATC notification capability
 * - Pilot incapacitation detection
 * - Multi-trigger monitoring
 * 
 * DAL: A (catastrophic failure condition)
 */
class EmergencyDescentSystem {
public:
    explicit EmergencyDescentSystem(const EmergencyDescentConfig& config,
                                  std::shared_ptr<FlightControlComputer> fcc,
                                  std::shared_ptr<AutopilotFlightDirector> afd);
    ~EmergencyDescentSystem();

    /**
     * @brief Initialize emergency descent system
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update emergency descent system
     * @param aircraft_state Current aircraft state
     * @param cabin_pressure Cabin pressure monitoring data
     * @param pilot_monitoring Pilot activity monitoring data
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& aircraft_state,
                     const CabinPressureMonitoring& cabin_pressure,
                     const PilotMonitoring& pilot_monitoring);

    /**
     * @brief Manually trigger emergency descent
     * @param trigger Reason for manual activation
     * @return Status code indicating success or failure
     */
    StatusCode triggerEmergencyDescent(EmergencyDescentTrigger trigger);

    /**
     * @brief Cancel emergency descent
     * @param pilot_override True if pilot is taking control
     * @return Status code indicating success or failure
     */
    StatusCode cancelEmergencyDescent(bool pilot_override = true);

    /**
     * @brief Get current emergency descent status
     * @return Current status information
     */
    EmergencyDescentStatus getStatus() const;

    /**
     * @brief Get performance metrics
     * @return Performance metrics for current/last descent
     */
    EmergencyDescentMetrics getMetrics() const;

    /**
     * @brief Check if emergency descent is active
     * @return True if descent is active
     */
    bool isActive() const;

    /**
     * @brief Get current phase
     * @return Current emergency descent phase
     */
    EmergencyDescentPhase getCurrentPhase() const;

    /**
     * @brief Set cabin pressure interface
     * @param cabin_interface Cabin pressure system interface
     * @return Status code indicating success or failure
     */
    StatusCode setCabinPressureInterface(std::shared_ptr<avionics::systems::CabinPressureInterface> cabin_interface);

    /**
     * @brief Enable/disable specific trigger
     * @param trigger Trigger type to enable/disable
     * @param enable True to enable, false to disable
     * @return Status code indicating success or failure
     */
    StatusCode configureTrigger(EmergencyDescentTrigger trigger, bool enable);

    /**
     * @brief Update configuration
     * @param config New configuration parameters
     * @return Status code indicating success or failure
     */
    StatusCode updateConfiguration(const EmergencyDescentConfig& config);

    /**
     * @brief Generate certification evidence
     * @return Map of certification evidence
     */
    std::map<std::string, std::string> generateCertificationEvidence() const;

private:
    /**
     * @brief Monitor for emergency conditions
     * @param aircraft_state Current aircraft state
     * @param cabin_pressure Cabin pressure data
     * @param pilot_monitoring Pilot monitoring data
     * @return Detected trigger condition or NONE
     */
    EmergencyDescentTrigger monitorEmergencyConditions(const AircraftState& aircraft_state,
                                                      const CabinPressureMonitoring& cabin_pressure,
                                                      const PilotMonitoring& pilot_monitoring);

    /**
     * @brief Check cabin pressure conditions
     * @param cabin_pressure Cabin pressure data
     * @return True if emergency descent needed
     */
    bool checkCabinPressure(const CabinPressureMonitoring& cabin_pressure);

    /**
     * @brief Check pilot incapacitation
     * @param pilot_monitoring Pilot monitoring data
     * @param aircraft_state Current aircraft state
     * @return True if pilot incapacitation suspected
     */
    bool checkPilotIncapacitation(const PilotMonitoring& pilot_monitoring,
                                const AircraftState& aircraft_state);

    /**
     * @brief Execute emergency descent sequence
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode executeEmergencyDescent(const AircraftState& aircraft_state);

    /**
     * @brief Update descent phase based on current state
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode updateDescentPhase(const AircraftState& aircraft_state);

    /**
     * @brief Generate descent commands
     * @param aircraft_state Current aircraft state
     * @return Control commands for descent
     */
    ControlCommands generateDescentCommands(const AircraftState& aircraft_state);

    /**
     * @brief Deploy oxygen masks
     * @return Status code indicating success or failure
     */
    StatusCode deployOxygenMasks();

    /**
     * @brief Set emergency transponder code
     * @return Status code indicating success or failure
     */
    StatusCode setEmergencySquawk();

    /**
     * @brief Notify ATC of emergency
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode notifyATC(const AircraftState& aircraft_state);

    /**
     * @brief Calculate safe descent profile
     * @param current_altitude Current altitude
     * @param terrain_data Terrain information
     * @return Safe target altitude
     */
    double calculateSafeAltitude(double current_altitude,
                               const TerrainData& terrain_data);

    /**
     * @brief Monitor terrain clearance
     * @param aircraft_state Current aircraft state
     * @return True if terrain clearance is safe
     */
    bool monitorTerrainClearance(const AircraftState& aircraft_state);

    /**
     * @brief Update performance metrics
     * @param aircraft_state Current aircraft state
     */
    void updateMetrics(const AircraftState& aircraft_state);

    /**
     * @brief Validate system health
     * @return True if system is healthy
     */
    bool validateSystemHealth();
    
    /**
     * @brief Assess performance
     * @return Performance assessment string
     */
    std::string assessPerformance() const;

    EmergencyDescentConfig config_;
    EmergencyDescentStatus status_;
    EmergencyDescentMetrics metrics_;
    
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<avionics::systems::CabinPressureInterface> cabin_interface_;
    
    std::atomic<bool> descent_active_;
    std::atomic<bool> initialized_;
    mutable std::mutex mutex_;
    
    EmergencyDescentPhase current_phase_;
    EmergencyDescentTrigger active_trigger_;
    
    std::chrono::steady_clock::time_point activation_time_;
    std::chrono::steady_clock::time_point phase_start_time_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    std::map<EmergencyDescentTrigger, bool> enabled_triggers_;
    std::map<std::string, std::string> certification_evidence_;
    
    // State tracking
    double initial_altitude_ft_;
    double initial_heading_deg_;
    bool oxygen_deployed_;
    bool squawk_set_;
    bool atc_notified_;
};

/**
 * @brief Emergency Descent Monitor
 * 
 * Monitors multiple systems for emergency conditions requiring descent
 * Provides redundant detection and validation of emergency triggers
 * 
 * Key Features:
 * - Multi-sensor fusion for detection
 * - False trigger prevention
 * - Redundant monitoring channels
 * - Trend analysis
 * - Predictive warnings
 * 
 * DAL: A (catastrophic failure condition)
 */
class EmergencyDescentMonitor {
public:
    explicit EmergencyDescentMonitor(const EmergencyDescentConfig& config);
    ~EmergencyDescentMonitor();

    /**
     * @brief Initialize monitor
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update monitoring
     * @param aircraft_state Current aircraft state
     * @param system_health System health status
     * @return Status code indicating success or failure
     */
    StatusCode updateMonitoring(const AircraftState& aircraft_state,
                               const EmergencyDescentHealth& system_health);

    /**
     * @brief Check if emergency descent is recommended
     * @return True if emergency descent should be initiated
     */
    bool isEmergencyDescentRecommended() const;

    /**
     * @brief Get detected triggers
     * @return Vector of detected emergency triggers
     */
    std::vector<EmergencyDescentTrigger> getDetectedTriggers() const;

    /**
     * @brief Get monitoring confidence
     * @return Confidence level (0-1) in detection
     */
    double getMonitoringConfidence() const;

    /**
     * @brief Reset monitor
     * @return Status code indicating success or failure
     */
    StatusCode reset();

private:
    /**
     * @brief Analyze trends for predictive warnings
     * @param aircraft_state Current aircraft state
     * @return Predicted trigger or NONE
     */
    EmergencyDescentTrigger analyzeTrends(const AircraftState& aircraft_state);

    /**
     * @brief Validate detected triggers
     * @param triggers Detected triggers
     * @return Validated triggers after cross-check
     */
    std::vector<EmergencyDescentTrigger> validateTriggers(const std::vector<EmergencyDescentTrigger>& triggers);

    EmergencyDescentConfig config_;
    std::vector<EmergencyDescentTrigger> detected_triggers_;
    
    std::atomic<bool> initialized_;
    mutable std::mutex mutex_;
    
    double monitoring_confidence_;
    std::chrono::steady_clock::time_point last_detection_time_;
    
    // Trend analysis data
    std::vector<CabinPressureMonitoring> pressure_history_;
    std::vector<PilotMonitoring> pilot_history_;
    std::vector<EmergencyDescentHealth> system_health_history_;
};

} // namespace ap

#endif // EMERGENCY_DESCENT_SYSTEM_H