#ifndef AUTOMATIC_GO_AROUND_TRIGGER_H
#define AUTOMATIC_GO_AROUND_TRIGGER_H

#include "ap_types.h"
#include "certification.h"
#include "flight_control_computer.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

// Forward declarations
class CoupledGoAroundSystem;
class AutopilotFlightDirector;
class FlightEnvelopeProtection;
class AuralAlertSystem;

/**
 * @brief Go around trigger reason enumeration per FR-AFDM-04
 *
 * Defines the specific condition that triggered automatic go-around
 */
enum class GoAroundTriggerReason : uint8_t {
    NONE = 0,
    UNSTABLE_APPROACH = 1,          // Approach stability criteria not met
    EXCESSIVE_DESCENT_RATE = 2,     // Descent rate exceeds safe limits
    LOW_ENERGY_STATE = 3,           // Energy state too low for landing
    EXCESSIVE_AIRSPEED = 4,         // Airspeed above approach limits
    INSUFFICIENT_AIRSPEED = 5,      // Airspeed below safe approach speed
    EXCESSIVE_DEVIATION = 6,        // Lateral or vertical deviation excessive
    GLIDESLOPE_DEVIATION = 7,       // Glideslope deviation above limits
    LOCALIZER_DEVIATION = 8,        // Localizer deviation above limits
    LATE_CONFIGURATION = 9,         // Aircraft not configured by decision height
    WINDSHEAR_DETECTED = 10,        // Windshear alert during approach
    TERRAIN_WARNING = 11,           // TAWS/GPWS terrain alert
    MULTIPLE_CONDITIONS = 12,       // Multiple abort conditions present
    PILOT_INITIATED = 13            // Pilot pressed TOGA (manual)
};

/**
 * @brief Approach stability criteria per industry standards
 *
 * Based on Flight Safety Foundation stabilized approach criteria
 * and FAA guidelines for stable approach parameters
 */
struct ApproachStabilityCriteria {
    // Airspeed criteria (relative to Vref)
    double max_airspeed_deviation_above_kts = 10.0;  // Max speed above Vref+5
    double max_airspeed_deviation_below_kts = 5.0;   // Max speed below Vref

    // Descent rate criteria
    double max_descent_rate_fpm = 1000.0;            // Max descent rate
    double max_descent_rate_below_500ft_fpm = 1000.0; // Max descent rate below 500 ft
    double excessive_descent_rate_fpm = 1500.0;      // Excessive rate requiring go-around

    // Track/heading deviation criteria
    double max_localizer_deviation_dots = 1.0;       // Max localizer deviation
    double max_glideslope_deviation_dots = 1.0;      // Max glideslope deviation
    double max_track_deviation_deg = 5.0;            // Max track deviation from runway

    // Configuration criteria
    bool require_gear_down_by_1000ft = true;         // Gear must be down by 1000 AGL
    bool require_flaps_by_1000ft = true;             // Flaps must be configured by 1000 AGL
    double configuration_altitude_agl_ft = 1000.0;   // Altitude for configuration check

    // Attitude criteria
    double max_pitch_deviation_deg = 5.0;            // Max pitch deviation from target
    double max_bank_angle_deg = 15.0;                // Max bank angle on final

    // Energy state criteria
    double min_energy_margin_pct = 10.0;             // Minimum energy margin percentage
    double low_energy_threshold_pct = 5.0;           // Critical low energy threshold

    // Timing criteria
    double stabilization_altitude_agl_ft = 1000.0;   // Altitude to be stabilized by
    double decision_altitude_agl_ft = 200.0;         // Go-around decision altitude

    // Rate of change limits
    double max_airspeed_rate_kts_per_s = 10.0;       // Max airspeed rate of change
    double max_pitch_rate_deg_per_s = 5.0;           // Max pitch rate
};

/**
 * @brief Current approach stability status
 */
struct ApproachStabilityStatus {
    bool is_stable = false;
    bool airspeed_stable = false;
    bool descent_rate_stable = false;
    bool track_stable = false;
    bool configuration_valid = false;
    bool attitude_stable = false;
    bool energy_state_adequate = false;
    bool glideslope_captured = false;
    bool localizer_captured = false;

    // Deviation values
    double airspeed_deviation_kts = 0.0;
    double descent_rate_fpm = 0.0;
    double localizer_deviation_dots = 0.0;
    double glideslope_deviation_dots = 0.0;
    double track_deviation_deg = 0.0;
    double pitch_deviation_deg = 0.0;
    double bank_angle_deg = 0.0;
    double energy_margin_pct = 0.0;

    // Instability counters for persistence detection
    uint32_t consecutive_unstable_cycles = 0;
    uint32_t total_unstable_cycles = 0;

    // Timing
    std::chrono::steady_clock::time_point last_stable_time;
    std::chrono::steady_clock::time_point instability_start_time;
    double time_unstable_sec = 0.0;

    std::string instability_reason;
};

/**
 * @brief Energy state calculation result
 */
struct EnergyStateAssessment {
    double total_energy_ft = 0.0;           // Total specific energy
    double kinetic_energy_ft = 0.0;         // Kinetic energy component
    double potential_energy_ft = 0.0;       // Potential energy component
    double energy_rate_ft_per_s = 0.0;      // Energy rate of change
    double required_energy_ft = 0.0;        // Energy required to complete approach
    double energy_margin_ft = 0.0;          // Energy margin
    double energy_margin_pct = 0.0;         // Energy margin percentage
    bool energy_adequate = false;           // Energy adequate for landing
    bool low_energy_alert = false;          // Low energy warning
    bool critical_energy_alert = false;     // Critical energy go-around required
};

/**
 * @brief Automatic go-around trigger event record
 */
struct GoAroundTriggerEvent {
    GoAroundTriggerReason reason;
    std::chrono::steady_clock::time_point trigger_time;
    double altitude_agl_ft;
    double airspeed_kts;
    double descent_rate_fpm;
    double energy_margin_pct;
    double localizer_deviation_dots;
    double glideslope_deviation_dots;
    ApproachStabilityStatus stability_status;
    std::string description;
    uint32_t sequence_number;
    bool automatic_trigger;             // True if automatic, false if pilot initiated
};

/**
 * @brief Configuration for automatic go-around trigger system
 */
struct AutomaticGoAroundConfig {
    // Enable/disable automatic triggering
    bool enable_automatic_trigger = true;
    bool enable_unstable_approach_trigger = true;
    bool enable_excessive_descent_trigger = true;
    bool enable_low_energy_trigger = true;

    // Stability criteria
    ApproachStabilityCriteria stability_criteria;

    // Timing parameters per PR-FEP-01 (200 ms detection)
    double detection_cycle_time_ms = 20.0;          // Detection cycle time
    double trigger_response_time_ms = 200.0;        // Maximum response time
    double min_instability_duration_ms = 500.0;     // Minimum instability before trigger
    double excessive_descent_response_ms = 100.0;   // Faster response for excessive descent

    // Altitude gates for different criteria
    double unstable_approach_gate_ft = 1000.0;      // Below this, trigger on instability
    double excessive_descent_gate_ft = 500.0;       // Below this, lower descent threshold
    double low_energy_gate_ft = 500.0;              // Below this, energy critical

    // Hysteresis to prevent oscillation per PR-FCC-03
    double stability_hysteresis_cycles = 5;         // Cycles to confirm stability
    double instability_hysteresis_cycles = 3;       // Cycles to confirm instability

    // Integration with other systems
    bool coordinate_with_gpws = true;               // Coordinate with GPWS/TAWS
    bool coordinate_with_windshear = true;          // Coordinate with windshear detection
    bool log_all_triggers = true;                   // Log all trigger events
};

/**
 * @brief Performance metrics for automatic go-around trigger system
 */
struct GoAroundTriggerMetrics {
    uint32_t total_automatic_triggers = 0;
    uint32_t unstable_approach_triggers = 0;
    uint32_t excessive_descent_triggers = 0;
    uint32_t low_energy_triggers = 0;
    uint32_t pilot_initiated_triggers = 0;
    uint32_t false_trigger_count = 0;               // False triggers (aborted before activation)

    double average_trigger_response_ms = 0.0;
    double max_trigger_response_ms = 0.0;
    double min_trigger_altitude_ft = 0.0;

    uint32_t total_approach_evaluations = 0;
    uint32_t stable_approach_count = 0;
    uint32_t unstable_approach_count = 0;

    std::chrono::steady_clock::time_point last_trigger_time;
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief Automatic Go Around Trigger System
 *
 * Monitors approach conditions and automatically triggers go-around
 * when landing abort conditions are detected per FR-AFDM-04/FR-AFDM-08.
 *
 * Key features:
 *   Unstable approach detection based on industry criteria
 *   Excessive descent rate monitoring with altitude dependent thresholds
 *   Low energy state detection using total energy management
 *   Automatic transition from APPROACH to GO_AROUND mode
 *   Coordination with coupled go-around system for thrust/pitch management
 *   Full DO-178C DAL A certification evidence generation
 *
 * Requirements addressed:
 *   FR-AFDM-04: Automatic transition from Approach to Go-Around
 *   FR-AFDM-08: Automatic mode reversions when criteria not met
 *   PR-FEP-01: 200 ms response time for envelope exceedance
 *   SR-AFDM-03: Prevent conflicting autopilot modes
 *   DR-AFDM-01: State machine architecture for mode management
 *   DR-AFDM-02: Log all mode transitions with timestamps
 *
 * DAL: A (catastrophic failure condition)
 */
class AutomaticGoAroundTrigger {
public:
    /**
     * @brief Constructor
     */
    AutomaticGoAroundTrigger();

    /**
     * @brief Destructor
     */
    ~AutomaticGoAroundTrigger();

    /**
     * @brief Initialize the system with configuration
     * @param config System configuration
     * @return Status code
     */
    StatusCode initialize(const AutomaticGoAroundConfig& config);

    /**
     * @brief Update system with current aircraft state
     * @param state Current aircraft state
     * @param sensor_data Current sensor data
     * @return Status code
     */
    StatusCode update(const AircraftState& state, const SensorData& sensor_data);

    /**
     * @brief Evaluate approach stability
     * @param state Current aircraft state
     * @param sensor_data Current sensor data
     * @return Approach stability status
     */
    ApproachStabilityStatus evaluateApproachStability(
        const AircraftState& state,
        const SensorData& sensor_data);

    /**
     * @brief Evaluate energy state
     * @param state Current aircraft state
     * @param distance_to_threshold_nm Distance to runway threshold
     * @return Energy state assessment
     */
    EnergyStateAssessment evaluateEnergyState(
        const AircraftState& state,
        double distance_to_threshold_nm);

    /**
     * @brief Check if automatic go-around should be triggered
     * @return True if go-around should be triggered
     */
    bool shouldTriggerGoAround() const;

    /**
     * @brief Get the reason for go-around trigger
     * @return Trigger reason enumeration
     */
    GoAroundTriggerReason getTriggerReason() const;

    /**
     * @brief Get current stability status
     * @return Current approach stability status
     */
    ApproachStabilityStatus getStabilityStatus() const;

    /**
     * @brief Get current energy assessment
     * @return Current energy state assessment
     */
    EnergyStateAssessment getEnergyAssessment() const;

    /**
     * @brief Acknowledge go-around trigger (for pilot notification tracking)
     */
    void acknowledgeGoAroundTrigger();

    /**
     * @brief Reset trigger state (after go-around completion)
     */
    void resetTriggerState();

    /**
     * @brief Set approach target parameters for stability evaluation
     * @param target_airspeed_kts Target approach airspeed
     * @param target_descent_rate_fpm Target descent rate
     * @param target_pitch_deg Target pitch angle
     * @param runway_heading_deg Runway heading
     */
    void setApproachTargets(
        double target_airspeed_kts,
        double target_descent_rate_fpm,
        double target_pitch_deg,
        double runway_heading_deg);

    /**
     * @brief Set ILS/GPS deviation data
     * @param localizer_dots Localizer deviation in dots
     * @param glideslope_dots Glideslope deviation in dots
     * @param localizer_valid Localizer signal valid
     * @param glideslope_valid Glideslope signal valid
     */
    void setNavigationDeviations(
        double localizer_dots,
        double glideslope_dots,
        bool localizer_valid,
        bool glideslope_valid);

    /**
     * @brief Set distance to runway threshold
     * @param distance_nm Distance in nautical miles
     */
    void setDistanceToThreshold(double distance_nm);

    /**
     * @brief Set reference to coupled go-around system
     * @param go_around_system Coupled go-around system
     */
    void setCoupledGoAroundSystem(std::shared_ptr<CoupledGoAroundSystem> go_around_system);

    /**
     * @brief Set reference to aural alert system
     * @param aural_alerts Aural alert system
     */
    void setAuralAlertSystem(std::shared_ptr<AuralAlertSystem> aural_alerts);

    /**
     * @brief Get performance metrics
     * @return Performance metrics
     */
    GoAroundTriggerMetrics getMetrics() const;

    /**
     * @brief Get recent trigger events
     * @param max_events Maximum number of events to return
     * @return Vector of trigger events
     */
    std::vector<GoAroundTriggerEvent> getRecentTriggerEvents(size_t max_events) const;

    /**
     * @brief Run built-in test
     * @return BIT result
     */
    BITResult runBuiltInTest();

    /**
     * @brief Generate certification evidence
     * @param filepath Output file path
     * @return True if successful
     */
    bool generateCertificationEvidence(const std::string& filepath);

    /**
     * @brief Enable or disable automatic triggering
     * @param enabled True to enable
     */
    void setAutomaticTriggerEnabled(bool enabled);

    /**
     * @brief Check if automatic triggering is enabled
     * @return True if enabled
     */
    bool isAutomaticTriggerEnabled() const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    AutomaticGoAroundConfig getConfiguration() const;

    /**
     * @brief Update configuration
     * @param config New configuration
     * @return Status code
     */
    StatusCode updateConfiguration(const AutomaticGoAroundConfig& config);

private:
    // Stability evaluation methods
    bool evaluateAirspeedStability(const AircraftState& state);
    bool evaluateDescentRateStability(const AircraftState& state);
    bool evaluateTrackStability(const AircraftState& state);
    bool evaluateConfigurationStatus(const AircraftState& state);
    bool evaluateAttitudeStability(const AircraftState& state);
    bool evaluateDeviationLimits();

    // Energy calculation methods
    double calculateTotalEnergy(const AircraftState& state);
    double calculateRequiredEnergy(double distance_nm, double target_altitude_loss_ft);
    double calculateEnergyRate(const AircraftState& state);

    // Trigger evaluation methods
    GoAroundTriggerReason evaluateTriggerConditions(const AircraftState& state);
    bool checkExcessiveDescentRate(const AircraftState& state);
    bool checkLowEnergyState(const AircraftState& state);
    bool checkUnstableApproach();

    // Trigger execution
    StatusCode executeGoAroundTrigger(
        GoAroundTriggerReason reason,
        const AircraftState& state,
        const SensorData& sensor_data);
    void recordTriggerEvent(GoAroundTriggerReason reason, const AircraftState& state);

    // Timing validation
    bool validateTimingRequirements() const;

    // Member variables
    AutomaticGoAroundConfig config_;
    ApproachStabilityStatus stability_status_;
    EnergyStateAssessment energy_assessment_;
    GoAroundTriggerMetrics metrics_;

    // Approach targets
    double target_airspeed_kts_;
    double target_descent_rate_fpm_;
    double target_pitch_deg_;
    double runway_heading_deg_;
    double distance_to_threshold_nm_;

    // Navigation deviations
    double localizer_deviation_dots_;
    double glideslope_deviation_dots_;
    bool localizer_valid_;
    bool glideslope_valid_;

    // Trigger state
    std::atomic<bool> go_around_triggered_;
    StatusCode activation_status_ = StatusCode::OK;
    GoAroundTriggerReason trigger_reason_;
    std::chrono::steady_clock::time_point trigger_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Previous state for rate calculations
    AircraftState previous_state_;
    double previous_energy_;
    std::chrono::steady_clock::time_point previous_state_time_;

    // Event history
    std::vector<GoAroundTriggerEvent> trigger_event_history_;
    uint32_t event_sequence_number_;

    // System interfaces
    std::shared_ptr<CoupledGoAroundSystem> coupled_go_around_;
    std::shared_ptr<AuralAlertSystem> aural_alerts_;

    // Thread safety
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_;
    std::atomic<bool> automatic_trigger_enabled_;

    // Certification (use singleton reference, not shared_ptr)
    certification::CertificationManager* cert_manager_;
};

} // namespace ap

#endif // AUTOMATIC_GO_AROUND_TRIGGER_H
