#ifndef PITCH_AUTHORITY_RESERVE_ENFORCER_H
#define PITCH_AUTHORITY_RESERVE_ENFORCER_H

#include "ap_types.h"
#include "control_laws.h"
#include "flight_envelope_protection.h"
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace ap {

/**
 * @file pitch_authority_reserve_enforcer.h
 * @brief Explicit Pitch Authority Reserve Enforcement Methodology
 *
 * This module implements the explicit methodology for steady state pitch authority
 * reserve enforcement as required by FR-FCC-07, PR-FCC-03, FR-FEP-05, FR-FEP-06,
 * and DR-FEP-02.
 *
 * ============================================================================
 * PITCH AUTHORITY RESERVE ENFORCEMENT METHODOLOGY DOCUMENTATION
 * ============================================================================
 *
 * 1. DEFINITION AND PURPOSE
 * -------------------------
 * Pitch authority reserve refers to the portion of available elevator deflection
 * capacity that must be maintained as a safety margin during steady state flight
 * operations. This reserve ensures that the flight control system retains
 * sufficient control authority to:
 *   a) Respond to sudden disturbances (gusts, turbulence)
 *   b) Execute protective maneuvers (stall recovery, overspeed correction)
 *   c) Maintain controllability during system degradation
 *   d) Comply with certification requirements per FAR 25.143 and CS 25.143
 *
 * 2. STEADY STATE DEFINITION
 * --------------------------
 * For the purposes of this enforcement methodology, "steady state" is defined as:
 *   a) Vertical speed magnitude less than 200 ft/min
 *   b) Pitch rate magnitude less than 2 degrees/second
 *   c) Roll rate magnitude less than 5 degrees/second
 *   d) Airspeed rate of change magnitude less than 5 knots/second
 *   e) Altitude rate of change magnitude less than 300 ft/min
 *   f) Load factor between 0.9g and 1.1g
 *   g) These conditions sustained for at least 3 seconds
 *
 * 3. AUTHORITY RESERVE CALCULATION
 * --------------------------------
 * The pitch authority reserve is calculated as:
 *
 *   Reserve_Nose_Up = (Max_Elevator_Up - Current_Elevator) / Total_Elevator_Range
 *   Reserve_Nose_Down = (Current_Elevator - Max_Elevator_Down) / Total_Elevator_Range
 *
 * Where:
 *   Max_Elevator_Up = Maximum nose up elevator deflection (negative value)
 *   Max_Elevator_Down = Maximum nose down elevator deflection (positive value)
 *   Current_Elevator = Current elevator command (normalized -1.0 to +1.0)
 *   Total_Elevator_Range = 2.0 (full range from -1.0 to +1.0)
 *
 * 4. MINIMUM RESERVE REQUIREMENTS
 * -------------------------------
 * The following minimum reserves must be maintained during steady state:
 *
 *   Flight Phase        | Nose Up Reserve | Nose Down Reserve
 *   --------------------|-----------------|-------------------
 *   CRUISE              |      20%        |       15%
 *   CLIMB               |      15%        |       20%
 *   DESCENT             |      20%        |       15%
 *   APPROACH            |      25%        |       20%
 *   LANDING             |      30%        |       15%
 *   GO_AROUND           |      15%        |       30%
 *   TAKEOFF             |      15%        |       25%
 *
 * Note: Higher nose up reserve is required during approach/landing to ensure
 * flare authority. Higher nose down reserve is required during go around to
 * enable pitch reduction if needed for overspeed protection.
 *
 * 5. ENFORCEMENT METHODOLOGY
 * --------------------------
 * The enforcement methodology operates as follows:
 *
 *   Step 1: DETECTION
 *           Monitor current aircraft state and control commands to determine
 *           if steady state conditions are met and if authority reserves
 *           are being violated.
 *
 *   Step 2: ASSESSMENT
 *           Calculate current authority reserves and compare against
 *           phase specific minimum requirements.
 *
 *   Step 3: GRADUATED RESPONSE
 *           Apply graduated limiting based on reserve deficit:
 *             a) 0 to 5% deficit: Advisory only (log warning)
 *             b) 5 to 10% deficit: Soft limiting (gradual command reduction)
 *             c) Greater than 10% deficit: Hard limiting (proportional reduction)
 *
 *   Step 4: TRIM ADJUSTMENT
 *           If persistent reserve violations occur (greater than 5 seconds),
 *           request trim adjustment to restore authority reserve.
 *
 *   Step 5: CERTIFICATION LOGGING
 *           Record all reserve violations, enforcement actions, and timing
 *           for DO-178C certification evidence.
 *
 * 6. HYSTERESIS AND OSCILLATION PREVENTION
 * ----------------------------------------
 * To prevent oscillation per PR-FCC-03:
 *   a) Entry threshold for enforcement is reserve less than (minimum minus 2%)
 *   b) Exit threshold for enforcement is reserve greater than (minimum plus 2%)
 *   c) Minimum enforcement duration is 500ms once activated
 *   d) Command rate limiting during enforcement is 0.1 units/second
 *
 * 7. INTEGRATION WITH EXISTING SYSTEMS
 * ------------------------------------
 * This enforcer integrates with:
 *   a) FEP Intervention Logic: Coordinates with envelope protection
 *   b) Stall Protection System: Yields authority to SPS when active
 *   c) Control Law Manager: Provides command limiting to control laws
 *   d) Trim System: Requests trim adjustments for persistent violations
 *
 * 8. CERTIFICATION COMPLIANCE
 * ---------------------------
 * This implementation satisfies:
 *   FR-FCC-07: Control surface commands within mechanical/aerodynamic limits
 *   PR-FCC-03: Altitude hold accuracy of plus/minus 50 ft
 *   FR-FEP-05: Intervention when approaching safe operating limits
 *   FR-FEP-06: Override/limit autopilot inputs for protection
 *   DR-FEP-02: Hysteresis in protection activation/deactivation
 *
 * ============================================================================
 */

/**
 * @brief Hysteresis configuration for deadband control
 *
 * Configures the hysteresis behavior for authority reserve enforcement
 * to prevent oscillation per DR-FEP-02. Entry and exit offsets define
 * the deadband around the minimum reserve threshold.
 *
 * DAL: A (Safety critical configuration affecting flight control)
 *
 * Requirements Traceability:
 *   DR-FEP-02: Hysteresis in protection activation/deactivation
 *   PR-FCC-03: Altitude hold accuracy (prevents oscillation)
 */
struct HysteresisConfiguration {
    double entry_offset_pct = 2.0;
    double exit_offset_pct = 2.0;
    std::chrono::milliseconds min_enforcement_duration_ms{500};
    double enforcement_rate_limit = 0.1;

    bool isValid() const {
        return entry_offset_pct >= 0.0 && entry_offset_pct <= 10.0 &&
               exit_offset_pct >= 0.0 && exit_offset_pct <= 10.0 &&
               min_enforcement_duration_ms.count() >= 100 &&
               min_enforcement_duration_ms.count() <= 5000 &&
               enforcement_rate_limit > 0.0 && enforcement_rate_limit <= 1.0;
    }
};

/**
 * @brief Steady state detection criteria
 */
struct SteadyStateDetectionCriteria {
    double max_vertical_speed_fpm = 200.0;
    double max_pitch_rate_deg_sec = 2.0;
    double max_roll_rate_deg_sec = 5.0;
    double max_airspeed_rate_kts_sec = 5.0;
    double max_altitude_rate_fpm = 300.0;
    double min_load_factor_g = 0.9;
    double max_load_factor_g = 1.1;
    std::chrono::milliseconds min_duration_ms{3000};
};

/**
 * @brief Authority reserve requirements per flight phase
 */
struct PhaseAuthorityReserveRequirements {
    FlightPhase phase;
    double min_nose_up_reserve_pct;
    double min_nose_down_reserve_pct;
    std::string rationale;
};

/**
 * @brief Current authority reserve status
 */
struct AuthorityReserveStatus {
    double nose_up_reserve_pct;
    double nose_down_reserve_pct;
    double required_nose_up_pct;
    double required_nose_down_pct;
    bool nose_up_adequate;
    bool nose_down_adequate;
    bool in_steady_state;
    bool enforcement_active;
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Enforcement action taken
 */
enum class EnforcementAction {
    NONE,
    ADVISORY_WARNING,
    SOFT_LIMITING,
    HARD_LIMITING,
    TRIM_ADJUSTMENT_REQUESTED
};

/**
 * @brief Enforcement event for certification logging
 */
struct EnforcementEvent {
    std::chrono::steady_clock::time_point timestamp;
    EnforcementAction action;
    FlightPhase phase;
    double nose_up_deficit_pct;
    double nose_down_deficit_pct;
    double original_command;
    double limited_command;
    double enforcement_duration_ms;
    std::string description;
};

/**
 * @brief Trim adjustment request
 */
struct TrimAdjustmentRequest {
    std::chrono::steady_clock::time_point timestamp;
    double requested_trim_change;
    std::string reason;
    bool acknowledged;
};

/**
 * @brief Certification evidence for authority reserve enforcement
 */
struct AuthorityReserveCertificationEvidence {
    std::vector<EnforcementEvent> enforcement_events;
    std::map<FlightPhase, size_t> violations_by_phase;
    std::map<EnforcementAction, size_t> actions_taken;
    double max_nose_up_deficit_observed;
    double max_nose_down_deficit_observed;
    std::chrono::milliseconds max_enforcement_duration;
    std::chrono::milliseconds total_enforcement_time;
    size_t total_violations;
    size_t total_trim_requests;
    bool all_timing_requirements_met;
};

/**
 * @brief Pitch Authority Reserve Enforcer
 *
 * Implements explicit methodology for steady state pitch authority reserve
 * enforcement with full DO-178C certification traceability.
 *
 * DAL: A (Safety critical component affecting primary flight controls)
 *
 * Requirements Traceability:
 *   FR-FCC-07: Control surface command limits
 *   PR-FCC-03: Altitude hold accuracy
 *   FR-FEP-05: Safe operating limit intervention
 *   FR-FEP-06: Autopilot override/limiting
 *   DR-FEP-02: Hysteresis for oscillation prevention
 */
class PitchAuthorityReserveEnforcer {
public:
    /**
     * @brief Constructor with aircraft configuration
     * @param config Aircraft configuration for limit determination
     *
     * Initializes the enforcer with default phase specific authority reserve
     * requirements based on the methodology documented in this header.
     */
    explicit PitchAuthorityReserveEnforcer(const AircraftConfiguration& config);

    /**
     * @brief Initialize the enforcer
     * @return StatusCode indicating initialization success
     *
     * Requirement: DR-FCC-06 (BIT capabilities for power up monitoring)
     *
     * Performs the following initialization:
     *   1. Validates phase authority requirements are properly configured
     *   2. Resets enforcement state
     *   3. Clears certification evidence history
     *   4. Verifies timing measurement capability
     */
    StatusCode initialize();

    /**
     * @brief Evaluate steady state conditions
     * @param state Current aircraft state
     * @return True if aircraft is in steady state per documented criteria
     *
     * Evaluates the six steady state criteria documented in Section 2:
     *   a) Vertical speed magnitude less than 200 ft/min
     *   b) Pitch rate magnitude less than 2 degrees/second
     *   c) Roll rate magnitude less than 5 degrees/second
     *   d) Airspeed rate of change magnitude less than 5 knots/second
     *   e) Altitude rate of change magnitude less than 300 ft/min
     *   f) Load factor between 0.9g and 1.1g
     *   g) These conditions sustained for at least 3 seconds
     */
    bool evaluateSteadyState(const AircraftState& state);

    /**
     * @brief Calculate current authority reserve status
     * @param state Current aircraft state
     * @param current_elevator_command Current elevator command (normalized)
     * @param phase Current flight phase
     * @return AuthorityReserveStatus with current and required reserves
     *
     * Implements the authority reserve calculation documented in Section 3:
     *   Reserve_Nose_Up = (Max_Elevator_Up - Current_Elevator) / Total_Range
     *   Reserve_Nose_Down = (Current_Elevator - Max_Elevator_Down) / Total_Range
     */
    AuthorityReserveStatus calculateAuthorityReserve(
        const AircraftState& state,
        double current_elevator_command,
        FlightPhase phase);

    /**
     * @brief Apply authority reserve enforcement to elevator command
     * @param elevator_command Input elevator command to potentially limit
     * @param state Current aircraft state
     * @param phase Current flight phase
     * @return Limited elevator command that preserves minimum authority reserve
     *
     * Implements the enforcement methodology documented in Section 5:
     *   Step 1: Detection of steady state and reserve violation
     *   Step 2: Assessment against phase specific requirements
     *   Step 3: Graduated response (advisory, soft, hard limiting)
     *   Step 4: Trim adjustment request if persistent
     *   Step 5: Certification logging
     *
     * Requirement: PR-FEP-01 (200ms response time)
     * Requirement: DR-FEP-02 (Hysteresis to prevent oscillation)
     */
    double enforceAuthorityReserve(
        double elevator_command,
        const AircraftState& state,
        FlightPhase phase);

    /**
     * @brief Get current authority reserve status
     * @return Current authority reserve status
     */
    AuthorityReserveStatus getCurrentStatus() const;

    /**
     * @brief Get pending trim adjustment request if any
     * @return Optional trim adjustment request
     *
     * Returns a trim adjustment request when persistent reserve violations
     * (greater than 5 seconds) indicate the need for trim adjustment to
     * restore authority reserve.
     */
    std::optional<TrimAdjustmentRequest> getPendingTrimRequest() const;

    /**
     * @brief Acknowledge trim adjustment
     * @param adjustment_applied The trim adjustment that was applied
     *
     * Called by the trim system after applying the requested adjustment.
     * Clears the pending trim request and logs the action.
     */
    void acknowledgeTrimAdjustment(double adjustment_applied);

    /**
     * @brief Set custom authority reserve requirements for a phase
     * @param requirements Phase specific authority reserve requirements
     * @return True if requirements are valid and were applied
     *
     * Allows configuration of authority reserve requirements per
     * DR-FEP-01 (configurable envelope limits).
     */
    bool setPhaseRequirements(const PhaseAuthorityReserveRequirements& requirements);

    /**
     * @brief Set custom steady state detection criteria
     * @param criteria Custom steady state detection criteria
     */
    void setSteadyStateCriteria(const SteadyStateDetectionCriteria& criteria);

    /**
     * @brief Configure hysteresis deadband parameters
     * @param config Hysteresis configuration parameters
     * @return True if configuration is valid and was applied
     *
     * Allows runtime configuration of hysteresis deadband control for
     * authority reserve enforcement. This replaces the default values
     * and affects oscillation prevention behavior per DR-FEP-02.
     *
     * Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
     */
    bool configureHysteresis(const HysteresisConfiguration& config);

    /**
     * @brief Set hysteresis entry and exit offsets
     * @param entry_offset_pct Entry threshold offset below minimum reserve (percentage)
     * @param exit_offset_pct Exit threshold offset above minimum reserve (percentage)
     * @return True if offsets are valid and were applied
     *
     * Simplified API for configuring only the entry/exit deadband offsets.
     * Entry threshold: reserve less than (minimum minus entry_offset_pct)
     * Exit threshold: reserve greater than (minimum plus exit_offset_pct)
     *
     * Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
     */
    bool setHysteresis(double entry_offset_pct, double exit_offset_pct);

    /**
     * @brief Get current hysteresis configuration
     * @return Current hysteresis configuration
     */
    HysteresisConfiguration getHysteresis() const;

    /**
     * @brief Get authority reserve requirements for a phase
     * @param phase Flight phase
     * @return Phase authority reserve requirements
     */
    PhaseAuthorityReserveRequirements getPhaseRequirements(FlightPhase phase) const;

    /**
     * @brief Check if enforcement is currently active
     * @return True if authority reserve enforcement is actively limiting commands
     */
    bool isEnforcementActive() const;

    /**
     * @brief Get the current enforcement action being applied
     * @return Current enforcement action
     */
    EnforcementAction getCurrentEnforcementAction() const;

    /**
     * @brief Get certification evidence for authority reserve enforcement
     * @return Certification evidence structure
     *
     * Provides certification evidence per CR-DEL-01 (Requirements Traceability)
     * and CR-DEL-04 (Issue and Anomaly Log).
     */
    AuthorityReserveCertificationEvidence getCertificationEvidence() const;

    /**
     * @brief Generate certification report
     * @param filepath Path for the report file
     * @return True if report was generated successfully
     *
     * Generates a DO-178C compliant certification report documenting:
     *   1. Methodology implemented
     *   2. Configuration parameters
     *   3. All enforcement events
     *   4. Timing compliance
     *   5. Requirements traceability
     */
    bool generateCertificationReport(const std::string& filepath);

    /**
     * @brief Check if all timing requirements have been met
     * @return True if no timing violations have occurred
     *
     * Requirement: PR-FEP-01 (200ms response time)
     */
    bool meetsTimingRequirements() const;

    /**
     * @brief Reset enforcement state and history
     *
     * Clears all enforcement history and resets to initial state.
     * Used for testing and system reset scenarios.
     */
    void reset();

private:
    /**
     * @brief Initialize default phase authority requirements
     *
     * Sets up the default authority reserve requirements per Section 4
     * of the methodology documentation.
     */
    void initializeDefaultPhaseRequirements();

    /**
     * @brief Calculate graduated enforcement response
     * @param deficit_pct Authority reserve deficit as percentage
     * @return Enforcement action and command reduction factor
     *
     * Implements graduated response per Section 5:
     *   0 to 5% deficit: Advisory only
     *   5 to 10% deficit: Soft limiting
     *   Greater than 10% deficit: Hard limiting
     */
    std::pair<EnforcementAction, double> calculateGraduatedResponse(double deficit_pct);

    /**
     * @brief Apply hysteresis to enforcement decision
     * @param should_enforce Raw enforcement decision
     * @param current_reserve Current reserve percentage
     * @param required_reserve Required reserve percentage
     * @return Hysteresis filtered enforcement decision
     *
     * Implements hysteresis per Section 6 and DR-FEP-02:
     *   Entry threshold: reserve less than (minimum minus 2%)
     *   Exit threshold: reserve greater than (minimum plus 2%)
     */
    bool applyEnforcementHysteresis(
        bool should_enforce,
        double current_reserve,
        double required_reserve);

    /**
     * @brief Update steady state tracking
     * @param state Current aircraft state
     * @param dt Time delta since last update
     */
    void updateSteadyStateTracking(const AircraftState& state, double dt);

    /**
     * @brief Check if trim request should be generated
     * @return True if persistent violation warrants trim request
     */
    bool shouldRequestTrimAdjustment() const;

    /**
     * @brief Calculate recommended trim adjustment
     * @return Recommended trim change to restore authority reserve
     */
    double calculateTrimAdjustment() const;

    /**
     * @brief Record enforcement event for certification
     * @param event Enforcement event to record
     */
    void recordEnforcementEvent(const EnforcementEvent& event);

    /**
     * @brief Get current timestamp string for logging
     * @return ISO 8601 formatted timestamp
     */
    std::string getCurrentTimestamp() const;

    // Configuration
    AircraftConfiguration config_;
    SteadyStateDetectionCriteria steady_state_criteria_;
    std::map<FlightPhase, PhaseAuthorityReserveRequirements> phase_requirements_;

    // State tracking
    AuthorityReserveStatus current_status_;
    bool enforcement_active_;
    EnforcementAction current_action_;
    std::chrono::steady_clock::time_point enforcement_start_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Steady state tracking
    bool in_steady_state_;
    std::chrono::steady_clock::time_point steady_state_start_time_;
    AircraftState previous_state_;

    // Hysteresis state
    bool hysteresis_enforcement_active_;
    std::chrono::steady_clock::time_point hysteresis_start_time_;

    // Persistent violation tracking for trim requests
    std::chrono::steady_clock::time_point violation_start_time_;
    bool persistent_violation_;
    std::optional<TrimAdjustmentRequest> pending_trim_request_;

    // Certification evidence
    std::deque<EnforcementEvent> enforcement_history_;
    std::map<FlightPhase, size_t> violations_by_phase_;
    std::map<EnforcementAction, size_t> actions_by_type_;
    double max_nose_up_deficit_;
    double max_nose_down_deficit_;
    std::chrono::milliseconds max_enforcement_duration_;
    std::chrono::milliseconds total_enforcement_time_;
    size_t total_violations_;
    size_t total_trim_requests_;
    size_t timing_violations_;

    // Thread safety
    mutable std::mutex mutex_;

    // Configurable hysteresis parameters (replaces former static constants)
    HysteresisConfiguration hysteresis_config_;

    // Constants that remain fixed
    static constexpr std::chrono::milliseconds PERSISTENT_VIOLATION_THRESHOLD_MS{5000};
    static constexpr size_t MAX_HISTORY_SIZE = 1000;
};

} // namespace ap

#endif // PITCH_AUTHORITY_RESERVE_ENFORCER_H
