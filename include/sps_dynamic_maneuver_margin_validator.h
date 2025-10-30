#ifndef SPS_DYNAMIC_MANEUVER_MARGIN_VALIDATOR_H
#define SPS_DYNAMIC_MANEUVER_MARGIN_VALIDATOR_H

#include <vector>
#include <string>
#include <cstdint>

/**
 * @file sps_dynamic_maneuver_margin_validator.h
 * @brief Stall Protection System Dynamic Maneuver Margin Validator
 *
 * Validates stall margins during dynamic maneuvers where load factor, bank angle,
 * and acceleration are actively changing. Complements static margin validation
 * by ensuring protection system maintains adequate margins during transient conditions.
 *
 * DO-178C Compliance: DAL A
 * ARP4754A: System-level safety analysis per Section 5.3
 *
 * Requirements Coverage:
 * - Section 5.2: 5-knot speed margin maintained during maneuvers
 * - Section 5.2: 3-second warning duration maintained during maneuvers
 * - Section 4.2: 200ms timing requirement for envelope protection calculations
 * - Section 1.2: 50 Hz minimum update rate for control loops
 *
 * Certification Traceability: REQ-SPS-DYN-001 through REQ-SPS-DYN-020
 */

namespace StallProtection {

/**
 * @brief Maneuver types for dynamic margin validation
 */
enum class ManeuverType {
    COORDINATED_TURN_15DEG,      // Coordinated turn at 15° bank angle
    COORDINATED_TURN_30DEG,      // Coordinated turn at 30° bank angle
    COORDINATED_TURN_45DEG,      // Coordinated turn at 45° bank angle
    COORDINATED_TURN_60DEG,      // Coordinated turn at 60° bank angle (steep turn)
    UNCOORDINATED_SLIP,          // Slipping turn (ball out, low side)
    UNCOORDINATED_SKID,          // Skidding turn (ball out, high side)
    PULLUP_1G_TO_2G,            // Pull-up maneuver from 1g to 2g load factor
    PULLUP_1G_TO_2_5G,          // Pull-up maneuver from 1g to 2.5g load factor
    PUSHOVER_1G_TO_0_5G,        // Push-over maneuver from 1g to 0.5g load factor
    WINDUP_TURN,                // Gradually increasing bank angle turn
    WINGOVER,                   // Wingover maneuver (climbing turn to descending turn)
    UPSET_RECOVERY_NOSE_HIGH,   // Recovery from nose-high upset
    UPSET_RECOVERY_NOSE_LOW,    // Recovery from nose-low upset
    UPSET_RECOVERY_BANK_HIGH,   // Recovery from high bank angle upset
    ACCELERATED_STALL_APPROACH, // Approach to accelerated stall conditions
    DYNAMIC_CONFIGURATION_CHANGE // Flap/gear extension during maneuvering
};

/**
 * @brief Maneuver execution phase
 */
enum class ManeuverPhase {
    ENTRY,          // Initial phase of maneuver
    STEADY_STATE,   // Sustained maneuver condition
    PEAK,           // Maximum load factor or bank angle
    RECOVERY,       // Return to level flight
    COMPLETE        // Maneuver completed
};

/**
 * @brief Flight conditions during maneuver
 */
struct ManeuverFlightConditions {
    double altitude_ft;              // Pressure altitude (feet)
    double indicated_airspeed_kts;   // Indicated airspeed (knots)
    double true_airspeed_kts;        // True airspeed (knots)
    double mach_number;              // Mach number
    double weight_lbs;               // Aircraft weight (pounds)
    double cg_percent_mac;           // Center of gravity (% MAC)
    double temperature_celsius;      // Outside air temperature (°C)

    // Configuration
    double flap_position_deg;        // Flap position (degrees)
    double slat_position_deg;        // Slat position (degrees)
    bool landing_gear_down;          // Landing gear state

    // Ice/contamination
    double ice_accretion_mm;         // Ice thickness (millimeters)
    bool anti_ice_active;            // Anti-ice system state
};

/**
 * @brief Maneuver state during execution
 */
struct ManeuverState {
    double timestamp_sec;            // Time since maneuver start (seconds)
    ManeuverPhase phase;             // Current maneuver phase

    // Aircraft state
    double angle_of_attack_deg;      // Current AoA (degrees)
    double pitch_angle_deg;          // Pitch attitude (degrees)
    double bank_angle_deg;           // Bank angle (degrees)
    double pitch_rate_deg_sec;       // Pitch rate (deg/sec)
    double roll_rate_deg_sec;        // Roll rate (deg/sec)
    double yaw_rate_deg_sec;         // Yaw rate (deg/sec)

    // Load and acceleration
    double load_factor_g;            // Current load factor (g)
    double load_factor_rate_g_sec;   // Rate of load factor change (g/sec)
    double acceleration_kts_sec;     // Longitudinal acceleration (kts/sec)

    // Stall margins
    double stall_aoa_deg;            // Stall AoA for current conditions (degrees)
    double aoa_margin_deg;           // Margin to stall AoA (degrees)
    double stall_speed_kts;          // Stall speed for current conditions (knots)
    double speed_margin_kts;         // Margin to stall speed (knots)
    double margin_percent;           // Margin as percentage (0-100%)

    // Warnings and protection
    bool stick_shaker_active;        // Stick shaker activation state
    bool stick_pusher_active;        // Stick pusher activation state
    double time_to_stall_sec;        // Predicted time to stall (seconds)
};

/**
 * @brief Margin measurement at a single point during maneuver
 */
struct DynamicMarginMeasurement {
    ManeuverState state;

    // Margin validation results
    bool margin_adequate;            // True if margin meets requirements
    bool speed_margin_ok;            // True if speed margin >= 5 knots
    bool aoa_margin_ok;              // True if AoA margin adequate
    bool warning_timing_ok;          // True if warning timing >= 3 seconds

    // Violation tracking
    double margin_violation_amount;  // Amount of margin violation (if any)
    double margin_degradation_rate;  // Rate of margin decrease (units/sec)

    // Protection system response
    bool protection_active;          // True if protection intervened
    double protection_response_time_ms; // Time from detection to response (ms)
};

/**
 * @brief Results from a complete maneuver validation test
 */
struct ManeuverValidationResult {
    ManeuverType maneuver_type;
    ManeuverFlightConditions initial_conditions;

    // Measurement history
    std::vector<DynamicMarginMeasurement> measurements;

    // Summary statistics
    double min_speed_margin_kts;     // Minimum speed margin during maneuver
    double min_aoa_margin_deg;       // Minimum AoA margin during maneuver
    double min_margin_percent;       // Minimum margin percentage
    double max_load_factor_g;        // Maximum load factor reached
    double max_bank_angle_deg;       // Maximum bank angle reached

    // Timing statistics
    double maneuver_duration_sec;    // Total maneuver duration
    double time_at_min_margin_sec;   // Time when minimum margin occurred
    ManeuverPhase phase_at_min_margin; // Phase when minimum margin occurred

    // Compliance results
    bool passed_minimum_margin;      // True if never violated minimum margin
    bool passed_warning_timing;      // True if maintained 3-second warning
    bool passed_protection_timing;   // True if protection response within 200ms
    bool passed_no_nuisance;         // True if no nuisance activations
    bool overall_pass;               // True if all criteria passed

    // Violation details
    uint32_t margin_violation_count;       // Number of margin violations
    uint32_t timing_violation_count;       // Number of timing violations
    uint32_t nuisance_activation_count;    // Number of nuisance activations

    std::vector<std::string> failure_reasons; // Detailed failure descriptions
};

/**
 * @brief Maneuver test scenario configuration
 */
struct ManeuverScenario {
    ManeuverType type;
    ManeuverFlightConditions conditions;

    // Maneuver execution parameters
    double entry_rate;               // Rate of maneuver entry (deg/sec or g/sec)
    double hold_duration_sec;        // Duration to hold maneuver (seconds)
    double recovery_rate;            // Rate of recovery (deg/sec or g/sec)

    // Target parameters
    double target_bank_angle_deg;    // Target bank angle (for turns)
    double target_load_factor_g;     // Target load factor (for pull-ups)
    double target_pitch_rate_deg_sec; // Target pitch rate

    // Validation thresholds
    double min_acceptable_margin_kts;  // Minimum acceptable speed margin
    double min_acceptable_margin_percent; // Minimum acceptable margin percentage
    double max_acceptable_margin_degradation_rate; // Max margin loss rate
};

/**
 * @brief Aggregated statistics across multiple maneuver tests
 */
struct ValidationStatistics {
    uint32_t total_maneuvers_tested;
    uint32_t maneuvers_passed;
    uint32_t maneuvers_failed;

    // Margin statistics across all maneuvers
    double overall_min_speed_margin_kts;
    double overall_min_aoa_margin_deg;
    double average_min_margin_kts;
    double std_dev_min_margin_kts;

    // Worst-case scenarios
    ManeuverType worst_case_maneuver;
    double worst_case_margin_kts;
    ManeuverFlightConditions worst_case_conditions;

    // Protection effectiveness
    uint32_t protection_activations;
    uint32_t successful_protections;
    double average_protection_response_ms;
    double max_protection_response_ms;

    // Compliance summary
    double pass_rate_percent;
    bool certification_criteria_met; // True if all DO-178C criteria met
};

/**
 * @brief Dynamic Maneuver Margin Validator
 *
 * Validates that stall protection margins remain adequate during dynamic
 * maneuvers where aircraft state is rapidly changing. Ensures compliance
 * with DO-178C DAL A requirements for stall protection systems.
 *
 * Verification Strategy:
 * - Requirement-based testing per DO-178C Objectives A-3, A-4
 * - MC/DC structural coverage for all critical decision paths
 * - Hardware-in-the-loop (HIL) testing for real-time validation
 * - Flight test correlation for final certification evidence
 */
class SPSDynamicManeuverMarginValidator {
public:
    /**
     * @brief Constructor
     * @param update_rate_hz Update rate for margin measurements (minimum 50 Hz per Section 1.2)
     */
    explicit SPSDynamicManeuverMarginValidator(double update_rate_hz = 50.0);

    /**
     * @brief Destructor
     */
    ~SPSDynamicManeuverMarginValidator() = default;

    // Configuration

    /**
     * @brief Set minimum acceptable speed margin
     * @param margin_kts Minimum speed margin in knots (default 5.0 per Section 5.2)
     */
    void setMinimumSpeedMargin(double margin_kts);

    /**
     * @brief Set minimum warning duration requirement
     * @param duration_sec Minimum warning duration in seconds (default 3.0 per Section 5.2)
     */
    void setMinimumWarningDuration(double duration_sec);

    /**
     * @brief Set maximum protection response time
     * @param time_ms Maximum response time in milliseconds (default 200.0 per Section 4.2)
     */
    void setMaximumProtectionResponseTime(double time_ms);

    /**
     * @brief Enable detailed measurement logging
     * @param enable True to enable detailed logging
     */
    void enableDetailedLogging(bool enable);

    // Maneuver execution and validation

    /**
     * @brief Start a new maneuver validation test
     * @param scenario Maneuver scenario configuration
     * @return True if test started successfully
     */
    bool startManeuverTest(const ManeuverScenario& scenario);

    /**
     * @brief Update maneuver state and measure margins
     * @param state Current maneuver state
     * @return Measurement result for current state
     *
     * This method must be called at the configured update rate (minimum 50 Hz)
     * to ensure accurate margin tracking during dynamic conditions.
     */
    DynamicMarginMeasurement updateAndMeasure(const ManeuverState& state);

    /**
     * @brief Complete the current maneuver test
     * @return Validation result for the completed maneuver
     */
    ManeuverValidationResult completeManeuverTest();

    /**
     * @brief Abort the current maneuver test
     */
    void abortManeuverTest();

    // Batch testing

    /**
     * @brief Run a complete test suite of maneuvers
     * @param scenarios Vector of maneuver scenarios to test
     * @return Vector of validation results for each scenario
     */
    std::vector<ManeuverValidationResult> runManeuverTestSuite(
        const std::vector<ManeuverScenario>& scenarios);

    /**
     * @brief Create standard maneuver test scenarios
     * @param conditions Base flight conditions for scenarios
     * @return Vector of standard maneuver scenarios
     *
     * Generates a comprehensive set of maneuvers covering:
     * - Various bank angles (15°, 30°, 45°, 60°)
     * - Load factor variations (0.5g to 2.5g)
     * - Coordinated and uncoordinated turns
     * - Upset recovery scenarios
     */
    std::vector<ManeuverScenario> createStandardManeuverScenarios(
        const ManeuverFlightConditions& conditions) const;

    /**
     * @brief Create maneuver scenarios across flight envelope
     * @return Vector of scenarios covering altitude, speed, weight, and configuration
     */
    std::vector<ManeuverScenario> createEnvelopeSweepScenarios() const;

    // Analysis and reporting

    /**
     * @brief Get validation statistics for all completed tests
     * @return Aggregated statistics across all maneuvers
     */
    ValidationStatistics getValidationStatistics() const;

    /**
     * @brief Analyze margin degradation trends during maneuver
     * @param result Maneuver validation result to analyze
     * @return Vector of critical margin degradation events
     *
     * Identifies rapid margin decreases that may indicate inadequate
     * protection or approaching limits.
     */
    std::vector<DynamicMarginMeasurement> analyzeMarginDegradation(
        const ManeuverValidationResult& result) const;

    /**
     * @brief Identify worst-case maneuver conditions
     * @param results Vector of validation results
     * @return Vector of results sorted by minimum margin (worst first)
     */
    std::vector<ManeuverValidationResult> identifyWorstCaseManeuvers(
        const std::vector<ManeuverValidationResult>& results) const;

    /**
     * @brief Generate certification compliance report
     * @return String containing DO-178C compliance report
     *
     * Report includes:
     * - Requirements traceability
     * - Test coverage summary
     * - Pass/fail criteria evaluation
     * - Anomaly log (Category 1/2 critical issues)
     * - Certification evidence status
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Export test results to CSV format
     * @param filepath Path to output CSV file
     * @param results Vector of validation results to export
     * @return True if export successful
     */
    bool exportResultsToCSV(const std::string& filepath,
                           const std::vector<ManeuverValidationResult>& results) const;

    // Reset and state management

    /**
     * @brief Reset validator and clear all test data
     */
    void reset();

    /**
     * @brief Check if a maneuver test is currently active
     * @return True if test is active
     */
    bool isTestActive() const;

    /**
     * @brief Get the current maneuver scenario being tested
     * @return Current scenario (only valid if test is active)
     */
    const ManeuverScenario& getCurrentScenario() const;

private:
    // Configuration parameters
    double update_rate_hz_;
    double min_speed_margin_kts_;
    double min_warning_duration_sec_;
    double max_protection_response_ms_;
    bool detailed_logging_enabled_;

    // Current test state
    bool test_active_;
    ManeuverScenario current_scenario_;
    std::vector<DynamicMarginMeasurement> current_measurements_;
    double test_start_time_;
    double last_update_time_;

    // Historical data
    std::vector<ManeuverValidationResult> all_results_;
    ValidationStatistics statistics_;

    // Internal validation methods

    /**
     * @brief Validate speed margin requirement
     * @param measurement Measurement to validate
     * @return True if speed margin adequate
     */
    bool validateSpeedMargin(const DynamicMarginMeasurement& measurement) const;

    /**
     * @brief Validate AoA margin requirement
     * @param measurement Measurement to validate
     * @return True if AoA margin adequate
     */
    bool validateAoAMargin(const DynamicMarginMeasurement& measurement) const;

    /**
     * @brief Validate warning timing requirement
     * @param measurements Vector of measurements to analyze
     * @return True if warning timing adequate
     */
    bool validateWarningTiming(
        const std::vector<DynamicMarginMeasurement>& measurements) const;

    /**
     * @brief Validate protection system response timing
     * @param measurement Measurement with protection activation
     * @return True if response timing within limits
     */
    bool validateProtectionTiming(const DynamicMarginMeasurement& measurement) const;

    /**
     * @brief Check for nuisance activation
     * @param measurement Measurement to check
     * @return True if activation is nuisance (false positive)
     */
    bool isNuisanceActivation(const DynamicMarginMeasurement& measurement) const;

    /**
     * @brief Calculate margin degradation rate
     * @param measurements Recent measurements
     * @param window_size Number of measurements to analyze
     * @return Degradation rate (units/sec)
     */
    double calculateMarginDegradationRate(
        const std::vector<DynamicMarginMeasurement>& measurements,
        size_t window_size) const;

    /**
     * @brief Calculate load factor adjusted stall speed
     * @param base_stall_speed_kts Base stall speed at 1g
     * @param load_factor_g Current load factor
     * @return Adjusted stall speed (knots)
     */
    double calculateLoadFactorAdjustedStallSpeed(
        double base_stall_speed_kts,
        double load_factor_g) const;

    /**
     * @brief Update validation statistics
     * @param result Latest validation result
     */
    void updateStatistics(const ManeuverValidationResult& result);

    /**
     * @brief Generate detailed failure analysis
     * @param result Validation result to analyze
     * @return Vector of failure reason strings
     */
    std::vector<std::string> generateFailureReasons(
        const ManeuverValidationResult& result) const;
};

} // namespace StallProtection

#endif // SPS_DYNAMIC_MANEUVER_MARGIN_VALIDATOR_H
