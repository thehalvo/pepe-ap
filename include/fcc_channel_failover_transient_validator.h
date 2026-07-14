#ifndef FCC_CHANNEL_FAILOVER_TRANSIENT_VALIDATOR_H
#define FCC_CHANNEL_FAILOVER_TRANSIENT_VALIDATOR_H

/**
 * @file fcc_channel_failover_transient_validator.h
 * @brief Transient Validation for FCC Channel Failover Events
 *
 * DO-178C DAL A Verification Evidence:
 * - [VR-FCC-04]: Fault injection tests shall demonstrate correct channel failover
 *                with no unintended control surface commands
 * - [SR-FCC-05]: System shall continue providing valid control commands from healthy
 *                channels without significant transient disruptions
 * - [SR-FCC-07]: System shall not produce uncommanded control surface movements
 *                exceeding +/- 2 degrees during channel failover
 *
 * This module provides explicit quantitative validation criteria for FCC channel
 * failover transients as required for DO-178C DAL A compliance.
 */

#include "ap_types.h"
#include "control_laws.h"
#include "certification.h"
#include <vector>
#include <string>
#include <chrono>
#include <functional>
#include <mutex>

namespace ap {

/**
 * @brief Explicit quantitative criteria for FCC channel failover transients
 *
 * Defines "without significant transient disruptions" per FCC-1.3 requirement
 */
struct FCCFailoverTransientCriteria {
    // DO-178C DAL A requirement: Control surface rate limits during failover
    double max_elevator_rate_deg_per_sec = 10.0;    // Section 1.3
    double max_aileron_rate_deg_per_sec = 15.0;
    double max_rudder_rate_deg_per_sec = 8.0;
    double max_throttle_rate_percent_per_sec = 20.0;

    // Control surface deflection change limits per SR-FCC-07: max 2 degrees uncommanded movement
    double max_elevator_deflection_change_deg = 2.0;
    double max_aileron_deflection_change_deg = 2.0;
    double max_rudder_deflection_change_deg = 2.0;
    double max_throttle_change_percent = 10.0;

    // Timing requirements
    Milliseconds max_transient_duration_ms = 100.0;  // FCC-1.3.3: Detection + response
    Milliseconds max_settling_time_ms = 500.0;       // Time to reach steady state
    Milliseconds min_failover_detection_time_ms = 0.0;   // Minimum detection time
    Milliseconds max_failover_detection_time_ms = 100.0; // FCC-1.3.3 requirement

    // Attitude excursion limits (Section 2.2: "no uncommanded attitude changes > ±5°")
    double max_pitch_excursion_deg = 5.0;
    double max_roll_excursion_deg = 5.0;
    double max_yaw_excursion_deg = 5.0;

    // Overshoot limits
    double max_overshoot_percent = 10.0;  // Max overshoot beyond target

    // Steady-state settling thresholds
    double settling_threshold_control_surfaces_deg = 0.5;
    double settling_threshold_throttle_percent = 1.0;

    // Requirement traceability
    std::string requirement_id = "FCC-1.3";
    std::string requirement_text = "Channel failover without significant transient disruptions";
};

/**
 * @brief Detailed validation result for a single criterion
 */
struct FCCFailoverCriterionResult {
    std::string criterion_name;
    std::string requirement_trace;  // e.g., "FCC-1.3.1"
    bool passed;
    double measured_value;
    double limit_value;
    double margin;  // Positive = within limit, negative = violation
    std::string units;
    bool is_critical;  // DAL A critical safety requirement
    std::chrono::steady_clock::time_point measurement_time;
};

/**
 * @brief Comprehensive failover transient validation report
 */
struct FCCFailoverTransientValidationReport {
    // Identification
    int source_channel_id;
    int target_channel_id;
    std::chrono::steady_clock::time_point failover_start_time;
    std::chrono::steady_clock::time_point failover_end_time;
    Milliseconds total_duration_ms;

    // Overall assessment
    bool overall_pass;
    bool meets_fcc_1_3_requirements;
    int critical_violations_count;
    int total_criteria_checked;
    int criteria_passed;
    int criteria_failed;

    // Detailed criterion results
    std::vector<FCCFailoverCriterionResult> criterion_results;

    // Measured values
    struct MeasuredValues {
        double max_elevator_rate;
        double max_aileron_rate;
        double max_rudder_rate;
        double max_throttle_rate;

        double elevator_deflection_change;
        double aileron_deflection_change;
        double rudder_deflection_change;
        double throttle_change;

        Milliseconds detection_time_ms;
        Milliseconds transient_duration_ms;
        Milliseconds settling_time_ms;

        double estimated_pitch_excursion;
        double estimated_roll_excursion;
        double estimated_yaw_excursion;

        double overshoot_percentage;
    } measured_values;

    // Certification evidence
    std::string certification_status;
    std::string dal_level = "DAL A";
    std::vector<std::string> violations;
    std::vector<std::string> warnings;

    // Worst-case margin (most critical)
    double worst_case_margin;
    std::string worst_case_criterion;
};

/**
 * @brief FCC Channel Failover Transient Validator
 *
 * Provides explicit quantitative validation criteria for FCC channel failover
 * transient disruptions as required by Section 1.3 (Safety & Redundancy Requirements).
 *
 * This validator formally defines what "without significant transient disruptions"
 * means in measurable, quantitative terms for DO-178C DAL A compliance.
 *
 * @requirement [VR-FCC-04] Fault injection tests shall demonstrate correct channel
 *              failover with no unintended control surface commands
 * @requirement [SR-FCC-07] System shall not produce uncommanded control surface
 *              movements exceeding +/- 2 degrees during channel failover
 *
 * Key Requirements Addressed:
 * - FCC-1.3: "If one channel fails or exhibits anomalous behavior, the healthy
 *            channel(s) shall continue providing valid control commands without
 *            significant transient disruptions."
 * - FCC-1.3.3: "The FCCs shall detect input data discrepancies (e.g., sensor mismatch)
 *              within 100 ms of occurrence and automatically switch to a fallback mode"
 * - Section 2.2: "no uncommanded attitude changes > +/- 5 degrees"
 *
 * DAL: A (catastrophic failure condition)
 */
class FCCChannelFailoverTransientValidator {
public:
    FCCChannelFailoverTransientValidator();
    ~FCCChannelFailoverTransientValidator() = default;

    /**
     * @brief Initialize validator with explicit criteria
     * @param criteria Custom criteria (optional, uses defaults if not provided)
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const FCCFailoverTransientCriteria& criteria = FCCFailoverTransientCriteria());

    /**
     * @brief Start validation session for a channel failover event
     * @param source_channel Source channel ID
     * @param target_channel Target channel ID
     * @param initial_commands Control commands before failover
     * @param detection_start_time Time when fault was first detected
     */
    void startFailoverValidation(
        int source_channel,
        int target_channel,
        const ControlCommands& initial_commands,
        const std::chrono::steady_clock::time_point& detection_start_time);

    /**
     * @brief Validate transient in real-time during failover
     * @param current_commands Current control commands during transient
     * @param current_attitude Current aircraft attitude (for excursion tracking)
     * @return Vector of criterion results for this sample
     */
    std::vector<FCCFailoverCriterionResult> validateFailoverTransient(
        const ControlCommands& current_commands,
        const AttitudeData& current_attitude);

    /**
     * @brief End validation and generate comprehensive report
     * @param final_commands Final settled control commands
     * @param final_attitude Final settled attitude
     * @return Complete failover validation report with certification evidence
     */
    FCCFailoverTransientValidationReport endFailoverValidation(
        const ControlCommands& final_commands,
        const AttitudeData& final_attitude);

    /**
     * @brief Check if failover meets FCC-1.3 requirements
     * @return true if all critical criteria are satisfied
     */
    bool meetsFailoverRequirements() const;

    /**
     * @brief Get active criterion violations
     * @return Vector of current violations
     */
    std::vector<FCCFailoverCriterionResult> getActiveViolations() const;

    /**
     * @brief Get current validation criteria
     * @return Current criteria configuration
     */
    FCCFailoverTransientCriteria getCriteria() const;

    /**
     * @brief Update validation criteria
     * @param criteria New criteria configuration
     */
    void updateCriteria(const FCCFailoverTransientCriteria& criteria);

    /**
     * @brief Set violation callback for real-time alerting
     * @param callback Function called when critical violation occurs
     */
    void setViolationCallback(
        std::function<void(const FCCFailoverCriterionResult&)> callback);

    /**
     * @brief Get historical validation reports
     * @param count Number of reports to retrieve
     * @return Vector of historical validation reports
     */
    std::vector<FCCFailoverTransientValidationReport> getHistoricalReports(
        size_t count = 10) const;

    /**
     * @brief Get compliance percentage over time window
     * @param window_hours Time window in hours
     * @return Compliance percentage (0-100)
     */
    double getCompliancePercentage(double window_hours = 1.0) const;

    /**
     * @brief Generate DO-178C DAL A certification evidence
     * @return Formatted certification evidence document
     */
    std::string generateCertificationEvidence() const;

    /**
     * @brief Export validation report to JSON format
     * @param report Report to export
     * @return JSON formatted string
     */
    std::string exportReportToJSON(const FCCFailoverTransientValidationReport& report) const;

    /**
     * @brief Check if system is ready for certification
     * @param min_failover_events Minimum number of failover events required
     * @return true if sufficient validation data exists
     */
    bool isReadyForCertification(size_t min_failover_events = 100) const;

    /**
     * @brief Clear validation history
     */
    void clearHistory();

private:
    /**
     * @brief Validate control surface rate criterion
     * @param surface_name Name of control surface
     * @param rate_deg_per_sec Measured rate
     * @param limit_deg_per_sec Rate limit
     * @param requirement_id Requirement traceability ID
     * @return Criterion validation result
     */
    FCCFailoverCriterionResult validateRateCriterion(
        const std::string& surface_name,
        double rate_deg_per_sec,
        double limit_deg_per_sec,
        const std::string& requirement_id) const;

    /**
     * @brief Validate deflection change criterion
     * @param surface_name Name of control surface
     * @param deflection_change Change in deflection
     * @param limit Maximum allowed change
     * @param requirement_id Requirement traceability ID
     * @return Criterion validation result
     */
    FCCFailoverCriterionResult validateDeflectionChangeCriterion(
        const std::string& surface_name,
        double deflection_change,
        double limit,
        const std::string& requirement_id) const;

    /**
     * @brief Validate timing criterion
     * @param criterion_name Name of timing criterion
     * @param measured_time_ms Measured time
     * @param limit_time_ms Time limit
     * @param requirement_id Requirement traceability ID
     * @return Criterion validation result
     */
    FCCFailoverCriterionResult validateTimingCriterion(
        const std::string& criterion_name,
        Milliseconds measured_time_ms,
        Milliseconds limit_time_ms,
        const std::string& requirement_id) const;

    /**
     * @brief Validate attitude excursion criterion
     * @param axis_name Attitude axis name
     * @param excursion_deg Measured excursion
     * @param limit_deg Excursion limit
     * @param requirement_id Requirement traceability ID
     * @return Criterion validation result
     */
    FCCFailoverCriterionResult validateAttitudeExcursionCriterion(
        const std::string& axis_name,
        double excursion_deg,
        double limit_deg,
        const std::string& requirement_id) const;

    /**
     * @brief Calculate rate of change between commands
     * @param prev Previous commands
     * @param curr Current commands
     * @param dt_ms Time delta in milliseconds
     * @return Calculated rates
     */
    struct SurfaceRates {
        double elevator_rate;
        double aileron_rate;
        double rudder_rate;
        double throttle_rate;
    };

    SurfaceRates calculateRates(
        const ControlCommands& prev,
        const ControlCommands& curr,
        Milliseconds dt_ms) const;

    /**
     * @brief Calculate attitude excursions from initial
     * @param initial_attitude Initial attitude at failover start
     * @param current_attitude Current attitude
     * @return Excursions in pitch, roll, yaw
     */
    struct AttitudeExcursions {
        double pitch_excursion;
        double roll_excursion;
        double yaw_excursion;
    };

    AttitudeExcursions calculateAttitudeExcursions(
        const AttitudeData& initial_attitude,
        const AttitudeData& current_attitude) const;

    /**
     * @brief Check if commands have settled
     * @param current Current commands
     * @param target Target commands
     * @return true if settled within thresholds
     */
    bool hasSettled(
        const ControlCommands& current,
        const ControlCommands& target) const;

    /**
     * @brief Record criterion violation
     * @param result Criterion result (violation)
     */
    void recordViolation(const FCCFailoverCriterionResult& result);

    // Validation state
    bool validation_active_ = false;
    int source_channel_ = -1;
    int target_channel_ = -1;
    std::chrono::steady_clock::time_point detection_start_time_;
    std::chrono::steady_clock::time_point failover_start_time_;

    // Initial state
    ControlCommands initial_commands_;
    AttitudeData initial_attitude_;

    // Previous state for rate calculation
    ControlCommands previous_commands_;
    std::chrono::steady_clock::time_point previous_time_;

    // Peak values tracking
    ControlCommands peak_commands_;
    AttitudeData peak_attitude_;
    AttitudeExcursions max_excursions_;
    SurfaceRates max_rates_;

    // Settling time tracking
    bool settled_ = false;
    Milliseconds settling_time_ms_ = 0.0;

    // Validation criteria
    FCCFailoverTransientCriteria criteria_;

    // Violations and results
    std::vector<FCCFailoverCriterionResult> active_violations_;
    std::vector<FCCFailoverCriterionResult> all_criterion_results_;

    // Historical reports
    std::vector<FCCFailoverTransientValidationReport> historical_reports_;
    static constexpr size_t MAX_REPORT_HISTORY = 1000;

    // Callbacks
    std::function<void(const FCCFailoverCriterionResult&)> violation_callback_;

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

// Requirement traceability for DO-178C DAL A compliance
AP_REQUIREMENT_TRACE("VR-FCC-04", "Fault injection tests shall demonstrate correct channel failover with no unintended control surface commands");
AP_REQUIREMENT_TRACE("SR-FCC-05", "System shall continue providing valid control commands without significant transient disruptions");
AP_REQUIREMENT_TRACE("SR-FCC-07", "System shall not produce uncommanded control surface movements exceeding +/- 2 degrees during failover");
AP_REQUIREMENT_TRACE("FCC-1.3", "Channel failover without significant transient disruptions");
AP_REQUIREMENT_TRACE("FCC-1.3.1", "Redundant Channel Architecture");
AP_REQUIREMENT_TRACE("FCC-1.3.2", "Control surface rate limits during failover");
AP_REQUIREMENT_TRACE("FCC-1.3.3", "Fault Detection & Isolation within 100ms");
AP_REQUIREMENT_TRACE("FCC-1.3.4", "Maximum transient duration and settling time");
AP_REQUIREMENT_TRACE("FCC-1.3.5", "Attitude excursion limits during failover");
AP_REQUIREMENT_TRACE("FCC-1.3.6", "Control surface deflection change limits");

#endif // FCC_CHANNEL_FAILOVER_TRANSIENT_VALIDATOR_H
