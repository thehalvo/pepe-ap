#ifndef TIMING_TOLERANCE_SPECIFICATION_H
#define TIMING_TOLERANCE_SPECIFICATION_H

#include "ap_types.h"
#include "certification.h"
#include <chrono>
#include <string>
#include <map>
#include <vector>
#include <memory>
#include <mutex>
#include <optional>

namespace ap {

/**
 * @brief Tolerance band type specifying how deviation is measured
 *
 * Per DO-178C Section 6.3.4 and ARP4754A timing requirements,
 * tolerance bands can be specified as absolute values, percentages,
 * or asymmetric bounds for different operational scenarios.
 */
enum class ToleranceBandType {
    ABSOLUTE_SYMMETRIC,      // +/- fixed value (e.g., +/- 10ms)
    ABSOLUTE_ASYMMETRIC,     // Different upper/lower bounds (e.g., +5ms/-15ms)
    PERCENTAGE_SYMMETRIC,    // +/- percentage of target (e.g., +/- 5%)
    PERCENTAGE_ASYMMETRIC,   // Different upper/lower percentages
    COMBINED                 // Both absolute and percentage constraints
};

/**
 * @brief Tolerance enforcement mode
 *
 * Specifies how timing tolerance violations are handled
 * during system operation.
 */
enum class ToleranceEnforcementMode {
    STRICT,                  // Any violation triggers failure
    WARNING_THEN_FAIL,       // Log warning on first violation, fail on repeated
    STATISTICAL,             // Allow violations within statistical bounds
    ADAPTIVE                 // Adjust tolerance based on operational conditions
};

/**
 * @brief Timing tolerance band configuration
 *
 * Defines the allowable deviation from a timing target per
 * PR-FEP-01, SR-FCC-06, and related timing requirements.
 */
struct TimingToleranceBand {
    std::string requirement_id;           // Associated requirement (e.g., "PR-FEP-01")
    std::string requirement_name;         // Human readable name
    Milliseconds target_time_ms;          // Target timing value (e.g., 200ms)

    ToleranceBandType band_type;

    Milliseconds upper_absolute_tolerance_ms;  // Upper absolute tolerance (e.g., +10ms)
    Milliseconds lower_absolute_tolerance_ms;  // Lower absolute tolerance (e.g., -10ms)

    double upper_percentage_tolerance;    // Upper percentage tolerance (e.g., 0.05 for 5%)
    double lower_percentage_tolerance;    // Lower percentage tolerance

    ToleranceEnforcementMode enforcement_mode;

    CertificationLevel dal_level;         // DAL A/B/C/D/E

    size_t max_consecutive_violations;    // Max allowed consecutive violations before failure
    double max_violation_rate_percent;    // Max acceptable violation rate (e.g., 0.1%)

    std::string rationale;                // Certification rationale for tolerance selection
    std::string traced_requirements;      // Comma separated traced requirement IDs

    bool isValid() const {
        if (target_time_ms <= 0) return false;
        if (band_type == ToleranceBandType::ABSOLUTE_SYMMETRIC ||
            band_type == ToleranceBandType::ABSOLUTE_ASYMMETRIC ||
            band_type == ToleranceBandType::COMBINED) {
            if (upper_absolute_tolerance_ms < 0 || lower_absolute_tolerance_ms > 0) {
                return false;
            }
        }
        if (band_type == ToleranceBandType::PERCENTAGE_SYMMETRIC ||
            band_type == ToleranceBandType::PERCENTAGE_ASYMMETRIC ||
            band_type == ToleranceBandType::COMBINED) {
            if (upper_percentage_tolerance < 0 || lower_percentage_tolerance > 0) {
                return false;
            }
        }
        return true;
    }

    Milliseconds getUpperLimit() const {
        Milliseconds absolute_upper = target_time_ms + upper_absolute_tolerance_ms;
        Milliseconds percentage_upper = target_time_ms * (1.0 + upper_percentage_tolerance);

        switch (band_type) {
            case ToleranceBandType::ABSOLUTE_SYMMETRIC:
            case ToleranceBandType::ABSOLUTE_ASYMMETRIC:
                return absolute_upper;
            case ToleranceBandType::PERCENTAGE_SYMMETRIC:
            case ToleranceBandType::PERCENTAGE_ASYMMETRIC:
                return percentage_upper;
            case ToleranceBandType::COMBINED:
                return std::min(absolute_upper, percentage_upper);
        }
        return absolute_upper;
    }

    Milliseconds getLowerLimit() const {
        Milliseconds absolute_lower = target_time_ms + lower_absolute_tolerance_ms;
        Milliseconds percentage_lower = target_time_ms * (1.0 + lower_percentage_tolerance);

        switch (band_type) {
            case ToleranceBandType::ABSOLUTE_SYMMETRIC:
            case ToleranceBandType::ABSOLUTE_ASYMMETRIC:
                return absolute_lower;
            case ToleranceBandType::PERCENTAGE_SYMMETRIC:
            case ToleranceBandType::PERCENTAGE_ASYMMETRIC:
                return percentage_lower;
            case ToleranceBandType::COMBINED:
                return std::max(absolute_lower, percentage_lower);
        }
        return absolute_lower;
    }
};

/**
 * @brief Timing tolerance validation result
 */
struct ToleranceValidationResult {
    std::string requirement_id;
    Milliseconds measured_value_ms;
    Milliseconds target_value_ms;
    Milliseconds deviation_ms;
    double deviation_percentage;
    bool within_tolerance;
    bool within_warning_threshold;
    std::string violation_type;           // "UPPER_EXCEEDED", "LOWER_EXCEEDED", "NONE"
    Milliseconds margin_to_limit_ms;      // Distance to nearest limit
    std::chrono::steady_clock::time_point validation_time;
    std::string validation_context;
};

/**
 * @brief Tolerance violation record for certification evidence
 */
struct ToleranceViolationRecord {
    std::string requirement_id;
    Milliseconds measured_value_ms;
    Milliseconds target_value_ms;
    Milliseconds deviation_ms;
    Milliseconds upper_limit_ms;
    Milliseconds lower_limit_ms;
    std::chrono::steady_clock::time_point violation_time;
    std::string system_state;
    std::string operational_conditions;
    size_t consecutive_violation_count;
    std::string recommended_action;
    bool certification_impact;
};

/**
 * @brief Tolerance statistics for certification reporting
 */
struct ToleranceStatistics {
    std::string requirement_id;
    size_t total_validations;
    size_t total_violations;
    double violation_rate_percent;
    size_t max_consecutive_violations;
    Milliseconds worst_case_deviation_ms;
    Milliseconds best_case_deviation_ms;
    Milliseconds mean_deviation_ms;
    Milliseconds std_deviation_ms;
    Milliseconds percentile_95_ms;
    Milliseconds percentile_99_ms;
    bool meets_certification_criteria;
    std::string certification_status;
};

/**
 * @brief Pre-defined tolerance bands for critical timing requirements
 *
 * These values are derived from DO-178C Section 6.3.4 guidance
 * and industry best practices for flight envelope protection systems.
 */
struct CriticalTimingTolerances {
    static constexpr Milliseconds FEP_INTERVENTION_TARGET_MS = 200.0;
    static constexpr Milliseconds FEP_INTERVENTION_TOLERANCE_MS = 10.0;

    static constexpr Milliseconds FCC_CYCLE_TARGET_MS = 20.0;
    static constexpr Milliseconds FCC_CYCLE_TOLERANCE_MS = 1.0;

    static constexpr Milliseconds SENSOR_LATENCY_TARGET_MS = 40.0;
    static constexpr Milliseconds SENSOR_LATENCY_TOLERANCE_MS = 2.0;

    static constexpr Milliseconds CHANNEL_FAILOVER_TARGET_MS = 200.0;
    static constexpr Milliseconds CHANNEL_FAILOVER_TOLERANCE_MS = 10.0;

    static constexpr Milliseconds PILOT_OVERRIDE_TARGET_MS = 100.0;
    static constexpr Milliseconds PILOT_OVERRIDE_TOLERANCE_MS = 5.0;

    static constexpr Milliseconds MODE_ENGAGEMENT_TARGET_MS = 1000.0;
    static constexpr Milliseconds MODE_ENGAGEMENT_TOLERANCE_MS = 50.0;

    static constexpr Milliseconds SENSOR_DISCREPANCY_TARGET_MS = 100.0;
    static constexpr Milliseconds SENSOR_DISCREPANCY_TOLERANCE_MS = 5.0;

    static constexpr Milliseconds WATCHDOG_DETECTION_TARGET_MS = 50.0;
    static constexpr Milliseconds WATCHDOG_DETECTION_TOLERANCE_MS = 2.5;

    static constexpr double DEFAULT_WARNING_THRESHOLD_PERCENT = 0.80;
    static constexpr double DEFAULT_CRITICAL_THRESHOLD_PERCENT = 0.95;
    static constexpr size_t DEFAULT_MAX_CONSECUTIVE_VIOLATIONS = 3;
    static constexpr double DEFAULT_MAX_VIOLATION_RATE_PERCENT = 0.1;
};

/**
 * @brief Timing Tolerance Specification Manager
 *
 * Manages timing tolerance specifications for all critical timing
 * requirements per DO-178C, ARP4754A, and system safety assessment.
 *
 * This class provides:
 * 1. Explicit tolerance band documentation for certification
 * 2. Runtime tolerance validation
 * 3. Certification evidence generation
 * 4. Statistical analysis of timing deviations
 *
 * Per PR-FEP-01: "The system shall detect envelope exceedance conditions
 * and initiate autopilot override commands within 200ms."
 *
 * This implementation adds explicit tolerance specification:
 * Target: 200ms, Tolerance: +/- 10ms (5% of target)
 * Upper limit: 210ms, Lower limit: 190ms
 *
 * DAL: A (catastrophic failure condition)
 */
class TimingToleranceSpecification {
public:
    /**
     * @brief Constructor
     * @param dal_level Certification level
     */
    explicit TimingToleranceSpecification(CertificationLevel dal_level = CertificationLevel::DAL_A);

    ~TimingToleranceSpecification() = default;

    /**
     * @brief Initialize with default critical timing tolerances
     * @return Status code
     */
    StatusCode initializeDefaultTolerances();

    /**
     * @brief Register a timing tolerance band
     * @param tolerance_band Tolerance band configuration
     * @return Status code
     */
    StatusCode registerToleranceBand(const TimingToleranceBand& tolerance_band);

    /**
     * @brief Get tolerance band for a requirement
     * @param requirement_id Requirement ID
     * @return Optional tolerance band if registered
     */
    std::optional<TimingToleranceBand> getToleranceBand(const std::string& requirement_id) const;

    /**
     * @brief Validate a timing measurement against its tolerance
     * @param requirement_id Requirement ID
     * @param measured_value_ms Measured timing value in milliseconds
     * @param context Optional validation context
     * @return Validation result
     */
    ToleranceValidationResult validateTiming(
        const std::string& requirement_id,
        Milliseconds measured_value_ms,
        const std::string& context = "");

    /**
     * @brief Check if timing is within tolerance
     * @param requirement_id Requirement ID
     * @param measured_value_ms Measured timing value
     * @return True if within tolerance
     */
    bool isWithinTolerance(const std::string& requirement_id, Milliseconds measured_value_ms) const;

    /**
     * @brief Get margin to tolerance limit
     * @param requirement_id Requirement ID
     * @param measured_value_ms Measured timing value
     * @return Margin to nearest limit (positive = within tolerance)
     */
    Milliseconds getMarginToLimit(const std::string& requirement_id, Milliseconds measured_value_ms) const;

    /**
     * @brief Record a tolerance violation
     * @param requirement_id Requirement ID
     * @param measured_value_ms Measured timing value
     * @param system_state Current system state description
     * @param operational_conditions Current operational conditions
     * @return Violation record
     */
    ToleranceViolationRecord recordViolation(
        const std::string& requirement_id,
        Milliseconds measured_value_ms,
        const std::string& system_state,
        const std::string& operational_conditions);

    /**
     * @brief Get tolerance statistics for a requirement
     * @param requirement_id Requirement ID
     * @return Tolerance statistics
     */
    ToleranceStatistics getStatistics(const std::string& requirement_id) const;

    /**
     * @brief Get all registered tolerance bands
     * @return Map of requirement ID to tolerance band
     */
    std::map<std::string, TimingToleranceBand> getAllToleranceBands() const;

    /**
     * @brief Get all violation records
     * @return Vector of violation records
     */
    std::vector<ToleranceViolationRecord> getViolationRecords() const;

    /**
     * @brief Check if all requirements meet certification criteria
     * @return True if all requirements are compliant
     */
    bool meetsCertificationCriteria() const;

    /**
     * @brief Generate certification evidence report
     * @return Formatted certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Export tolerance specification to file
     * @param filename Output filename
     * @param format Output format ("CSV", "JSON", "XML")
     * @return Status code
     */
    StatusCode exportSpecification(const std::string& filename, const std::string& format = "CSV") const;

    /**
     * @brief Reset statistics and violation records
     */
    void resetStatistics();

    /**
     * @brief Set warning threshold percentage
     * @param threshold Warning threshold (0.0 to 1.0)
     */
    void setWarningThreshold(double threshold);

    /**
     * @brief Set critical threshold percentage
     * @param threshold Critical threshold (0.0 to 1.0)
     */
    void setCriticalThreshold(double threshold);

    /**
     * @brief Get pre-configured FEP intervention tolerance band per PR-FEP-01
     * @return FEP intervention timing tolerance band
     */
    static TimingToleranceBand getFEPInterventionToleranceBand();

    /**
     * @brief Get pre-configured FCC cycle tolerance band per PR-FCC-01
     * @return FCC cycle timing tolerance band
     */
    static TimingToleranceBand getFCCCycleToleranceBand();

    /**
     * @brief Get pre-configured channel failover tolerance band per SR-FCC-06
     * @return Channel failover timing tolerance band
     */
    static TimingToleranceBand getChannelFailoverToleranceBand();

    /**
     * @brief Get pre-configured sensor latency tolerance band per PR-FCC-02
     * @return Sensor latency timing tolerance band
     */
    static TimingToleranceBand getSensorLatencyToleranceBand();

private:
    /**
     * @brief Update statistics after validation
     * @param requirement_id Requirement ID
     * @param result Validation result
     */
    void updateStatistics(const std::string& requirement_id, const ToleranceValidationResult& result);

    /**
     * @brief Check if violation triggers certification impact
     * @param requirement_id Requirement ID
     * @return True if certification is impacted
     */
    bool checkCertificationImpact(const std::string& requirement_id) const;

    /**
     * @brief Generate recommended action for violation
     * @param requirement_id Requirement ID
     * @param deviation_ms Deviation from target
     * @return Recommended action string
     */
    std::string generateRecommendedAction(const std::string& requirement_id, Milliseconds deviation_ms) const;

    CertificationLevel dal_level_;

    std::map<std::string, TimingToleranceBand> tolerance_bands_;
    std::map<std::string, ToleranceStatistics> statistics_;
    std::vector<ToleranceViolationRecord> violation_records_;
    std::map<std::string, size_t> consecutive_violation_counts_;

    double warning_threshold_;
    double critical_threshold_;

    mutable std::mutex mutex_;

    static constexpr size_t MAX_VIOLATION_RECORDS = 10000;
};

/**
 * @brief RAII helper for scoped timing tolerance validation
 */
class ScopedToleranceValidation {
public:
    ScopedToleranceValidation(
        TimingToleranceSpecification& spec,
        const std::string& requirement_id,
        const std::string& context = "")
        : spec_(spec),
          requirement_id_(requirement_id),
          context_(context),
          start_time_(std::chrono::steady_clock::now()) {}

    ~ScopedToleranceValidation() {
        auto end_time = std::chrono::steady_clock::now();
        auto duration_us = std::chrono::duration_cast<std::chrono::microseconds>(
            end_time - start_time_);
        double duration_ms = duration_us.count() / 1000.0;

        result_ = spec_.validateTiming(requirement_id_, duration_ms, context_);
    }

    ToleranceValidationResult getResult() const { return result_; }

private:
    TimingToleranceSpecification& spec_;
    std::string requirement_id_;
    std::string context_;
    std::chrono::steady_clock::time_point start_time_;
    ToleranceValidationResult result_;
};

} // namespace ap

AP_REQUIREMENT_TRACE("PR-FEP-01", "200ms envelope exceedance detection with +/- 10ms tolerance");
AP_REQUIREMENT_TRACE("PR-FCC-01", "20ms FCC cycle time with +/- 1ms tolerance");
AP_REQUIREMENT_TRACE("PR-FCC-02", "40ms sensor to actuator latency with +/- 2ms tolerance");
AP_REQUIREMENT_TRACE("SR-FCC-06", "200ms channel failover with +/- 10ms tolerance");
AP_REQUIREMENT_TRACE("SR-FCC-03", "100ms sensor discrepancy detection with +/- 5ms tolerance");
AP_REQUIREMENT_TRACE("SR-FCC-08", "50ms watchdog detection with +/- 2.5ms tolerance");
AP_REQUIREMENT_TRACE("PR-AFDM-01", "1000ms mode engagement with +/- 50ms tolerance");
AP_REQUIREMENT_TRACE("PR-AFDM-05", "100ms pilot override recognition with +/- 5ms tolerance");

#endif // TIMING_TOLERANCE_SPECIFICATION_H
