#ifndef TRANSIENT_DISRUPTION_VALIDATOR_H
#define TRANSIENT_DISRUPTION_VALIDATOR_H

#include "ap_types.h"
#include "control_laws.h"
#include "channel_failover_transient_analyzer.h"
#include <vector>
#include <deque>
#include <map>
#include <string>
#include <chrono>
#include <functional>
#include <mutex>

namespace ap {

/**
 * @brief Constraint violation event during failover
 */
struct ConstraintViolation {
    enum ViolationType {
        RATE_LIMIT_EXCEEDED,
        MAGNITUDE_LIMIT_EXCEEDED,
        DURATION_LIMIT_EXCEEDED,
        SETTLING_TIME_EXCEEDED,
        ATTITUDE_CHANGE_EXCEEDED
    };

    ViolationType type;
    std::string parameter_name;
    double actual_value;
    double limit_value;
    std::chrono::steady_clock::time_point violation_time;
    Milliseconds duration_ms;
    int source_channel;
    int target_channel;
    bool critical;
};

/**
 * @brief Real-time constraint definition for transient validation
 */
struct TransientConstraint {
    enum ConstraintType {
        RATE_CONSTRAINT,      // deg/s or %/s
        MAGNITUDE_CONSTRAINT, // absolute deviation
        DURATION_CONSTRAINT,  // time limit
        SETTLING_CONSTRAINT,  // settling time
        FREQUENCY_CONSTRAINT  // spectral content
    };

    std::string name;
    ConstraintType type;
    double limit_value;
    bool is_critical;
    std::function<double(const ControlCommands&, const ControlCommands&, Milliseconds)> evaluator;
};

/**
 * @brief Validation result for a single constraint check
 */
struct ValidationResult {
    bool passed;
    double margin;  // Positive = within limit, negative = exceeded
    double actual_value;
    std::string constraint_name;
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Comprehensive validation report
 */
struct TransientValidationReport {
    std::chrono::steady_clock::time_point validation_start;
    std::chrono::steady_clock::time_point validation_end;
    int total_constraints_checked;
    int constraints_passed;
    int constraints_failed;
    int critical_violations;
    std::vector<ConstraintViolation> violations;
    std::map<std::string, ValidationResult> constraint_results;
    bool overall_pass;
    double worst_case_margin;
    std::string certification_status;
};

/**
 * @brief Real-time transient disruption validator for DO-178C compliance
 *
 * Validates control transients during channel failover against certification
 * requirements and generates compliance evidence.
 *
 * DAL: A (critical for certification compliance)
 */
class TransientDisruptionValidator {
public:
    TransientDisruptionValidator();
    ~TransientDisruptionValidator() = default;

    /**
     * @brief Initialize validator with DO-178C constraints
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Start validation session for a failover event
     * @param source_channel Source channel ID
     * @param target_channel Target channel ID
     * @param initial_commands Initial control commands
     */
    void startValidation(int source_channel, int target_channel,
                        const ControlCommands& initial_commands);

    /**
     * @brief Validate transient in real-time
     * @param current_commands Current control commands during transient
     * @param elapsed_ms Time elapsed since failover start
     * @return Vector of validation results for all constraints
     */
    std::vector<ValidationResult> validateTransient(
        const ControlCommands& current_commands,
        Milliseconds elapsed_ms);

    /**
     * @brief End validation and generate comprehensive report
     * @param final_commands Final settled commands
     * @return Complete validation report
     */
    TransientValidationReport endValidation(const ControlCommands& final_commands);

    /**
     * @brief Check if current transient meets all constraints
     * @return true if all constraints are satisfied
     */
    bool isTransientCompliant() const;

    /**
     * @brief Get active constraint violations
     * @return Vector of current violations
     */
    std::vector<ConstraintViolation> getActiveViolations() const;

    /**
     * @brief Register custom constraint
     * @param constraint Custom constraint definition
     */
    void registerConstraint(const TransientConstraint& constraint);

    /**
     * @brief Set alert callback for violations
     * @param callback Function called when violation occurs
     */
    void setViolationCallback(
        std::function<void(const ConstraintViolation&)> callback);

    /**
     * @brief Get compliance percentage over time window
     * @param window_minutes Time window in minutes
     * @return Compliance percentage (0-100)
     */
    double getCompliancePercentage(int window_minutes = 60) const;

    /**
     * @brief Generate DO-178C certification evidence
     * @return Formatted certification evidence string
     */
    std::string generateCertificationEvidence() const;

    /**
     * @brief Get historical validation reports
     * @param count Number of reports to retrieve
     * @return Vector of historical reports
     */
    std::vector<TransientValidationReport> getHistoricalReports(size_t count = 10) const;

    /**
     * @brief Clear violation history
     */
    void clearViolationHistory();

private:
    /**
     * @brief Load DO-178C constraint definitions
     */
    void loadDO178CConstraints();

    /**
     * @brief Create rate constraint
     * @param name Constraint name
     * @param surface Control surface
     * @param limit Maximum rate (deg/s or %/s)
     * @param critical Whether constraint is critical
     * @return Constraint definition
     */
    TransientConstraint createRateConstraint(
        const std::string& name,
        const std::string& surface,
        double limit,
        bool critical = true);

    /**
     * @brief Check single constraint
     * @param constraint Constraint to check
     * @param current Current commands
     * @param elapsed_ms Elapsed time
     * @return Validation result
     */
    ValidationResult checkConstraint(
        const TransientConstraint& constraint,
        const ControlCommands& current,
        Milliseconds elapsed_ms);

    /**
     * @brief Record constraint violation
     * @param violation Violation to record
     */
    void recordViolation(const ConstraintViolation& violation);

    /**
     * @brief Calculate rate of change
     * @param prev Previous commands
     * @param curr Current commands
     * @param dt Time difference
     * @return Rate of change for each surface
     */
    struct SurfaceRates {
        double elevator_rate;
        double aileron_rate;
        double rudder_rate;
        double throttle_rate;
    };

    SurfaceRates calculateRates(const ControlCommands& prev,
                               const ControlCommands& curr,
                               Milliseconds dt) const;

    // Validation state
    bool validation_active_ = false;
    int source_channel_ = -1;
    int target_channel_ = -1;
    std::chrono::steady_clock::time_point validation_start_time_;
    ControlCommands initial_commands_;
    ControlCommands previous_commands_;
    std::chrono::steady_clock::time_point previous_time_;

    // Constraints
    std::vector<TransientConstraint> constraints_;
    std::map<std::string, ValidationResult> current_results_;

    // Violations and history
    std::vector<ConstraintViolation> active_violations_;
    std::deque<ConstraintViolation> violation_history_;
    static constexpr size_t MAX_VIOLATION_HISTORY = 1000;

    // Reports
    std::deque<TransientValidationReport> historical_reports_;
    static constexpr size_t MAX_REPORT_HISTORY = 100;

    // Callbacks
    std::function<void(const ConstraintViolation&)> violation_callback_;

    // DO-178C limits (from requirements)
    static constexpr double DO178C_ELEVATOR_RATE_LIMIT = 10.0;    // deg/s
    static constexpr double DO178C_AILERON_RATE_LIMIT = 15.0;     // deg/s
    static constexpr double DO178C_RUDDER_RATE_LIMIT = 8.0;       // deg/s
    static constexpr double DO178C_THROTTLE_RATE_LIMIT = 20.0;    // %/s
    static constexpr double DO178C_MAX_TRANSIENT_DURATION = 100.0; // ms
    static constexpr double DO178C_MAX_SETTLING_TIME = 500.0;     // ms
    static constexpr double DO178C_MAX_ATTITUDE_CHANGE = 5.0;     // degrees
    static constexpr double SETTLING_THRESHOLD_DEG = 0.5;         // degrees
    static constexpr double SETTLING_THRESHOLD_PERCENT = 1.0;     // percent

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // TRANSIENT_DISRUPTION_VALIDATOR_H