#ifndef SMOOTH_CONTROL_LAW_HANDOVER_VALIDATOR_H
#define SMOOTH_CONTROL_LAW_HANDOVER_VALIDATOR_H

#include "ap_types.h"
#include <chrono>
#include <vector>
#include <map>
#include <mutex>
#include <functional>
#include <optional>
#include <cmath>

namespace ap {

/**
 * @brief Real-time attitude deviation monitoring data
 *
 * Tracks attitude changes during mode transitions to ensure compliance
 * with DO-178C Section 2.1 requirement for no uncommanded attitude changes > ±5°
 */
struct AttitudeDeviationData {
    std::chrono::steady_clock::time_point timestamp;
    double pitch_deviation;     // Degrees from baseline
    double roll_deviation;      // Degrees from baseline
    double yaw_deviation;       // Degrees from baseline
    double total_deviation;     // Combined magnitude of deviation
    bool constraint_violated;   // True if any axis exceeds ±5°
    double time_since_start_ms; // Time since handover started
};

/**
 * @brief Handover validation metrics for certification evidence
 */
struct HandoverValidationMetrics {
    uint32_t total_handovers;
    uint32_t successful_handovers;
    uint32_t failed_handovers;
    uint32_t constraint_violations;
    double average_handover_duration_ms;
    double max_handover_duration_ms;
    double average_max_pitch_deviation;
    double average_max_roll_deviation;
    double average_max_yaw_deviation;
    double worst_case_pitch_deviation;
    double worst_case_roll_deviation;
    double worst_case_yaw_deviation;
    std::map<std::pair<AutopilotMode, AutopilotMode>, uint32_t> transition_counts;
    std::map<std::pair<AutopilotMode, AutopilotMode>, uint32_t> transition_failures;
};

/**
 * @brief Configuration for handover validation behavior
 */
struct HandoverValidationConfig {
    static constexpr double MAX_ATTITUDE_DEVIATION_DEG = 5.0;
    double max_attitude_deviation_deg = MAX_ATTITUDE_DEVIATION_DEG;
    double deviation_rate_limit_deg_per_s = 10.0; // Maximum rate of attitude change
    std::chrono::milliseconds sampling_interval{10}; // How often to sample attitude
    std::chrono::milliseconds max_handover_duration{3000}; // Maximum allowed handover time
    bool enable_real_time_alerts = true;          // Enable immediate alerts on violations
    bool enable_predictive_monitoring = true;     // Predict future violations
    bool enable_adaptive_constraints = false;     // Adapt constraints based on flight phase
    bool log_detailed_telemetry = true;          // Log all attitude samples
};

/**
 * @brief Callback function types for event notifications
 */
using HandoverStartCallback = std::function<void(AutopilotMode from, AutopilotMode to)>;
using HandoverCompleteCallback = std::function<void(AutopilotMode from, AutopilotMode to, bool success)>;
using ConstraintViolationCallback = std::function<void(const AttitudeDeviationData& violation)>;
using HandoverProgressCallback = std::function<void(double progress_percent, const AttitudeDeviationData& current)>;

/**
 * @brief Smooth Control Law Handover Validator
 *
 * Validates that attitude changes remain within ±5° during mode transitions
 * as required by DO-178C Section 2.1 for the Autopilot Flight Director.
 *
 * Key Features:
 * - Real-time attitude deviation monitoring during mode transitions
 * - Immediate constraint violation detection and alerting
 * - Predictive monitoring to anticipate violations
 * - Comprehensive metrics collection for certification evidence
 * - Flight phase adaptive constraint adjustment (optional)
 * - High-resolution telemetry logging for analysis
 *
 * Performance Requirements:
 * - Attitude sampling at 100Hz during handover
 * - Violation detection within 10ms
 * - Zero false positive constraint violations
 *
 * DAL: B (hazardous failure condition)
 */
class SmoothControlLawHandoverValidator {
public:
    /**
     * @brief Constructor
     * @param config Validation configuration
     */
    explicit SmoothControlLawHandoverValidator(const HandoverValidationConfig& config = HandoverValidationConfig{});

    ~SmoothControlLawHandoverValidator();

    /**
     * @brief Initialize the validator
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Start handover validation for a mode transition
     * @param from_mode Source autopilot mode
     * @param to_mode Target autopilot mode
     * @param baseline_attitude Aircraft attitude at handover start
     * @param flight_phase Current flight phase for adaptive constraints
     * @param baseline_time Acquisition time of the baseline observation
     * @return Status code indicating success or failure
     */
    StatusCode startHandover(AutopilotMode from_mode,
                           AutopilotMode to_mode,
                           const Attitude& baseline_attitude,
                           FlightPhase flight_phase = FlightPhase::CRUISE,
                           std::optional<TimePoint> baseline_time = std::nullopt);

    /**
     * @brief Update handover validation with current aircraft attitude
     * @param current_attitude Current aircraft attitude
     * @param current_time Current timestamp (optional, uses system time if not provided)
     * @return Status code indicating validation status
     */
    StatusCode updateAttitude(const Attitude& current_attitude,
                            std::optional<std::chrono::steady_clock::time_point> current_time = std::nullopt);

    /**
     * @brief Complete handover validation and finalize results
     * @return Status code indicating final validation result
     */
    StatusCode completeHandover();

    /**
     * @brief Abort handover validation (e.g., due to pilot override)
     * @param reason Reason for abort
     * @return Status code
     */
    StatusCode abortHandover(const std::string& reason);

    /**
     * @brief Check if handover is currently in progress
     * @return True if handover validation is active
     */
    bool isHandoverInProgress() const;

    /**
     * @brief Get current handover progress
     * @return Progress percentage (0-100)
     */
    double getHandoverProgress() const;

    /**
     * @brief Get current maximum deviations
     * @param pitch_dev Output: Maximum pitch deviation so far
     * @param roll_dev Output: Maximum roll deviation so far
     * @param yaw_dev Output: Maximum yaw deviation so far
     * @return True if handover is in progress, false otherwise
     */
    bool getCurrentMaxDeviations(double& pitch_dev, double& roll_dev, double& yaw_dev) const;

    /**
     * @brief Get real-time deviation data
     * @return Current attitude deviation data
     */
    AttitudeDeviationData getCurrentDeviationData() const;

    /**
     * @brief Get handover telemetry history
     * @return Vector of attitude deviation samples
     */
    std::vector<AttitudeDeviationData> getTelemetryHistory() const;

    /**
     * @brief Get validation metrics for certification
     * @return Comprehensive validation metrics
     */
    HandoverValidationMetrics getValidationMetrics() const;

    /**
     * @brief Predict if current trend will violate constraints
     * @param prediction_horizon_ms How far ahead to predict
     * @return Predicted deviation data at horizon
     */
    AttitudeDeviationData predictFutureDeviation(std::chrono::milliseconds prediction_horizon_ms) const;

    /**
     * @brief Register callback for handover start events
     * @param callback Callback function
     */
    void registerHandoverStartCallback(HandoverStartCallback callback);

    /**
     * @brief Register callback for handover completion events
     * @param callback Callback function
     */
    void registerHandoverCompleteCallback(HandoverCompleteCallback callback);

    /**
     * @brief Register callback for constraint violations
     * @param callback Callback function
     */
    void registerConstraintViolationCallback(ConstraintViolationCallback callback);

    /**
     * @brief Register callback for handover progress updates
     * @param callback Callback function
     */
    void registerHandoverProgressCallback(HandoverProgressCallback callback);

    /**
     * @brief Update validation configuration
     * @param config New configuration
     * @return Status code
     */
    StatusCode updateConfiguration(const HandoverValidationConfig& config);

    std::chrono::milliseconds getMaxHandoverDuration() const;

    /**
     * @brief Reset all metrics (for testing/maintenance)
     * @return Status code
     */
    StatusCode resetMetrics();

    /**
     * @brief Generate certification report
     * @return Formatted report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Check if last handover passed validation
     * @return True if last handover was successful
     */
    bool wasLastHandoverSuccessful() const;

    /**
     * @brief Get detailed failure reason for last handover
     * @return Failure description (empty if successful)
     */
    std::string getLastFailureReason() const;

private:
    /**
     * @brief Calculate attitude deviations from baseline
     * @param current Current attitude
     * @param baseline Baseline attitude
     * @return Deviation data
     */
    AttitudeDeviationData calculateDeviations(const Attitude& current,
                                             const Attitude& baseline) const;

    /**
     * @brief Check if deviations violate constraints
     * @param deviation Deviation data to check
     * @return True if constraints are violated
     */
    bool checkConstraintViolation(const AttitudeDeviationData& deviation) const;

    /**
     * @brief Get adaptive constraint for current flight phase
     * @param flight_phase Current flight phase
     * @return Maximum allowed deviation for this phase
     */
    double getAdaptiveConstraint(FlightPhase flight_phase) const;

    /**
     * @brief Normalize angle difference to [-180, 180] range
     * @param angle_diff Angle difference in degrees
     * @return Normalized angle
     */
    double normalizeAngleDifference(double angle_diff) const;

    /**
     * @brief Calculate rate of attitude change
     * @param current Current deviation data
     * @param previous Previous deviation data
     * @return Rate of change in degrees per second
     */
    double calculateDeviationRate(const AttitudeDeviationData& current,
                                const AttitudeDeviationData& previous) const;

    /**
     * @brief Notify registered callbacks of events
     */
    void notifyHandoverStart();
    void notifyHandoverComplete(bool success);
    void notifyConstraintViolation(const AttitudeDeviationData& violation);
    void notifyProgress();

    /**
     * @brief Update internal metrics
     */
    void updateMetrics(bool success);

    // Configuration
    HandoverValidationConfig config_;

    // Current handover state
    bool handover_in_progress_;
    AutopilotMode from_mode_;
    AutopilotMode to_mode_;
    FlightPhase current_flight_phase_;
    Attitude baseline_attitude_;
    Attitude current_attitude_;
    std::chrono::steady_clock::time_point handover_start_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Maximum deviations tracked
    double max_pitch_deviation_;
    double max_roll_deviation_;
    double max_yaw_deviation_;
    double max_deviation_rate_;

    // Validation results
    bool validation_passed_;
    bool constraint_violated_;
    std::string failure_reason_;
    std::chrono::steady_clock::time_point violation_time_;

    // Telemetry history
    std::vector<AttitudeDeviationData> telemetry_history_;

    // Metrics
    HandoverValidationMetrics metrics_;

    // Callbacks
    std::vector<HandoverStartCallback> start_callbacks_;
    std::vector<HandoverCompleteCallback> complete_callbacks_;
    std::vector<ConstraintViolationCallback> violation_callbacks_;
    std::vector<HandoverProgressCallback> progress_callbacks_;

    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create handover validator with flight-phase specific config
 * @param flight_phase Flight phase to configure for
 * @return Configured handover validator
 */
std::unique_ptr<SmoothControlLawHandoverValidator> createHandoverValidatorForPhase(FlightPhase flight_phase);

} // namespace ap

#endif // SMOOTH_CONTROL_LAW_HANDOVER_VALIDATOR_H
