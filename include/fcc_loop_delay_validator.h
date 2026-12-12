#ifndef FCC_LOOP_DELAY_VALIDATOR_H
#define FCC_LOOP_DELAY_VALIDATOR_H

#include "ap_types.h"
#include "certification.h"
#include "automated_certification_report_builder.h"
#include <chrono>
#include <deque>
#include <mutex>
#include <atomic>
#include <map>
#include <vector>

namespace ap {

/**
 * @brief Loop delay measurement point in the control pipeline
 */
enum class DelayMeasurementPoint {
    SENSOR_INPUT_RECEIVED,
    SENSOR_VALIDATION_START,
    SENSOR_VALIDATION_END,
    DATA_FUSION_START,
    DATA_FUSION_END,
    CONTROL_LAW_START,
    CONTROL_LAW_END,
    PROTECTION_SYSTEM_START,
    PROTECTION_SYSTEM_END,
    ACTUATOR_COMMAND_START,
    ACTUATOR_COMMAND_SENT
};

/**
 * @brief Single loop delay measurement
 */
struct LoopDelayMeasurement {
    uint64_t cycle_id;
    TimePoint sensor_input_time;
    TimePoint actuator_output_time;
    Milliseconds total_delay;
    std::map<DelayMeasurementPoint, TimePoint> timestamps;
    std::map<std::string, Milliseconds> stage_delays;
    bool meets_requirement;
    FlightPhase flight_phase;
    AutopilotMode autopilot_mode;
    bool protection_active;
};

/**
 * @brief Statistical analysis of loop delays
 */
struct LoopDelayStatistics {
    Milliseconds min_delay;
    Milliseconds max_delay;
    Milliseconds mean_delay;
    Milliseconds median_delay;
    Milliseconds p95_delay;      // 95th percentile
    Milliseconds p99_delay;      // 99th percentile
    double std_deviation;
    double compliance_rate;      // Percentage meeting 40ms requirement
    size_t total_measurements;
    size_t violations;
    Duration analysis_period;
    
    // Per-stage statistics
    std::map<std::string, Milliseconds> mean_stage_delays;
    std::map<std::string, Milliseconds> max_stage_delays;
};

/**
 * @brief FCC Loop Delay Validator
 * 
 * Validates end-to-end control loop delay from sensor input to actuator command
 * per DO-178C requirement: Total loop delay shall not exceed 40ms
 * 
 * DAL: A (certification-critical)
 */
class FCCLoopDelayValidator {
public:
    // DO-178C Requirements
    static constexpr Milliseconds MAX_LOOP_DELAY_REQUIREMENT = 40.0;
    static constexpr double MIN_COMPLIANCE_RATE = 0.99;  // 99% compliance required
    static constexpr size_t MIN_SAMPLES_FOR_VALIDATION = 1000;
    static constexpr size_t ROLLING_WINDOW_SIZE = 50000;

    FCCLoopDelayValidator();
    ~FCCLoopDelayValidator() = default;

    /**
     * @brief Initialize the validator
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Start a new loop delay measurement
     * @param cycle_id Unique cycle identifier
     * @return Status code
     */
    StatusCode startMeasurement(uint64_t cycle_id,
                                TimePoint sensor_input = std::chrono::steady_clock::now());

    /**
     * @brief Record a timestamp for a measurement point
     * @param cycle_id Cycle identifier
     * @param point Measurement point in the pipeline
     * @param timestamp Optional timestamp (uses current time if not provided)
     * @return Status code
     */
    StatusCode recordTimestamp(
        uint64_t cycle_id,
        DelayMeasurementPoint point,
        const TimePoint& timestamp = std::chrono::steady_clock::now()
    );

    /**
     * @brief Complete a loop delay measurement
     * @param cycle_id Cycle identifier
     * @param flight_phase Current flight phase
     * @param autopilot_mode Current autopilot mode
     * @param protection_active Whether protection systems are active
     * @return Status code
     */
    StatusCode completeMeasurement(
        uint64_t cycle_id,
        FlightPhase flight_phase,
        AutopilotMode autopilot_mode,
        bool protection_active
    );

    /**
     * @brief Get loop delay statistics
     * @return Loop delay statistics
     */
    LoopDelayStatistics getStatistics() const;

    /**
     * @brief Validate loop delay compliance
     * @return true if loop delay meets 40ms requirement
     */
    bool validateLoopDelay() const;

    /**
     * @brief Get recent violations
     * @param count Number of recent violations to retrieve
     * @return Vector of violation measurements
     */
    std::vector<LoopDelayMeasurement> getRecentViolations(size_t count = 10) const;

    /**
     * @brief Generate DO-178C certification report
     * @param filename Output filename
     * @return true if report generated successfully
     */
    bool generateCertificationReport(const std::string& filename) const;

    /**
     * @brief Get real-time compliance status
     * @return Map of requirement ID to compliance status
     */
    std::map<std::string, bool> getComplianceStatus() const;

    /**
     * @brief Clear all measurements
     */
    void clearMeasurements();

    /**
     * @brief Get measurement count
     * @return Number of completed measurements
     */
    size_t getMeasurementCount() const;

    /**
     * @brief Enable/disable continuous validation
     * @param enabled Enable state
     */
    void setContinuousValidation(bool enabled);

    /**
     * @brief Get worst-case delay observed
     * @return Worst-case delay measurement
     */
    LoopDelayMeasurement getWorstCaseDelay() const;

    /**
     * @brief Get stage delay breakdown
     * @return Map of stage name to average delay
     */
    std::map<std::string, Milliseconds> getStageDelayBreakdown() const;

private:
    // Active measurements (in progress)
    mutable std::mutex active_mutex_;
    std::map<uint64_t, LoopDelayMeasurement> active_measurements_;

    // Completed measurements
    mutable std::mutex completed_mutex_;
    std::deque<LoopDelayMeasurement> completed_measurements_;

    // Statistics cache
    mutable std::mutex stats_mutex_;
    mutable LoopDelayStatistics cached_stats_;
    mutable std::atomic<bool> stats_valid_{false};
    mutable TimePoint last_stats_update_;

    // Validation state
    std::atomic<bool> continuous_validation_;
    std::atomic<size_t> total_violations_;
    TimePoint validation_start_time_;

    // Worst case tracking
    LoopDelayMeasurement worst_case_measurement_{};
    std::atomic<Milliseconds> worst_case_delay_;

    // Certification tracking
    std::map<std::string, size_t> requirement_violations_;

    /**
     * @brief Calculate statistics from measurements
     */
    void calculateStatistics() const;

    /**
     * @brief Calculate stage delays for a measurement
     * @param measurement Measurement to process
     */
    void calculateStageDelays(LoopDelayMeasurement& measurement) const;

    /**
     * @brief Log compliance violation
     * @param requirement_id Requirement identifier
     * @param measurement Violating measurement
     */
    void logComplianceViolation(const std::string& requirement_id,
                                const LoopDelayMeasurement& measurement);

    /**
     * @brief Generate certification evidence
     * @return Certification evidence structure
     */
    certification::CertificationEvidence generateCertificationEvidence() const;

    /**
     * @brief Get stage name from measurement points
     * @param start Start point
     * @param end End point
     * @return Stage name
     */
    std::string getStageName(DelayMeasurementPoint start, 
                            DelayMeasurementPoint end) const;

    /**
     * @brief Check if measurement point is a stage start
     * @param point Measurement point
     * @return true if stage start
     */
    bool isStageStart(DelayMeasurementPoint point) const;

    /**
     * @brief Get corresponding stage end for a start point
     * @param start Stage start point
     * @return Stage end point
     */
    DelayMeasurementPoint getStageEnd(DelayMeasurementPoint start) const;
};

} // namespace ap

#endif // FCC_LOOP_DELAY_VALIDATOR_H
