#ifndef SPS_WCET_INSTRUMENTATION_H
#define SPS_WCET_INSTRUMENTATION_H

#include "ap_types.h"
#include "stall_protection.h"
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief SPS timing requirement thresholds per DO-178C certification
 *
 * Defines worst case execution time limits for all SPS time critical functions
 * per CR-PT-05 (worst case execution time analysis)
 */
struct SPSTimingRequirements {
    // PR-FEP-01: 200ms envelope detection and intervention
    Milliseconds max_update_cycle_ms = 20.0;           // SPS update cycle (50Hz rate)
    Milliseconds max_stall_detection_ms = 10.0;        // AoA analysis and stall detection
    Milliseconds max_stick_shaker_activation_ms = 5.0; // Shaker command generation
    Milliseconds max_stick_pusher_activation_ms = 5.0; // Pusher command generation
    Milliseconds max_autopilot_coordination_ms = 15.0; // AP override coordination
    Milliseconds max_fep_coordination_ms = 10.0;       // FEP system coordination
    Milliseconds max_sensor_processing_ms = 8.0;       // Sensor fusion processing
    Milliseconds max_total_intervention_ms = 200.0;    // Total stall to intervention (PR-FEP-01)

    // PR-SP-03: Stick pusher within 1 second of critical AoA
    Milliseconds max_pusher_response_ms = 1000.0;

    // CPU and resource constraints
    double max_cpu_utilization_percent = 15.0;         // SPS CPU budget
    double max_jitter_percent = 5.0;                   // Timing jitter limit
};

/**
 * @brief Individual timing measurement record
 */
struct SPSTimingMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds duration_ms;
    StallProtectionState sps_state;
    bool requirement_met;
};

/**
 * @brief Update cycle timing measurement
 */
struct SPSUpdateCycleMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds total_cycle_ms;
    Milliseconds stall_detection_ms;
    Milliseconds stick_shaker_ms;
    Milliseconds stick_pusher_ms;
    Milliseconds ap_coordination_ms;
    Milliseconds fep_coordination_ms;
    Milliseconds sensor_processing_ms;
    StallProtectionState state_at_measurement;
    bool all_requirements_met;
};

/**
 * @brief SPS worst case metrics for all timed operations
 */
struct SPSWorstCaseMetrics {
    // Update cycle worst case
    Milliseconds update_cycle_ms = 0.0;
    std::chrono::steady_clock::time_point update_cycle_timestamp;
    StallProtectionState update_cycle_state = StallProtectionState::NORMAL;

    // Stall detection worst case
    Milliseconds stall_detection_ms = 0.0;
    std::chrono::steady_clock::time_point stall_detection_timestamp;

    // Stick shaker activation worst case
    Milliseconds stick_shaker_activation_ms = 0.0;
    std::chrono::steady_clock::time_point stick_shaker_timestamp;

    // Stick pusher activation worst case
    Milliseconds stick_pusher_activation_ms = 0.0;
    std::chrono::steady_clock::time_point stick_pusher_timestamp;

    // Autopilot coordination worst case
    Milliseconds autopilot_coordination_ms = 0.0;
    std::chrono::steady_clock::time_point ap_coordination_timestamp;

    // FEP coordination worst case
    Milliseconds fep_coordination_ms = 0.0;
    std::chrono::steady_clock::time_point fep_coordination_timestamp;

    // Sensor processing worst case
    Milliseconds sensor_processing_ms = 0.0;
    std::chrono::steady_clock::time_point sensor_processing_timestamp;

    // Total intervention worst case (stall detection to pusher command)
    Milliseconds total_intervention_ms = 0.0;
    std::chrono::steady_clock::time_point intervention_timestamp;

    // Pusher response worst case (critical AoA to pusher activation)
    Milliseconds pusher_response_ms = 0.0;
    std::chrono::steady_clock::time_point pusher_response_timestamp;

    // CPU utilization worst case
    double cpu_utilization_percent = 0.0;
    std::chrono::steady_clock::time_point cpu_timestamp;

    // Jitter worst case
    double jitter_percent = 0.0;
    std::chrono::steady_clock::time_point jitter_timestamp;
};

/**
 * @brief SPS WCET statistics for certification reporting
 */
struct SPSWCETStatistics {
    uint64_t total_update_cycles;
    uint64_t total_violations;

    // Per operation violation counts
    uint64_t update_cycle_violations;
    uint64_t stall_detection_violations;
    uint64_t stick_shaker_violations;
    uint64_t stick_pusher_violations;
    uint64_t ap_coordination_violations;
    uint64_t fep_coordination_violations;
    uint64_t sensor_processing_violations;
    uint64_t total_intervention_violations;
    uint64_t pusher_response_violations;
    uint64_t cpu_violations;
    uint64_t jitter_violations;

    // Statistical metrics
    double avg_update_cycle_ms;
    double avg_stall_detection_ms;
    double update_cycle_95th_percentile_ms;
    double update_cycle_99th_percentile_ms;
    double stall_detection_95th_percentile_ms;
    double stall_detection_99th_percentile_ms;

    // Compliance percentages
    double overall_compliance_percent;
    double update_cycle_compliance_percent;
    double intervention_timing_compliance_percent;
};

/**
 * @brief WCET analysis results for SPS
 */
struct SPSWCETAnalysis {
    std::chrono::system_clock::time_point analysis_timestamp;
    SPSWorstCaseMetrics worst_case_metrics;
    SPSWCETStatistics statistics;
    bool all_requirements_met;

    // Trend analysis
    double update_cycle_trend;           // Positive = increasing execution time
    double stall_detection_trend;

    // Critical conditions identified
    std::vector<StallProtectionState> critical_states;
    std::vector<std::string> recommendations;

    // Certification evidence
    std::string requirement_traceability;
};

/**
 * @brief Violation callback for real time alerting
 */
using SPSTimingViolationCallback = std::function<void(
    const std::string& operation_name,
    Milliseconds measured_time,
    Milliseconds limit,
    StallProtectionState state
)>;

/**
 * @brief SPS Worst Case Execution Time Instrumentation System
 *
 * Provides production runtime WCET measurement for all SPS time critical
 * functions per CR-PT-05 (worst case execution time analysis) and
 * DR-FCC-04 (deterministic real time scheduling with WCET analysis).
 *
 * This system operates during normal production flight operations,
 * continuously measuring and validating timing performance against
 * DO-178C DAL A certification requirements.
 *
 * Key timing requirements monitored:
 *   PR-FEP-01: 200ms envelope exceedance to intervention
 *   PR-SP-03: 1 second stick pusher response to critical AoA
 *   PR-SIF-04: 50ms sensor pipeline latency
 *
 * Features:
 *   Real time timing measurement with minimal overhead
 *   Worst case metric tracking across all SPS operations
 *   Statistical analysis (percentiles, trends)
 *   DO-178C compliance reporting and evidence generation
 *   Violation detection with configurable callbacks
 *   State aware timing analysis
 *
 * DAL: A (required for certification evidence per CR-PT-05)
 *
 * @requirement [CR-PT-05] Worst case execution time analysis for time critical functions
 * @requirement [DR-FCC-04] Deterministic real time scheduling with WCET analysis
 * @requirement [PR-FEP-01] 200ms envelope detection and intervention
 * @requirement [PR-SP-03] Stick pusher within 1 second of critical AoA
 */
class SPSWCETInstrumentation {
public:
    SPSWCETInstrumentation();
    ~SPSWCETInstrumentation() = default;

    /**
     * @brief Initialize the WCET instrumentation system
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief RAII timing scope for automatic measurement
     *
     * Usage:
     *   {
     *       auto scope = wcet.startUpdateCycleScope(state);
     *       // ... SPS update code ...
     *   } // Measurement recorded automatically
     */
    class TimingScope {
    public:
        TimingScope(SPSWCETInstrumentation* instrumentation,
                   const std::string& operation,
                   StallProtectionState state);
        ~TimingScope();

        // Prevent copy
        TimingScope(const TimingScope&) = delete;
        TimingScope& operator=(const TimingScope&) = delete;

        // Allow move
        TimingScope(TimingScope&& other) noexcept;
        TimingScope& operator=(TimingScope&& other) noexcept;

        /**
         * @brief Get elapsed time since scope started
         * @return Elapsed time in milliseconds
         */
        Milliseconds getElapsedMs() const;

        /**
         * @brief Complete the measurement early
         */
        void complete();

    private:
        SPSWCETInstrumentation* instrumentation_;
        std::string operation_;
        StallProtectionState state_;
        std::chrono::steady_clock::time_point start_time_;
        bool completed_;
    };

    /**
     * @brief Start a timing scope for SPS update cycle
     * @param state Current SPS state
     * @return TimingScope that records measurement on destruction
     */
    TimingScope startUpdateCycleScope(StallProtectionState state);

    /**
     * @brief Start a timing scope for stall detection
     * @param state Current SPS state
     * @return TimingScope for stall detection measurement
     */
    TimingScope startStallDetectionScope(StallProtectionState state);

    /**
     * @brief Start a timing scope for stick shaker activation
     * @param state Current SPS state
     * @return TimingScope for stick shaker measurement
     */
    TimingScope startStickShakerScope(StallProtectionState state);

    /**
     * @brief Start a timing scope for stick pusher activation
     * @param state Current SPS state
     * @return TimingScope for stick pusher measurement
     */
    TimingScope startStickPusherScope(StallProtectionState state);

    /**
     * @brief Start a timing scope for autopilot coordination
     * @param state Current SPS state
     * @return TimingScope for autopilot coordination measurement
     */
    TimingScope startAutopilotCoordinationScope(StallProtectionState state);

    /**
     * @brief Start a timing scope for FEP coordination
     * @param state Current SPS state
     * @return TimingScope for FEP coordination measurement
     */
    TimingScope startFEPCoordinationScope(StallProtectionState state);

    /**
     * @brief Start a timing scope for sensor processing
     * @param state Current SPS state
     * @return TimingScope for sensor processing measurement
     */
    TimingScope startSensorProcessingScope(StallProtectionState state);

    /**
     * @brief Record a complete update cycle measurement
     * @param measurement Update cycle timing breakdown
     */
    void recordUpdateCycle(const SPSUpdateCycleMeasurement& measurement);

    /**
     * @brief Record total intervention timing (detection to pusher command)
     * @param detection_time Time when stall was detected
     * @param pusher_command_time Time when pusher command was issued
     * @param state SPS state during intervention
     */
    void recordInterventionTiming(
        std::chrono::steady_clock::time_point detection_time,
        std::chrono::steady_clock::time_point pusher_command_time,
        StallProtectionState state);

    /**
     * @brief Record pusher response timing (critical AoA to activation)
     * @param critical_aoa_time Time when critical AoA was reached
     * @param pusher_activation_time Time when pusher activated
     */
    void recordPusherResponseTiming(
        std::chrono::steady_clock::time_point critical_aoa_time,
        std::chrono::steady_clock::time_point pusher_activation_time);

    /**
     * @brief Record CPU utilization for SPS processing
     * @param cpu_percent CPU utilization percentage
     */
    void recordCPUUtilization(double cpu_percent);

    /**
     * @brief Record timing jitter for update cycle
     * @param jitter_percent Jitter as percentage of nominal cycle time
     */
    void recordJitter(double jitter_percent);

    /**
     * @brief Get current worst case metrics
     * @return Worst case measurements across all operations
     */
    SPSWorstCaseMetrics getWorstCaseMetrics() const;

    /**
     * @brief Get WCET statistics
     * @return Statistical summary of timing measurements
     */
    SPSWCETStatistics getStatistics() const;

    /**
     * @brief Perform WCET analysis
     * @return Analysis results with trends and recommendations
     */
    SPSWCETAnalysis performAnalysis() const;

    /**
     * @brief Generate DO-178C compliance report
     * @return Formatted certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Generate certification evidence package
     * @return Evidence data for DO-178C compliance
     */
    std::string generateCertificationEvidence() const;

    /**
     * @brief Check if all timing requirements are met
     * @return true if all requirements satisfied
     */
    bool allRequirementsMet() const;

    /**
     * @brief Get timing requirements
     * @return Current timing requirement thresholds
     */
    SPSTimingRequirements getRequirements() const;

    /**
     * @brief Set custom timing requirements
     * @param requirements New timing requirements
     */
    void setRequirements(const SPSTimingRequirements& requirements);

    /**
     * @brief Enable or disable instrumentation
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);

    /**
     * @brief Check if instrumentation is enabled
     * @return true if enabled
     */
    bool isEnabled() const;

    /**
     * @brief Set violation callback for real time alerting
     * @param callback Function to call when violation occurs
     */
    void setViolationCallback(SPSTimingViolationCallback callback);

    /**
     * @brief Clear all measurements and reset statistics
     */
    void reset();

    /**
     * @brief Get recent violations for diagnostics
     * @param count Maximum number of violations to return
     * @return Vector of recent timing violations
     */
    std::vector<std::string> getRecentViolations(size_t count = 10) const;

private:
    /**
     * @brief Record timing measurement for a specific operation
     * @param operation Operation name
     * @param duration_ms Measured duration
     * @param state SPS state during measurement
     * @param limit_ms Timing limit for this operation
     */
    void recordMeasurement(const std::string& operation,
                          Milliseconds duration_ms,
                          StallProtectionState state,
                          Milliseconds limit_ms);

    /**
     * @brief Update worst case tracking for an operation
     * @param operation Operation name
     * @param duration_ms Measured duration
     * @param state SPS state
     */
    void updateWorstCase(const std::string& operation,
                        Milliseconds duration_ms,
                        StallProtectionState state);

    /**
     * @brief Calculate average of measurements
     * @param measurements Vector of timing measurements
     * @return Average duration in milliseconds
     */
    double calculateAverage(const std::vector<SPSTimingMeasurement>& measurements) const;

    /**
     * @brief Calculate percentile of measurements
     * @param measurements Vector of timing measurements
     * @param percentile Percentile to calculate (0 to 100)
     * @return Percentile value in milliseconds
     */
    double calculatePercentile(const std::vector<SPSTimingMeasurement>& measurements,
                              double percentile) const;

    /**
     * @brief Analyze trend in measurements
     * @param measurements Vector of timing measurements
     * @return Trend slope (positive = increasing)
     */
    double analyzeTrend(const std::vector<SPSTimingMeasurement>& measurements) const;

    /**
     * @brief Generate recommendations based on analysis
     * @param analysis Current analysis results
     * @return Vector of recommendation strings
     */
    std::vector<std::string> generateRecommendations(const SPSWCETAnalysis& analysis) const;

    /**
     * @brief Convert SPS state to string
     * @param state SPS state
     * @return String representation
     */
    std::string stateToString(StallProtectionState state) const;

    /**
     * @brief Format timestamp for reporting
     * @param tp Time point
     * @return Formatted timestamp string
     */
    std::string formatTimestamp(std::chrono::steady_clock::time_point tp) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;

    /**
     * @brief Get timing limit for an operation
     * @param operation Operation name
     * @return Timing limit in milliseconds
     */
    Milliseconds getOperationLimit(const std::string& operation) const;

    SPSWCETStatistics getStatisticsUnlocked() const;

    // Configuration
    std::atomic<bool> enabled_;
    SPSTimingRequirements requirements_;
    SPSTimingViolationCallback violation_callback_;

    // Measurement storage
    mutable std::mutex mutex_;
    static constexpr size_t MAX_MEASUREMENTS = 10000;

    std::vector<SPSTimingMeasurement> update_cycle_measurements_;
    std::vector<SPSTimingMeasurement> stall_detection_measurements_;
    std::vector<SPSTimingMeasurement> stick_shaker_measurements_;
    std::vector<SPSTimingMeasurement> stick_pusher_measurements_;
    std::vector<SPSTimingMeasurement> ap_coordination_measurements_;
    std::vector<SPSTimingMeasurement> fep_coordination_measurements_;
    std::vector<SPSTimingMeasurement> sensor_processing_measurements_;
    std::vector<SPSTimingMeasurement> intervention_measurements_;
    std::vector<SPSTimingMeasurement> pusher_response_measurements_;
    std::vector<SPSTimingMeasurement> cpu_measurements_;
    std::vector<SPSTimingMeasurement> jitter_measurements_;

    // Worst case tracking
    SPSWorstCaseMetrics worst_case_metrics_;

    // Violation tracking
    std::vector<std::string> recent_violations_;
    static constexpr size_t MAX_VIOLATIONS = 100;

    // Statistics counters
    std::atomic<uint64_t> total_cycles_;
    std::atomic<uint64_t> total_violations_;
    std::atomic<uint64_t> update_cycle_violations_;
    std::atomic<uint64_t> stall_detection_violations_;
    std::atomic<uint64_t> stick_shaker_violations_;
    std::atomic<uint64_t> stick_pusher_violations_;
    std::atomic<uint64_t> ap_coordination_violations_;
    std::atomic<uint64_t> fep_coordination_violations_;
    std::atomic<uint64_t> sensor_processing_violations_;
    std::atomic<uint64_t> intervention_violations_;
    std::atomic<uint64_t> pusher_response_violations_;
    std::atomic<uint64_t> cpu_violations_;
    std::atomic<uint64_t> jitter_violations_;

    // Operation name constants
    static constexpr const char* OP_UPDATE_CYCLE = "sps_update_cycle";
    static constexpr const char* OP_STALL_DETECTION = "stall_detection";
    static constexpr const char* OP_STICK_SHAKER = "stick_shaker_activation";
    static constexpr const char* OP_STICK_PUSHER = "stick_pusher_activation";
    static constexpr const char* OP_AP_COORDINATION = "autopilot_coordination";
    static constexpr const char* OP_FEP_COORDINATION = "fep_coordination";
    static constexpr const char* OP_SENSOR_PROCESSING = "sensor_processing";
    static constexpr const char* OP_TOTAL_INTERVENTION = "total_intervention";
    static constexpr const char* OP_PUSHER_RESPONSE = "pusher_response";
    static constexpr const char* OP_CPU_UTILIZATION = "cpu_utilization";
    static constexpr const char* OP_JITTER = "timing_jitter";
};

/**
 * @brief RAII helper macro for timing SPS operations
 *
 * Usage:
 *   SPS_WCET_SCOPE(wcet_instance, "operation_name", current_state);
 */
#define SPS_WCET_SCOPE(wcet, operation, state) \
    auto _sps_wcet_scope_##__LINE__ = (wcet).startUpdateCycleScope(state)

/**
 * @brief Factory function to create SPS WCET instrumentation instance
 * @return Shared pointer to instrumentation instance
 */
std::shared_ptr<SPSWCETInstrumentation> createSPSWCETInstrumentation();

/**
 * @brief Global SPS WCET instrumentation accessor
 * @return Reference to global instrumentation instance
 */
SPSWCETInstrumentation& getSPSWCETInstrumentation();

} // namespace ap

#endif // SPS_WCET_INSTRUMENTATION_H
