#ifndef CONTROL_LAW_WCET_INSTRUMENTATION_H
#define CONTROL_LAW_WCET_INSTRUMENTATION_H

#include "control_laws.h"
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <map>

namespace ap {

/**
 * @brief Control law timing requirement thresholds per DO-178C certification
 *
 * Defines worst case execution time limits for all control law time critical functions
 * per CR-PT-05 (worst case execution time analysis) and DR-FCC-04 (deterministic
 * real time scheduling with WCET analysis).
 *
 * @requirement [PR-FCC-01] FCC iteration cycle within 20ms
 * @requirement [FR-FCC-03] Actuator commands at 50Hz (20ms cycle)
 * @requirement [PR-FCC-05] CPU utilization below 70%
 */
struct ControlLawTimingRequirements {
    Milliseconds max_pitch_control_law_ms = 4.0;     // Pitch control law execution
    Milliseconds max_roll_control_law_ms = 4.0;      // Roll control law execution
    Milliseconds max_yaw_control_law_ms = 3.0;       // Yaw control law execution
    Milliseconds max_combined_control_laws_ms = 12.0; // All control laws combined
    Milliseconds max_pid_computation_ms = 1.0;       // Single PID computation
    Milliseconds max_rate_limiting_ms = 0.5;         // Rate limiting operation
    Milliseconds max_gain_lookup_ms = 0.2;           // Gain table lookup
    Milliseconds max_fep_coordination_ms = 2.0;      // FEP protection application
    Milliseconds max_sps_coordination_ms = 2.0;      // SPS coordination
    Milliseconds max_total_fcc_cycle_ms = 20.0;      // Total FCC cycle (PR-FCC-01)

    double max_cpu_utilization_percent = 70.0;       // PR-FCC-05
    double max_jitter_percent = 5.0;                 // Timing jitter limit
};

/**
 * @brief Control law operation being timed
 */
enum class ControlLawOperation {
    PITCH_EXECUTE,            // PitchControlLaw::execute()
    ROLL_EXECUTE,             // RollControlLaw::execute()
    YAW_EXECUTE,              // YawControlLaw::execute()
    COMBINED_EXECUTE,         // ControlLawManager::executeAll()
    PITCH_PID_COMPUTATION,    // Pitch PID inner loop
    ROLL_PID_COMPUTATION,     // Roll PID inner loop
    YAW_PID_COMPUTATION,      // Yaw PID inner loop
    RATE_LIMITING,            // Rate limit application
    GAIN_LOOKUP,              // Phase dependent gain lookup
    FEP_COORDINATION,         // Flight envelope protection
    SPS_COORDINATION,         // Stall protection coordination
    COMMAND_VALIDATION,       // Command limit validation
    CROSS_CHANNEL_COORD       // Cross channel coordination
};

/**
 * @brief Control law execution context for timing measurement
 */
struct ControlLawExecutionContext {
    ControlLawOperation operation;
    AutopilotMode autopilot_mode;
    ControlLawFlightPhase flight_phase;
    std::string control_law_name;
    bool fep_active;
    bool sps_active;
};

/**
 * @brief Individual control law timing measurement
 */
struct ControlLawTimingMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds duration_ms;
    ControlLawExecutionContext context;
    bool requirement_met;
};

/**
 * @brief Detailed control law cycle measurement with breakdown
 */
struct ControlLawCycleMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds total_cycle_ms;
    Milliseconds pitch_control_law_ms;
    Milliseconds roll_control_law_ms;
    Milliseconds yaw_control_law_ms;
    Milliseconds fep_coordination_ms;
    Milliseconds sps_coordination_ms;
    Milliseconds command_validation_ms;
    Milliseconds cross_channel_ms;
    AutopilotMode mode;
    ControlLawFlightPhase phase;
    bool all_requirements_met;
};

/**
 * @brief Branch decision record for MC/DC coverage per CR-SW-01
 */
struct ControlLawBranchDecision {
    std::chrono::steady_clock::time_point timestamp;
    std::string function_name;
    std::string branch_id;
    bool decision;
    std::string condition_expression;
};

/**
 * @brief Worst case metrics for control law execution
 */
struct ControlLawWorstCaseMetrics {
    Milliseconds pitch_control_law_ms = 0.0;
    std::chrono::steady_clock::time_point pitch_timestamp;
    AutopilotMode pitch_worst_mode = AutopilotMode::NONE;
    ControlLawFlightPhase pitch_worst_phase = ControlLawFlightPhase::CRUISE;

    Milliseconds roll_control_law_ms = 0.0;
    std::chrono::steady_clock::time_point roll_timestamp;
    AutopilotMode roll_worst_mode = AutopilotMode::NONE;
    ControlLawFlightPhase roll_worst_phase = ControlLawFlightPhase::CRUISE;

    Milliseconds yaw_control_law_ms = 0.0;
    std::chrono::steady_clock::time_point yaw_timestamp;
    AutopilotMode yaw_worst_mode = AutopilotMode::NONE;
    ControlLawFlightPhase yaw_worst_phase = ControlLawFlightPhase::CRUISE;

    Milliseconds combined_control_laws_ms = 0.0;
    std::chrono::steady_clock::time_point combined_timestamp;

    Milliseconds pid_computation_ms = 0.0;
    std::chrono::steady_clock::time_point pid_timestamp;

    Milliseconds rate_limiting_ms = 0.0;
    std::chrono::steady_clock::time_point rate_limit_timestamp;

    Milliseconds gain_lookup_ms = 0.0;
    std::chrono::steady_clock::time_point gain_lookup_timestamp;

    Milliseconds fep_coordination_ms = 0.0;
    std::chrono::steady_clock::time_point fep_timestamp;

    Milliseconds sps_coordination_ms = 0.0;
    std::chrono::steady_clock::time_point sps_timestamp;

    double cpu_utilization_percent = 0.0;
    std::chrono::steady_clock::time_point cpu_timestamp;

    double jitter_percent = 0.0;
    std::chrono::steady_clock::time_point jitter_timestamp;
};

/**
 * @brief Control law WCET statistics for certification
 */
struct ControlLawWCETStatistics {
    uint64_t total_executions;
    uint64_t total_violations;

    uint64_t pitch_violations;
    uint64_t roll_violations;
    uint64_t yaw_violations;
    uint64_t combined_violations;
    uint64_t pid_violations;
    uint64_t rate_limit_violations;
    uint64_t gain_lookup_violations;
    uint64_t fep_violations;
    uint64_t sps_violations;
    uint64_t cpu_violations;
    uint64_t jitter_violations;

    double avg_pitch_ms;
    double avg_roll_ms;
    double avg_yaw_ms;
    double avg_combined_ms;

    double pitch_95th_percentile_ms;
    double pitch_99th_percentile_ms;
    double roll_95th_percentile_ms;
    double roll_99th_percentile_ms;
    double yaw_95th_percentile_ms;
    double yaw_99th_percentile_ms;
    double combined_95th_percentile_ms;
    double combined_99th_percentile_ms;

    double overall_compliance_percent;
    double pitch_compliance_percent;
    double roll_compliance_percent;
    double yaw_compliance_percent;

    std::map<AutopilotMode, double> avg_time_by_mode;
    std::map<ControlLawFlightPhase, double> avg_time_by_phase;
};

/**
 * @brief WCET analysis results for control laws
 */
struct ControlLawWCETAnalysis {
    std::chrono::system_clock::time_point analysis_timestamp;
    ControlLawWorstCaseMetrics worst_case_metrics;
    ControlLawWCETStatistics statistics;
    bool all_requirements_met;

    double pitch_trend;
    double roll_trend;
    double yaw_trend;
    double combined_trend;

    std::vector<AutopilotMode> critical_modes;
    std::vector<ControlLawFlightPhase> critical_phases;
    std::vector<std::string> recommendations;

    std::string requirement_traceability;
    std::string certification_evidence;
};

/**
 * @brief Violation callback for real time alerting
 */
using ControlLawViolationCallback = std::function<void(
    ControlLawOperation operation,
    Milliseconds measured_time,
    Milliseconds limit,
    const ControlLawExecutionContext& context
)>;

/**
 * @brief Control Law Worst Case Execution Time Instrumentation System
 *
 * Provides production runtime WCET measurement for all control law time critical
 * functions per CR-PT-05 (worst case execution time analysis) and
 * DR-FCC-04 (deterministic real time scheduling with WCET analysis).
 *
 * This system operates during normal production flight operations,
 * continuously measuring and validating timing performance against
 * DO-178C DAL A certification requirements for flight critical control laws.
 *
 * Key timing requirements monitored:
 *   PR-FCC-01: 20ms FCC iteration cycle time
 *   FR-FCC-03: 50Hz actuator command rate
 *   PR-FCC-05: 70% maximum CPU utilization
 *   CR-PT-05: WCET analysis for time critical functions
 *
 * Features:
 *   Real time timing measurement with minimal overhead
 *   Per axis control law timing (pitch, roll, yaw)
 *   Mode and phase aware timing analysis
 *   Branch decision tracking for MC/DC coverage (CR-SW-01)
 *   Worst case metric tracking across all operations
 *   Statistical analysis (percentiles, trends)
 *   DO-178C compliance reporting and evidence generation
 *   Violation detection with configurable callbacks
 *
 * DAL: A (required for certification evidence per CR-PT-05 and DR-FCC-04)
 *
 * @requirement [DR-FCC-04] Deterministic real time scheduling with WCET analysis
 * @requirement [CR-PT-05] Worst case execution time analysis for time critical functions
 * @requirement [PR-FCC-01] FCC iteration cycle within 20ms
 * @requirement [FR-FCC-03] Actuator commands at 50Hz nominal rate
 * @requirement [CR-SW-01] MC/DC coverage for DAL A
 */
class ControlLawWCETInstrumentation {
public:
    ControlLawWCETInstrumentation();
    ~ControlLawWCETInstrumentation() = default;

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
     *       auto scope = wcet.startPitchControlLawScope(mode, phase);
     *       // ... pitch control law code ...
     *   } // Measurement recorded automatically
     */
    class TimingScope {
    public:
        TimingScope(ControlLawWCETInstrumentation* instrumentation,
                   ControlLawOperation operation,
                   AutopilotMode mode,
                   ControlLawFlightPhase phase,
                   const std::string& control_law_name = "");
        ~TimingScope();

        TimingScope(const TimingScope&) = delete;
        TimingScope& operator=(const TimingScope&) = delete;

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

        /**
         * @brief Record a branch decision within this scope
         * @param branch_id Unique identifier for the branch
         * @param decision Branch outcome (true or false)
         * @param condition_expression Human readable condition
         */
        void recordBranch(const std::string& branch_id, bool decision,
                         const std::string& condition_expression = "");

    private:
        ControlLawWCETInstrumentation* instrumentation_;
        ControlLawOperation operation_;
        AutopilotMode mode_;
        ControlLawFlightPhase phase_;
        std::string control_law_name_;
        std::chrono::steady_clock::time_point start_time_;
        bool completed_;
    };

    /**
     * @brief Start a timing scope for pitch control law execution
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope that records measurement on destruction
     */
    TimingScope startPitchControlLawScope(AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Start a timing scope for roll control law execution
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope that records measurement on destruction
     */
    TimingScope startRollControlLawScope(AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Start a timing scope for yaw control law execution
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope that records measurement on destruction
     */
    TimingScope startYawControlLawScope(AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Start a timing scope for combined control law execution
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope for combined measurement
     */
    TimingScope startCombinedControlLawScope(AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Start a timing scope for PID computation
     * @param control_law_name Name of the control law (pitch, roll, yaw)
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope for PID computation measurement
     */
    TimingScope startPIDComputationScope(const std::string& control_law_name,
                                         AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Start a timing scope for rate limiting operation
     * @param control_law_name Name of the control law
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope for rate limiting measurement
     */
    TimingScope startRateLimitingScope(const std::string& control_law_name,
                                       AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Start a timing scope for gain lookup
     * @param control_law_name Name of the control law
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope for gain lookup measurement
     */
    TimingScope startGainLookupScope(const std::string& control_law_name,
                                     AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Start a timing scope for FEP coordination
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope for FEP coordination measurement
     */
    TimingScope startFEPCoordinationScope(AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Start a timing scope for SPS coordination
     * @param mode Current autopilot mode
     * @param phase Current flight phase
     * @return TimingScope for SPS coordination measurement
     */
    TimingScope startSPSCoordinationScope(AutopilotMode mode, ControlLawFlightPhase phase);

    /**
     * @brief Record a complete control law cycle measurement
     * @param measurement Cycle timing breakdown
     */
    void recordCycleMeasurement(const ControlLawCycleMeasurement& measurement);

    /**
     * @brief Record a branch decision for MC/DC tracking
     * @param function_name Name of the function containing the branch
     * @param branch_id Unique identifier for the branch
     * @param decision Branch outcome
     * @param condition_expression Human readable condition
     */
    void recordBranchDecision(const std::string& function_name,
                             const std::string& branch_id,
                             bool decision,
                             const std::string& condition_expression = "");

    /**
     * @brief Record CPU utilization for control law processing
     * @param cpu_percent CPU utilization percentage
     */
    void recordCPUUtilization(double cpu_percent);

    /**
     * @brief Record timing jitter for control law cycle
     * @param jitter_percent Jitter as percentage of nominal cycle time
     */
    void recordJitter(double jitter_percent);

    /**
     * @brief Get current worst case metrics
     * @return Worst case measurements across all operations
     */
    ControlLawWorstCaseMetrics getWorstCaseMetrics() const;

    /**
     * @brief Get WCET statistics
     * @return Statistical summary of timing measurements
     */
    ControlLawWCETStatistics getStatistics() const;

    /**
     * @brief Perform WCET analysis
     * @return Analysis results with trends and recommendations
     */
    ControlLawWCETAnalysis performAnalysis() const;

    /**
     * @brief Generate DO-178C compliance report
     * @return Formatted certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Generate certification evidence for DR-FCC-04
     * @return Evidence data for DO-178C compliance
     */
    std::string generateCertificationEvidence() const;

    /**
     * @brief Generate MC/DC branch coverage report
     * @return Branch coverage report for CR-SW-01
     */
    std::string generateBranchCoverageReport() const;

    /**
     * @brief Check if all timing requirements are met
     * @return true if all requirements satisfied
     */
    bool allRequirementsMet() const;

    /**
     * @brief Get timing requirements
     * @return Current timing requirement thresholds
     */
    ControlLawTimingRequirements getRequirements() const;

    /**
     * @brief Set custom timing requirements
     * @param requirements New timing requirements
     */
    void setRequirements(const ControlLawTimingRequirements& requirements);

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
    void setViolationCallback(ControlLawViolationCallback callback);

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

    /**
     * @brief Get branch decisions for MC/DC analysis
     * @return Vector of all recorded branch decisions
     */
    std::vector<ControlLawBranchDecision> getBranchDecisions() const;

    /**
     * @brief Get singleton instance for global access
     * @return Reference to global instrumentation instance
     */
    static ControlLawWCETInstrumentation& getInstance();

private:
    /**
     * @brief Record timing measurement for a specific operation
     * @param operation Operation type
     * @param duration_ms Measured duration
     * @param context Execution context
     * @param limit_ms Timing limit for this operation
     */
    void recordMeasurement(ControlLawOperation operation,
                          Milliseconds duration_ms,
                          const ControlLawExecutionContext& context,
                          Milliseconds limit_ms);

    /**
     * @brief Update worst case tracking for an operation
     * @param operation Operation type
     * @param duration_ms Measured duration
     * @param context Execution context
     */
    void updateWorstCase(ControlLawOperation operation,
                        Milliseconds duration_ms,
                        const ControlLawExecutionContext& context);

    /**
     * @brief Get timing limit for an operation
     * @param operation Operation type
     * @return Timing limit in milliseconds
     */
    Milliseconds getOperationLimit(ControlLawOperation operation) const;

    /**
     * @brief Calculate average of measurements
     * @param measurements Vector of timing measurements
     * @return Average duration in milliseconds
     */
    double calculateAverage(const std::vector<ControlLawTimingMeasurement>& measurements) const;

    /**
     * @brief Calculate percentile of measurements
     * @param measurements Vector of timing measurements
     * @param percentile Percentile to calculate (0 to 100)
     * @return Percentile value in milliseconds
     */
    double calculatePercentile(const std::vector<ControlLawTimingMeasurement>& measurements,
                              double percentile) const;

    /**
     * @brief Analyze trend in measurements
     * @param measurements Vector of timing measurements
     * @return Trend slope (positive = increasing)
     */
    double analyzeTrend(const std::vector<ControlLawTimingMeasurement>& measurements) const;

    /**
     * @brief Generate recommendations based on analysis
     * @param analysis Current analysis results
     * @return Vector of recommendation strings
     */
    std::vector<std::string> generateRecommendations(const ControlLawWCETAnalysis& analysis) const;

    /**
     * @brief Convert operation to string
     * @param operation Operation type
     * @return String representation
     */
    std::string operationToString(ControlLawOperation operation) const;

    /**
     * @brief Convert autopilot mode to string
     * @param mode Autopilot mode
     * @return String representation
     */
    std::string modeToString(AutopilotMode mode) const;

    /**
     * @brief Convert flight phase to string
     * @param phase Flight phase
     * @return String representation
     */
    std::string phaseToString(ControlLawFlightPhase phase) const;

    /**
     * @brief Format timestamp for reporting
     * @param tp Time point
     * @return Formatted timestamp string
     */
    std::string formatTimestamp(std::chrono::steady_clock::time_point tp) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;

    std::atomic<bool> enabled_;
    ControlLawTimingRequirements requirements_;
    ControlLawViolationCallback violation_callback_;

    mutable std::mutex mutex_;
    static constexpr size_t MAX_MEASUREMENTS = 10000;
    static constexpr size_t MAX_BRANCH_DECISIONS = 50000;
    static constexpr size_t MAX_VIOLATIONS = 100;

    std::vector<ControlLawTimingMeasurement> pitch_measurements_;
    std::vector<ControlLawTimingMeasurement> roll_measurements_;
    std::vector<ControlLawTimingMeasurement> yaw_measurements_;
    std::vector<ControlLawTimingMeasurement> combined_measurements_;
    std::vector<ControlLawTimingMeasurement> pid_measurements_;
    std::vector<ControlLawTimingMeasurement> rate_limit_measurements_;
    std::vector<ControlLawTimingMeasurement> gain_lookup_measurements_;
    std::vector<ControlLawTimingMeasurement> fep_measurements_;
    std::vector<ControlLawTimingMeasurement> sps_measurements_;
    std::vector<ControlLawTimingMeasurement> cpu_measurements_;
    std::vector<ControlLawTimingMeasurement> jitter_measurements_;

    std::vector<ControlLawBranchDecision> branch_decisions_;

    ControlLawWorstCaseMetrics worst_case_metrics_;

    std::vector<std::string> recent_violations_;

    std::atomic<uint64_t> total_executions_;
    std::atomic<uint64_t> total_violations_;
    std::atomic<uint64_t> pitch_violations_;
    std::atomic<uint64_t> roll_violations_;
    std::atomic<uint64_t> yaw_violations_;
    std::atomic<uint64_t> combined_violations_;
    std::atomic<uint64_t> pid_violations_;
    std::atomic<uint64_t> rate_limit_violations_;
    std::atomic<uint64_t> gain_lookup_violations_;
    std::atomic<uint64_t> fep_violations_;
    std::atomic<uint64_t> sps_violations_;
    std::atomic<uint64_t> cpu_violations_;
    std::atomic<uint64_t> jitter_violations_;
};

/**
 * @brief RAII helper macro for timing pitch control law
 */
#define CONTROL_LAW_WCET_PITCH(mode, phase) \
    auto _wcet_pitch_scope = ap::ControlLawWCETInstrumentation::getInstance() \
        .startPitchControlLawScope(mode, phase)

/**
 * @brief RAII helper macro for timing roll control law
 */
#define CONTROL_LAW_WCET_ROLL(mode, phase) \
    auto _wcet_roll_scope = ap::ControlLawWCETInstrumentation::getInstance() \
        .startRollControlLawScope(mode, phase)

/**
 * @brief RAII helper macro for timing yaw control law
 */
#define CONTROL_LAW_WCET_YAW(mode, phase) \
    auto _wcet_yaw_scope = ap::ControlLawWCETInstrumentation::getInstance() \
        .startYawControlLawScope(mode, phase)

/**
 * @brief RAII helper macro for timing combined control laws
 */
#define CONTROL_LAW_WCET_COMBINED(mode, phase) \
    auto _wcet_combined_scope = ap::ControlLawWCETInstrumentation::getInstance() \
        .startCombinedControlLawScope(mode, phase)

/**
 * @brief Helper macro for recording branch decisions
 */
#define CONTROL_LAW_BRANCH(function, branch_id, decision) \
    ap::ControlLawWCETInstrumentation::getInstance().recordBranchDecision( \
        function, branch_id, decision)

/**
 * @brief Helper macro for recording branch decisions with expression
 */
#define CONTROL_LAW_BRANCH_EXPR(function, branch_id, decision, expr) \
    ap::ControlLawWCETInstrumentation::getInstance().recordBranchDecision( \
        function, branch_id, decision, expr)

/**
 * @brief Factory function to create control law WCET instrumentation instance
 * @return Shared pointer to instrumentation instance
 */
std::shared_ptr<ControlLawWCETInstrumentation> createControlLawWCETInstrumentation();

} // namespace ap

#endif // CONTROL_LAW_WCET_INSTRUMENTATION_H
