#ifndef FORMAL_DATA_SOURCE_SWITCHING_H
#define FORMAL_DATA_SOURCE_SWITCHING_H

#include "../sensor_interface.h"
#include "../sensor_fallback_manager.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <functional>
#include <deque>

namespace autopilot {
namespace sensors {

/**
 * @brief Formal validated alternative data source switching logic
 *
 * Implements DO-178C compliant sensor switching with formal verification
 * of switching conditions, hysteresis, and timing guarantees.
 *
 * DAL: A (catastrophic failure condition - incorrect switching could cause loss of control)
 */
class FormalDataSourceSwitching {
public:
    /**
     * @brief Sensor source priority levels
     */
    enum class SourcePriority {
        PRIMARY = 0,        // Highest priority source
        SECONDARY = 1,      // First backup
        TERTIARY = 2,       // Second backup
        ANALYTICAL = 3,     // Model-based estimation
        EMERGENCY = 4       // Last resort/default values
    };

    /**
     * @brief Switching trigger conditions
     */
    enum class SwitchingTrigger {
        SENSOR_FAILURE = 0,         // Complete sensor failure
        ACCURACY_DEGRADED = 1,      // Accuracy below threshold
        LATENCY_EXCEEDED = 2,       // Data too old
        REASONABLENESS_FAIL = 3,    // Data unreasonable
        CROSS_CHECK_FAIL = 4,       // Disagreement with other sensors
        MANUAL_OVERRIDE = 5,        // Pilot commanded switch
        INTEGRITY_FAIL = 6,         // RAIM/integrity check failure
        ENVIRONMENTAL = 7           // Environmental conditions
    };

    /**
     * @brief Formal switching decision record
     */
    struct SwitchingDecision {
        std::string sensor_type;                    // Type of sensor
        SourcePriority from_priority;               // Previous source priority
        SourcePriority to_priority;                 // New source priority
        std::string from_source_id;                 // Previous source ID
        std::string to_source_id;                   // New source ID
        SwitchingTrigger trigger;                   // What triggered the switch
        double decision_confidence;                 // Confidence in decision (0-1)
        std::chrono::steady_clock::time_point decision_time;
        double switching_latency_ms;                // Time to complete switch
        bool meets_timing_requirement;              // Met 200ms requirement
        std::vector<std::string> decision_rationale; // Formal rationale
    };

    /**
     * @brief Sensor source health metrics for formal evaluation
     */
    struct SourceHealthMetrics {
        std::string source_id;
        SourcePriority priority;
        bool is_available;
        bool is_valid;
        double accuracy_metric;         // 0-1, 1 = best accuracy
        double reliability_metric;      // 0-1, 1 = most reliable
        double latency_ms;             // Current data latency
        uint32_t consecutive_failures;
        double time_since_last_valid_s;
        std::vector<ap::SensorFallbackManager::FailureMode> active_failures;

        // Formal metrics for switching logic
        double quality_score;           // Composite quality score
        double stability_score;         // Measurement stability
        double integrity_score;         // Integrity/trustworthiness
        bool meets_dal_a_requirements;  // Meets DAL A requirements
    };

    /**
     * @brief Switching configuration with formal constraints
     */
    struct SwitchingConfiguration {
        // Timing constraints (DO-178C Section 3.1)
        double max_switching_time_ms = 200.0;       // Max time to switch
        double min_stable_time_ms = 1000.0;         // Min time before switching again
        double max_decision_latency_ms = 50.0;      // Max time to decide

        // Accuracy thresholds
        double min_accuracy_metric = 0.7;           // Min acceptable accuracy
        double accuracy_hysteresis = 0.1;           // Hysteresis band

        // Reliability thresholds
        double min_reliability_metric = 0.8;        // Min acceptable reliability
        double reliability_hysteresis = 0.05;       // Hysteresis band

        // Voting logic
        uint8_t min_sources_for_voting = 2;         // Min sources for voting
        double voting_agreement_threshold = 0.9;     // Agreement threshold

        // Formal validation
        bool enable_formal_proofs = true;           // Enable formal verification
        bool enable_timing_guarantees = true;       // Enforce timing guarantees
        bool enable_dal_a_constraints = true;       // Enforce DAL A constraints

        // Manual override
        bool allow_manual_override = true;          // Allow pilot override
        double manual_override_timeout_s = 300.0;   // Override timeout
    };

    /**
     * @brief Formal state machine for switching logic
     */
    enum class SwitchingState {
        STABLE = 0,             // Using stable source
        EVALUATING = 1,         // Evaluating switch need
        SWITCHING = 2,          // Actively switching
        VALIDATING = 3,         // Validating new source
        LOCKED = 4,             // Locked to current source
        EMERGENCY = 5           // Emergency mode
    };

    FormalDataSourceSwitching(const SwitchingConfiguration& config);
    ~FormalDataSourceSwitching();

    /**
     * @brief Initialize switching logic
     * @return Status code
     */
    ap::StatusCode initialize();

    /**
     * @brief Register a data source
     * @param sensor_type Type of sensor
     * @param source_id Unique source identifier
     * @param priority Source priority
     * @param validator Validation function
     * @return Status code
     */
    ap::StatusCode registerDataSource(
        const std::string& sensor_type,
        const std::string& source_id,
        SourcePriority priority,
        std::function<bool(const ap::SensorData&)> validator);

    /**
     * @brief Evaluate and switch data sources if needed
     * @param sensor_type Type of sensor
     * @param current_data Current sensor data from all sources
     * @param selected_source Output: selected source ID
     * @return Switching decision
     */
    SwitchingDecision evaluateAndSwitch(
        const std::string& sensor_type,
        const std::vector<std::pair<std::string, ap::SensorData>>& current_data,
        std::string& selected_source);

    /**
     * @brief Update source health metrics
     * @param source_id Source identifier
     * @param metrics Updated health metrics
     */
    void updateSourceHealth(const std::string& source_id,
                           const SourceHealthMetrics& metrics);

    /**
     * @brief Get current switching state
     * @param sensor_type Type of sensor
     * @return Current state
     */
    SwitchingState getCurrentState(const std::string& sensor_type) const;

    /**
     * @brief Manual source selection override
     * @param sensor_type Type of sensor
     * @param source_id Source to switch to
     * @param reason Reason for override
     * @return Success status
     */
    bool manualSourceOverride(const std::string& sensor_type,
                             const std::string& source_id,
                             const std::string& reason);

    /**
     * @brief Get switching history for analysis
     * @param sensor_type Type of sensor
     * @param max_entries Maximum entries to return
     * @return Switching history
     */
    std::vector<SwitchingDecision> getSwitchingHistory(
        const std::string& sensor_type,
        size_t max_entries = 100) const;

    /**
     * @brief Formal verification of switching logic
     * @return Verification results
     */
    struct FormalVerificationResult {
        bool timing_constraints_met;        // All timing constraints satisfied
        bool determinism_verified;          // Switching logic is deterministic
        bool safety_properties_hold;        // Safety properties verified
        bool liveness_properties_hold;      // System makes progress
        bool dal_a_compliant;              // Meets DAL A requirements
        std::vector<std::string> violations; // Any violations found
        double worst_case_switch_time_ms;   // WCET for switching
        double verification_confidence;     // Confidence in verification
    };

    FormalVerificationResult performFormalVerification() const;

    /**
     * @brief Generate DO-178C compliance evidence
     * @return Compliance report
     */
    struct ComplianceEvidence {
        bool timing_requirement_met;        // 200ms switching requirement
        bool accuracy_requirement_met;      // Accuracy maintained
        bool reliability_requirement_met;   // Reliability maintained
        bool traceability_complete;        // Requirements traced
        uint32_t total_switches;           // Total switches performed
        uint32_t failed_switches;          // Switches that failed
        double success_rate;               // Switch success rate
        double mean_switch_time_ms;        // Average switch time
        double max_switch_time_ms;         // Maximum switch time
        std::chrono::steady_clock::time_point report_time;
    };

    ComplianceEvidence generateComplianceEvidence() const;

    /**
     * @brief Enable/disable formal constraints
     * @param enable True to enable
     */
    void enableFormalConstraints(bool enable);

    /**
     * @brief Set switching hysteresis parameters
     * @param sensor_type Type of sensor
     * @param accuracy_band Accuracy hysteresis band
     * @param reliability_band Reliability hysteresis band
     * @param time_band_ms Time hysteresis in ms
     */
    void setHysteresis(const std::string& sensor_type,
                      double accuracy_band,
                      double reliability_band,
                      double time_band_ms);

private:
    /**
     * @brief Internal state for each sensor type
     */
    struct SensorSwitchingState {
        SwitchingState state;
        std::string current_source_id;
        SourcePriority current_priority;
        std::chrono::steady_clock::time_point last_switch_time;
        std::chrono::steady_clock::time_point state_entry_time;
        std::deque<SwitchingDecision> history;
        bool manual_override_active;
        std::chrono::steady_clock::time_point override_start_time;
    };

    /**
     * @brief Registered data source
     */
    struct RegisteredSource {
        std::string sensor_type;
        std::string source_id;
        SourcePriority priority;
        std::function<bool(const ap::SensorData&)> validator;
        SourceHealthMetrics health_metrics;
    };

    /**
     * @brief Formal evaluation of switching need
     * @return True if switch is needed
     */
    bool formallyEvaluateSwitchNeed(
        const std::string& sensor_type,
        const SourceHealthMetrics& current_source,
        const std::vector<SourceHealthMetrics>& available_sources);

    /**
     * @brief Select best available source using formal criteria
     * @return Selected source ID
     */
    std::string selectBestSource(
        const std::string& sensor_type,
        const std::vector<SourceHealthMetrics>& available_sources);

    /**
     * @brief Validate switching decision formally
     * @return True if decision is valid
     */
    bool validateSwitchingDecision(const SwitchingDecision& decision);

    /**
     * @brief Execute source switch with timing guarantees
     * @return Actual switching time in ms
     */
    double executeSwitch(const std::string& sensor_type,
                        const std::string& new_source_id,
                        SourcePriority new_priority);

    /**
     * @brief Calculate composite quality score
     * @return Quality score 0-1
     */
    double calculateQualityScore(const SourceHealthMetrics& metrics) const;

    /**
     * @brief Check if timing constraints are met
     * @return True if constraints satisfied
     */
    bool checkTimingConstraints(double elapsed_ms) const;

    /**
     * @brief Apply hysteresis to switching decision
     * @return True if switch should proceed
     */
    bool applyHysteresis(const std::string& sensor_type,
                        const SourceHealthMetrics& current,
                        const SourceHealthMetrics& candidate);

    // Configuration
    SwitchingConfiguration config_;

    // State tracking
    std::unordered_map<std::string, SensorSwitchingState> sensor_states_;

    // Registered sources
    std::vector<RegisteredSource> registered_sources_;

    // Performance tracking
    mutable std::deque<double> switch_times_ms_;
    mutable uint32_t total_switches_;
    mutable uint32_t failed_switches_;

    // Thread safety
    mutable std::mutex state_mutex_;

    // Timing measurement
    std::chrono::steady_clock::time_point system_start_time_;

    // Formal verification state
    bool formal_constraints_enabled_;
    mutable FormalVerificationResult last_verification_result_;
};

/**
 * @brief Multi-sensor voting logic for critical decisions
 */
class MultiSensorVoting {
public:
    enum class VotingAlgorithm {
        MAJORITY = 0,           // Simple majority
        WEIGHTED_AVERAGE = 1,   // Weighted by quality
        BYZANTINE = 2,          // Byzantine fault tolerant
        MEDIAN = 3             // Median selection
    };

    struct VotingResult {
        bool consensus_achieved;
        double consensus_value;
        double confidence_level;
        std::vector<std::string> agreeing_sources;
        std::vector<std::string> disagreeing_sources;
        std::string selected_source;
        VotingAlgorithm algorithm_used;
    };

    /**
     * @brief Perform multi-sensor voting
     * @param sensor_data Vector of source ID and sensor data pairs
     * @param health_metrics Health metrics for each source
     * @param algorithm Voting algorithm to use
     * @return Voting result
     */
    static VotingResult performVoting(
        const std::vector<std::pair<std::string, ap::SensorData>>& sensor_data,
        const std::vector<FormalDataSourceSwitching::SourceHealthMetrics>& health_metrics,
        VotingAlgorithm algorithm = VotingAlgorithm::WEIGHTED_AVERAGE);

    /**
     * @brief Check for Byzantine failures
     * @param sensor_data Sensor data from multiple sources
     * @return True if Byzantine failure detected
     */
    static bool detectByzantineFailure(
        const std::vector<std::pair<std::string, ap::SensorData>>& sensor_data);

    /**
     * @brief Calculate agreement metric between sensors
     * @param data1 First sensor data
     * @param data2 Second sensor data
     * @return Agreement score 0-1
     */
    static double calculateAgreement(const ap::SensorData& data1,
                                    const ap::SensorData& data2);
};

} // namespace sensors
} // namespace autopilot

#endif // FORMAL_DATA_SOURCE_SWITCHING_H