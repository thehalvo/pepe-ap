/**
 * @file mode_annunciation_timing_validator.h
 * @brief Mode Annunciation Timing Validator for DO-178C Section 2.2 Compliance
 *
 * Provides explicit 0.5 second update timing validation for mode annunciations
 * on cockpit displays and aural alerts per certification requirements.
 *
 * DAL: B (hazardous failure condition)
 */

#ifndef AP_MODE_ANNUNCIATION_TIMING_VALIDATOR_H
#define AP_MODE_ANNUNCIATION_TIMING_VALIDATOR_H

#include "ap_types.h"
#include <chrono>
#include <map>
#include <vector>
#include <mutex>
#include <atomic>
#include <functional>
#include <deque>

namespace ap {

/**
 * @brief Annunciation timing event for tracking
 */
struct AnnunciationTimingEvent {
    AutopilotMode mode;
    AnnunciationType type;
    AnnunciationPriority priority;
    std::chrono::steady_clock::time_point request_time;
    std::chrono::steady_clock::time_point display_time;
    double elapsed_ms;
    bool compliant;
    bool comprehensive_0_5s_compliant;
    std::string display_identifier;  // Identifies specific display/alert system
    std::string violation_reason;
    uint64_t event_id;
};

/**
 * @brief Timing validation configuration
 */
struct TimingValidationConfig {
    bool enable_real_time_monitoring = true;
    bool generate_certification_reports = true;
    bool enforce_strict_0_5s_limit = true;
    double timing_tolerance_ms = 10.0;  // Measurement tolerance
    size_t event_history_size = 10000;  // Number of events to retain
    bool enable_callbacks = true;
    bool enable_detailed_logging = false;
};

/**
 * @brief Comprehensive timing metrics for certification
 */
struct ComprehensiveTimingMetrics {
    // Overall compliance metrics
    double total_events;
    double compliant_events;
    double violation_events;
    double compliance_percentage;
    double comprehensive_0_5s_compliance_percentage;

    // Timing statistics
    double min_timing_ms;
    double max_timing_ms;
    double avg_timing_ms;
    double std_deviation_ms;
    double percentile_95_ms;
    double percentile_99_ms;

    // By annunciation type
    std::map<AnnunciationType, double> type_compliance_rates;
    std::map<AnnunciationType, double> type_avg_timing_ms;
    std::map<AnnunciationType, size_t> type_violation_counts;

    // By priority level
    std::map<AnnunciationPriority, double> priority_compliance_rates;
    std::map<AnnunciationPriority, double> priority_avg_timing_ms;
    std::map<AnnunciationPriority, size_t> priority_violation_counts;

    // By display/alert system
    std::map<std::string, double> display_compliance_rates;
    std::map<std::string, double> display_avg_timing_ms;

    // Time-based analysis
    std::map<std::string, double> hourly_compliance_rates;
    std::vector<std::pair<std::chrono::system_clock::time_point, double>> compliance_trend;

    // Worst case scenarios
    std::vector<AnnunciationTimingEvent> worst_timing_events;

    // Certification specific
    bool meets_do178c_requirements;
    std::vector<std::string> certification_issues;
};

/**
 * @brief Callback types for timing events
 */
using TimingViolationCallback = std::function<void(const AnnunciationTimingEvent&)>;
using TimingComplianceCallback = std::function<void(const AnnunciationTimingEvent&)>;

/**
 * @brief Mode Annunciation Timing Validator
 *
 * Monitors and validates mode annunciation timing to ensure compliance with
 * DO-178C Section 2.2 requirement: "Mode annunciations on cockpit displays
 * and aural alerts must update consistently within 0.5 seconds of mode
 * engagement/disengagement."
 *
 * Features:
 * - Real-time timing validation with microsecond precision
 * - Comprehensive metrics collection for certification
 * - Violation detection and reporting
 * - Statistical analysis of timing performance
 * - Integration with display and aural alert systems
 * - Certification report generation
 *
 * DAL: B (hazardous failure condition)
 */
class ModeAnnunciationTimingValidator {
public:
    /**
     * @brief Constructor
     * @param config Timing validation configuration
     */
    explicit ModeAnnunciationTimingValidator(const TimingValidationConfig& config = TimingValidationConfig{});

    ~ModeAnnunciationTimingValidator() = default;

    /**
     * @brief Initialize the timing validator
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Record annunciation request
     * @param mode Autopilot mode
     * @param type Annunciation type
     * @param priority Annunciation priority
     * @param display_id Display or alert system identifier
     * @return Event ID for tracking
     */
    uint64_t recordAnnunciationRequest(AutopilotMode mode,
                                      AnnunciationType type,
                                      AnnunciationPriority priority,
                                      const std::string& display_id,
                                      TimePoint transition_time = std::chrono::steady_clock::now());

    /**
     * @brief Record annunciation display/alert completion
     * @param event_id Event ID from recordAnnunciationRequest
     * @return Timing validation result
     */
    bool recordAnnunciationDisplay(uint64_t event_id,
                                   TimePoint output_time = std::chrono::steady_clock::now());

    bool recordAnnunciationTimeout(uint64_t event_id, TimePoint observed_at);

    /**
     * @brief Validate timing for specific event
     * @param event_id Event ID to validate
     * @return True if timing is compliant, false otherwise
     */
    bool validateTiming(uint64_t event_id) const;

    /**
     * @brief Get comprehensive timing metrics
     * @return Current timing metrics
     */
    ComprehensiveTimingMetrics getComprehensiveMetrics() const;

    /**
     * @brief Generate certification report
     * @return Certification report as formatted string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Check if system meets DO-178C timing requirements
     * @return True if compliant, false otherwise
     */
    bool meetsDoRequirements() const;

    /**
     * @brief Get recent timing violations
     * @param count Number of violations to retrieve (0 = all)
     * @return Vector of timing violation events
     */
    std::vector<AnnunciationTimingEvent> getRecentViolations(size_t count = 10) const;

    /**
     * @brief Register callback for timing violations
     * @param callback Function to call on timing violation
     */
    void registerViolationCallback(TimingViolationCallback callback);

    /**
     * @brief Register callback for compliant events
     * @param callback Function to call on compliant timing
     */
    void registerComplianceCallback(TimingComplianceCallback callback);

    /**
     * @brief Clear all timing history (for testing/reset)
     * @return Status code indicating success or failure
     */
    StatusCode clearHistory();

    /**
     * @brief Export timing data for external analysis
     * @param filename Path to export file
     * @return Status code indicating success or failure
     */
    StatusCode exportTimingData(const std::string& filename) const;

    /**
     * @brief Get timing event by ID
     * @param event_id Event ID to retrieve
     * @param event Output parameter for event data
     * @return True if event found, false otherwise
     */
    bool getTimingEvent(uint64_t event_id, AnnunciationTimingEvent& event) const;

    /**
     * @brief Perform real-time analysis of timing trends
     * @return Analysis results as formatted string
     */
    std::string performTrendAnalysis() const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    TimingValidationConfig getConfiguration() const;

    /**
     * @brief Update configuration
     * @param config New configuration
     * @return Status code indicating success or failure
     */
    StatusCode updateConfiguration(const TimingValidationConfig& config);

private:
    /**
     * @brief Process completed timing event
     * @param event Completed event to process
     */
    void processCompletedEvent(
        AnnunciationTimingEvent& event,
        std::vector<TimingViolationCallback>& violation_callbacks,
        std::vector<TimingComplianceCallback>& compliance_callbacks);

    /**
     * @brief Update metrics with new event
     * @param event Event to include in metrics
     */
    void updateMetrics(const AnnunciationTimingEvent& event);

    /**
     * @brief Calculate statistical metrics
     */
    void calculateStatistics();

    /**
     * @brief Get priority-specific timing limit
     * @param priority Annunciation priority
     * @return Timing limit in milliseconds
     */
    double getPriorityTimingLimit(AnnunciationPriority priority) const;

    /**
     * @brief Invoke violation callbacks
     * @param event Violation event
     */
    void invokeViolationCallbacks(
        const AnnunciationTimingEvent& event,
        const std::vector<TimingViolationCallback>& callbacks);

    /**
     * @brief Invoke compliance callbacks
     * @param event Compliant event
     */
    void invokeComplianceCallbacks(
        const AnnunciationTimingEvent& event,
        const std::vector<TimingComplianceCallback>& callbacks);

    /**
     * @brief Log timing event
     * @param event Event to log
     */
    void logTimingEvent(const AnnunciationTimingEvent& event) const;

    /**
     * @brief Format duration for display
     * @param ms Duration in milliseconds
     * @return Formatted string
     */
    std::string formatDuration(double ms) const;

    /**
     * @brief Calculate percentile from sorted values
     * @param sorted_values Sorted vector of values
     * @param percentile Percentile to calculate (0-100)
     * @return Percentile value
     */
    double calculatePercentile(const std::vector<double>& sorted_values, double percentile) const;

    // Configuration
    TimingValidationConfig config_;

    // Event tracking
    std::map<uint64_t, AnnunciationTimingEvent> pending_events_;
    std::deque<AnnunciationTimingEvent> completed_events_;
    std::atomic<uint64_t> event_counter_;

    // Metrics
    mutable ComprehensiveTimingMetrics metrics_;
    mutable bool metrics_dirty_;

    // Callbacks
    std::vector<TimingViolationCallback> violation_callbacks_;
    std::vector<TimingComplianceCallback> compliance_callbacks_;

    // DO-178C specific constants
    static constexpr double DO178C_0_5S_LIMIT_MS = 500.0;
    static constexpr double CRITICAL_TIMING_LIMIT_MS = 100.0;
    static constexpr double WARNING_TIMING_LIMIT_MS = 200.0;
    static constexpr double CAUTION_TIMING_LIMIT_MS = 300.0;
    static constexpr double ADVISORY_TIMING_LIMIT_MS = 400.0;
    static constexpr double STATUS_TIMING_LIMIT_MS = 500.0;

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // AP_MODE_ANNUNCIATION_TIMING_VALIDATOR_H
