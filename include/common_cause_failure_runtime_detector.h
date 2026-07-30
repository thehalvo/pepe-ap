#ifndef COMMON_CAUSE_FAILURE_RUNTIME_DETECTOR_H
#define COMMON_CAUSE_FAILURE_RUNTIME_DETECTOR_H

#include "ap_types.h"
#include "environmental_conditions_monitor.h"
#include "cross_channel_monitor.h"
#include "common_mode_analysis.h"
#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief Environmental factor categories for common cause correlation
 */
enum class EnvironmentalFactorType {
    TEMPERATURE_EXCURSION,      // Temperature outside normal operating range
    TEMPERATURE_GRADIENT,       // Rapid temperature change
    HUMIDITY_EXCURSION,        // Humidity outside normal range
    VIBRATION_EXCEEDANCE,      // Vibration above threshold
    PRESSURE_ANOMALY,          // Pressure outside normal range
    EMI_EVENT,                 // Electromagnetic interference detected
    LIGHTNING_PROXIMITY,       // Lightning strike or proximity
    ICING_CONDITIONS,          // Icing conditions present
    COMBINED_STRESS,           // Multiple environmental factors combined
    UNKNOWN                    // Unable to identify specific factor
};

/**
 * @brief Common cause failure event classification
 */
enum class CommonCauseEventType {
    SUSPECTED,                 // Initial detection, correlation in progress
    PROBABLE,                  // High correlation with environmental factor
    CONFIRMED,                 // Verified common cause with clear correlation
    INDEPENDENT,               // Determined to be independent failures
    CASCADING                  // One failure caused subsequent failures
};

/**
 * @brief Severity level for common cause failure events
 */
enum class CommonCauseSeverity {
    ADVISORY,                  // Informational, monitor situation
    CAUTION,                   // Potential common cause, increased monitoring
    WARNING,                   // Likely common cause, protective action recommended
    CRITICAL                   // Confirmed common cause, immediate action required
};

/**
 * @brief Channel failure event record
 */
struct ChannelFailureEvent {
    int channel_id;
    TimePoint timestamp;
    std::string failure_reason;
    double deviation_magnitude;
    std::vector<std::string> parameters_affected;
    bool isolated;
};

/**
 * @brief Environmental snapshot at time of failure
 */
struct EnvironmentalSnapshot {
    TimePoint timestamp;

    // Temperature data
    double avionics_bay_temp_c;
    double equipment_bay_temp_c;
    double temp_rate_of_change_c_per_min;

    // Humidity data
    double relative_humidity_percent;
    double dew_point_margin_c;

    // Vibration data
    double vibration_magnitude_g;
    double dominant_frequency_hz;

    // Pressure data
    double pressure_kpa;
    double pressure_altitude_ft;

    // EMI indicators
    double electromagnetic_field_v_per_m;
    bool emi_spike_detected;

    // Environmental faults active
    std::vector<EnvironmentalFault> active_faults;
    std::vector<EnvironmentalZone> affected_zones;

    // Overall environmental health
    double overall_environmental_health;
};

/**
 * @brief Common cause failure correlation analysis result
 */
struct CommonCauseCorrelation {
    EnvironmentalFactorType primary_factor;
    double correlation_confidence;          // 0.0 to 1.0
    std::vector<EnvironmentalFactorType> contributing_factors;
    std::string correlation_evidence;
    TimePoint environmental_event_start;
    Milliseconds lag_from_environmental_event_ms;
};

/**
 * @brief Common cause failure event
 */
struct CommonCauseFailureEvent {
    std::string event_id;
    TimePoint detection_time;
    CommonCauseEventType event_type;
    CommonCauseSeverity severity;

    // Affected channels
    std::vector<ChannelFailureEvent> channel_failures;
    Milliseconds time_span_between_failures_ms;

    // Environmental correlation
    EnvironmentalSnapshot environmental_conditions;
    CommonCauseCorrelation correlation;

    // Response status
    bool crew_alerted;
    bool protective_action_taken;
    std::string recommended_action;

    // Analysis metadata
    uint32_t analysis_iteration_count;
    double analysis_confidence;
};

/**
 * @brief Configuration for common cause failure detection
 */
struct CommonCauseDetectorConfig {
    // Temporal correlation window
    Milliseconds simultaneous_failure_window_ms = 500.0;
    Milliseconds environmental_lag_window_ms = 2000.0;

    // Environmental thresholds for correlation
    double temp_excursion_threshold_c = 10.0;
    double temp_gradient_threshold_c_per_min = 5.0;
    double humidity_excursion_threshold_percent = 20.0;
    double vibration_exceedance_factor = 1.5;
    double emi_threshold_v_per_m = 50.0;

    // Correlation confidence thresholds
    double suspected_threshold = 0.3;
    double probable_threshold = 0.6;
    double confirmed_threshold = 0.85;

    // Alert thresholds
    double advisory_threshold = 0.2;
    double caution_threshold = 0.4;
    double warning_threshold = 0.6;
    double critical_threshold = 0.8;

    // History retention
    size_t max_event_history = 100;
    size_t max_environmental_history = 1000;
    Milliseconds environmental_sample_rate_ms = 100.0;

    // Analysis parameters
    uint32_t max_analysis_iterations = 10;
    bool enable_predictive_detection = true;
    bool enable_cascading_failure_detection = true;
};

/**
 * @brief Statistics for common cause failure detection
 */
struct CommonCauseDetectorStatistics {
    uint64_t total_channel_failures_analyzed;
    uint64_t common_cause_events_detected;
    uint64_t independent_failures_detected;
    uint64_t suspected_events;
    uint64_t probable_events;
    uint64_t confirmed_events;
    uint64_t cascading_events;

    // Environmental correlation statistics
    std::unordered_map<EnvironmentalFactorType, uint32_t> factor_occurrence_count;
    double average_correlation_confidence;
    Milliseconds average_environmental_lag_ms;

    // Detection timing
    Milliseconds average_detection_time_ms;
    Milliseconds max_detection_time_ms;
    Milliseconds min_detection_time_ms;

    // Alert statistics
    uint32_t advisory_alerts_issued;
    uint32_t caution_alerts_issued;
    uint32_t warning_alerts_issued;
    uint32_t critical_alerts_issued;

    TimePoint last_event_time;
    TimePoint statistics_start_time;
};

/**
 * @brief Callback type for common cause failure event notification
 */
using CommonCauseEventCallback = std::function<void(const CommonCauseFailureEvent&)>;

/**
 * @brief Callback type for common cause alert notification
 */
using CommonCauseAlertCallback = std::function<void(
    CommonCauseSeverity severity,
    const std::string& message,
    const CommonCauseFailureEvent& event)>;

/**
 * @brief Runtime detector for common cause failures in redundant FCC channels
 *
 * This class provides real time detection of common cause failures by correlating
 * channel failures with environmental conditions. It bridges the CrossChannelMonitor,
 * EnvironmentalConditionsMonitor, and RedundancyManager to identify when simultaneous
 * failures across redundant channels are caused by shared environmental factors.
 *
 * Key features:
 * - Real time correlation of channel failures with environmental events
 * - Temporal analysis to identify simultaneous vs cascading failures
 * - Environmental factor identification (temperature, vibration, EMI, etc.)
 * - Confidence based classification (suspected, probable, confirmed)
 * - Severity based alerting with recommended actions
 * - Statistics and trend analysis for predictive detection
 *
 * Requirements addressed:
 * - CR-SYS-05: Common cause failure analysis for redundant systems
 * - SR-FCC-01: Dual redundant configuration with common cause awareness
 * - SR-FCC-06: Channel isolation with common cause identification
 *
 * DAL: A (catastrophic failure condition if common cause failures undetected)
 */
class CommonCauseFailureRuntimeDetector {
public:
    /**
     * @brief Constructor
     * @param config Detection configuration parameters
     */
    explicit CommonCauseFailureRuntimeDetector(const CommonCauseDetectorConfig& config);

    /**
     * @brief Destructor
     */
    ~CommonCauseFailureRuntimeDetector() = default;

    /**
     * @brief Initialize the detector
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Report a channel failure for common cause analysis
     * @param channel_id ID of the failed channel
     * @param reason Description of the failure
     * @param deviation_magnitude Magnitude of deviation that triggered failure
     * @param parameters_affected List of parameters showing deviation
     */
    void reportChannelFailure(
        int channel_id,
        const std::string& reason,
        double deviation_magnitude,
        const std::vector<std::string>& parameters_affected);

    /**
     * @brief Update environmental conditions snapshot
     * @param environmental_data Vector of environmental sensor data
     * @param environmental_health Vector of zone health statuses
     */
    void updateEnvironmentalConditions(
        const std::vector<EnvironmentalSensorData>& environmental_data,
        const std::vector<EnvironmentalHealth>& environmental_health);

    /**
     * @brief Process cross channel comparison results
     * @param comparison_result Results from cross channel monitor
     */
    void processCrossChannelResult(const CrossChannelComparisonResult& comparison_result);

    /**
     * @brief Run common cause analysis on pending failures
     * @return Vector of detected common cause events
     */
    std::vector<CommonCauseFailureEvent> analyzeCommonCauseFailures();

    /**
     * @brief Check if common cause failure is currently suspected
     * @return true if common cause suspected based on recent failures
     */
    bool isCommonCauseSuspected() const;

    /**
     * @brief Get the most recent common cause event
     * @return Optional containing the most recent event, or empty if none
     */
    std::optional<CommonCauseFailureEvent> getMostRecentEvent() const;

    /**
     * @brief Get all common cause events in history
     * @return Vector of historical events
     */
    std::vector<CommonCauseFailureEvent> getEventHistory() const;

    /**
     * @brief Get events filtered by severity
     * @param min_severity Minimum severity to include
     * @return Vector of events meeting severity threshold
     */
    std::vector<CommonCauseFailureEvent> getEventsBySeverity(
        CommonCauseSeverity min_severity) const;

    /**
     * @brief Get current environmental snapshot
     * @return Current environmental conditions
     */
    EnvironmentalSnapshot getCurrentEnvironmentalSnapshot() const;

    /**
     * @brief Get detection statistics
     * @return Current statistics
     */
    CommonCauseDetectorStatistics getStatistics() const;

    /**
     * @brief Register callback for common cause events
     * @param callback Function to call when events detected
     */
    void registerEventCallback(CommonCauseEventCallback callback);

    /**
     * @brief Register callback for common cause alerts
     * @param callback Function to call when alerts issued
     */
    void registerAlertCallback(CommonCauseAlertCallback callback);

    /**
     * @brief Clear event history
     */
    void clearEventHistory();

    /**
     * @brief Reset statistics
     */
    void resetStatistics();

    /**
     * @brief Generate common cause failure report for certification
     * @return Formatted report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Check compliance with CR-SYS-05
     * @return true if detection capabilities meet requirements
     */
    bool verifyCRSYS05Compliance() const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const CommonCauseDetectorConfig& getConfig() const { return config_; }

    /**
     * @brief Update configuration
     * @param config New configuration
     */
    void setConfig(const CommonCauseDetectorConfig& config);

    /**
     * @brief Perform built in test
     * @return true if BIT passes
     */
    bool performBuiltInTest();

private:
    /**
     * @brief Check if recent failures are temporally correlated
     * @param failures Vector of failure events to analyze
     * @return true if failures occurred within simultaneous window
     */
    bool areFailuresSimultaneous(const std::vector<ChannelFailureEvent>& failures) const;

    /**
     * @brief Find environmental events correlated with failures
     * @param failure_time Timestamp of failure
     * @return Vector of potential environmental correlations
     */
    std::vector<CommonCauseCorrelation> findEnvironmentalCorrelations(
        TimePoint failure_time) const;

    /**
     * @brief Analyze correlation between failures and environmental factor
     * @param failures Channel failures to analyze
     * @param environmental_snapshot Environmental conditions at failure time
     * @return Correlation analysis result
     */
    CommonCauseCorrelation analyzeCorrelation(
        const std::vector<ChannelFailureEvent>& failures,
        const EnvironmentalSnapshot& environmental_snapshot) const;

    /**
     * @brief Calculate correlation confidence for a specific factor
     * @param factor Environmental factor type
     * @param snapshot Environmental snapshot
     * @param failures Associated failures
     * @return Confidence value 0.0 to 1.0
     */
    double calculateFactorCorrelationConfidence(
        EnvironmentalFactorType factor,
        const EnvironmentalSnapshot& snapshot,
        const std::vector<ChannelFailureEvent>& failures) const;

    /**
     * @brief Classify common cause event based on correlation
     * @param correlation Correlation analysis result
     * @return Event type classification
     */
    CommonCauseEventType classifyEvent(const CommonCauseCorrelation& correlation) const;

    /**
     * @brief Determine severity based on event and correlation
     * @param event_type Event classification
     * @param correlation Correlation analysis
     * @param failures Associated failures
     * @return Severity level
     */
    CommonCauseSeverity determineSeverity(
        CommonCauseEventType event_type,
        const CommonCauseCorrelation& correlation,
        const std::vector<ChannelFailureEvent>& failures) const;

    /**
     * @brief Generate recommended action for event
     * @param event Common cause event
     * @return Recommended action string
     */
    std::string generateRecommendedAction(const CommonCauseFailureEvent& event) const;

    /**
     * @brief Capture current environmental snapshot
     * @return Current environmental conditions
     */
    EnvironmentalSnapshot captureEnvironmentalSnapshot() const;

    /**
     * @brief Find historical environmental snapshot near timestamp
     * @param timestamp Target timestamp
     * @return Closest environmental snapshot
     */
    EnvironmentalSnapshot findEnvironmentalSnapshotNear(TimePoint timestamp) const;

    /**
     * @brief Check for EMI event indicators
     * @param snapshot Environmental snapshot
     * @return true if EMI indicators present
     */
    bool detectEMIEvent(const EnvironmentalSnapshot& snapshot) const;

    /**
     * @brief Detect cascading failure pattern
     * @param failures Sequence of failures
     * @return true if cascading pattern detected
     */
    bool detectCascadingPattern(const std::vector<ChannelFailureEvent>& failures) const;

    /**
     * @brief Update detection statistics
     * @param event Detected event
     * @param detection_duration Time taken to detect
     */
    void updateStatistics(
        const CommonCauseFailureEvent& event,
        Milliseconds detection_duration);

    /**
     * @brief Issue alert for common cause event
     * @param event Event triggering alert
     */
    void issueAlert(const CommonCauseFailureEvent& event);

    /**
     * @brief Generate unique event ID
     * @return Unique event identifier
     */
    std::string generateEventId() const;

    /**
     * @brief Convert environmental factor type to string
     * @param factor Factor type
     * @return String representation
     */
    static std::string factorTypeToString(EnvironmentalFactorType factor);

    /**
     * @brief Convert event type to string
     * @param event_type Event type
     * @return String representation
     */
    static std::string eventTypeToString(CommonCauseEventType event_type);

    /**
     * @brief Convert severity to string
     * @param severity Severity level
     * @return String representation
     */
    static std::string severityToString(CommonCauseSeverity severity);

    // Configuration
    CommonCauseDetectorConfig config_;

    // Pending channel failures awaiting analysis
    std::deque<ChannelFailureEvent> pending_failures_;

    // Environmental condition history
    std::deque<EnvironmentalSnapshot> environmental_history_;
    EnvironmentalSnapshot current_environmental_snapshot_;

    // Detected common cause events
    std::deque<CommonCauseFailureEvent> event_history_;

    // Statistics
    CommonCauseDetectorStatistics statistics_;

    // Callbacks
    std::vector<CommonCauseEventCallback> event_callbacks_;
    std::vector<CommonCauseAlertCallback> alert_callbacks_;

    // State tracking
    bool common_cause_suspected_;
    TimePoint last_analysis_time_;
    uint32_t event_sequence_number_;

    // Synchronization
    mutable std::mutex mutex_;

    // Constants
    static constexpr size_t MIN_CHANNELS_FOR_COMMON_CAUSE = 2;
    static constexpr double EMI_SPIKE_THRESHOLD_V_PER_M = 100.0;
    static constexpr double TEMP_STRESS_THRESHOLD_C = 15.0;
};

/**
 * @brief Factory for creating common cause detector with standard configurations
 */
class CommonCauseDetectorFactory {
public:
    /**
     * @brief Create detector for dual redundant FCC system
     * @return Configured detector instance
     */
    static std::unique_ptr<CommonCauseFailureRuntimeDetector> createForDualRedundantFCC();

    /**
     * @brief Create detector for triple redundant FCC system
     * @return Configured detector instance
     */
    static std::unique_ptr<CommonCauseFailureRuntimeDetector> createForTripleRedundantFCC();

    /**
     * @brief Create detector with high sensitivity for DAL A systems
     * @return Configured detector instance
     */
    static std::unique_ptr<CommonCauseFailureRuntimeDetector> createHighSensitivity();

    /**
     * @brief Create detector for testing and validation
     * @return Configured detector instance
     */
    static std::unique_ptr<CommonCauseFailureRuntimeDetector> createForTesting();
};

} // namespace ap

#endif // COMMON_CAUSE_FAILURE_RUNTIME_DETECTOR_H
