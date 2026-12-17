#ifndef CHANNEL_ISOLATION_TIMING_MONITOR_H
#define CHANNEL_ISOLATION_TIMING_MONITOR_H

#include "ap_types.h"
#include "certification.h"
#include <chrono>
#include <atomic>
#include <mutex>
#include <deque>
#include <string>
#include <unordered_map>
#include <optional>

namespace ap {

/**
 * @brief Isolation event type for categorizing different channel isolation scenarios
 */
enum class IsolationEventType {
    CHANNEL_FAILURE_DETECTED,       // Hardware or software failure in channel
    CHANNEL_HEALTH_DEGRADED,        // Channel health below threshold
    CROSS_CHECK_DISCREPANCY,        // Cross channel parameter mismatch
    WATCHDOG_TIMEOUT,               // Channel watchdog expired
    MANUAL_ISOLATION,               // Operator commanded isolation
    BIST_FAILURE                    // Built in self test failure
};

/**
 * @brief Timing metrics for channel isolation performance monitoring per SR-FCC-06
 *
 * Tracks runtime metrics for the 200ms channel isolation timing requirement.
 * This provides certification evidence that failed channels are detected and
 * isolated within the required timing window.
 */
struct ChannelIsolationTimingMetrics {
    Milliseconds last_isolation_time_ms = 0.0;
    Milliseconds max_isolation_time_ms = 0.0;
    Milliseconds min_isolation_time_ms = 1000.0;
    Milliseconds avg_isolation_time_ms = 0.0;
    int total_isolations = 0;
    int timing_violations = 0;
    double violation_rate = 0.0;
    std::chrono::steady_clock::time_point last_violation_time;

    int isolations_by_type[6] = {0};  // Indexed by IsolationEventType
    Milliseconds avg_time_by_type[6] = {0.0};
};

/**
 * @brief Individual isolation event record for audit trail
 */
struct IsolationEventRecord {
    uint64_t event_id;
    int source_channel;
    int target_channel;
    IsolationEventType event_type;
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point end_time;
    Milliseconds duration_ms;
    bool timing_compliant;
    std::string failure_description;
};

/**
 * @brief Monitors channel isolation timing to ensure SR-FCC-06 200ms requirement compliance
 *
 * This class provides runtime monitoring and validation of the channel isolation
 * timing requirement per SR-FCC-06: "The system shall detect and isolate failed
 * channels within 200ms of failure occurrence."
 *
 * The 200ms requirement encompasses:
 * 1. Failure detection time (should be within 100ms per SR-FCC-03)
 * 2. Isolation decision time
 * 3. Channel state transition time
 * 4. Verification of isolation completion
 *
 * Unlike static constants and formal verification specs that define the requirement,
 * this monitor provides continuous runtime enforcement with:
 * - Real time timing measurement for each isolation event
 * - Statistical analysis of isolation timing performance
 * - Violation detection and alerting
 * - Certification evidence generation
 * - Trend analysis for degradation detection
 *
 * DAL: A (critical for safety requirement SR-FCC-06 compliance)
 *
 * TLA+ Traceability: FAILURE_DETECT_MS constant in FlightControlComputer.tla
 * Requirement Trace: SR-FCC-06 "200ms channel failover with +/ 10ms tolerance"
 */
class ChannelIsolationTimingMonitor {
public:
    static constexpr Milliseconds MAX_CHANNEL_ISOLATION_TIME_MS = 200.0;
    static constexpr Milliseconds ISOLATION_TOLERANCE_MS = 10.0;
    static constexpr Milliseconds WARNING_THRESHOLD_MS = 180.0;  // 90% of max
    static constexpr int TIMING_HISTORY_SIZE = 100;
    static constexpr int EVENT_LOG_SIZE = 1000;

    ChannelIsolationTimingMonitor();
    ~ChannelIsolationTimingMonitor() = default;

    /**
     * @brief Start timing a channel isolation sequence
     * @param source_channel Channel being isolated
     * @param event_type Type of isolation event
     * @param failure_description Description of the failure triggering isolation
     * @param occurrence_time Original fault time on the steady clock
     * @return Handle to identify this timing sequence
     */
    uint64_t startIsolationTiming(int source_channel,
                                   IsolationEventType event_type,
                                   const std::string& failure_description = "",
                                   TimePoint occurrence_time = std::chrono::steady_clock::now());

    /**
     * @brief End timing a channel isolation sequence
     * @param handle Timing handle from startIsolationTiming()
     * @param target_channel Channel that took over (for failover scenarios)
     * @return Isolation time in milliseconds, or negative on error
     */
    Milliseconds endIsolationTiming(uint64_t handle, int target_channel = -1);

    /**
     * @brief Check if last isolation met timing requirement
     * @return true if within 200ms, false otherwise
     */
    bool isTimingRequirementMet() const;

    /**
     * @brief Check if last isolation is within warning threshold (180ms)
     * @return true if isolation time approaching limit
     */
    bool isApproachingLimit() const;

    /**
     * @brief Get current timing metrics
     * @return Current timing metrics
     */
    ChannelIsolationTimingMetrics getMetrics() const;

    /**
     * @brief Get timing history for analysis
     * @return Recent timing measurements
     */
    std::deque<Milliseconds> getTimingHistory() const;

    /**
     * @brief Get recent isolation events for audit trail
     * @param count Number of events to retrieve (0 for all available)
     * @return Recent isolation event records
     */
    std::vector<IsolationEventRecord> getRecentEvents(size_t count = 0) const;

    /**
     * @brief Get isolation events for a specific channel
     * @param channel_id Channel to filter by
     * @return Isolation events involving the specified channel
     */
    std::vector<IsolationEventRecord> getEventsForChannel(int channel_id) const;

    /**
     * @brief Check if system is consistently meeting timing requirements
     * @param threshold Maximum allowed violation rate (0.0 to 1.0)
     * @return true if violation rate is below threshold
     */
    bool isTimingHealthy(double threshold = 0.01) const;

    /**
     * @brief Check for timing degradation trend
     * @return true if recent timing measurements show degradation trend
     */
    bool isTimingDegrading() const;

    /**
     * @brief Get average isolation time for a specific event type
     * @param event_type Event type to query
     * @return Average isolation time for that event type
     */
    Milliseconds getAverageTimeForType(IsolationEventType event_type) const;

    /**
     * @brief Generate timing report for logging and certification
     * @return Formatted timing report string
     */
    std::string generateTimingReport() const;

    /**
     * @brief Generate certification evidence report
     * @return Certification report with SR-FCC-06 compliance evidence
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Get percentile timing value
     * @param percentile Percentile to retrieve (0.0 to 1.0)
     * @return Timing value at the specified percentile
     */
    Milliseconds getPercentileTiming(double percentile) const;

    /**
     * @brief Reset timing statistics
     */
    void reset();

    /**
     * @brief Check if there are any active (unterminated) isolation events
     * @return Number of active isolation events
     */
    size_t getActiveEventCount() const;

private:
    /**
     * @brief Update timing statistics with new measurement
     * @param isolation_time_ms New isolation time measurement
     * @param event_type Type of isolation event
     */
    void updateStatistics(Milliseconds isolation_time_ms, IsolationEventType event_type);

    /**
     * @brief Record completed isolation event
     * @param record Completed event record
     */
    void recordEvent(const IsolationEventRecord& record);

    // Active timing sequences
    struct ActiveIsolation {
        std::chrono::steady_clock::time_point start_time;
        int source_channel;
        IsolationEventType event_type;
        std::string failure_description;
    };
    std::unordered_map<uint64_t, ActiveIsolation> active_isolations_;

    // Timing metrics
    ChannelIsolationTimingMetrics metrics_;

    // Timing history for trend analysis
    std::deque<Milliseconds> timing_history_;

    // Event log for audit trail
    std::deque<IsolationEventRecord> event_log_;

    // Handle counter
    std::atomic<uint64_t> next_handle_{1};

    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Convert IsolationEventType to string for logging
 * @param type Event type to convert
 * @return String representation
 */
inline const char* isolationEventTypeToString(IsolationEventType type) {
    switch (type) {
        case IsolationEventType::CHANNEL_FAILURE_DETECTED:
            return "CHANNEL_FAILURE_DETECTED";
        case IsolationEventType::CHANNEL_HEALTH_DEGRADED:
            return "CHANNEL_HEALTH_DEGRADED";
        case IsolationEventType::CROSS_CHECK_DISCREPANCY:
            return "CROSS_CHECK_DISCREPANCY";
        case IsolationEventType::WATCHDOG_TIMEOUT:
            return "WATCHDOG_TIMEOUT";
        case IsolationEventType::MANUAL_ISOLATION:
            return "MANUAL_ISOLATION";
        case IsolationEventType::BIST_FAILURE:
            return "BIST_FAILURE";
        default:
            return "UNKNOWN";
    }
}

} // namespace ap

AP_REQUIREMENT_TRACE("SR-FCC-06", "Channel isolation within 200ms of failure occurrence");
AP_REQUIREMENT_TRACE("SR-FCC-05", "Continue valid commands from healthy channels during failover");

#endif // CHANNEL_ISOLATION_TIMING_MONITOR_H
