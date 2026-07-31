#ifndef FCC_FAULT_DETECTION_TIMING_TRACKER_H
#define FCC_FAULT_DETECTION_TIMING_TRACKER_H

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
 * @brief Types of faults that can be detected
 */
enum class FaultType {
    SENSOR_MISMATCH,
    SENSOR_FAILURE,
    ACTUATOR_FAILURE,
    CONTROL_LAW_DIVERGENCE,
    CROSS_CHANNEL_MISMATCH,
    TIMING_VIOLATION,
    RESOURCE_EXHAUSTION,
    HARDWARE_FAILURE,
    COMMUNICATION_FAULT,
    ENVELOPE_EXCEEDANCE
};

/**
 * @brief Fault detection event
 */
struct FaultDetectionEvent {
    uint64_t event_id;
    FaultType fault_type;
    TimePoint fault_occurrence_time;
    TimePoint detection_start_time;
    TimePoint detection_complete_time;
    Milliseconds detection_latency;
    bool meets_requirement;         // <= 100ms
    std::string fault_description;
    std::string affected_component;
    double severity;               // 0.0-1.0
    bool isolation_successful;
    Milliseconds isolation_time;
    FlightPhase flight_phase;
    AutopilotMode autopilot_mode;
    std::map<std::string, double> diagnostic_data;
};

/**
 * @brief Fault detection timing statistics
 */
struct FaultDetectionStatistics {
    Milliseconds min_detection_time;
    Milliseconds max_detection_time;
    Milliseconds mean_detection_time;
    Milliseconds median_detection_time;
    Milliseconds p95_detection_time;
    Milliseconds p99_detection_time;
    double std_deviation;
    double compliance_rate;         // Percentage <= 100ms
    size_t total_events;
    size_t timing_violations;
    Duration analysis_period;
    
    // Per-fault-type statistics
    std::map<FaultType, Milliseconds> mean_detection_by_type;
    std::map<FaultType, size_t> count_by_type;
    std::map<FaultType, double> compliance_by_type;
    
    // Isolation statistics
    double isolation_success_rate;
    Milliseconds mean_isolation_time;
};

/**
 * @brief FCC Fault Detection Timing Tracker
 * 
 * Tracks fault detection timing to ensure compliance with DO-178C requirement:
 * Fault detection shall occur within 100ms of fault occurrence
 * 
 * DAL: A (certification-critical)
 */
class FCCFaultDetectionTimingTracker {
public:
    // DO-178C Requirements
    static constexpr Milliseconds MAX_DETECTION_TIME_REQUIREMENT = 100.0;
    static constexpr double MIN_COMPLIANCE_RATE = 0.99;  // 99% compliance required
    static constexpr size_t MIN_EVENTS_FOR_VALIDATION = 500;
    static constexpr size_t ROLLING_WINDOW_SIZE = 50000;

    FCCFaultDetectionTimingTracker();
    ~FCCFaultDetectionTimingTracker() = default;

    /**
     * @brief Initialize the tracker
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Record fault occurrence (start of fault)
     * @param event_id Unique event identifier
     * @param fault_type Type of fault
     * @param description Fault description
     * @param affected_component Component affected by fault
     * @param severity Fault severity (0.0-1.0)
     * @return Status code
     */
    StatusCode recordFaultOccurrence(
        uint64_t event_id,
        FaultType fault_type,
        const std::string& description,
        const std::string& affected_component,
        double severity
    );

    /**
     * @brief Record fault detection start
     * @param event_id Event identifier
     * @param timestamp Optional timestamp (uses current time if not provided)
     * @return Status code
     */
    StatusCode recordDetectionStart(
        uint64_t event_id,
        const TimePoint& timestamp = std::chrono::steady_clock::now()
    );

    /**
     * @brief Complete fault detection event
     * @param event_id Event identifier
     * @param isolation_successful Whether fault isolation succeeded
     * @param flight_phase Current flight phase
     * @param autopilot_mode Current autopilot mode
     * @param diagnostic_data Additional diagnostic data
     * @return Status code
     */
    StatusCode completeFaultDetection(
        uint64_t event_id,
        bool isolation_successful,
        FlightPhase flight_phase,
        AutopilotMode autopilot_mode,
        const std::map<std::string, double>& diagnostic_data = {}
    );

    /**
     * @brief Get fault detection statistics
     * @return Fault detection statistics
     */
    FaultDetectionStatistics getStatistics() const;

    /**
     * @brief Validate fault detection timing compliance
     * @return true if detection timing meets 100ms requirement
     */
    bool validateDetectionTiming() const;

    /**
     * @brief Get recent timing violations
     * @param count Number of recent violations to retrieve
     * @return Vector of violation events
     */
    std::vector<FaultDetectionEvent> getRecentViolations(size_t count = 10) const;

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
     * @brief Clear all events
     */
    void clearEvents();

    /**
     * @brief Get event count
     * @return Number of completed events
     */
    size_t getEventCount() const;

    /**
     * @brief Get worst-case detection time
     * @return Worst-case detection event
     */
    FaultDetectionEvent getWorstCaseDetection() const;

    /**
     * @brief Get detection time breakdown by fault type
     * @return Map of fault type to average detection time
     */
    std::map<FaultType, Milliseconds> getDetectionTimeByType() const;

    /**
     * @brief Enable/disable continuous validation
     * @param enabled Enable state
     */
    void setContinuousValidation(bool enabled);

    /**
     * @brief Inject simulated fault for testing
     * @param fault_type Type of fault to inject
     * @param detection_delay Simulated detection delay
     * @return Event ID of injected fault
     */
    uint64_t injectSimulatedFault(FaultType fault_type, Milliseconds detection_delay);

private:
    // Active events (faults in progress)
    mutable std::mutex active_mutex_;
    std::map<uint64_t, FaultDetectionEvent> active_events_;

    // Completed events
    mutable std::mutex completed_mutex_;
    std::deque<FaultDetectionEvent> completed_events_;

    // Statistics cache
    mutable std::mutex stats_mutex_;
    mutable FaultDetectionStatistics cached_stats_;
    mutable bool stats_valid_ = false;
    mutable TimePoint last_stats_update_;

    // Validation state
    std::atomic<bool> continuous_validation_;
    std::atomic<size_t> total_violations_;
    TimePoint validation_start_time_;

    // Worst case tracking
    FaultDetectionEvent worst_case_event_;
    std::atomic<Milliseconds> worst_case_detection_time_;

    // Certification tracking
    std::map<std::string, size_t> requirement_violations_;
    std::map<std::string, double> requirement_compliance_rates_;

    // Event ID generator
    std::atomic<uint64_t> next_event_id_;

    /**
     * @brief Calculate statistics from events
     */
    void calculateStatistics() const;

    /**
     * @brief Log compliance violation
     * @param requirement_id Requirement identifier
     * @param event Violating event
     */
    void logComplianceViolation(const std::string& requirement_id,
                                const FaultDetectionEvent& event);

    /**
     * @brief Generate certification evidence
     * @return Certification evidence structure
     */
    certification::CertificationEvidence generateCertificationEvidence() const;

    /**
     * @brief Convert fault type to string
     * @param type Fault type
     * @return String representation
     */
    std::string faultTypeToString(FaultType type) const;

    /**
     * @brief Validate fault severity
     * @param severity Severity value
     * @return Clamped severity (0.0-1.0)
     */
    double validateSeverity(double severity) const;

    /**
     * @brief Check if fault type requires fast detection
     * @param type Fault type
     * @return true if fast detection is critical
     */
    bool requiresFastDetection(FaultType type) const;
};

} // namespace ap

#endif // FCC_FAULT_DETECTION_TIMING_TRACKER_H