#ifndef TIMING_REQUIREMENTS_VERIFICATION_H
#define TIMING_REQUIREMENTS_VERIFICATION_H

#include "ap_types.h"
#include "timing_certification_evidence.h"
#include "timing_tolerance_specification.h"
#include "sensor_pipeline_latency.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "force_based_override_detector.h"
#include <chrono>
#include <memory>
#include <map>
#include <vector>
#include <atomic>
#include <thread>
#include <functional>
#include <deque>

namespace ap {

/**
 * @brief Critical timing requirements per DO-178C with explicit tolerance bands
 *
 * Each timing requirement includes:
 * 1. Target value: The nominal timing requirement
 * 2. Tolerance: Allowable deviation from target (+/- value)
 * 3. Upper limit: Maximum acceptable value (target + upper tolerance)
 * 4. Lower limit: Minimum acceptable value (target + lower tolerance)
 *
 * Tolerance values account for WCET analysis uncertainty, measurement jitter,
 * and system clock resolution per DO-178C Section 6.3.4.
 */
struct CriticalTimingRequirements {
    // FCC Cycle Time (PR-FCC-01)
    // Target: 20ms, Tolerance: +/- 1ms (5%), Limits: [19ms, 21ms]
    static constexpr Milliseconds FCC_CYCLE_TIME = 20.0;
    static constexpr Milliseconds FCC_CYCLE_TOLERANCE = 1.0;
    static constexpr Milliseconds FCC_CYCLE_UPPER_LIMIT = 21.0;
    static constexpr Milliseconds FCC_CYCLE_LOWER_LIMIT = 19.0;

    // Sensor to Actuator Latency (PR-FCC-02)
    // Target: 40ms, Tolerance: +/- 2ms (5%), Limits: [38ms, 42ms]
    static constexpr Milliseconds SENSOR_TO_ACTUATOR_LATENCY = 40.0;
    static constexpr Milliseconds SENSOR_TO_ACTUATOR_TOLERANCE = 2.0;
    static constexpr Milliseconds SENSOR_TO_ACTUATOR_UPPER_LIMIT = 42.0;
    static constexpr Milliseconds SENSOR_TO_ACTUATOR_LOWER_LIMIT = 38.0;

    // Fault Detection / FEP Intervention Time (PR-FEP-01, SR-FCC-06)
    // Target: 200ms, Tolerance: +/- 10ms (5%), Limits: [190ms, 210ms]
    static constexpr Milliseconds FAULT_DETECTION_TIME = 200.0;
    static constexpr Milliseconds FAULT_DETECTION_TOLERANCE = 10.0;
    static constexpr Milliseconds FAULT_DETECTION_UPPER_LIMIT = 210.0;
    static constexpr Milliseconds FAULT_DETECTION_LOWER_LIMIT = 190.0;

    // Mode Engagement Time (PR-AFDM-01)
    // Target: 1000ms, Tolerance: +/- 50ms (5%), Limits: [950ms, 1050ms]
    static constexpr Milliseconds MODE_ENGAGEMENT_TIME = 1000.0;
    static constexpr Milliseconds MODE_ENGAGEMENT_TOLERANCE = 50.0;
    static constexpr Milliseconds MODE_ENGAGEMENT_UPPER_LIMIT = 1050.0;
    static constexpr Milliseconds MODE_ENGAGEMENT_LOWER_LIMIT = 950.0;

    // Pilot Override Detection (PR-AFDM-05)
    // Target: 100ms, Tolerance: +/- 5ms (5%), Limits: [95ms, 105ms]
    static constexpr Milliseconds PILOT_OVERRIDE_DETECTION = 100.0;
    static constexpr Milliseconds PILOT_OVERRIDE_TOLERANCE = 5.0;
    static constexpr Milliseconds PILOT_OVERRIDE_UPPER_LIMIT = 105.0;
    static constexpr Milliseconds PILOT_OVERRIDE_LOWER_LIMIT = 95.0;

    // Sensor Discrepancy Detection (SR-FCC-03)
    // Target: 100ms, Tolerance: +/- 5ms (5%), Limits: [95ms, 105ms]
    static constexpr Milliseconds SENSOR_DISCREPANCY_TIME = 100.0;
    static constexpr Milliseconds SENSOR_DISCREPANCY_TOLERANCE = 5.0;
    static constexpr Milliseconds SENSOR_DISCREPANCY_UPPER_LIMIT = 105.0;
    static constexpr Milliseconds SENSOR_DISCREPANCY_LOWER_LIMIT = 95.0;

    // Watchdog Detection (SR-FCC-08)
    // Target: 50ms, Tolerance: +/- 2.5ms (5%), Limits: [47.5ms, 52.5ms]
    static constexpr Milliseconds WATCHDOG_DETECTION_TIME = 50.0;
    static constexpr Milliseconds WATCHDOG_DETECTION_TOLERANCE = 2.5;
    static constexpr Milliseconds WATCHDOG_DETECTION_UPPER_LIMIT = 52.5;
    static constexpr Milliseconds WATCHDOG_DETECTION_LOWER_LIMIT = 47.5;

    // Default thresholds for all timing requirements
    static constexpr double WARNING_THRESHOLD_PERCENT = 80.0;
    static constexpr double CRITICAL_THRESHOLD_PERCENT = 95.0;
    static constexpr size_t MAX_CONSECUTIVE_VIOLATIONS = 3;
    static constexpr double MAX_VIOLATION_RATE_PERCENT = 0.1;
};

/**
 * @brief Timing measurement result
 */
struct TimingMeasurementResult {
    std::string measurement_name;
    Milliseconds measured_value;
    Milliseconds required_value;
    bool requirement_met;
    Milliseconds margin;
    double confidence_level;
    std::chrono::steady_clock::time_point timestamp;
    std::string conditions;
};

/**
 * @brief Real-time timing monitor configuration
 */
struct TimingMonitorConfig {
    bool enable_fcc_monitoring = true;
    bool enable_sensor_latency_monitoring = true;
    bool enable_fault_detection_monitoring = true;
    bool enable_mode_timing_monitoring = true;
    bool enable_override_monitoring = true;

    // Monitoring intervals
    std::chrono::milliseconds fcc_monitor_interval{100};      // Check every 100ms
    std::chrono::milliseconds sensor_monitor_interval{50};     // Check every 50ms
    std::chrono::milliseconds fault_monitor_interval{100};     // Check every 100ms

    // Alert thresholds
    double warning_threshold_percent = 80.0;   // Warn at 80% of limit
    double critical_threshold_percent = 90.0;  // Critical at 90% of limit

    // History size
    size_t measurement_history_size = 1000;
    size_t violation_history_size = 100;
};

/**
 * @brief Timing violation record
 */
struct TimingViolation {
    std::string requirement_name;
    Milliseconds measured_value;
    Milliseconds limit_value;
    Milliseconds excess;
    std::chrono::steady_clock::time_point violation_time;
    std::string system_state;
    std::string recommended_action;
    bool critical;
};

/**
 * @brief Mode engagement queue entry for timing verification
 */
struct TimingModeEngagementRequest {
    AutopilotMode requested_mode;
    std::chrono::steady_clock::time_point request_time;
    std::chrono::steady_clock::time_point deadline;
    bool completed = false;
    bool timed_out = false;
    Milliseconds actual_time;
};

/**
 * @brief Comprehensive Timing Requirements Verification System
 *
 * Verifies all critical timing requirements for DO-178C certification:
 * - 20ms FCC cycle time validation
 * - 40ms sensor-to-actuator latency
 * - 200ms fault detection timing
 * - 1-second mode engagement with queuing
 * - 100ms pilot override detection
 *
 * DAL: A (catastrophic failure condition)
 */
class TimingRequirementsVerification {
public:
    /**
     * @brief Constructor
     */
    TimingRequirementsVerification();

    /**
     * @brief Destructor
     */
    ~TimingRequirementsVerification();

    /**
     * @brief Initialize the timing verification system
     * @param config Monitor configuration
     * @return Status code
     */
    StatusCode initialize(const TimingMonitorConfig& config = TimingMonitorConfig{});

    /**
     * @brief Register system components for monitoring
     */
    void registerFCC(std::shared_ptr<FlightControlComputer> fcc);
    void registerSensorPipeline(std::shared_ptr<SensorPipelineLatency> sensor_pipeline);
    void registerAutopilot(std::shared_ptr<AutopilotFlightDirector> autopilot);
    void registerOverrideDetector(std::shared_ptr<ForceBasedOverrideDetector> override_detector);

    /**
     * @brief Start real-time monitoring
     * @return Status code
     */
    StatusCode startMonitoring();

    /**
     * @brief Stop monitoring
     * @return Status code
     */
    StatusCode stopMonitoring();

    /**
     * @brief FCC Cycle Time Monitoring (20ms requirement)
     */
    void recordFCCCycleStart(const std::string& fcc_id);
    void recordFCCCycleEnd(const std::string& fcc_id);
    TimingMeasurementResult getFCCCycleTiming(const std::string& fcc_id) const;

    /**
     * @brief Sensor-to-Actuator Latency Monitoring (40ms requirement)
     */
    void recordSensorRead(const std::string& sensor_id, const std::chrono::steady_clock::time_point& timestamp);
    void recordActuatorCommand(const std::string& actuator_id, const std::string& sensor_id,
                              const std::chrono::steady_clock::time_point& timestamp);
    TimingMeasurementResult getSensorToActuatorLatency(const std::string& chain_id) const;

    /**
     * @brief Fault Detection Timing (200ms requirement)
     */
    void recordFaultInjection(const std::string& fault_id, const std::chrono::steady_clock::time_point& timestamp);
    void recordFaultDetection(const std::string& fault_id, const std::chrono::steady_clock::time_point& timestamp);
    TimingMeasurementResult getFaultDetectionTiming(const std::string& fault_id) const;

    /**
     * @brief Mode Engagement Timing with Queuing (1 second requirement)
     */
    void recordModeRequest(AutopilotMode mode, const std::chrono::steady_clock::time_point& timestamp);
    void recordModeEngaged(AutopilotMode mode, const std::chrono::steady_clock::time_point& timestamp);
    TimingMeasurementResult getModeEngagementTiming(AutopilotMode mode) const;
    std::vector<TimingModeEngagementRequest> getModeQueue() const;

    /**
     * @brief Pilot Override Detection (100ms requirement)
     */
    void recordForceApplication(const std::chrono::steady_clock::time_point& timestamp);
    void recordOverrideDetected(const std::chrono::steady_clock::time_point& timestamp);
    TimingMeasurementResult getPilotOverrideTiming() const;

    /**
     * @brief Get all current timing violations
     * @return Vector of timing violations
     */
    std::vector<TimingViolation> getCurrentViolations() const;

    /**
     * @brief Check if all timing requirements are met
     * @return true if all requirements are satisfied
     */
    bool allRequirementsMet() const;

    /**
     * @brief Get worst-case timing analysis
     * @return Map of requirement names to worst-case measurements
     */
    std::map<std::string, TimingMeasurementResult> getWorstCaseAnalysis() const;

    /**
     * @brief Generate certification report
     * @return Timing certification report
     */
    TimingCertificationReport generateCertificationReport() const;

    /**
     * @brief Set timing violation callback
     * @param callback Function to call on timing violations
     */
    void setViolationCallback(std::function<void(const TimingViolation&)> callback);

    /**
     * @brief Get timing statistics
     * @param requirement_name Name of the timing requirement
     * @return Timing statistics
     */
    TimingStatistics getTimingStatistics(const std::string& requirement_name) const;

    /**
     * @brief Enable/disable specific monitors
     */
    void setFCCMonitoringEnabled(bool enabled);
    void setSensorLatencyMonitoringEnabled(bool enabled);
    void setFaultDetectionMonitoringEnabled(bool enabled);
    void setModeTimingMonitoringEnabled(bool enabled);
    void setOverrideMonitoringEnabled(bool enabled);

    /**
     * @brief Export timing data for analysis
     * @param filename Output file path
     * @param format Export format ("CSV", "JSON", "MATLAB")
     * @return Status code
     */
    StatusCode exportTimingData(const std::string& filename, const std::string& format = "CSV") const;

private:
    /**
     * @brief Active timing measurement
     */
    struct ActiveMeasurement {
        std::string id;
        std::chrono::steady_clock::time_point start_time;
        std::string measurement_type;
        std::map<std::string, std::string> metadata;
    };

    /**
     * @brief Timing history entry
     */
    struct TimingHistoryEntry {
        Milliseconds value;
        std::chrono::steady_clock::time_point timestamp;
        std::string conditions;
    };

    /**
     * @brief Monitor thread functions
     */
    void fccMonitorThread();
    void sensorLatencyMonitorThread();
    void faultDetectionMonitorThread();
    void modeTimingMonitorThread();
    void overrideMonitorThread();

    /**
     * @brief Update timing statistics
     */
    void updateStatistics(const std::string& requirement_name, Milliseconds value);

    /**
     * @brief Check for violations
     */
    void checkForViolation(const std::string& requirement_name,
                          Milliseconds measured,
                          Milliseconds limit);

    /**
     * @brief Record timing measurement
     */
    void recordMeasurement(const TimingMeasurementResult& result);

    /**
     * @brief Calculate timing margin
     */
    double calculateMarginPercent(Milliseconds measured, Milliseconds limit) const;

    // Configuration
    TimingMonitorConfig config_;

    // Component references
    std::weak_ptr<FlightControlComputer> fcc_;
    std::weak_ptr<SensorPipelineLatency> sensor_pipeline_;
    std::weak_ptr<AutopilotFlightDirector> autopilot_;
    std::weak_ptr<ForceBasedOverrideDetector> override_detector_;

    // Certification evidence collector
    std::shared_ptr<TimingCertificationEvidence> evidence_collector_;
    std::unique_ptr<RealTimeTimingMonitor> realtime_monitor_;

    // Active measurements
    std::map<std::string, ActiveMeasurement> active_measurements_;

    // Timing history
    std::map<std::string, std::deque<TimingHistoryEntry>> timing_history_;

    // Mode engagement queue
    std::deque<TimingModeEngagementRequest> mode_queue_;

    // Statistics
    std::map<std::string, TimingStatistics> timing_statistics_;

    // Violations
    std::deque<TimingViolation> violation_history_;
    std::map<std::string, size_t> violation_counts_;

    // Worst-case measurements
    std::map<std::string, TimingMeasurementResult> worst_case_measurements_;

    // Callbacks
    std::function<void(const TimingViolation&)> violation_callback_;

    // Monitoring state
    std::atomic<bool> monitoring_active_{false};
    std::vector<std::unique_ptr<std::thread>> monitor_threads_;

    // Monitoring flags
    std::atomic<bool> fcc_monitoring_enabled_;
    std::atomic<bool> sensor_monitoring_enabled_;
    std::atomic<bool> fault_monitoring_enabled_;
    std::atomic<bool> mode_monitoring_enabled_;
    std::atomic<bool> override_monitoring_enabled_;

    // Thread safety
    mutable std::mutex mutex_;
    mutable std::mutex measurement_mutex_;
    mutable std::mutex violation_mutex_;

    // Constants
    static constexpr size_t MAX_QUEUE_SIZE = 10;
};

/**
 * @brief RAII helper for timing measurements
 */
class ScopedTimingMeasurement {
public:
    ScopedTimingMeasurement(TimingRequirementsVerification& verifier,
                           const std::string& measurement_id,
                           const std::function<void(const std::string&)>& start_func,
                           const std::function<void(const std::string&)>& end_func)
        : verifier_(verifier), id_(measurement_id), end_func_(end_func) {
        start_func(id_);
    }

    ~ScopedTimingMeasurement() {
        end_func_(id_);
    }

private:
    TimingRequirementsVerification& verifier_;
    std::string id_;
    std::function<void(const std::string&)> end_func_;
};

// Macros for easy timing measurements
#define MEASURE_FCC_CYCLE(verifier, fcc_id) \
    ScopedTimingMeasurement _fcc_timing(verifier, fcc_id, \
        [&](const std::string& id) { verifier.recordFCCCycleStart(id); }, \
        [&](const std::string& id) { verifier.recordFCCCycleEnd(id); })

#define MEASURE_MODE_ENGAGEMENT(verifier, mode) \
    do { \
        verifier.recordModeRequest(mode, std::chrono::steady_clock::now()); \
    } while(0)

} // namespace ap

// DO-178C Requirement traceability
AP_REQUIREMENT_TRACE("TIM-001", "20ms FCC cycle time validation");
AP_REQUIREMENT_TRACE("TIM-002", "40ms sensor-to-actuator latency measurement");
AP_REQUIREMENT_TRACE("TIM-003", "200ms fault detection timing");
AP_REQUIREMENT_TRACE("TIM-004", "1-second mode engagement timing");
AP_REQUIREMENT_TRACE("TIM-005", "100ms pilot override detection");

#endif // TIMING_REQUIREMENTS_VERIFICATION_H