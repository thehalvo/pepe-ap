#ifndef SENSOR_TIMING_VALIDATION_H
#define SENSOR_TIMING_VALIDATION_H

#include "ap_types.h"
#include "timing_validation.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <atomic>
#include <string>
#include <unordered_map>
#include <vector>
#include <deque>
#include <functional>

namespace ap {

/**
 * @brief Enhanced sensor timing validation for explicit DO-178C compliance
 *
 * This class implements explicit timing requirements for sensor processing,
 * ensuring all sensor inputs are validated and processed at defined update rates
 * per the detailed autopilot requirements specification.
 *
 * Key Requirements:
 * - FCCs shall process validated sensor inputs at nominal 50 Hz update rate
 * - Each FCC iteration cycle shall complete within 20 ms
 * - Total loop delay from sensor input to actuator command shall not exceed 40 ms
 * - Sensor data inputs must be processed at minimum 40 Hz for stable control
 * - End-to-end sensor pipeline latency must be < 50 ms
 * - Input data discrepancies must be detected within 100 ms
 *
 * DAL: A (catastrophic failure condition)
 */
class SensorTimingValidation {
public:
    // Timing requirement constants per specification
    static constexpr double NOMINAL_SENSOR_UPDATE_RATE_HZ = 50.0;  // FCC nominal rate
    static constexpr double MIN_SENSOR_UPDATE_RATE_HZ = 40.0;      // Minimum for stability
    static constexpr double MAX_FCC_CYCLE_TIME_MS = 20.0;          // Max iteration cycle time
    static constexpr double MAX_LOOP_DELAY_MS = 40.0;              // Max sensor-to-actuator delay
    static constexpr double MAX_PIPELINE_LATENCY_MS = 50.0;        // Max sensor pipeline latency
    static constexpr double MAX_FAULT_DETECTION_TIME_MS = 100.0;   // Max time to detect discrepancy

    // Derived timing constraints
    static constexpr double NOMINAL_PERIOD_MS = 1000.0 / NOMINAL_SENSOR_UPDATE_RATE_HZ;  // 20ms
    static constexpr double MAX_PERIOD_MS = 1000.0 / MIN_SENSOR_UPDATE_RATE_HZ;         // 25ms
    static constexpr double TIMING_JITTER_THRESHOLD_MS = NOMINAL_PERIOD_MS * 0.05;      // 5% jitter

    // Violation thresholds
    static constexpr int MAX_CONSECUTIVE_TIMING_VIOLATIONS = 3;
    static constexpr int TIMING_HISTORY_WINDOW = 100;  // Samples for statistics

    /**
     * @brief Sensor timing measurement structure
     */
    struct SensorTimingMeasurement {
        std::string sensor_id;
        std::string sensor_type;
        std::chrono::steady_clock::time_point read_start_time;
        std::chrono::steady_clock::time_point validation_start_time;
        std::chrono::steady_clock::time_point processing_end_time;
        std::chrono::steady_clock::time_point loop_end_time;

        // Timing measurements
        double sensor_read_time_ms;
        double validation_time_ms;
        double processing_time_ms;
        double total_pipeline_latency_ms;
        double loop_delay_ms;
        double update_period_ms;
        double instantaneous_rate_hz;

        // Compliance flags
        bool rate_compliant;
        bool pipeline_latency_compliant;
        bool loop_delay_compliant;
        bool overall_compliant;

        // Sequence tracking
        uint64_t sequence_number;
        int consecutive_violations;
    };

    /**
     * @brief Sensor timing statistics per sensor
     */
    struct SensorTimingStatistics {
        std::string sensor_id;
        std::string sensor_type;

        // Rate statistics
        double current_rate_hz;
        double min_rate_hz;
        double max_rate_hz;
        double avg_rate_hz;
        double rate_std_dev;

        // Latency statistics
        double current_pipeline_latency_ms;
        double max_pipeline_latency_ms;
        double avg_pipeline_latency_ms;
        double latency_std_dev;

        // Loop delay statistics
        double current_loop_delay_ms;
        double max_loop_delay_ms;
        double avg_loop_delay_ms;

        // Jitter analysis
        double max_jitter_ms;
        double avg_jitter_ms;
        double jitter_std_dev;

        // Violation tracking
        int total_measurements;
        int rate_violations;
        int latency_violations;
        int loop_delay_violations;
        int consecutive_violations;
        double compliance_percentage;

        // Timing history
        std::chrono::steady_clock::time_point last_update_time;
        std::chrono::steady_clock::time_point monitoring_start_time;
        std::deque<SensorTimingMeasurement> recent_measurements;
    };

    /**
     * @brief Real-time sensor timing monitor
     */
    class RealTimeSensorMonitor {
    public:
        RealTimeSensorMonitor(const std::string& sensor_id, SensorTimingValidation* validator);
        ~RealTimeSensorMonitor();

        // Timing checkpoints
        void recordReadStart();
        void recordValidationStart();
        void recordProcessingEnd();
        void recordLoopEnd();

        // Get current measurement
        SensorTimingMeasurement getCurrentMeasurement() const;
        bool isTimingCompliant() const;

    private:
        std::string sensor_id_;
        SensorTimingValidation* validator_;
        std::chrono::steady_clock::time_point read_start_;
        std::chrono::steady_clock::time_point validation_start_;
        std::chrono::steady_clock::time_point processing_end_;
        std::chrono::steady_clock::time_point loop_end_;
        uint64_t sequence_number_;
    };

    /**
     * @brief System-wide sensor timing health
     */
    struct SystemSensorTimingHealth {
        bool overall_compliant;
        double system_min_rate_hz;
        double system_avg_rate_hz;
        double system_max_latency_ms;
        double system_avg_latency_ms;
        double system_max_loop_delay_ms;

        // Per-sensor compliance
        std::unordered_map<std::string, bool> sensor_compliance;
        std::unordered_map<std::string, SensorTimingStatistics> sensor_stats;

        // System-level violations
        int total_rate_violations;
        int total_latency_violations;
        int total_loop_delay_violations;
        int critical_timing_events;

        // Timing report
        std::chrono::system_clock::time_point last_update_time;
        double monitoring_duration_hours;
    };

    /**
     * @brief Timing violation event for logging and analysis
     */
    struct TimingViolationEvent {
        std::chrono::system_clock::time_point timestamp;
        std::string sensor_id;
        std::string violation_type;  // "rate", "latency", "loop_delay"
        double measured_value;
        double required_value;
        double violation_margin;
        int consecutive_count;
        bool critical;
        std::string details;
    };

public:
    static SensorTimingValidation& getInstance();

    /**
     * @brief Initialize sensor timing validation
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Register a sensor for timing validation
     * @param sensor_id Unique sensor identifier
     * @param sensor_type Type of sensor (airspeed, altitude, etc.)
     * @return Status code
     */
    StatusCode registerSensor(const std::string& sensor_id, const std::string& sensor_type);
    void unregisterSensor(const std::string& sensor_id);

    /**
     * @brief Create a real-time monitor for a sensor
     * @param sensor_id Sensor to monitor
     * @return Real-time monitor instance
     */
    std::unique_ptr<RealTimeSensorMonitor> createMonitor(const std::string& sensor_id);

    /**
     * @brief Record sensor timing measurement
     * @param measurement Complete timing measurement
     * @return Status code
     */
    StatusCode recordMeasurement(const SensorTimingMeasurement& measurement);

    /**
     * @brief Validate sensor update rate
     * @param sensor_id Sensor identifier
     * @param current_time Current timestamp
     * @return true if rate is compliant
     */
    bool validateUpdateRate(const std::string& sensor_id,
                           std::chrono::steady_clock::time_point current_time);

    /**
     * @brief Validate pipeline latency
     * @param sensor_id Sensor identifier
     * @param latency_ms Measured latency
     * @return true if latency is compliant
     */
    bool validatePipelineLatency(const std::string& sensor_id, double latency_ms);

    /**
     * @brief Validate loop delay
     * @param sensor_id Sensor identifier
     * @param loop_delay_ms Measured loop delay
     * @return true if delay is compliant
     */
    bool validateLoopDelay(const std::string& sensor_id, double loop_delay_ms);

    /**
     * @brief Enforce nominal 50Hz update rate with tolerance
     * @param sensor_id Sensor identifier
     * @return true if enforcement successful
     */
    bool enforceNominalUpdateRate(const std::string& sensor_id);

    /**
     * @brief Check if fault detection timing requirement is met
     * @param fault_detection_time_ms Time to detect fault
     * @return true if within 100ms requirement
     */
    bool validateFaultDetectionTiming(double fault_detection_time_ms);

    /**
     * @brief Get timing statistics for a sensor
     * @param sensor_id Sensor identifier
     * @return Timing statistics
     */
    SensorTimingStatistics getSensorStatistics(const std::string& sensor_id) const;

    /**
     * @brief Get system-wide timing health
     * @return System timing health status
     */
    SystemSensorTimingHealth getSystemHealth() const;

    /**
     * @brief Get recent timing violations
     * @param sensor_id Optional sensor filter
     * @param max_count Maximum violations to return
     * @return Vector of timing violations
     */
    std::vector<TimingViolationEvent> getRecentViolations(
        const std::string& sensor_id = "",
        size_t max_count = 100) const;

    /**
     * @brief Check if specific sensor timing is compliant
     * @param sensor_id Sensor identifier
     * @return true if all timing requirements met
     */
    bool isSensorCompliant(const std::string& sensor_id) const;

    /**
     * @brief Check if system timing is compliant
     * @return true if all sensors meet timing requirements
     */
    bool isSystemCompliant() const;

    uint32_t getCriticalTimingEventCount() const noexcept;

    bool isNominalUpdateRateSnapshot(const char* sensor_id) const noexcept;

    /**
     * @brief Enable/disable real-time monitoring
     * @param enable true to enable monitoring
     */
    void enableRealTimeMonitoring(bool enable);

    /**
     * @brief Set violation callback for critical timing events
     * @param callback Function to call on violation
     */
    void setViolationCallback(std::function<void(const TimingViolationEvent&)> callback);

    /**
     * @brief Generate DO-178C timing compliance report
     * @param filename Output report filename
     * @return true if report generated successfully
     */
    bool generateComplianceReport(const std::string& filename) const;

    /**
     * @brief Export timing data for analysis
     * @param filename Output data filename
     * @param sensor_id Optional sensor filter
     * @return true if export successful
     */
    bool exportTimingData(const std::string& filename,
                         const std::string& sensor_id = "") const;

    /**
     * @brief Reset timing statistics
     * @param sensor_id Optional sensor filter, empty for all
     */
    void resetStatistics(const std::string& sensor_id = "");

    /**
     * @brief Get timing requirement margins
     * @param sensor_id Sensor identifier
     * @return Map of requirement name to margin percentage
     */
    std::unordered_map<std::string, double> getTimingMargins(const std::string& sensor_id) const;

private:
    SensorTimingValidation();
    ~SensorTimingValidation() = default;
    SensorTimingValidation(const SensorTimingValidation&) = delete;
    SensorTimingValidation& operator=(const SensorTimingValidation&) = delete;

    /**
     * @brief Update sensor statistics with new measurement
     */
    void updateStatistics(const std::string& sensor_id,
                         const SensorTimingMeasurement& measurement);

    /**
     * @brief Check for timing violations and record events
     */
    void checkViolations(const std::string& sensor_id,
                        const SensorTimingMeasurement& measurement);

    /**
     * @brief Record timing violation event
     */
    void recordViolation(const TimingViolationEvent& event);

    /**
     * @brief Calculate timing jitter
     */
    double calculateJitter(const std::string& sensor_id, double current_period_ms);

    /**
     * @brief Cleanup old measurements and violations
     */
    void cleanupOldData();

    /**
     * @brief Calculate standard deviation
     */
    double calculateStdDev(const std::vector<double>& values, double mean);

    bool isSensorCompliantUnlocked(const std::string& sensor_id) const;
    void refreshControlTimingSnapshotUnlocked() noexcept;

    // Data storage
    mutable std::mutex mutex_;
    std::unordered_map<std::string, SensorTimingStatistics> sensor_stats_;
    std::deque<TimingViolationEvent> violation_history_;
    std::atomic<bool> system_compliant_snapshot_{true};
    std::atomic<bool> air_data_nominal_snapshot_{false};
    std::atomic<bool> inertial_nominal_snapshot_{false};
    std::atomic<uint32_t> critical_timing_event_count_snapshot_{0};

    // Configuration
    std::atomic<bool> real_time_monitoring_enabled_;
    std::atomic<bool> initialized_;
    std::function<void(const TimingViolationEvent&)> violation_callback_;

    // Sequence tracking
    std::atomic<uint64_t> global_sequence_number_;

    // System start time
    std::chrono::steady_clock::time_point system_start_time_;

    // Integration with main timing validation
    TimingValidation& main_timing_validator_;
};

// Convenience macros for sensor timing validation
#define SENSOR_TIMING_MONITOR(sensor_id) \
    auto _sensor_monitor = SensorTimingValidation::getInstance().createMonitor(sensor_id)

#define RECORD_SENSOR_READ_START() \
    if (_sensor_monitor) _sensor_monitor->recordReadStart()

#define RECORD_SENSOR_VALIDATION_START() \
    if (_sensor_monitor) _sensor_monitor->recordValidationStart()

#define RECORD_SENSOR_PROCESSING_END() \
    if (_sensor_monitor) _sensor_monitor->recordProcessingEnd()

#define RECORD_SENSOR_LOOP_END() \
    if (_sensor_monitor) _sensor_monitor->recordLoopEnd()

#define VALIDATE_SENSOR_UPDATE_RATE(sensor_id, current_time) \
    SensorTimingValidation::getInstance().validateUpdateRate(sensor_id, current_time)

#define VALIDATE_SENSOR_PIPELINE_LATENCY(sensor_id, latency_ms) \
    SensorTimingValidation::getInstance().validatePipelineLatency(sensor_id, latency_ms)

#define VALIDATE_SENSOR_LOOP_DELAY(sensor_id, delay_ms) \
    SensorTimingValidation::getInstance().validateLoopDelay(sensor_id, delay_ms)

#define ENFORCE_50HZ_SENSOR_RATE(sensor_id) \
    SensorTimingValidation::getInstance().enforceNominalUpdateRate(sensor_id)

} // namespace ap

#endif // SENSOR_TIMING_VALIDATION_H
