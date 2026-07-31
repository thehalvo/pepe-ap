#ifndef SENSOR_PIPELINE_LATENCY_H
#define SENSOR_PIPELINE_LATENCY_H

#include "ap_types.h"
#include "sensor_interface.h"
#include "certification.h"
#include <chrono>
#include <memory>
#include <vector>
#include <unordered_map>
#include <atomic>
#include <mutex>
#include <deque>

namespace ap {

/**
 * @brief Sensor Pipeline Latency Measurement System
 * 
 * Provides comprehensive end-to-end latency tracking from sensor reading
 * to fused data availability. Critical for meeting DO-178C timing requirements
 * and ensuring control loop stability.
 * 
 * Per Section 3.2 requirements:
 * - End-to-end sensor pipeline latency must be < 50 ms in normal operation
 * - Fault detection must occur within 100 ms (Section 3.3.1)
 * 
 * DAL: A (catastrophic failure condition)
 */
class SensorPipelineLatency {
public:
    /**
     * @brief Latency measurement points in the pipeline
     */
    enum class MeasurementPoint {
        SENSOR_HARDWARE_READ,        // Raw sensor hardware read
        DRIVER_PROCESSING,          // Driver level processing
        HAL_INTERFACE,             // Hardware abstraction layer
        DATA_VALIDATION,           // Input validation and range checking
        FAULT_DETECTION,           // Fault detection algorithms
        REDUNDANCY_VOTING,         // Redundancy management and voting
        DATA_FUSION,              // Kalman filter or other fusion
        OUTPUT_FORMATTING,         // Final data formatting
        INTERFACE_DELIVERY,        // Delivery to consumer interface
        TOTAL_END_TO_END          // Total pipeline latency
    };
    
    /**
     * @brief Latency statistics for a measurement point
     */
    struct LatencyStatistics {
        double current_latency_ms;          // Most recent measurement
        double min_latency_ms;              // Minimum observed
        double max_latency_ms;              // Maximum observed (WCET indicator)
        double avg_latency_ms;              // Running average
        double std_dev_ms;                  // Standard deviation
        double percentile_95_ms;            // 95th percentile
        double percentile_99_ms;            // 99th percentile
        uint64_t sample_count;              // Number of measurements
        std::chrono::steady_clock::time_point last_update;
        bool meets_requirements;            // True if within spec
        
        LatencyStatistics() : 
            current_latency_ms(0.0), min_latency_ms(999999.0), 
            max_latency_ms(0.0), avg_latency_ms(0.0), std_dev_ms(0.0),
            percentile_95_ms(0.0), percentile_99_ms(0.0), 
            sample_count(0), meets_requirements(true) {}
    };
    
    /**
     * @brief Pipeline stage timing breakdown
     */
    struct PipelineBreakdown {
        std::string sensor_type;
        std::unordered_map<MeasurementPoint, double> stage_latencies_ms;
        double total_latency_ms;
        std::chrono::steady_clock::time_point measurement_time;
        bool critical_path;                 // True if on critical timing path
        std::vector<std::string> bottlenecks; // Identified bottleneck stages
    };
    
    /**
     * @brief Latency alert configuration
     */
    struct LatencyAlertConfig {
        double warning_threshold_ms;        // Trigger warning
        double error_threshold_ms;          // Trigger error
        double critical_threshold_ms;       // Critical violation
        bool enable_realtime_alerts;        // Real-time notifications
        int consecutive_violations_for_alert; // Violations before alert
        
        LatencyAlertConfig() : 
            warning_threshold_ms(40.0),     // 80% of 50ms requirement
            error_threshold_ms(50.0),       // 100% of requirement
            critical_threshold_ms(60.0),    // 120% - system degradation
            enable_realtime_alerts(true),
            consecutive_violations_for_alert(3) {}
    };
    
    /**
     * @brief Latency violation event
     */
    struct LatencyViolation {
        std::string sensor_id;
        MeasurementPoint measurement_point;
        double measured_latency_ms;
        double threshold_ms;
        std::string violation_type;        // "warning", "error", "critical"
        std::chrono::steady_clock::time_point violation_time;
        std::string probable_cause;
        std::string recommended_action;
    };
    
    SensorPipelineLatency();
    ~SensorPipelineLatency();
    
    /**
     * @brief Initialize latency measurement system
     * @param sensor_interface Sensor interface to monitor
     * @param config Alert configuration
     * @return Status code
     */
    StatusCode initialize(std::shared_ptr<SensorInterface> sensor_interface,
                         const LatencyAlertConfig& config);
    
    /**
     * @brief Start latency measurement for a sensor
     * @param sensor_id Unique sensor identifier
     * @param point Measurement point in pipeline
     * @return Measurement token for pairing with stopMeasurement
     */
    uint64_t startMeasurement(const std::string& sensor_id, 
                             MeasurementPoint point);
    
    /**
     * @brief Stop latency measurement
     * @param token Token from startMeasurement
     * @param sensor_id Sensor identifier (for validation)
     * @param point Measurement point (for validation)
     * @return Measured latency in milliseconds
     */
    double stopMeasurement(uint64_t token, const std::string& sensor_id,
                          MeasurementPoint point);
    
    /**
     * @brief Record instantaneous latency (for external measurements)
     * @param sensor_id Sensor identifier
     * @param point Measurement point
     * @param latency_ms Measured latency
     */
    void recordLatency(const std::string& sensor_id, 
                      MeasurementPoint point, 
                      double latency_ms);
    
    /**
     * @brief Get latency statistics for a sensor
     * @param sensor_id Sensor identifier
     * @param point Specific point or TOTAL_END_TO_END
     * @return Current statistics
     */
    LatencyStatistics getLatencyStatistics(const std::string& sensor_id,
                                          MeasurementPoint point) const;
    
    /**
     * @brief Get complete pipeline breakdown
     * @param sensor_id Sensor identifier
     * @return Detailed timing breakdown
     */
    PipelineBreakdown getPipelineBreakdown(const std::string& sensor_id) const;
    
    /**
     * @brief Get all sensors exceeding latency requirements
     * @return Map of sensor IDs to violation details
     */
    std::unordered_map<std::string, std::vector<LatencyViolation>> 
    getLatencyViolations() const;
    
    /**
     * @brief Check if system meets timing requirements
     * @return True if all sensors meet requirements
     */
    bool meetsTimingRequirements() const;
    
    /**
     * @brief Get worst-case execution time analysis
     * @return Map of measurement points to WCET estimates
     */
    std::unordered_map<MeasurementPoint, double> getWCETAnalysis() const;
    
    /**
     * @brief Enable/disable latency tracing
     * @param enable True to enable detailed tracing
     */
    void setLatencyTracingEnabled(bool enable);
    
    /**
     * @brief Set callback for latency violations
     * @param callback Function called on violations
     */
    void setViolationCallback(
        std::function<void(const LatencyViolation&)> callback);
    
    /**
     * @brief Generate latency report for certification
     * @return Formatted report string
     */
    std::string generateLatencyReport() const;
    
    /**
     * @brief Reset latency statistics
     * @param sensor_id Specific sensor or empty for all
     */
    void resetStatistics(const std::string& sensor_id = "");
    
    /**
     * @brief Get timing margin analysis
     * @return Percentage of timing budget used (0-100%)
     */
    double getTimingMargin() const;

    /**
     * @brief Convert measurement point to string name
     * @param point The measurement point enum value
     * @return String representation of the measurement point
     */
    std::string getMeasurementPointName(MeasurementPoint point) const;

private:
    /**
     * @brief Active measurement tracking
     */
    struct ActiveMeasurement {
        uint64_t token;
        std::string sensor_id;
        MeasurementPoint point;
        std::chrono::steady_clock::time_point start_time;
    };
    
    /**
     * @brief Update statistics with new measurement
     */
    void updateStatistics(const std::string& sensor_id, 
                         MeasurementPoint point,
                         double latency_ms);
    
    /**
     * @brief Check for timing violations
     */
    void checkForViolations(const std::string& sensor_id,
                           MeasurementPoint point,
                           double latency_ms);
    
    /**
     * @brief Calculate percentiles from history
     */
    void updatePercentiles(const std::string& sensor_id,
                          MeasurementPoint point);
    
    /**
     * @brief Identify pipeline bottlenecks
     */
    std::vector<std::string> identifyBottlenecks(
        const std::unordered_map<MeasurementPoint, double>& stage_latencies) const;
    
    /**
     * @brief Generate measurement token
     */
    uint64_t generateToken();
    
    // Sensor interface reference
    std::shared_ptr<SensorInterface> sensor_interface_;
    
    // Configuration
    LatencyAlertConfig config_;
    
    // Statistics storage: sensor_id -> measurement_point -> statistics
    std::unordered_map<std::string, 
                      std::unordered_map<MeasurementPoint, LatencyStatistics>> 
    latency_statistics_;
    
    // Latency history for percentile calculation
    std::unordered_map<std::string,
                      std::unordered_map<MeasurementPoint, std::deque<double>>>
    latency_history_;
    
    // Active measurements
    std::unordered_map<uint64_t, ActiveMeasurement> active_measurements_;
    
    // Violation tracking
    std::unordered_map<std::string, std::vector<LatencyViolation>> violations_;
    std::unordered_map<std::string, int> consecutive_violations_;
    
    // Callbacks
    std::function<void(const LatencyViolation&)> violation_callback_;
    
    // State
    std::atomic<bool> tracing_enabled_;
    std::atomic<uint64_t> next_token_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Constants
    static constexpr size_t MAX_HISTORY_SIZE = 1000;
    static constexpr double LATENCY_REQUIREMENT_MS = 50.0; // Per Section 3.2
    static constexpr double FAULT_DETECTION_REQUIREMENT_MS = 100.0; // Per Section 3.3.1
};

/**
 * @brief RAII helper for latency measurement
 */
class ScopedLatencyMeasurement {
public:
    ScopedLatencyMeasurement(SensorPipelineLatency& latency_tracker,
                           const std::string& sensor_id,
                           SensorPipelineLatency::MeasurementPoint point)
        : latency_tracker_(latency_tracker),
          sensor_id_(sensor_id),
          point_(point),
          token_(0) {
        token_ = latency_tracker_.startMeasurement(sensor_id_, point_);
    }
    
    ~ScopedLatencyMeasurement() {
        if (token_ != 0) {
            latency_tracker_.stopMeasurement(token_, sensor_id_, point_);
        }
    }
    
    // Disable copy
    ScopedLatencyMeasurement(const ScopedLatencyMeasurement&) = delete;
    ScopedLatencyMeasurement& operator=(const ScopedLatencyMeasurement&) = delete;
    
private:
    SensorPipelineLatency& latency_tracker_;
    std::string sensor_id_;
    SensorPipelineLatency::MeasurementPoint point_;
    uint64_t token_;
};

// Macro for easy latency measurement
#define MEASURE_LATENCY(tracker, sensor_id, point) \
    ScopedLatencyMeasurement _latency_##point(tracker, sensor_id, \
                                             SensorPipelineLatency::MeasurementPoint::point)

} // namespace ap

#endif // SENSOR_PIPELINE_LATENCY_H