#ifndef VNAV_PERFORMANCE_MONITOR_H
#define VNAV_PERFORMANCE_MONITOR_H

#include "ap_types.h"
#include "vnav_path_following.h"
#include "vnav_autopilot_integration.h"
#include <atomic>
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief VNAV performance metric types
 */
enum class VNAVMetricType : uint8_t {
    PATH_COMPUTATION_TIME = 0,
    VERTICAL_TRACKING_ERROR = 1,
    CONSTRAINT_COMPLIANCE = 2,
    TOD_PREDICTION_ACCURACY = 3,
    ENERGY_MANAGEMENT = 4,
    MODE_TRANSITION_TIME = 5,
    COMMAND_SMOOTHNESS = 6,
    CPU_UTILIZATION = 7
};

/**
 * @brief VNAV performance sample
 */
struct VNAVPerformanceSample {
    VNAVMetricType metric_type;
    double value;
    std::chrono::steady_clock::time_point timestamp;
    std::string context;
    bool within_limits;
};

/**
 * @brief VNAV performance statistics
 */
struct VNAVPerformanceStats {
    double mean;
    double std_deviation;
    double min_value;
    double max_value;
    double p95_value;      // 95th percentile
    double p99_value;      // 99th percentile
    size_t sample_count;
    double compliance_rate; // Percentage within limits
};

/**
 * @brief VNAV certification requirements
 */
struct VNAVCertificationRequirements {
    // Performance requirements
    static constexpr double MAX_PATH_COMPUTATION_TIME_MS = 200.0;
    static constexpr double MAX_VERTICAL_TRACKING_ERROR_FT = 50.0;
    static constexpr double MIN_CONSTRAINT_COMPLIANCE_RATE = 0.99;
    static constexpr double MAX_TOD_PREDICTION_ERROR_NM = 2.0;
    static constexpr double MAX_MODE_TRANSITION_TIME_MS = 1000.0;
    static constexpr double MAX_CPU_UTILIZATION_PERCENT = 70.0;
    
    // Timing requirements
    static constexpr auto MAX_GUIDANCE_UPDATE_PERIOD = std::chrono::milliseconds(100);
    static constexpr auto MAX_MONITORING_LATENCY = std::chrono::milliseconds(50);
    
    // Safety margins
    static constexpr double VERTICAL_DEVIATION_WARNING_FT = 100.0;
    static constexpr double VERTICAL_DEVIATION_ALERT_FT = 200.0;
    static constexpr double PATH_ANGLE_LIMIT_DEG = 6.0;
};

/**
 * @brief VNAV certification test result
 */
struct VNAVCertificationTestResult {
    std::string test_id;
    std::string test_description;
    bool passed;
    std::string failure_reason;
    std::map<std::string, double> measured_values;
    std::map<std::string, double> required_values;
    std::chrono::steady_clock::time_point test_time;
    std::string evidence_file_path;
};

/**
 * @brief VNAV Performance Monitoring System
 * 
 * Provides comprehensive performance monitoring and certification evidence
 * generation for VNAV path following system per DO-178C DAL B requirements.
 * 
 * Key Features:
 * - Real-time performance metric collection
 * - Statistical analysis of performance data
 * - Certification requirement validation
 * - Performance trend analysis
 * - Anomaly detection and alerting
 * - Evidence generation for DO-178C compliance
 * 
 * Monitored Metrics:
 * - Path computation timing
 * - Vertical tracking accuracy
 * - Constraint satisfaction rates
 * - TOD prediction accuracy
 * - Energy management effectiveness
 * - Mode transition performance
 * - Command smoothness
 * - Resource utilization
 * 
 * DAL: B (hazardous failure condition)
 */
class VNAVPerformanceMonitor {
public:
    /**
     * @brief Constructor
     * @param vnav_system VNAV path following system to monitor
     * @param vnav_integration VNAV autopilot integration to monitor
     */
    VNAVPerformanceMonitor(
        std::shared_ptr<VNAVPathFollowing> vnav_system,
        std::shared_ptr<VNAVAutopilotIntegration> vnav_integration);
    
    ~VNAVPerformanceMonitor();
    
    /**
     * @brief Initialize performance monitoring
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Record performance sample
     * @param metric_type Type of metric
     * @param value Metric value
     * @param context Additional context
     * @return Status code
     */
    StatusCode recordSample(
        VNAVMetricType metric_type,
        double value,
        const std::string& context = "");
    
    /**
     * @brief Update monitoring cycle
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode updateMonitoring(const AircraftState& state);
    
    /**
     * @brief Get performance statistics
     * @param metric_type Type of metric
     * @param time_window Time window for analysis (0 = all data)
     * @return Performance statistics
     */
    VNAVPerformanceStats getStatistics(
        VNAVMetricType metric_type,
        std::chrono::seconds time_window = std::chrono::seconds(0)) const;
    
    /**
     * @brief Check certification compliance
     * @return Map of requirement to compliance status
     */
    std::map<std::string, bool> checkCertificationCompliance() const;
    
    /**
     * @brief Run certification test
     * @param test_id Test identifier
     * @param state Current aircraft state
     * @return Test result
     */
    VNAVCertificationTestResult runCertificationTest(
        const std::string& test_id,
        const AircraftState& state);
    
    /**
     * @brief Generate performance report
     * @param output_path Path for report file
     * @return Status code
     */
    StatusCode generatePerformanceReport(const std::string& output_path) const;
    
    /**
     * @brief Generate certification evidence package
     * @param output_dir Output directory for evidence files
     * @return Status code
     */
    StatusCode generateCertificationEvidence(const std::string& output_dir) const;
    
    /**
     * @brief Get performance trending data
     * @param metric_type Type of metric
     * @param sample_count Number of recent samples
     * @return Vector of performance samples
     */
    std::vector<VNAVPerformanceSample> getTrendingData(
        VNAVMetricType metric_type,
        size_t sample_count = 100) const;
    
    /**
     * @brief Check for performance anomalies
     * @return Vector of detected anomalies
     */
    std::vector<std::string> detectAnomalies() const;
    
    /**
     * @brief Get real-time performance metrics
     * @return Map of metric names to current values
     */
    std::map<std::string, double> getRealTimeMetrics() const;
    
    /**
     * @brief Set performance alert threshold
     * @param metric_type Type of metric
     * @param threshold Threshold value
     * @param alert_above True to alert when above threshold
     * @return Status code
     */
    StatusCode setAlertThreshold(
        VNAVMetricType metric_type,
        double threshold,
        bool alert_above = true);
    
    /**
     * @brief Clear performance history
     * @param metric_type Type of metric (nullopt = all)
     * @return Status code
     */
    StatusCode clearHistory(
        std::optional<VNAVMetricType> metric_type = std::nullopt);
    
    /**
     * @brief Get performance health score
     * @return Health score (0-100)
     */
    double getHealthScore() const;
    
    /**
     * @brief Export performance data
     * @param output_path Path for export file
     * @param format Export format (csv, json)
     * @return Status code
     */
    StatusCode exportData(
        const std::string& output_path,
        const std::string& format = "csv") const;

private:
    /**
     * @brief Monitor path computation performance
     * @return Status code
     */
    StatusCode monitorPathComputation();
    
    /**
     * @brief Monitor vertical tracking performance
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode monitorVerticalTracking(const AircraftState& state);
    
    /**
     * @brief Monitor constraint compliance
     * @return Status code
     */
    StatusCode monitorConstraintCompliance();
    
    /**
     * @brief Monitor TOD prediction accuracy
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode monitorTODPrediction(const AircraftState& state);
    
    /**
     * @brief Monitor energy management
     * @return Status code
     */
    StatusCode monitorEnergyManagement();
    
    /**
     * @brief Monitor mode transitions
     * @return Status code
     */
    StatusCode monitorModeTransitions();
    
    /**
     * @brief Monitor command smoothness
     * @return Status code
     */
    StatusCode monitorCommandSmoothness();
    
    /**
     * @brief Monitor resource utilization
     * @return Status code
     */
    StatusCode monitorResourceUtilization();
    
    /**
     * @brief Calculate statistics for samples
     * @param samples Vector of samples
     * @return Calculated statistics
     */
    VNAVPerformanceStats calculateStatistics(
        const std::vector<VNAVPerformanceSample>& samples) const;
    
    /**
     * @brief Check if value is within limits
     * @param metric_type Type of metric
     * @param value Value to check
     * @return True if within limits
     */
    bool isWithinLimits(VNAVMetricType metric_type, double value) const;
    
    /**
     * @brief Get metric name
     * @param metric_type Type of metric
     * @return Human-readable metric name
     */
    std::string getMetricName(VNAVMetricType metric_type) const;
    
    /**
     * @brief Log performance event
     * @param event Event description
     * @param details Event details
     */
    void logPerformanceEvent(
        const std::string& event,
        const std::string& details);
    
    /**
     * @brief Check and trigger alerts
     * @param metric_type Type of metric
     * @param value Current value
     */
    void checkAlerts(VNAVMetricType metric_type, double value);
    
    // System components
    std::shared_ptr<VNAVPathFollowing> vnav_system_;
    std::shared_ptr<VNAVAutopilotIntegration> vnav_integration_;
    
    // Performance data storage
    std::map<VNAVMetricType, std::deque<VNAVPerformanceSample>> performance_data_;
    size_t max_samples_per_metric_{10000};
    
    // Alert thresholds
    struct AlertThreshold {
        double value;
        bool alert_above;
        bool active;
    };
    std::map<VNAVMetricType, AlertThreshold> alert_thresholds_;
    
    // Certification test results
    std::vector<VNAVCertificationTestResult> certification_results_;
    
    // State tracking
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point monitoring_start_time_;
    std::atomic<bool> monitoring_active_{false};
    
    // Performance tracking
    double last_vertical_deviation_{0.0};
    double last_command_pitch_{0.0};
    std::optional<double> predicted_tod_distance_;
    std::chrono::steady_clock::time_point last_mode_change_time_;
    
    // Certification logging
    std::vector<std::string> performance_log_;
    
    // Thread safety
    mutable std::mutex data_mutex_;
    mutable std::mutex log_mutex_;
};

} // namespace ap

#endif // VNAV_PERFORMANCE_MONITOR_H