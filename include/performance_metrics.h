#ifndef PERFORMANCE_METRICS_H
#define PERFORMANCE_METRICS_H

#include "ap_types.h"
#include "error_management.h"
#include <array>
#include <atomic>
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief Types of metrics to be monitored
 */
enum class MetricType {
    EXECUTION_TIME,            // Execution time of a component's cycle
    CPU_UTILIZATION,           // CPU utilization percentage
    LATENCY,                   // End-to-end latency from input to output
    TRACKING_ACCURACY,         // Tracking accuracy for a specified parameter
    THROUGHPUT,                // Operations per second
    MEMORY_USAGE,              // Memory usage
    ITERATION_COUNT,           // Number of iterations or cycles executed
    ERROR_COUNT,               // Number of errors or exceptions
    TARGET_VALUE,              // Target value for control laws
    ACTUAL_VALUE,              // Actual value measured
    COMPLIANCE_STATUS,         // Compliance status (0 = non-compliant, 1 = compliant)
    COUNT,                     // Generic count metric
    TEST_DURATION              // Duration of a test execution
};

/**
 * @brief Units for metrics
 */
enum class MetricUnit {
    MILLISECONDS,              // Time in milliseconds
    MICROSECONDS,              // Time in microseconds
    PERCENTAGE,                // Percentage (0-100)
    BYTES,                     // Size in bytes
    KILOBYTES,                 // Size in kilobytes
    MEGABYTES,                 // Size in megabytes
    HERTZ,                     // Frequency in Hz
    COUNT,                     // Count (unitless)
    FEET,                      // Distance in feet
    DEGREES,                   // Angle in degrees
    BOOLEAN                    // Boolean value (0 or 1)
};

/**
 * @brief Threshold type for metric monitoring
 */
enum class ThresholdType {
    MAXIMUM,                   // Alert when value exceeds threshold
    MINIMUM,                   // Alert when value falls below threshold
    AVERAGE,                   // Alert when average exceeds threshold
    VARIANCE                   // Alert when variance exceeds threshold
};

/**
 * @brief Metric data point with timestamp
 */
struct MetricDataPoint {
    TimePoint timestamp;       // Data timestamp
    double value;              // Metric value
    MetricType type;           // Type of metric
    MetricUnit unit;           // Unit of measurement
    std::string component;     // Source component
    std::string operation;     // Associated operation or function
};

/**
 * @brief Threshold configuration for metrics monitoring
 */
struct MetricThreshold {
    MetricType type;           // Metric type
    ThresholdType threshold_type; // Threshold type
    double value;              // Threshold value
    ErrorSeverity severity;    // Severity level when threshold is breached
    std::string message;       // Message to log when threshold is breached
};

/**
 * @brief Statistical metrics calculator
 */
class MetricsStatistics {
public:
    MetricsStatistics(size_t max_samples = 100);
    MetricsStatistics(MetricsStatistics&& other) noexcept;
    MetricsStatistics& operator=(MetricsStatistics&& other) noexcept;
    MetricsStatistics(const MetricsStatistics&) = delete;
    MetricsStatistics& operator=(const MetricsStatistics&) = delete;

    /**
     * @brief Add a data point to the statistics
     * @param value New value to add
     */
    void addSample(double value);
    
    /**
     * @brief Get the current average
     * @return Current average value
     */
    double getAverage() const;
    
    /**
     * @brief Get the minimum value
     * @return Minimum value observed
     */
    double getMinimum() const;
    
    /**
     * @brief Get the maximum value
     * @return Maximum value observed
     */
    double getMaximum() const;
    
    /**
     * @brief Get the standard deviation
     * @return Standard deviation of values
     */
    double getStandardDeviation() const;
    
    /**
     * @brief Get the 95th percentile value
     * @return 95th percentile value
     */
    double get95thPercentile() const;
    
    /**
     * @brief Get all samples
     * @return Vector of all samples
     */
    std::vector<double> getSamples() const;
    
    /**
     * @brief Get number of samples
     * @return Number of samples collected
     */
    size_t getSampleCount() const;
    
    /**
     * @brief Reset all statistics
     */
    void reset();
    
private:
    std::deque<double> samples_;
    size_t max_samples_;
    double sum_;
    double min_;
    double max_;
    mutable std::mutex mutex_;
};

/**
 * @brief Interface for a performance monitor
 */
class PerformanceMonitor {
public:
    virtual ~PerformanceMonitor() = default;
    
    /**
     * @brief Initialize the monitor
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Start monitoring a specific operation or function
     * @param operation_name Name of the operation or function
     * @param component_name Name of the component being monitored
     * @return Unique operation ID for stopping the timer
     */
    virtual int startOperation(const std::string& operation_name, 
                               const std::string& component_name) = 0;
    
    /**
     * @brief Stop monitoring an operation and record metrics
     * @param operation_id Operation ID returned from startOperation
     * @return Status code indicating success or failure
     */
    virtual StatusCode stopOperation(int operation_id) = 0;
    
    /**
     * @brief Record a specific metric
     * @param type Metric type
     * @param value Metric value
     * @param unit Metric unit
     * @param component_name Component name
     * @param operation_name Operation name
     * @return Status code indicating success or failure
     */
    virtual StatusCode recordMetric(MetricType type, 
                                   double value, 
                                   MetricUnit unit,
                                   const std::string& component_name,
                                   const std::string& operation_name = "") = 0;
    
    /**
     * @brief Check if any thresholds have been exceeded
     * @return Status code indicating success or threshold breach
     */
    virtual StatusCode checkThresholds() = 0;
    
    /**
     * @brief Add a threshold to monitor
     * @param threshold Threshold configuration
     * @param component_name Component name to monitor
     * @param operation_name Operation name to monitor (optional)
     * @return Status code indicating success or failure
     */
    virtual StatusCode addThreshold(const MetricThreshold& threshold,
                                   const std::string& component_name,
                                   const std::string& operation_name = "") = 0;
    
    /**
     * @brief Get statistics for a specific metric
     * @param type Metric type
     * @param component_name Component name
     * @param operation_name Operation name (optional)
     * @return Pointer to the statistics object, or nullptr if not found
     */
    virtual const MetricsStatistics* getStatistics(MetricType type,
                                                  const std::string& component_name,
                                                  const std::string& operation_name = "") const = 0;
};

/**
 * @brief Implementation of a performance monitor
 */
class PerformanceMonitorImpl : public PerformanceMonitor {
public:
    PerformanceMonitorImpl();
    ~PerformanceMonitorImpl() override = default;
    
    /**
     * @brief Initialize the monitor
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Start monitoring a specific operation or function
     * @param operation_name Name of the operation or function
     * @param component_name Name of the component being monitored
     * @return Unique operation ID for stopping the timer
     */
    int startOperation(const std::string& operation_name, 
                        const std::string& component_name) override;
    
    /**
     * @brief Stop monitoring an operation and record metrics
     * @param operation_id Operation ID returned from startOperation
     * @return Status code indicating success or failure
     */
    StatusCode stopOperation(int operation_id) override;
    
    /**
     * @brief Record a specific metric
     * @param type Metric type
     * @param value Metric value
     * @param unit Metric unit
     * @param component_name Component name
     * @param operation_name Operation name
     * @return Status code indicating success or failure
     */
    StatusCode recordMetric(MetricType type, 
                            double value, 
                            MetricUnit unit,
                            const std::string& component_name,
                            const std::string& operation_name = "") override;
    
    /**
     * @brief Check if any thresholds have been exceeded
     * @return Status code indicating success or threshold breach
     */
    StatusCode checkThresholds() override;
    
    /**
     * @brief Add a threshold to monitor
     * @param threshold Threshold configuration
     * @param component_name Component name to monitor
     * @param operation_name Operation name to monitor (optional)
     * @return Status code indicating success or failure
     */
    StatusCode addThreshold(const MetricThreshold& threshold,
                           const std::string& component_name,
                           const std::string& operation_name = "") override;
    
    /**
     * @brief Get statistics for a specific metric
     * @param type Metric type
     * @param component_name Component name
     * @param operation_name Operation name (optional)
     * @return Pointer to the statistics object, or nullptr if not found
     */
    const MetricsStatistics* getStatistics(MetricType type,
                                          const std::string& component_name,
                                          const std::string& operation_name = "") const override;
    
    /**
     * @brief Get all recorded metric data points
     * @param max_points Maximum number of points to retrieve
     * @return Vector of metric data points
     */
    std::vector<MetricDataPoint> getMetricHistory(size_t max_points = 1000) const;
    
    /**
     * @brief Get metrics for a specific component
     * @param component_name Component name
     * @param max_points Maximum number of points to retrieve
     * @return Vector of metric data points
     */
    std::vector<MetricDataPoint> getComponentMetrics(
        const std::string& component_name, 
        size_t max_points = 1000) const;
    
    /**
     * @brief Reset all metrics
     */
    void reset();
    
private:
    struct OperationInfo {
        std::string name;
        std::string component;
        TimePoint start_time;
    };
    
    struct MetricKey {
        MetricType type;
        std::string component;
        std::string operation;
        
        bool operator==(const MetricKey& other) const {
            return type == other.type && 
                   component == other.component && 
                   operation == other.operation;
        }
    };
    
    struct MetricKeyHash {
        std::size_t operator()(const MetricKey& k) const {
            return std::hash<int>()(static_cast<int>(k.type)) ^ 
                   std::hash<std::string>()(k.component) ^ 
                   std::hash<std::string>()(k.operation);
        }
    };
    
    struct ThresholdInfo {
        MetricThreshold threshold;
        std::string component;
        std::string operation;
    };
    
    std::unordered_map<MetricKey, MetricsStatistics, MetricKeyHash> statistics_;
    std::vector<MetricDataPoint> metric_history_;
    std::unordered_map<int, OperationInfo> active_operations_;
    std::vector<ThresholdInfo> thresholds_;
    
    std::atomic<int> next_operation_id_;
    size_t max_history_size_;
    
    mutable std::mutex mutex_;
    mutable std::mutex operations_mutex_;
};

/**
 * @brief Execution tracker for timing critical sections
 * 
 * Used to track execution time of specific code sections to ensure
 * real-time constraints are met.
 */
class ExecutionTracker {
public:
    /**
     * @brief Constructor
     * @param monitor Performance monitor to use
     * @param operation_name Name of the operation or function
     * @param component_name Name of the component being monitored
     */
    ExecutionTracker(PerformanceMonitor& monitor, 
                     const std::string& operation_name,
                     const std::string& component_name);
    
    /**
     * @brief Destructor - automatically stops timing on scope exit
     */
    ~ExecutionTracker();
    
    /**
     * @brief Record an additional metric during this operation
     * @param type Metric type
     * @param value Metric value
     * @param unit Metric unit
     */
    void recordMetric(MetricType type, double value, MetricUnit unit);
    
private:
    PerformanceMonitor& monitor_;
    int operation_id_;
    std::string component_name_;
};

/**
 * @brief Performance metrics manager class
 * 
 * Singleton class that manages system-wide performance metrics
 * 
 * DAL: E (no safety effect)
 */
class PerformanceMetricsManager {
public:
    /**
     * @brief Get the singleton instance of the metrics manager
     * @return Reference to the metrics manager instance
     */
    static PerformanceMetricsManager& getInstance();
    
    /**
     * @brief Initialize the metrics manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Get the main performance monitor
     * @return Reference to the performance monitor
     */
    PerformanceMonitor& getMonitor();
    
    /**
     * @brief Create a new execution tracker for a specific operation
     * @param operation_name Name of the operation to track
     * @param component_name Name of the component being monitored
     * @return Unique pointer to the execution tracker
     */
    std::unique_ptr<ExecutionTracker> trackExecution(
        const std::string& operation_name,
        const std::string& component_name);
    
    /**
     * @brief Define a standard set of thresholds for FCC performance monitoring
     * @return Status code indicating success or failure
     */
    StatusCode defineStandardFCCThresholds();
    
    /**
     * @brief Generate a performance report
     * @return Formatted performance report as a string
     */
    std::string generateReport() const;
    
    /**
     * @brief Export metrics data to a file
     * @param file_path Output file path
     * @return Status code indicating success or failure
     */
    StatusCode exportMetrics(const std::string& file_path) const;
    
    /**
     * @brief Check if metrics collection is enabled
     * @return true if enabled, false if disabled
     */
    bool isEnabled() const;
    
    /**
     * @brief Enable or disable metrics collection
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);
    
private:
    // Private constructor for singleton
    PerformanceMetricsManager();
    ~PerformanceMetricsManager() = default;
    PerformanceMetricsManager(const PerformanceMetricsManager&) = delete;
    PerformanceMetricsManager& operator=(const PerformanceMetricsManager&) = delete;
    
    std::unique_ptr<PerformanceMonitorImpl> monitor_;
    bool enabled_ = true;
    mutable std::mutex mutex_;
};

/**
 * @brief Convenience macro to track execution time
 */
#define AP_TRACK_EXECUTION(component_name, operation_name) \
    auto execution_tracker = ap::PerformanceMetricsManager::getInstance().trackExecution(operation_name, component_name)

/**
 * @brief Convenience macro to record a metric
 */
#define AP_RECORD_METRIC(type, value, unit, component_name, operation_name) \
    ap::PerformanceMetricsManager::getInstance().getMonitor().recordMetric(type, value, unit, component_name, operation_name)

/**
 * @brief Convenience macro to record an execution time metric
 */
#define AP_RECORD_EXECUTION_TIME(value, component_name, operation_name) \
    AP_RECORD_METRIC(ap::MetricType::EXECUTION_TIME, value, ap::MetricUnit::MILLISECONDS, component_name, operation_name)

/**
 * @brief Convenience macro to record a CPU utilization metric
 */
#define AP_RECORD_CPU_UTILIZATION(value, component_name) \
    AP_RECORD_METRIC(ap::MetricType::CPU_UTILIZATION, value, ap::MetricUnit::PERCENTAGE, component_name, "")

/**
 * @brief Convenience macro to record a latency metric
 */
#define AP_RECORD_LATENCY(value, component_name, operation_name) \
    AP_RECORD_METRIC(ap::MetricType::LATENCY, value, ap::MetricUnit::MILLISECONDS, component_name, operation_name)

} // namespace ap

#endif // PERFORMANCE_METRICS_H