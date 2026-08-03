#include "performance_metrics.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>

namespace ap {

//---------------------------------------------------------------------
// MetricsStatistics Implementation
//---------------------------------------------------------------------

MetricsStatistics::MetricsStatistics(size_t max_samples)
    : max_samples_(max_samples),
      sum_(0.0),
      min_(std::numeric_limits<double>::max()),
      max_(std::numeric_limits<double>::lowest()) {
}

MetricsStatistics::MetricsStatistics(MetricsStatistics&& other) noexcept
    : samples_(std::move(other.samples_)),
      max_samples_(other.max_samples_),
      sum_(other.sum_),
      min_(other.min_),
      max_(other.max_) {
}

MetricsStatistics& MetricsStatistics::operator=(MetricsStatistics&& other) noexcept {
    if (this != &other) {
        samples_ = std::move(other.samples_);
        max_samples_ = other.max_samples_;
        sum_ = other.sum_;
        min_ = other.min_;
        max_ = other.max_;
    }
    return *this;
}

void MetricsStatistics::addSample(double value) {
    std::lock_guard<std::mutex> lock(mutex_);

    bool removed_extreme = false;

    // Add the sample to the queue
    samples_.push_back(value);
    
    // Keep the size limited
    if (samples_.size() > max_samples_) {
        double old_value = samples_.front();
        samples_.pop_front();
        
        // Adjust the sum
        sum_ -= old_value;
        removed_extreme = old_value == min_ || old_value == max_;
    }
    
    // Update statistics
    sum_ += value;

    if (samples_.empty()) {
        min_ = std::numeric_limits<double>::max();
        max_ = std::numeric_limits<double>::lowest();
    } else if (removed_extreme) {
        min_ = *std::min_element(samples_.begin(), samples_.end());
        max_ = *std::max_element(samples_.begin(), samples_.end());
    } else {
        min_ = std::min(min_, value);
        max_ = std::max(max_, value);
    }
}

double MetricsStatistics::getAverage() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (samples_.empty()) {
        return 0.0;
    }
    
    return sum_ / samples_.size();
}

double MetricsStatistics::getMinimum() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (samples_.empty()) {
        return 0.0;
    }
    
    return min_;
}

double MetricsStatistics::getMaximum() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (samples_.empty()) {
        return 0.0;
    }
    
    return max_;
}

double MetricsStatistics::getStandardDeviation() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (samples_.size() < 2) {
        return 0.0;
    }
    
    double avg = sum_ / samples_.size();
    double variance = 0.0;
    
    for (const auto& sample : samples_) {
        double diff = sample - avg;
        variance += diff * diff;
    }
    
    variance /= (samples_.size() - 1);
    return std::sqrt(variance);
}

double MetricsStatistics::get95thPercentile() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (samples_.empty()) {
        return 0.0;
    }
    
    // Copy the samples for sorting
    std::vector<double> sorted_samples(samples_.begin(), samples_.end());
    std::sort(sorted_samples.begin(), sorted_samples.end());
    
    // Calculate the 95th percentile index
    size_t index = static_cast<size_t>(sorted_samples.size() * 0.95);
    if (index >= sorted_samples.size()) {
        index = sorted_samples.size() - 1;
    }
    
    return sorted_samples[index];
}

std::vector<double> MetricsStatistics::getSamples() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::vector<double>(samples_.begin(), samples_.end());
}

size_t MetricsStatistics::getSampleCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return samples_.size();
}

void MetricsStatistics::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    samples_.clear();
    sum_ = 0.0;
    min_ = std::numeric_limits<double>::max();
    max_ = std::numeric_limits<double>::lowest();
}

//---------------------------------------------------------------------
// PerformanceMonitorImpl Implementation
//---------------------------------------------------------------------

PerformanceMonitorImpl::PerformanceMonitorImpl()
    : next_operation_id_(0),
      max_history_size_(10000) {
}

StatusCode PerformanceMonitorImpl::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_INFO(Subsystem::GENERAL, "Initializing Performance Monitor");
    
    // Clear history and reset statistics
    metric_history_.clear();
    statistics_.clear();
    thresholds_.clear();
    
    {
        std::lock_guard<std::mutex> ops_lock(operations_mutex_);
        active_operations_.clear();
    }
    
    next_operation_id_ = 0;
    
    return StatusCode::OK;
}

int PerformanceMonitorImpl::startOperation(
    const std::string& operation_name,
    const std::string& component_name) {
    
    // Generate a unique operation ID
    int operation_id = next_operation_id_++;
    
    // Record operation info
    OperationInfo info;
    info.name = operation_name;
    info.component = component_name;
    info.start_time = std::chrono::steady_clock::now();
    
    // Store in active operations
    {
        std::lock_guard<std::mutex> lock(operations_mutex_);
        active_operations_[operation_id] = info;
    }
    
    return operation_id;
}

StatusCode PerformanceMonitorImpl::stopOperation(int operation_id) {
    // Find the operation
    OperationInfo info;
    {
        std::lock_guard<std::mutex> lock(operations_mutex_);
        auto it = active_operations_.find(operation_id);
        if (it == active_operations_.end()) {
            AP_LOG_WARNING(Subsystem::GENERAL, 
                          "Unable to stop unknown operation ID: " + 
                          std::to_string(operation_id));
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        
        info = it->second;
        active_operations_.erase(it);
    }
    
    // Calculate execution time
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - info.start_time).count();
    
    // Record the execution time metric
    return recordMetric(
        MetricType::EXECUTION_TIME,
        static_cast<double>(duration),
        MetricUnit::MILLISECONDS,
        info.component,
        info.name);
}

StatusCode PerformanceMonitorImpl::recordMetric(
    MetricType type,
    double value,
    MetricUnit unit,
    const std::string& component_name,
    const std::string& operation_name) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Create data point
    MetricDataPoint data_point;
    data_point.timestamp = std::chrono::steady_clock::now();
    data_point.value = value;
    data_point.type = type;
    data_point.unit = unit;
    data_point.component = component_name;
    data_point.operation = operation_name;
    
    // Add to history
    metric_history_.push_back(data_point);
    
    // Limit history size
    if (metric_history_.size() > max_history_size_) {
        metric_history_.erase(metric_history_.begin());
    }
    
    // Create key for statistics lookup
    MetricKey key = {type, component_name, operation_name};
    
    // Update statistics using try_emplace which constructs in place
    auto [it, inserted] = statistics_.try_emplace(key);
    it->second.addSample(value);
    
    return StatusCode::OK;
}

StatusCode PerformanceMonitorImpl::checkThresholds() {
    struct ThresholdBreach {
        ErrorSeverity severity;
        std::string message;
    };

    std::vector<ThresholdBreach> breaches;
    bool any_threshold_breached = false;

    {
        std::lock_guard<std::mutex> lock(mutex_);

        for (const auto& threshold_info : thresholds_) {
            MetricKey key = {
                threshold_info.threshold.type,
                threshold_info.component,
                threshold_info.operation
            };

            auto it = statistics_.find(key);
            if (it == statistics_.end()) {
                continue;
            }

            const MetricsStatistics& stats = it->second;
            double value_to_check = 0.0;

            switch (threshold_info.threshold.threshold_type) {
                case ThresholdType::MAXIMUM:
                    value_to_check = stats.getMaximum();
                    break;

                case ThresholdType::MINIMUM:
                    value_to_check = stats.getMinimum();
                    break;

                case ThresholdType::AVERAGE:
                    value_to_check = stats.getAverage();
                    break;

                case ThresholdType::VARIANCE:
                    value_to_check = stats.getStandardDeviation();
                    break;
            }

            bool threshold_breached = false;
            switch (threshold_info.threshold.threshold_type) {
                case ThresholdType::MAXIMUM:
                    threshold_breached = value_to_check > threshold_info.threshold.value;
                    break;

                case ThresholdType::MINIMUM:
                    threshold_breached = value_to_check < threshold_info.threshold.value;
                    break;

                case ThresholdType::AVERAGE:
                case ThresholdType::VARIANCE:
                    threshold_breached = value_to_check > threshold_info.threshold.value;
                    break;
            }

            if (!threshold_breached) {
                continue;
            }

            any_threshold_breached = true;
            std::string message = threshold_info.threshold.message;
            if (message.empty()) {
                message = "Performance threshold breached for " +
                          threshold_info.component + "::" +
                          threshold_info.operation;
            }

            std::stringstream details;
            details << " samples: " << stats.getSampleCount()
                    << ", current value: " << std::fixed << std::setprecision(3)
                    << value_to_check
                    << ", threshold: " << threshold_info.threshold.value;

            breaches.push_back({threshold_info.threshold.severity, message + details.str()});
        }
    }

    for (const auto& breach : breaches) {
        switch (breach.severity) {
            case ErrorSeverity::DEBUG:
            case ErrorSeverity::INFO:
            case ErrorSeverity::NOTICE:
                AP_LOG_INFO(Subsystem::GENERAL, breach.message);
                break;

            case ErrorSeverity::WARNING:
                AP_WARNING(
                    ErrorCode::TIMING_CONSTRAINT_VIOLATED,
                    Subsystem::GENERAL,
                    ErrorCategory::TIMING,
                    breach.message
                );
                break;

            case ErrorSeverity::ERROR:
                AP_ERROR(
                    ErrorCode::TIMING_CONSTRAINT_VIOLATED,
                    Subsystem::GENERAL,
                    ErrorCategory::TIMING,
                    breach.message
                );
                break;

            case ErrorSeverity::CRITICAL:
            case ErrorSeverity::ALERT:
            case ErrorSeverity::EMERGENCY:
                AP_CRITICAL(
                    ErrorCode::TIMING_CONSTRAINT_VIOLATED,
                    Subsystem::GENERAL,
                    ErrorCategory::TIMING,
                    breach.message
                );
                break;
        }
    }

    return any_threshold_breached ? StatusCode::ERROR_TIMEOUT : StatusCode::OK;
}

StatusCode PerformanceMonitorImpl::addThreshold(
    const MetricThreshold& threshold,
    const std::string& component_name,
    const std::string& operation_name) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    ThresholdInfo info;
    info.threshold = threshold;
    info.component = component_name;
    info.operation = operation_name;
    
    thresholds_.push_back(info);
    
    AP_LOG_INFO(
        Subsystem::GENERAL,
        "Added performance threshold for " + component_name + "::" + operation_name +
        " with value " + std::to_string(threshold.value)
    );
    
    return StatusCode::OK;
}

const MetricsStatistics* PerformanceMonitorImpl::getStatistics(
    MetricType type,
    const std::string& component_name,
    const std::string& operation_name) const {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    MetricKey key = {type, component_name, operation_name};
    auto it = statistics_.find(key);
    
    if (it == statistics_.end()) {
        return nullptr;
    }
    
    return &(it->second);
}

std::vector<MetricDataPoint> PerformanceMonitorImpl::getMetricHistory(
    size_t max_points) const {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (metric_history_.empty()) {
        return {};
    }
    
    // Determine how many points to return
    size_t count = std::min(max_points, metric_history_.size());
    auto start_pos = metric_history_.end() - count;
    
    return std::vector<MetricDataPoint>(start_pos, metric_history_.end());
}

std::vector<MetricDataPoint> PerformanceMonitorImpl::getComponentMetrics(
    const std::string& component_name,
    size_t max_points) const {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<MetricDataPoint> result;
    
    // Filter metrics by component name
    for (const auto& metric : metric_history_) {
        if (metric.component == component_name) {
            result.push_back(metric);
        }
    }
    
    // Sort by timestamp
    std::sort(result.begin(), result.end(), 
              [](const MetricDataPoint& a, const MetricDataPoint& b) {
                  return a.timestamp < b.timestamp;
              });
    
    // Limit size if needed
    if (result.size() > max_points) {
        result.erase(result.begin(), result.end() - max_points);
    }
    
    return result;
}

void PerformanceMonitorImpl::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    metric_history_.clear();
    
    for (auto& stat_pair : statistics_) {
        stat_pair.second.reset();
    }
    
    // Don't clear thresholds, they are still valid
}

//---------------------------------------------------------------------
// ExecutionTracker Implementation
//---------------------------------------------------------------------

ExecutionTracker::ExecutionTracker(
    PerformanceMonitor& monitor,
    const std::string& operation_name,
    const std::string& component_name)
    : monitor_(monitor),
      component_name_(component_name) {
    
    operation_id_ = monitor_.startOperation(operation_name, component_name);
}

ExecutionTracker::~ExecutionTracker() {
    monitor_.stopOperation(operation_id_);
}

void ExecutionTracker::recordMetric(
    MetricType type,
    double value,
    MetricUnit unit) {
    
    monitor_.recordMetric(type, value, unit, component_name_);
}

//---------------------------------------------------------------------
// PerformanceMetricsManager Implementation
//---------------------------------------------------------------------

PerformanceMetricsManager& PerformanceMetricsManager::getInstance() {
    static PerformanceMetricsManager instance;
    return instance;
}

PerformanceMetricsManager::PerformanceMetricsManager()
    : enabled_(true) {
    
    monitor_ = std::make_unique<PerformanceMonitorImpl>();
}

StatusCode PerformanceMetricsManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!monitor_) {
        monitor_ = std::make_unique<PerformanceMonitorImpl>();
    }
    
    StatusCode status = monitor_->initialize();
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Set up standard thresholds
    defineStandardFCCThresholds();
    
    AP_LOG_INFO(Subsystem::GENERAL, "Performance Metrics Manager initialized");
    
    return StatusCode::OK;
}

PerformanceMonitor& PerformanceMetricsManager::getMonitor() {
    if (!monitor_) {
        throw std::runtime_error("Performance monitor not initialized");
    }
    
    return *monitor_;
}

std::unique_ptr<ExecutionTracker> PerformanceMetricsManager::trackExecution(
    const std::string& operation_name,
    const std::string& component_name) {
    
    if (!enabled_) {
        return nullptr;
    }
    
    return std::make_unique<ExecutionTracker>(*monitor_, operation_name, component_name);
}

StatusCode PerformanceMetricsManager::defineStandardFCCThresholds() {
    if (!monitor_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Define standard thresholds based on requirements

    // FCC iteration cycle must complete within 20ms
    MetricThreshold cycle_time_threshold;
    cycle_time_threshold.type = MetricType::EXECUTION_TIME;
    cycle_time_threshold.threshold_type = ThresholdType::MAXIMUM;
    cycle_time_threshold.value = 20.0;  // 20 ms
    cycle_time_threshold.severity = ErrorSeverity::CRITICAL;
    cycle_time_threshold.message = "FCC cycle time exceeded 20ms limit";
    monitor_->addThreshold(cycle_time_threshold, "FlightControlComputer", "controlLoop");
    
    // Total loop delay from sensor input to actuator command must not exceed 40ms
    MetricThreshold loop_delay_threshold;
    loop_delay_threshold.type = MetricType::LATENCY;
    loop_delay_threshold.threshold_type = ThresholdType::MAXIMUM;
    loop_delay_threshold.value = 40.0;  // 40 ms
    loop_delay_threshold.severity = ErrorSeverity::CRITICAL;
    loop_delay_threshold.message = "Total loop delay exceeded 40ms limit";
    monitor_->addThreshold(loop_delay_threshold, "FlightControlComputer", "inputToOutput");
    
    // FCC CPU utilization should not exceed 70%
    MetricThreshold cpu_utilization_threshold;
    cpu_utilization_threshold.type = MetricType::CPU_UTILIZATION;
    cpu_utilization_threshold.threshold_type = ThresholdType::MAXIMUM;
    cpu_utilization_threshold.value = 70.0;  // 70%
    cpu_utilization_threshold.severity = ErrorSeverity::ERROR;
    cpu_utilization_threshold.message = "FCC CPU utilization exceeded 70% limit";
    monitor_->addThreshold(cpu_utilization_threshold, "FlightControlComputer");
    
    // Tracking accuracy thresholds
    // Altitude hold accuracy: ±50 ft
    MetricThreshold altitude_tracking_threshold;
    altitude_tracking_threshold.type = MetricType::TRACKING_ACCURACY;
    altitude_tracking_threshold.threshold_type = ThresholdType::MAXIMUM;
    altitude_tracking_threshold.value = 50.0;  // 50 ft
    altitude_tracking_threshold.severity = ErrorSeverity::WARNING;
    altitude_tracking_threshold.message = "Altitude tracking error exceeded 50 ft";
    monitor_->addThreshold(altitude_tracking_threshold, "FlightControlComputer", "altitudeTracking");
    
    // Heading hold accuracy: ±2°
    MetricThreshold heading_tracking_threshold;
    heading_tracking_threshold.type = MetricType::TRACKING_ACCURACY;
    heading_tracking_threshold.threshold_type = ThresholdType::MAXIMUM;
    heading_tracking_threshold.value = 2.0;  // 2 degrees
    heading_tracking_threshold.severity = ErrorSeverity::WARNING;
    heading_tracking_threshold.message = "Heading tracking error exceeded 2 degrees";
    monitor_->addThreshold(heading_tracking_threshold, "FlightControlComputer", "headingTracking");
    
    return StatusCode::OK;
}

std::string PerformanceMetricsManager::generateReport() const {
    if (!monitor_) {
        return "Performance monitor not initialized";
    }
    
    std::stringstream report;
    report << "====================================================\n";
    report << "              PERFORMANCE METRICS REPORT            \n";
    report << "====================================================\n";
    report << "\n";
    
    // Define a helper function to summarize metrics
    auto summarizeMetrics = [this](const std::string& name, MetricType type, 
                                  const std::string& component, 
                                  const std::string& operation = "") -> std::string {
        std::stringstream ss;
        
        const MetricsStatistics* stats = monitor_->getStatistics(type, component, operation);
        if (!stats || stats->getSampleCount() == 0) {
            ss << name << ": No data available\n";
            return ss.str();
        }
        
        ss << name << ":\n";
        ss << "  Min: " << std::fixed << std::setprecision(3) << stats->getMinimum() << "\n";
        ss << "  Max: " << std::fixed << std::setprecision(3) << stats->getMaximum() << "\n";
        ss << "  Avg: " << std::fixed << std::setprecision(3) << stats->getAverage() << "\n";
        ss << "  StdDev: " << std::fixed << std::setprecision(3) << stats->getStandardDeviation() << "\n";
        ss << "  95th: " << std::fixed << std::setprecision(3) << stats->get95thPercentile() << "\n";
        ss << "  Samples: " << stats->getSampleCount() << "\n";
        
        return ss.str();
    };
    
    // FCC Metrics
    report << "FLIGHT CONTROL COMPUTER METRICS:\n";
    report << "--------------------------------\n";
    report << summarizeMetrics("controlLoop Control Loop Execution Time (ms)", 
                             MetricType::EXECUTION_TIME, 
                             "FlightControlComputer", 
                             "controlLoop");
    
    report << summarizeMetrics("inputToOutput End-to-End Latency (ms)", 
                             MetricType::LATENCY, 
                             "FlightControlComputer", 
                             "inputToOutput");
    
    report << summarizeMetrics("CPU Utilization (%)", 
                             MetricType::CPU_UTILIZATION, 
                             "FlightControlComputer");
    
    // Channel Metrics
    report << "\nFCC CHANNEL METRICS:\n";
    report << "-------------------\n";
    
    for (int i = 0; i < 3; i++) {  // Assuming triplex redundancy
        std::string channel = "Channel" + std::to_string(i);
        report << "Channel " << i << ":\n";
        report << summarizeMetrics("Execution Time (ms)", 
                                 MetricType::EXECUTION_TIME, 
                                 "FCCChannel", 
                                 channel);
    }
    
    // Control Law Metrics
    report << "\nCONTROL LAW METRICS:\n";
    report << "-------------------\n";
    report << summarizeMetrics("Pitch Control Law (ms)", 
                             MetricType::EXECUTION_TIME, 
                             "ControlLawManager", 
                             "pitchControlLaw");
    
    report << summarizeMetrics("Roll Control Law (ms)", 
                             MetricType::EXECUTION_TIME, 
                             "ControlLawManager", 
                             "rollControlLaw");
    
    report << summarizeMetrics("Yaw Control Law (ms)", 
                             MetricType::EXECUTION_TIME, 
                             "ControlLawManager", 
                             "yawControlLaw");
    
    // Tracking Accuracy Metrics
    report << "\nTRACKING ACCURACY METRICS:\n";
    report << "-------------------------\n";
    report << summarizeMetrics("Altitude Tracking Error (ft)", 
                             MetricType::TRACKING_ACCURACY, 
                             "FlightControlComputer", 
                             "altitudeTracking");
    
    report << summarizeMetrics("Heading Tracking Error (degrees)", 
                             MetricType::TRACKING_ACCURACY, 
                             "FlightControlComputer", 
                             "headingTracking");

    report << "\nFCC PERFORMANCE VALIDATION METRICS:\n";
    report << "-----------------------------------\n";
    report << summarizeMetrics("FCCPerformanceValidation AltitudeError",
                             MetricType::TRACKING_ACCURACY,
                             "FCCPerformanceValidation",
                             "AltitudeError");
    report << summarizeMetrics("FCCPerformanceValidation HeadingError",
                             MetricType::TRACKING_ACCURACY,
                             "FCCPerformanceValidation",
                             "HeadingError");
    report << summarizeMetrics("FCCPerformanceValidation CPU Utilization",
                             MetricType::CPU_UTILIZATION,
                             "FCCPerformanceValidation");

    report << "\n====================================================\n";
    
    return report.str();
}

StatusCode PerformanceMetricsManager::exportMetrics(const std::string& file_path) const {
    if (!monitor_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    try {
        std::ofstream file(file_path);
        if (!file.is_open()) {
            AP_LOG_ERROR(Subsystem::GENERAL, 
                        "Failed to open file for writing: " + file_path);
            return StatusCode::ERROR_GENERAL;
        }
        
        // Write CSV header
        file << "Timestamp,Component,Operation,MetricType,Value,Unit\n";
        
        // Get all metrics
        auto metrics = monitor_->getMetricHistory();
        
        // Helper function to convert TimePoint to string
        auto timePointToString = [](const TimePoint& tp) -> std::string {
            auto duration = tp.time_since_epoch();
            auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
            
            std::stringstream ss;
            ss << millis;
            return ss.str();
        };
        
        // Helper function to convert MetricType to string
        auto metricTypeToString = [](MetricType type) -> std::string {
            switch (type) {
                case MetricType::EXECUTION_TIME: return "EXECUTION_TIME";
                case MetricType::CPU_UTILIZATION: return "CPU_UTILIZATION";
                case MetricType::LATENCY: return "LATENCY";
                case MetricType::TRACKING_ACCURACY: return "TRACKING_ACCURACY";
                case MetricType::THROUGHPUT: return "THROUGHPUT";
                case MetricType::MEMORY_USAGE: return "MEMORY_USAGE";
                case MetricType::ITERATION_COUNT: return "ITERATION_COUNT";
                case MetricType::ERROR_COUNT: return "ERROR_COUNT";
                default: return "UNKNOWN";
            }
        };
        
        // Helper function to convert MetricUnit to string
        auto metricUnitToString = [](MetricUnit unit) -> std::string {
            switch (unit) {
                case MetricUnit::MILLISECONDS: return "ms";
                case MetricUnit::MICROSECONDS: return "us";
                case MetricUnit::PERCENTAGE: return "%";
                case MetricUnit::BYTES: return "bytes";
                case MetricUnit::KILOBYTES: return "KB";
                case MetricUnit::MEGABYTES: return "MB";
                case MetricUnit::HERTZ: return "Hz";
                case MetricUnit::COUNT: return "count";
                case MetricUnit::FEET: return "ft";
                case MetricUnit::DEGREES: return "deg";
                default: return "";
            }
        };
        
        // Write metrics data
        for (const auto& metric : metrics) {
            file << timePointToString(metric.timestamp) << ",";
            file << metric.component << ",";
            file << metric.operation << ",";
            file << metricTypeToString(metric.type) << ",";
            file << std::fixed << std::setprecision(3) << metric.value << ",";
            file << metricUnitToString(metric.unit) << "\n";
        }
        
        file.close();
        
        AP_LOG_INFO(Subsystem::GENERAL, 
                   "Successfully exported metrics to file: " + file_path);
        return StatusCode::OK;
    }
    catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::GENERAL, 
                    "Exception while exporting metrics: " + std::string(e.what()));
        return StatusCode::ERROR_GENERAL;
    }
}

bool PerformanceMetricsManager::isEnabled() const {
    return enabled_;
}

void PerformanceMetricsManager::setEnabled(bool enabled) {
    enabled_ = enabled;
}

} // namespace ap
