/**
 * @file tcas_performance_monitor.cpp
 * @brief TCAS Performance Monitor Implementation
 * 
 * Implementation of TCAS performance monitoring and fault detection
 * following DO-178C DAL B compliance requirements.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#include "tcas_performance_monitor.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <random>

#if defined(__linux__) || defined(__APPLE__)
#include <sys/resource.h>
#include <unistd.h>
#endif

namespace ap {

TCASPerformanceMonitor::TCASPerformanceMonitor(std::shared_ptr<TCASInterface> tcas_interface)
    : tcas_interface_(tcas_interface),
      monitoring_active_(false),
      shutdown_requested_(false),
      start_time_(std::chrono::steady_clock::now()),
      last_update_time_(std::chrono::steady_clock::now()),
      fault_count_(0),
      critical_fault_count_(0),
      last_fault_time_(std::chrono::steady_clock::now()) {
    
    // Initialize health metrics
    health_metrics_["monitoring_active"] = 0.0;
    health_metrics_["total_faults"] = 0.0;
    health_metrics_["critical_faults"] = 0.0;
    health_metrics_["availability_percent"] = 100.0;
    health_metrics_["reliability_percent"] = 100.0;
    health_metrics_["avg_processing_time_ms"] = 0.0;
    health_metrics_["peak_memory_usage_mb"] = 0.0;
    health_metrics_["current_update_rate_hz"] = 0.0;
    health_metrics_["active_alerts"] = 0.0;
}

TCASPerformanceMonitor::~TCASPerformanceMonitor() {
    if (monitoring_active_.load()) {
        stop();
    }
}

StatusCode TCASPerformanceMonitor::initialize() {
    try {
        // Verify TCAS interface is available
        if (!tcas_interface_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        // Initialize performance thresholds
        thresholds_ = PerformanceThresholds();
        
        // Initialize performance statistics
        performance_stats_ = PerformanceStatistics();
        
        // Initialize health status
        health_status_ = SystemHealthStatus();
        health_status_.last_health_check = std::chrono::steady_clock::now();
        
        // Clear alert queues
        {
            std::lock_guard<std::mutex> lock(alerts_mutex_);
            active_alerts_.clear();
            while (!alert_queue_.empty()) {
                alert_queue_.pop();
            }
        }
        
        // Update health metrics
        updateHealthMetrics();
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::start() {
    try {
        if (monitoring_active_.load()) {
            return StatusCode::ERROR_ALREADY_EXISTS;
        }
        
        // Start monitoring
        monitoring_active_ = true;
        shutdown_requested_ = false;
        start_time_ = std::chrono::steady_clock::now();
        
        // Start monitoring thread
        monitoring_thread_ = std::thread(&TCASPerformanceMonitor::monitoringThreadFunction, this);
        
        // Update health status
        {
            std::lock_guard<std::mutex> lock(health_mutex_);
            health_status_.overall_health = PerformanceAlertLevel::NORMAL;
            health_status_.last_health_check = std::chrono::steady_clock::now();
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        monitoring_active_ = false;
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::stop() {
    try {
        // Signal shutdown
        shutdown_requested_ = true;
        monitoring_active_ = false;
        
        // Wait for monitoring thread to finish
        if (monitoring_thread_.joinable()) {
            monitoring_thread_.join();
        }
        
        // Update health status
        {
            std::lock_guard<std::mutex> lock(health_mutex_);
            health_status_.overall_health = PerformanceAlertLevel::NORMAL;
            health_status_.last_health_check = std::chrono::steady_clock::now();
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::updateMetrics() {
    try {
        auto now = std::chrono::steady_clock::now();
        
        // Monitor processing performance
        auto processing_result = monitorProcessingPerformance();
        if (processing_result != StatusCode::SUCCESS) {
            return processing_result;
        }
        
        // Monitor memory usage
        auto memory_result = monitorMemoryUsage();
        if (memory_result != StatusCode::SUCCESS) {
            return memory_result;
        }
        
        // Monitor timing constraints
        auto timing_result = monitorTimingConstraints();
        if (timing_result != StatusCode::SUCCESS) {
            return timing_result;
        }
        
        // Monitor communication health
        auto comm_result = monitorCommunicationHealth();
        if (comm_result != StatusCode::SUCCESS) {
            return comm_result;
        }
        
        // Calculate statistics
        calculateStatistics();
        
        // Update health status
        updateHealthStatus();
        
        last_update_time_ = now;
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::checkForFaults() {
    try {
        // Detect sensor faults
        auto sensor_result = detectSensorFaults();
        if (sensor_result != StatusCode::SUCCESS) {
            fault_count_++;
            last_fault_time_ = std::chrono::steady_clock::now();
        }
        
        // Detect processing faults
        auto processing_result = detectProcessingFaults();
        if (processing_result != StatusCode::SUCCESS) {
            fault_count_++;
            last_fault_time_ = std::chrono::steady_clock::now();
        }
        
        // Check threshold violations
        auto threshold_result = checkThresholdViolations();
        if (threshold_result != StatusCode::SUCCESS) {
            fault_count_++;
            last_fault_time_ = std::chrono::steady_clock::now();
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        fault_count_++;
        return StatusCode::ERROR_GENERAL;
    }
}

PerformanceStatistics TCASPerformanceMonitor::getPerformanceStatistics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return performance_stats_;
}

SystemHealthStatus TCASPerformanceMonitor::getSystemHealthStatus() const {
    std::lock_guard<std::mutex> lock(health_mutex_);
    return health_status_;
}

std::vector<PerformanceAlert> TCASPerformanceMonitor::getActiveAlerts() const {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    return active_alerts_;
}

StatusCode TCASPerformanceMonitor::setPerformanceThresholds(
    const PerformanceThresholds& thresholds) {
    
    try {
        // Validate thresholds
        if (thresholds.max_processing_time_ms <= 0.0 ||
            thresholds.max_memory_usage_mb <= 0.0 ||
            thresholds.min_update_rate_hz <= 0.0 ||
            thresholds.max_fault_rate_per_hour < 0.0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            thresholds_ = thresholds;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

PerformanceThresholds TCASPerformanceMonitor::getPerformanceThresholds() const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return thresholds_;
}

StatusCode TCASPerformanceMonitor::acknowledgeAlert(const std::string& alert_id) {
    try {
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        
        for (auto& alert : active_alerts_) {
            if (alert.alert_id == alert_id) {
                alert.acknowledged = true;
                return StatusCode::SUCCESS;
            }
        }
        
        return StatusCode::ERROR_NOT_FOUND;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::clearResolvedAlerts() {
    try {
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        
        active_alerts_.erase(
            std::remove_if(active_alerts_.begin(), active_alerts_.end(),
                [](const PerformanceAlert& alert) {
                    return alert.resolved;
                }),
            active_alerts_.end());
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

void TCASPerformanceMonitor::setAlertCallback(
    std::function<void(const PerformanceAlert&)> callback) {
    alert_callback_ = callback;
}

StatusCode TCASPerformanceMonitor::performBuiltInTest() {
    try {
        // Test threshold validation
        PerformanceThresholds test_thresholds;
        test_thresholds.max_processing_time_ms = 25.0;
        test_thresholds.max_memory_usage_mb = 50.0;
        test_thresholds.min_update_rate_hz = 40.0;
        
        auto threshold_result = setPerformanceThresholds(test_thresholds);
        if (threshold_result != StatusCode::SUCCESS) {
            return StatusCode::ERROR_SELF_TEST_FAILURE;
        }
        
        // Test alert generation
        auto test_alert = generateAlert(
            PerformanceAlertLevel::ADVISORY,
            FaultType::NONE,
            "Built-in test alert",
            {}
        );
        
        if (test_alert.alert_id.empty()) {
            return StatusCode::ERROR_SELF_TEST_FAILURE;
        }
        
        // Test statistics calculation
        auto stats_result = calculateStatistics();
        if (stats_result != StatusCode::SUCCESS) {
            return StatusCode::ERROR_SELF_TEST_FAILURE;
        }
        
        // Test health status update
        auto health_result = updateHealthStatus();
        if (health_result != StatusCode::SUCCESS) {
            return StatusCode::ERROR_SELF_TEST_FAILURE;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
}

std::map<std::string, double> TCASPerformanceMonitor::getMonitoringHealthMetrics() const {
    std::lock_guard<std::mutex> lock(health_mutex_);
    return health_metrics_;
}

StatusCode TCASPerformanceMonitor::monitorProcessingPerformance() {
    try {
        // Get TCAS health metrics
        auto tcas_metrics = tcas_interface_->getHealthMetrics();
        
        // Extract processing time metrics
        double processing_time_ms = 0.0;
        auto it = tcas_metrics.find("processing_time_ms");
        if (it != tcas_metrics.end()) {
            processing_time_ms = it->second;
        }
        
        // Update performance history
        updatePerformanceHistory(
            std::chrono::milliseconds(static_cast<int>(processing_time_ms)),
            getSystemMemoryUsage(),
            processing_time_ms
        );
        
        // Check processing time threshold
        {
            std::lock_guard<std::mutex> config_lock(config_mutex_);
            if (processing_time_ms > thresholds_.max_processing_time_ms) {
                auto alert = generateAlert(
                    PerformanceAlertLevel::WARNING,
                    FaultType::PROCESSING_FAULT,
                    "Processing time exceeded threshold",
                    {{"processing_time_ms", processing_time_ms},
                     {"threshold_ms", thresholds_.max_processing_time_ms}}
                );
                processAlert(alert);
            }
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::monitorMemoryUsage() {
    try {
        double memory_usage_mb = getSystemMemoryUsage();
        
        // Check memory usage threshold
        {
            std::lock_guard<std::mutex> config_lock(config_mutex_);
            if (memory_usage_mb > thresholds_.max_memory_usage_mb) {
                auto alert = generateAlert(
                    PerformanceAlertLevel::CAUTION,
                    FaultType::MEMORY_FAULT,
                    "Memory usage exceeded threshold",
                    {{"memory_usage_mb", memory_usage_mb},
                     {"threshold_mb", thresholds_.max_memory_usage_mb}}
                );
                processAlert(alert);
            }
        }
        
        // Update statistics
        {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            performance_stats_.avg_memory_usage_mb = memory_usage_mb;
            performance_stats_.peak_memory_usage_mb = 
                std::max(performance_stats_.peak_memory_usage_mb, memory_usage_mb);
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::monitorTimingConstraints() {
    try {
        // Get TCAS status
        auto tcas_status = tcas_interface_->getStatus();
        
        // Check if system is meeting timing constraints
        if (tcas_status == TCASStatus::FAILED) {
            auto alert = generateAlert(
                PerformanceAlertLevel::CRITICAL,
                FaultType::TIMING_FAULT,
                "TCAS system failure detected",
                {{"system_status", static_cast<double>(tcas_status)}}
            );
            processAlert(alert);
            critical_fault_count_++;
        }
        
        // Calculate update rate
        auto now = std::chrono::steady_clock::now();
        auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_update_time_).count();
        
        if (time_diff > 0) {
            double update_rate_hz = 1000.0 / time_diff;
            
            {
                std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
                performance_stats_.current_update_rate_hz = update_rate_hz;
            }
            
            // Check update rate threshold
            {
                std::lock_guard<std::mutex> config_lock(config_mutex_);
                if (update_rate_hz < thresholds_.min_update_rate_hz) {
                    auto alert = generateAlert(
                        PerformanceAlertLevel::WARNING,
                        FaultType::TIMING_FAULT,
                        "Update rate below threshold",
                        {{"update_rate_hz", update_rate_hz},
                         {"threshold_hz", thresholds_.min_update_rate_hz}}
                    );
                    processAlert(alert);
                }
            }
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::monitorCommunicationHealth() {
    try {
        // Get TCAS health metrics
        auto tcas_metrics = tcas_interface_->getHealthMetrics();
        
        // Check for communication-related metrics
        auto it = tcas_metrics.find("fault_count");
        if (it != tcas_metrics.end()) {
            double fault_count = it->second;
            
            // Check fault rate
            auto now = std::chrono::steady_clock::now();
            auto time_diff = std::chrono::duration_cast<std::chrono::hours>(
                now - start_time_).count();
            
            if (time_diff > 0) {
                double fault_rate_per_hour = fault_count / time_diff;
                
                {
                    std::lock_guard<std::mutex> config_lock(config_mutex_);
                    if (fault_rate_per_hour > thresholds_.max_fault_rate_per_hour) {
                        auto alert = generateAlert(
                            PerformanceAlertLevel::CAUTION,
                            FaultType::COMMUNICATION_FAULT,
                            "Fault rate exceeded threshold",
                            {{"fault_rate_per_hour", fault_rate_per_hour},
                             {"threshold_per_hour", thresholds_.max_fault_rate_per_hour}}
                        );
                        processAlert(alert);
                    }
                }
            }
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::detectSensorFaults() {
    try {
        // Get TCAS health metrics
        auto tcas_metrics = tcas_interface_->getHealthMetrics();
        
        // Check for sensor-related issues
        auto it = tcas_metrics.find("transponder_sensor_valid");
        if (it != tcas_metrics.end()) {
            if (it->second == 0.0) {
                auto alert = generateAlert(
                    PerformanceAlertLevel::CRITICAL,
                    FaultType::SENSOR_FAULT,
                    "Transponder sensor fault detected",
                    {{"sensor_valid", it->second}}
                );
                processAlert(alert);
                return StatusCode::ERROR_SENSOR_FAILURE;
            }
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::detectProcessingFaults() {
    try {
        // Get TCAS health metrics
        auto tcas_metrics = tcas_interface_->getHealthMetrics();
        
        // Check for processing errors
        auto it = tcas_metrics.find("processing_errors");
        if (it != tcas_metrics.end()) {
            if (it->second > 0.0) {
                auto alert = generateAlert(
                    PerformanceAlertLevel::WARNING,
                    FaultType::PROCESSING_FAULT,
                    "Processing errors detected",
                    {{"processing_errors", it->second}}
                );
                processAlert(alert);
                return StatusCode::ERROR_GENERAL;
            }
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

PerformanceAlert TCASPerformanceMonitor::generateAlert(
    PerformanceAlertLevel level,
    FaultType fault_type,
    const std::string& description,
    const std::map<std::string, double>& metrics) {
    
    try {
        PerformanceAlert alert;
        alert.alert_id = generateAlertId();
        alert.level = level;
        alert.fault_type = fault_type;
        alert.description = description;
        alert.timestamp = std::chrono::steady_clock::now();
        alert.metrics = metrics;
        alert.acknowledged = false;
        alert.resolved = false;
        
        return alert;
        
    } catch (const std::exception& e) {
        return PerformanceAlert();
    }
}

StatusCode TCASPerformanceMonitor::processAlert(const PerformanceAlert& alert) {
    try {
        // Add to active alerts
        {
            std::lock_guard<std::mutex> lock(alerts_mutex_);
            
            // Check if we're at maximum alerts
            if (active_alerts_.size() >= MAX_ACTIVE_ALERTS) {
                // Remove oldest resolved alert
                auto oldest_resolved = std::find_if(
                    active_alerts_.begin(), active_alerts_.end(),
                    [](const PerformanceAlert& a) { return a.resolved; }
                );
                
                if (oldest_resolved != active_alerts_.end()) {
                    active_alerts_.erase(oldest_resolved);
                } else {
                    // Remove oldest alert if no resolved ones
                    active_alerts_.erase(active_alerts_.begin());
                }
            }
            
            active_alerts_.push_back(alert);
        }
        
        // Call alert callback if set
        if (alert_callback_) {
            alert_callback_(alert);
        }
        
        // Update fault counters
        if (alert.level == PerformanceAlertLevel::CRITICAL) {
            critical_fault_count_++;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::updateHealthStatus() {
    try {
        std::lock_guard<std::mutex> lock(health_mutex_);
        
        // Calculate availability
        auto now = std::chrono::steady_clock::now();
        auto uptime = std::chrono::duration_cast<std::chrono::hours>(
            now - start_time_).count();
        
        health_status_.uptime_hours = uptime;
        health_status_.total_faults_detected = fault_count_.load();
        health_status_.critical_faults_active = critical_fault_count_.load();
        
        // Calculate reliability
        if (uptime > 0) {
            double fault_rate = static_cast<double>(fault_count_.load()) / uptime;
            health_status_.reliability_percent = 
                std::max(0.0, 100.0 - (fault_rate * 10.0));
        }
        
        // Calculate availability based on system status
        auto tcas_status = tcas_interface_->getStatus();
        if (tcas_status == TCASStatus::ACTIVE) {
            health_status_.availability_percent = 100.0;
        } else if (tcas_status == TCASStatus::STANDBY) {
            health_status_.availability_percent = 50.0;
        } else {
            health_status_.availability_percent = 0.0;
        }
        
        // Determine overall health
        if (critical_fault_count_.load() > 0) {
            health_status_.overall_health = PerformanceAlertLevel::CRITICAL;
        } else if (fault_count_.load() > 5) {
            health_status_.overall_health = PerformanceAlertLevel::WARNING;
        } else if (fault_count_.load() > 0) {
            health_status_.overall_health = PerformanceAlertLevel::CAUTION;
        } else {
            health_status_.overall_health = PerformanceAlertLevel::NORMAL;
        }
        
        health_status_.last_health_check = now;
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::calculateStatistics() {
    try {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        
        // Calculate processing time statistics
        if (!processing_times_.empty()) {
            performance_stats_.avg_processing_time_ms =
                calculateMovingAverageMs(processing_times_);

            // Find max/min by iterating through a copy of the queue
            auto times_copy = processing_times_;
            auto max_time = std::chrono::milliseconds(0);
            auto min_time = std::chrono::milliseconds::max();
            while (!times_copy.empty()) {
                auto t = times_copy.front();
                times_copy.pop();
                if (t > max_time) max_time = t;
                if (t < min_time) min_time = t;
            }
            performance_stats_.max_processing_time_ms = max_time.count();
            performance_stats_.min_processing_time_ms = min_time.count();
        }
        
        // Calculate memory statistics
        if (!memory_usage_history_.empty()) {
            performance_stats_.avg_memory_usage_mb = 
                calculateMovingAverageDouble(memory_usage_history_);
        }
        
        // Calculate latency statistics
        if (!latency_history_.empty()) {
            performance_stats_.avg_latency_ms =
                calculateMovingAverageDouble(latency_history_);

            // Find max latency by iterating through a copy of the queue
            auto latency_copy = latency_history_;
            double max_latency = 0.0;
            while (!latency_copy.empty()) {
                auto l = latency_copy.front();
                latency_copy.pop();
                if (l > max_latency) max_latency = l;
            }
            performance_stats_.max_latency_ms = max_latency;
        }
        
        // Update cycle counters
        performance_stats_.total_processing_cycles++;
        
        // Check for successful cycle
        if (tcas_interface_->getStatus() == TCASStatus::ACTIVE) {
            performance_stats_.successful_cycles++;
        } else {
            performance_stats_.failed_cycles++;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASPerformanceMonitor::checkThresholdViolations() {
    try {
        std::lock_guard<std::mutex> config_lock(config_mutex_);
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        
        // Check processing time threshold
        if (performance_stats_.avg_processing_time_ms > thresholds_.max_processing_time_ms) {
            auto alert = generateAlert(
                PerformanceAlertLevel::WARNING,
                FaultType::TIMING_FAULT,
                "Average processing time exceeded threshold",
                {{"avg_processing_time_ms", performance_stats_.avg_processing_time_ms},
                 {"threshold_ms", thresholds_.max_processing_time_ms}}
            );
            processAlert(alert);
        }
        
        // Check memory threshold
        if (performance_stats_.avg_memory_usage_mb > thresholds_.max_memory_usage_mb) {
            auto alert = generateAlert(
                PerformanceAlertLevel::CAUTION,
                FaultType::MEMORY_FAULT,
                "Average memory usage exceeded threshold",
                {{"avg_memory_usage_mb", performance_stats_.avg_memory_usage_mb},
                 {"threshold_mb", thresholds_.max_memory_usage_mb}}
            );
            processAlert(alert);
        }
        
        // Check update rate threshold
        if (performance_stats_.current_update_rate_hz < thresholds_.min_update_rate_hz) {
            auto alert = generateAlert(
                PerformanceAlertLevel::WARNING,
                FaultType::TIMING_FAULT,
                "Update rate below threshold",
                {{"current_update_rate_hz", performance_stats_.current_update_rate_hz},
                 {"threshold_hz", thresholds_.min_update_rate_hz}}
            );
            processAlert(alert);
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

void TCASPerformanceMonitor::monitoringThreadFunction() {
    while (!shutdown_requested_.load()) {
        try {
            auto cycle_start = std::chrono::steady_clock::now();
            
            // Update metrics
            updateMetrics();
            
            // Check for faults
            checkForFaults();
            
            // Update health metrics
            updateHealthMetrics();
            
            // Calculate sleep time
            auto cycle_end = std::chrono::steady_clock::now();
            auto cycle_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                cycle_end - cycle_start);
            
            auto sleep_time = MONITORING_INTERVAL - cycle_time;
            if (sleep_time > std::chrono::milliseconds(0)) {
                std::this_thread::sleep_for(sleep_time);
            }
            
        } catch (const std::exception& e) {
            // Log error and continue monitoring
            fault_count_++;
            std::this_thread::sleep_for(MONITORING_INTERVAL);
        }
    }
}

void TCASPerformanceMonitor::updatePerformanceHistory(
    std::chrono::milliseconds processing_time,
    double memory_usage,
    double latency) {
    
    try {
        // Update processing time history
        processing_times_.push(processing_time);
        if (processing_times_.size() > MAX_HISTORY_SIZE) {
            processing_times_.pop();
        }
        
        // Update memory usage history
        memory_usage_history_.push(memory_usage);
        if (memory_usage_history_.size() > MAX_HISTORY_SIZE) {
            memory_usage_history_.pop();
        }
        
        // Update latency history
        latency_history_.push(latency);
        if (latency_history_.size() > MAX_HISTORY_SIZE) {
            latency_history_.pop();
        }
        
    } catch (const std::exception& e) {
        // Error updating history
    }
}

double TCASPerformanceMonitor::calculateMovingAverageMs(const std::queue<std::chrono::milliseconds>& queue) const {
    if (queue.empty()) {
        return 0.0;
    }

    double sum = 0.0;
    auto temp_queue = queue;

    while (!temp_queue.empty()) {
        sum += static_cast<double>(temp_queue.front().count());
        temp_queue.pop();
    }

    return sum / queue.size();
}

double TCASPerformanceMonitor::calculateMovingAverageDouble(const std::queue<double>& queue) const {
    if (queue.empty()) {
        return 0.0;
    }

    double sum = 0.0;
    auto temp_queue = queue;

    while (!temp_queue.empty()) {
        sum += temp_queue.front();
        temp_queue.pop();
    }

    return sum / queue.size();
}

std::string TCASPerformanceMonitor::generateAlertId() {
    static std::atomic<uint64_t> counter{0};
    
    auto now = std::chrono::steady_clock::now();
    auto timestamp = now.time_since_epoch().count();
    
    std::ostringstream oss;
    oss << "TCAS_ALERT_" << timestamp << "_" << counter++;
    
    return oss.str();
}

double TCASPerformanceMonitor::getSystemMemoryUsage() const {
    try {
#if defined(__linux__) || defined(__APPLE__)
        struct rusage usage;
        if (getrusage(RUSAGE_SELF, &usage) == 0) {
            // Convert to MB
            return static_cast<double>(usage.ru_maxrss) / 1024.0;
        }
#endif
        // Fallback: return estimated usage
        return 10.0; // 10 MB estimate
        
    } catch (const std::exception& e) {
        return 0.0;
    }
}

bool TCASPerformanceMonitor::shouldEscalateAlert(const PerformanceAlert& alert) const {
    try {
        // Check if alert has been unresolved for too long
        auto now = std::chrono::steady_clock::now();
        auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - alert.timestamp);
        
        if (age > ALERT_TIMEOUT) {
            return true;
        }
        
        // Check if alert is critical and unacknowledged
        if (alert.level == PerformanceAlertLevel::CRITICAL && !alert.acknowledged) {
            return true;
        }
        
        return false;
        
    } catch (const std::exception& e) {
        return false;
    }
}

void TCASPerformanceMonitor::updateHealthMetrics() {
    try {
        std::lock_guard<std::mutex> lock(health_mutex_);
        
        // Update monitoring status
        health_metrics_["monitoring_active"] = monitoring_active_.load() ? 1.0 : 0.0;
        
        // Update fault counts
        health_metrics_["total_faults"] = static_cast<double>(fault_count_.load());
        health_metrics_["critical_faults"] = static_cast<double>(critical_fault_count_.load());
        
        // Update system health
        health_metrics_["availability_percent"] = health_status_.availability_percent;
        health_metrics_["reliability_percent"] = health_status_.reliability_percent;
        
        // Update performance metrics
        health_metrics_["avg_processing_time_ms"] = performance_stats_.avg_processing_time_ms;
        health_metrics_["peak_memory_usage_mb"] = performance_stats_.peak_memory_usage_mb;
        health_metrics_["current_update_rate_hz"] = performance_stats_.current_update_rate_hz;
        
        // Update alert count
        {
            std::lock_guard<std::mutex> alerts_lock(alerts_mutex_);
            health_metrics_["active_alerts"] = static_cast<double>(active_alerts_.size());
        }
        
    } catch (const std::exception& e) {
        // Error updating health metrics
    }
}

} // namespace ap