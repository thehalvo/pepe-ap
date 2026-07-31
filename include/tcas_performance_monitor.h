/**
 * @file tcas_performance_monitor.h
 * @brief TCAS Performance Monitoring and Fault Detection
 * 
 * Provides performance monitoring and fault detection capabilities for TCAS
 * system, following DO-178C DAL B compliance requirements.
 * 
 * This module monitors system performance, detects faults, and provides
 * health status reporting for the TCAS collision avoidance system.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#pragma once

#include <memory>
#include <vector>
#include <chrono>
#include <string>
#include <map>
#include <queue>
#include <atomic>
#include <mutex>
#include <thread>
#include <functional>

#include "ap_types.h"
#include "tcas_interface.h"

namespace ap {

/**
 * @brief Performance Alert Level
 * 
 * Severity levels for performance alerts
 */
enum class PerformanceAlertLevel : uint8_t {
    NORMAL = 0,         ///< Normal operation
    ADVISORY = 1,       ///< Advisory level alert
    CAUTION = 2,        ///< Caution level alert
    WARNING = 3,        ///< Warning level alert
    CRITICAL = 4        ///< Critical level alert
};

/**
 * @brief Fault Type Classification
 * 
 * Types of faults that can be detected
 */
enum class FaultType : uint8_t {
    NONE = 0,           ///< No fault
    SENSOR_FAULT = 1,   ///< Sensor malfunction
    PROCESSING_FAULT = 2, ///< Processing error
    COMMUNICATION_FAULT = 3, ///< Communication failure
    TIMING_FAULT = 4,   ///< Timing constraint violation
    MEMORY_FAULT = 5,   ///< Memory error
    HARDWARE_FAULT = 6, ///< Hardware failure
    SOFTWARE_FAULT = 7, ///< Software error
    SYSTEM_FAULT = 8    ///< System-level fault
};

/**
 * @brief Performance Alert Structure
 * 
 * Information about a performance alert
 */
struct PerformanceAlert {
    std::string alert_id;               ///< Unique alert identifier
    PerformanceAlertLevel level;        ///< Alert severity level
    FaultType fault_type;               ///< Type of fault detected
    std::string description;            ///< Alert description
    std::chrono::steady_clock::time_point timestamp; ///< Alert timestamp
    std::map<std::string, double> metrics; ///< Associated metrics
    bool acknowledged;                  ///< Alert acknowledgment status
    bool resolved;                      ///< Alert resolution status
    
    PerformanceAlert() :
        alert_id(""),
        level(PerformanceAlertLevel::NORMAL),
        fault_type(FaultType::NONE),
        description(""),
        timestamp(std::chrono::steady_clock::now()),
        acknowledged(false),
        resolved(false) {}
};

/**
 * @brief Performance Threshold Configuration
 * 
 * Configuration for performance monitoring thresholds
 */
struct PerformanceThresholds {
    double max_processing_time_ms;      ///< Maximum processing time in milliseconds
    double max_memory_usage_mb;         ///< Maximum memory usage in megabytes
    double min_update_rate_hz;          ///< Minimum update rate in hertz
    double max_fault_rate_per_hour;     ///< Maximum fault rate per hour
    double max_latency_ms;              ///< Maximum latency in milliseconds
    double min_availability_percent;    ///< Minimum availability percentage
    double max_response_time_ms;        ///< Maximum response time in milliseconds
    
    PerformanceThresholds() :
        max_processing_time_ms(50.0),
        max_memory_usage_mb(100.0),
        min_update_rate_hz(40.0),
        max_fault_rate_per_hour(5.0),
        max_latency_ms(50.0),
        min_availability_percent(99.0),
        max_response_time_ms(200.0) {}
};

/**
 * @brief System Health Status
 * 
 * Overall system health assessment
 */
struct SystemHealthStatus {
    PerformanceAlertLevel overall_health; ///< Overall health level
    double availability_percent;          ///< System availability percentage
    double reliability_percent;           ///< System reliability percentage
    uint64_t total_faults_detected;       ///< Total faults detected
    uint64_t critical_faults_active;      ///< Active critical faults
    uint64_t uptime_hours;                ///< System uptime in hours
    std::chrono::steady_clock::time_point last_health_check; ///< Last health check
    
    SystemHealthStatus() :
        overall_health(PerformanceAlertLevel::NORMAL),
        availability_percent(100.0),
        reliability_percent(100.0),
        total_faults_detected(0),
        critical_faults_active(0),
        uptime_hours(0),
        last_health_check(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Performance Statistics
 * 
 * Statistical performance data
 */
struct PerformanceStatistics {
    double avg_processing_time_ms;      ///< Average processing time
    double max_processing_time_ms;      ///< Maximum processing time
    double min_processing_time_ms;      ///< Minimum processing time
    double avg_memory_usage_mb;         ///< Average memory usage
    double peak_memory_usage_mb;        ///< Peak memory usage
    double current_update_rate_hz;      ///< Current update rate
    double avg_latency_ms;              ///< Average latency
    double max_latency_ms;              ///< Maximum latency
    uint64_t total_processing_cycles;   ///< Total processing cycles
    uint64_t successful_cycles;         ///< Successful cycles
    uint64_t failed_cycles;             ///< Failed cycles
    
    PerformanceStatistics() :
        avg_processing_time_ms(0.0),
        max_processing_time_ms(0.0),
        min_processing_time_ms(0.0),
        avg_memory_usage_mb(0.0),
        peak_memory_usage_mb(0.0),
        current_update_rate_hz(0.0),
        avg_latency_ms(0.0),
        max_latency_ms(0.0),
        total_processing_cycles(0),
        successful_cycles(0),
        failed_cycles(0) {}
};

/**
 * @brief TCAS Performance Monitor Class
 * 
 * Main class for TCAS performance monitoring and fault detection.
 * Provides DO-178C DAL B compliant performance monitoring capabilities.
 */
class TCASPerformanceMonitor {
public:
    /**
     * @brief Constructor
     * 
     * Initializes TCAS performance monitor
     * 
     * @param tcas_interface Shared pointer to TCAS interface
     */
    TCASPerformanceMonitor(std::shared_ptr<TCASInterface> tcas_interface);
    
    /**
     * @brief Destructor
     */
    virtual ~TCASPerformanceMonitor();
    
    /**
     * @brief Initialize performance monitor
     * 
     * Performs monitor initialization
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode initialize();
    
    /**
     * @brief Start performance monitoring
     * 
     * Begins continuous performance monitoring
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode start();
    
    /**
     * @brief Stop performance monitoring
     * 
     * Stops performance monitoring
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode stop();
    
    /**
     * @brief Update performance metrics
     * 
     * Updates current performance metrics
     * 
     * @return StatusCode indicating update result
     */
    virtual StatusCode updateMetrics();
    
    /**
     * @brief Check for faults
     * 
     * Performs fault detection analysis
     * 
     * @return StatusCode indicating check result
     */
    virtual StatusCode checkForFaults();
    
    /**
     * @brief Get current performance statistics
     * 
     * @return Current performance statistics
     */
    virtual PerformanceStatistics getPerformanceStatistics() const;
    
    /**
     * @brief Get system health status
     * 
     * @return Current system health status
     */
    virtual SystemHealthStatus getSystemHealthStatus() const;
    
    /**
     * @brief Get active alerts
     * 
     * Returns list of active performance alerts
     * 
     * @return Vector of active alerts
     */
    virtual std::vector<PerformanceAlert> getActiveAlerts() const;
    
    /**
     * @brief Set performance thresholds
     * 
     * Configures performance monitoring thresholds
     * 
     * @param thresholds Threshold configuration
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode setPerformanceThresholds(const PerformanceThresholds& thresholds);
    
    /**
     * @brief Get performance thresholds
     * 
     * @return Current performance thresholds
     */
    virtual PerformanceThresholds getPerformanceThresholds() const;
    
    /**
     * @brief Acknowledge alert
     * 
     * Acknowledges a performance alert
     * 
     * @param alert_id Alert identifier
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode acknowledgeAlert(const std::string& alert_id);
    
    /**
     * @brief Clear resolved alerts
     * 
     * Removes resolved alerts from active list
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode clearResolvedAlerts();
    
    /**
     * @brief Set alert callback
     * 
     * Sets callback function for performance alerts
     * 
     * @param callback Function to call on alert
     */
    virtual void setAlertCallback(std::function<void(const PerformanceAlert&)> callback);
    
    /**
     * @brief Perform built-in test
     * 
     * Executes performance monitor self-test
     * 
     * @return StatusCode indicating test results
     */
    virtual StatusCode performBuiltInTest();
    
    /**
     * @brief Get monitoring health metrics
     * 
     * Returns performance monitor health metrics
     * 
     * @return Map of health metrics
     */
    virtual std::map<std::string, double> getMonitoringHealthMetrics() const;

protected:
    /**
     * @brief Monitor processing performance
     * 
     * Monitors TCAS processing performance
     * 
     * @return StatusCode indicating monitoring result
     */
    virtual StatusCode monitorProcessingPerformance();
    
    /**
     * @brief Monitor memory usage
     * 
     * Monitors system memory usage
     * 
     * @return StatusCode indicating monitoring result
     */
    virtual StatusCode monitorMemoryUsage();
    
    /**
     * @brief Monitor timing constraints
     * 
     * Monitors system timing constraints
     * 
     * @return StatusCode indicating monitoring result
     */
    virtual StatusCode monitorTimingConstraints();
    
    /**
     * @brief Monitor communication health
     * 
     * Monitors communication system health
     * 
     * @return StatusCode indicating monitoring result
     */
    virtual StatusCode monitorCommunicationHealth();
    
    /**
     * @brief Detect sensor faults
     * 
     * Detects sensor-related faults
     * 
     * @return StatusCode indicating detection result
     */
    virtual StatusCode detectSensorFaults();
    
    /**
     * @brief Detect processing faults
     * 
     * Detects processing-related faults
     * 
     * @return StatusCode indicating detection result
     */
    virtual StatusCode detectProcessingFaults();
    
    /**
     * @brief Generate alert
     * 
     * Generates a performance alert
     * 
     * @param level Alert severity level
     * @param fault_type Type of fault
     * @param description Alert description
     * @param metrics Associated metrics
     * @return Generated alert
     */
    virtual PerformanceAlert generateAlert(
        PerformanceAlertLevel level,
        FaultType fault_type,
        const std::string& description,
        const std::map<std::string, double>& metrics);
    
    /**
     * @brief Process alert
     * 
     * Processes a generated alert
     * 
     * @param alert Alert to process
     * @return StatusCode indicating processing result
     */
    virtual StatusCode processAlert(const PerformanceAlert& alert);
    
    /**
     * @brief Update health status
     * 
     * Updates system health status
     * 
     * @return StatusCode indicating update result
     */
    virtual StatusCode updateHealthStatus();
    
    /**
     * @brief Calculate statistics
     * 
     * Calculates performance statistics
     * 
     * @return StatusCode indicating calculation result
     */
    virtual StatusCode calculateStatistics();
    
    /**
     * @brief Check threshold violations
     * 
     * Checks for threshold violations
     * 
     * @return StatusCode indicating check result
     */
    virtual StatusCode checkThresholdViolations();

private:
    // System components
    std::shared_ptr<TCASInterface> tcas_interface_;
    
    // Monitoring state
    std::atomic<bool> monitoring_active_;
    std::atomic<bool> shutdown_requested_;
    std::thread monitoring_thread_;
    
    // Performance data
    mutable std::mutex metrics_mutex_;
    PerformanceStatistics performance_stats_;
    SystemHealthStatus health_status_;
    
    // Alert management
    mutable std::mutex alerts_mutex_;
    std::vector<PerformanceAlert> active_alerts_;
    std::queue<PerformanceAlert> alert_queue_;
    std::function<void(const PerformanceAlert&)> alert_callback_;
    
    // Configuration
    mutable std::mutex config_mutex_;
    PerformanceThresholds thresholds_;
    
    // Performance tracking
    std::chrono::steady_clock::time_point start_time_;
    std::chrono::steady_clock::time_point last_update_time_;
    std::queue<std::chrono::milliseconds> processing_times_;
    std::queue<double> memory_usage_history_;
    std::queue<double> latency_history_;
    
    // Fault detection
    std::atomic<uint64_t> fault_count_;
    std::atomic<uint64_t> critical_fault_count_;
    std::chrono::steady_clock::time_point last_fault_time_;
    
    // Health metrics
    mutable std::mutex health_mutex_;
    std::map<std::string, double> health_metrics_;
    
    // Timing constraints
    static constexpr std::chrono::milliseconds MONITORING_INTERVAL{100}; // 10Hz monitoring
    static constexpr std::chrono::milliseconds FAULT_CHECK_INTERVAL{200}; // 5Hz fault check
    static constexpr std::chrono::milliseconds STATS_UPDATE_INTERVAL{1000}; // 1Hz stats update
    static constexpr std::chrono::milliseconds ALERT_TIMEOUT{300000}; // 5 minute alert timeout
    
    // Performance limits
    static constexpr size_t MAX_HISTORY_SIZE = 100;    // Maximum history entries
    static constexpr size_t MAX_ACTIVE_ALERTS = 50;    // Maximum active alerts
    static constexpr double FAULT_RATE_WINDOW_HOURS = 1.0; // Fault rate calculation window
    
    /**
     * @brief Monitoring thread function
     * 
     * Main monitoring loop
     */
    void monitoringThreadFunction();
    
    /**
     * @brief Update performance history
     * 
     * Updates performance history queues
     * 
     * @param processing_time Latest processing time
     * @param memory_usage Latest memory usage
     * @param latency Latest latency
     */
    void updatePerformanceHistory(
        std::chrono::milliseconds processing_time,
        double memory_usage,
        double latency);
    
    /**
     * @brief Calculate moving average
     *
     * Calculates moving average from queue of milliseconds
     *
     * @param queue Queue of milliseconds values
     * @return Moving average
     */
    double calculateMovingAverageMs(const std::queue<std::chrono::milliseconds>& queue) const;

    /**
     * @brief Calculate moving average for doubles
     *
     * Calculates moving average from queue of doubles
     *
     * @param queue Queue of double values
     * @return Moving average
     */
    double calculateMovingAverageDouble(const std::queue<double>& queue) const;
    
    /**
     * @brief Generate unique alert ID
     * 
     * Generates unique identifier for alert
     * 
     * @return Unique alert identifier
     */
    std::string generateAlertId();
    
    /**
     * @brief Get system memory usage
     * 
     * Gets current system memory usage
     * 
     * @return Memory usage in megabytes
     */
    double getSystemMemoryUsage() const;
    
    /**
     * @brief Check alert escalation
     * 
     * Checks if alert should be escalated
     * 
     * @param alert Alert to check
     * @return True if should be escalated
     */
    bool shouldEscalateAlert(const PerformanceAlert& alert) const;
    
    /**
     * @brief Update health metrics
     * 
     * Updates internal health metrics
     */
    void updateHealthMetrics();
};

} // namespace ap