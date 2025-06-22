#ifndef PERFORMANCE_BOUNDS_VERIFICATION_H
#define PERFORMANCE_BOUNDS_VERIFICATION_H

#include "ap_types.h"
#include "error_management.h"
#include "performance_metrics.h"
#include "performance_measurement_tools.h"
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

enum class BoundType {
    HARD_REAL_TIME,        // Absolute deadline that must not be missed
    SOFT_REAL_TIME,        // Performance degradation acceptable but monitored
    STATISTICAL,           // Statistical performance bound (e.g., 95th percentile)
    AVERAGE,               // Average performance over time window
    THROUGHPUT,            // Minimum throughput requirement
    ACCURACY               // Accuracy bounds for control systems
};

enum class ViolationSeverity {
    MINOR,                 // Performance degraded but still functional
    MAJOR,                 // Significant degradation, may affect safety margins
    CRITICAL,              // Safety-critical bounds violated
    CATASTROPHIC           // Bounds violation could lead to loss of aircraft
};

struct PerformanceBound {
    std::string id;                    // Unique identifier
    std::string description;           // Human-readable description
    std::string subsystem;             // Target subsystem (FCC, FEP, etc.)
    std::string operation;             // Specific operation or function
    BoundType type;                    // Type of bound
    double limit;                      // Bound limit value
    MetricUnit unit;                   // Unit of measurement
    ViolationSeverity severity;        // Severity of violation
    bool enabled;                      // Whether bound is actively monitored
    
    // DO-178C compliance info
    std::string requirement_id;        // Traceability to requirement
    std::string dal_level;             // DAL A/B classification
    
    // Fault tolerance
    double degraded_limit;             // Limit under fault conditions
    double recovery_time_limit;        // Time to recover from violation
};

class BoundsViolation {
public:
    std::string bound_id;
    std::string subsystem;
    std::string operation;
    TimePoint timestamp;
    double measured_value;
    double bound_limit;
    ViolationSeverity severity;
    std::string context;               // Additional context about the violation
    bool under_fault_conditions;      // Whether system was under fault
    double recovery_time;              // Time to recover (if applicable)
    
    std::string toString() const;
};

class SubsystemBoundsMonitor {
public:
    SubsystemBoundsMonitor(const std::string& subsystem_name);
    virtual ~SubsystemBoundsMonitor() = default;
    
    virtual StatusCode initialize() = 0;
    virtual StatusCode addBound(const PerformanceBound& bound) = 0;
    virtual StatusCode recordMeasurement(const std::string& operation, 
                                        double value, 
                                        MetricUnit unit,
                                        const std::string& context = "") = 0;
    virtual std::vector<BoundsViolation> checkBounds() = 0;
    virtual StatusCode setFaultMode(bool fault_active) = 0;
    
    const std::string& getSubsystemName() const { return subsystem_name_; }
    
protected:
    std::string subsystem_name_;
    std::map<std::string, PerformanceBound> bounds_;
    std::atomic<bool> fault_mode_active_{false};
    mutable std::mutex bounds_mutex_;
};

class FCCBoundsMonitor : public SubsystemBoundsMonitor {
public:
    FCCBoundsMonitor();
    
    StatusCode initialize() override;
    StatusCode addBound(const PerformanceBound& bound) override;
    StatusCode recordMeasurement(const std::string& operation, 
                                double value, 
                                MetricUnit unit,
                                const std::string& context = "") override;
    std::vector<BoundsViolation> checkBounds() override;
    StatusCode setFaultMode(bool fault_active) override;
    
    // FCC-specific methods
    StatusCode recordControlLoopTime(double execution_time_ms);
    StatusCode recordSensorToActuatorLatency(double latency_ms);
    StatusCode recordCPUUtilization(double utilization_percent);
    StatusCode recordTrackingAccuracy(const std::string& parameter, double error_value);
    
private:
    void setupFCCBounds();
    bool checkControlLoopTimingBound(double measured_ms);
    bool checkLatencyBound(double measured_ms);
    bool checkCPUUtilizationBound(double measured_percent);
    bool checkTrackingAccuracy(const std::string& parameter, double error);
    
    // Statistics for trending analysis
    std::map<std::string, MetricsStatistics> operation_stats_;
};

class FEPBoundsMonitor : public SubsystemBoundsMonitor {
public:
    FEPBoundsMonitor();
    
    StatusCode initialize() override;
    StatusCode addBound(const PerformanceBound& bound) override;
    StatusCode recordMeasurement(const std::string& operation, 
                                double value, 
                                MetricUnit unit,
                                const std::string& context = "") override;
    std::vector<BoundsViolation> checkBounds() override;
    StatusCode setFaultMode(bool fault_active) override;
    
    // FEP-specific methods
    StatusCode recordInterventionTime(double intervention_time_ms);
    StatusCode recordAoAAccuracy(double aoa_error_degrees);
    StatusCode recordOverrideLatency(double override_latency_ms);
    
private:
    void setupFEPBounds();
    bool checkInterventionTimingBound(double measured_ms);
    bool checkAoAAccuracyBound(double measured_degrees);
    
    std::map<std::string, MetricsStatistics> operation_stats_;
};

class SensorInterfaceBoundsMonitor : public SubsystemBoundsMonitor {
public:
    SensorInterfaceBoundsMonitor();
    
    StatusCode initialize() override;
    StatusCode addBound(const PerformanceBound& bound) override;
    StatusCode recordMeasurement(const std::string& operation, 
                                double value, 
                                MetricUnit unit,
                                const std::string& context = "") override;
    std::vector<BoundsViolation> checkBounds() override;
    StatusCode setFaultMode(bool fault_active) override;
    
    // Sensor-specific methods
    StatusCode recordSensorUpdateRate(const std::string& sensor_type, double rate_hz);
    StatusCode recordPipelineLatency(double latency_ms);
    StatusCode recordFaultDetectionTime(double detection_time_ms);
    StatusCode recordDataAccuracy(const std::string& sensor_type, double accuracy_error);
    
private:
    void setupSensorBounds();
    bool checkUpdateRateBound(const std::string& sensor_type, double measured_hz);
    bool checkPipelineLatencyBound(double measured_ms);
    bool checkFaultDetectionBound(double measured_ms);
    
    std::map<std::string, MetricsStatistics> operation_stats_;
};

class StallProtectionBoundsMonitor : public SubsystemBoundsMonitor {
public:
    StallProtectionBoundsMonitor();
    
    StatusCode initialize() override;
    StatusCode addBound(const PerformanceBound& bound) override;
    StatusCode recordMeasurement(const std::string& operation, 
                                double value, 
                                MetricUnit unit,
                                const std::string& context = "") override;
    std::vector<BoundsViolation> checkBounds() override;
    StatusCode setFaultMode(bool fault_active) override;
    
    // Stall protection specific methods
    StatusCode recordShakerActivationTime(double activation_time_ms);
    StatusCode recordPusherActivationTime(double activation_time_ms);
    StatusCode recordSpeedMargin(double margin_knots);
    StatusCode recordAoAMargin(double margin_degrees);
    
private:
    void setupStallProtectionBounds();
    bool checkShakerTimingBound(double measured_ms);
    bool checkPusherTimingBound(double measured_ms);
    bool checkMarginBounds(const std::string& margin_type, double measured_value);
    
    std::map<std::string, MetricsStatistics> operation_stats_;
};

class AutopilotFlightDirectorBoundsMonitor : public SubsystemBoundsMonitor {
public:
    AutopilotFlightDirectorBoundsMonitor();
    
    StatusCode initialize() override;
    StatusCode addBound(const PerformanceBound& bound) override;
    StatusCode recordMeasurement(const std::string& operation, 
                                double value, 
                                MetricUnit unit,
                                const std::string& context = "") override;
    std::vector<BoundsViolation> checkBounds() override;
    StatusCode setFaultMode(bool fault_active) override;
    
    // AFD-specific methods
    StatusCode recordModeTransitionTime(const std::string& from_mode, 
                                       const std::string& to_mode, 
                                       double transition_time_ms);
    StatusCode recordPilotOverrideResponse(double response_time_ms);
    StatusCode recordAnnunciationUpdate(double update_time_ms);
    
private:
    void setupAFDBounds();
    bool checkModeTransitionBound(double measured_ms);
    bool checkPilotOverrideBound(double measured_ms);
    bool checkAnnunciationBound(double measured_ms);
    
    std::map<std::string, MetricsStatistics> operation_stats_;
};

class PerformanceBoundsVerificationManager {
public:
    static PerformanceBoundsVerificationManager& getInstance();
    
    StatusCode initialize();
    StatusCode shutdown();
    
    // Monitor registration
    StatusCode registerSubsystemMonitor(std::unique_ptr<SubsystemBoundsMonitor> monitor);
    SubsystemBoundsMonitor* getSubsystemMonitor(const std::string& subsystem);
    
    // Global bounds verification
    StatusCode performSystemWideCheck();
    std::vector<BoundsViolation> getAllViolations() const;
    StatusCode clearViolationHistory();
    
    // Fault tolerance
    StatusCode setSystemFaultMode(bool fault_active);
    StatusCode setSubsystemFaultMode(const std::string& subsystem, bool fault_active);
    
    // Reporting and compliance
    StatusCode generateBoundsComplianceReport(const std::string& file_path) const;
    StatusCode exportViolationsToCSV(const std::string& file_path) const;
    StatusCode generateDO178CTimingReport(const std::string& file_path) const;
    
    // Real-time monitoring
    StatusCode enableRealTimeMonitoring(bool enable);
    StatusCode setViolationCallback(std::function<void(const BoundsViolation&)> callback);
    
    // Statistics and analysis
    struct SystemPerformanceStats {
        size_t total_measurements;
        size_t total_violations;
        size_t critical_violations;
        double system_availability_percent;
        std::map<std::string, size_t> violations_by_subsystem;
        std::map<ViolationSeverity, size_t> violations_by_severity;
        TimePoint last_critical_violation;
        double mean_time_between_violations;
    };
    
    SystemPerformanceStats getSystemStats() const;
    
    // Configuration
    StatusCode loadBoundsConfiguration(const std::string& config_file);
    StatusCode saveBoundsConfiguration(const std::string& config_file) const;
    
    // Trend analysis
    bool detectPerformanceTrend(const std::string& subsystem, 
                               const std::string& operation,
                               double& trend_slope) const;
    StatusCode generateTrendAnalysisReport(const std::string& file_path) const;
    
private:
    PerformanceBoundsVerificationManager();
    ~PerformanceBoundsVerificationManager() = default;
    PerformanceBoundsVerificationManager(const PerformanceBoundsVerificationManager&) = delete;
    PerformanceBoundsVerificationManager& operator=(const PerformanceBoundsVerificationManager&) = delete;
    
    void setupStandardBounds();
    void processViolation(const BoundsViolation& violation);
    std::string generateViolationReport(const BoundsViolation& violation) const;
    
    std::map<std::string, std::unique_ptr<SubsystemBoundsMonitor>> subsystem_monitors_;
    std::vector<BoundsViolation> violation_history_;
    std::atomic<bool> real_time_monitoring_enabled_{false};
    std::function<void(const BoundsViolation&)> violation_callback_;
    
    // Thread safety
    mutable std::mutex manager_mutex_;
    mutable std::mutex violation_history_mutex_;
    
    // Statistics
    std::atomic<size_t> total_measurements_{0};
    std::atomic<size_t> total_violations_{0};
    SystemPerformanceStats cached_stats_;
    mutable std::mutex stats_mutex_;
    
    // Integration with existing performance infrastructure
    PerformanceMonitor* performance_monitor_;
    bool initialized_{false};
};

// Convenience macros for bounds monitoring
#define AP_RECORD_BOUNDS_MEASUREMENT(subsystem, operation, value, unit) \
    do { \
        auto* monitor = ap::PerformanceBoundsVerificationManager::getInstance() \
                         .getSubsystemMonitor(subsystem); \
        if (monitor) { \
            monitor->recordMeasurement(operation, value, unit); \
        } \
    } while(0)

#define AP_RECORD_FCC_CONTROL_LOOP_TIME(time_ms) \
    do { \
        auto* monitor = dynamic_cast<ap::FCCBoundsMonitor*>( \
            ap::PerformanceBoundsVerificationManager::getInstance() \
            .getSubsystemMonitor("FlightControlComputer")); \
        if (monitor) { \
            monitor->recordControlLoopTime(time_ms); \
        } \
    } while(0)

#define AP_RECORD_FEP_INTERVENTION_TIME(time_ms) \
    do { \
        auto* monitor = dynamic_cast<ap::FEPBoundsMonitor*>( \
            ap::PerformanceBoundsVerificationManager::getInstance() \
            .getSubsystemMonitor("FlightEnvelopeProtection")); \
        if (monitor) { \
            monitor->recordInterventionTime(time_ms); \
        } \
    } while(0)

#define AP_RECORD_SENSOR_PIPELINE_LATENCY(latency_ms) \
    do { \
        auto* monitor = dynamic_cast<ap::SensorInterfaceBoundsMonitor*>( \
            ap::PerformanceBoundsVerificationManager::getInstance() \
            .getSubsystemMonitor("SensorInterface")); \
        if (monitor) { \
            monitor->recordPipelineLatency(latency_ms); \
        } \
    } while(0)

#define AP_RECORD_STALL_PUSHER_TIME(time_ms) \
    do { \
        auto* monitor = dynamic_cast<ap::StallProtectionBoundsMonitor*>( \
            ap::PerformanceBoundsVerificationManager::getInstance() \
            .getSubsystemMonitor("StallProtection")); \
        if (monitor) { \
            monitor->recordPusherActivationTime(time_ms); \
        } \
    } while(0)

// Performance bounds validation utilities
class BoundsValidationUtilities {
public:
    // Statistical analysis
    static bool isWithinStatisticalBound(const std::vector<double>& measurements,
                                        double bound_limit,
                                        double confidence_level = 0.95);
    
    // Trend detection
    static double calculateTrendSlope(const std::vector<double>& measurements,
                                     const std::vector<TimePoint>& timestamps);
    
    // Fault tolerance analysis
    static double calculateSystemReliability(const std::vector<BoundsViolation>& violations,
                                           const TimePoint& analysis_start,
                                           const TimePoint& analysis_end);
    
    // DO-178C compliance checking
    static bool validateDO178CCompliance(const std::string& subsystem,
                                        const std::vector<BoundsViolation>& violations);
    
    // Safety margin calculation
    static double calculateSafetyMargin(double measured_value,
                                       double bound_limit,
                                       bool higher_is_better = false);
};

} // namespace ap

#endif // PERFORMANCE_BOUNDS_VERIFICATION_H