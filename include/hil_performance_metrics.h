#ifndef HIL_PERFORMANCE_METRICS_H
#define HIL_PERFORMANCE_METRICS_H

#include <memory>
#include <vector>
#include <string>
#include <chrono>
#include <mutex>
#include <atomic>
#include <map>
#include <fstream>

#include "ap_types.h"

namespace ap {
namespace test {

/**
 * @brief Comprehensive performance metrics collection for HIL testing
 * 
 * Provides detailed performance monitoring for all critical autopilot components
 * including timing, throughput, CPU utilization, and certification compliance metrics.
 */
class HILPerformanceMetrics {
public:
    /**
     * @brief Performance metrics snapshot
     */
    struct MetricsSnapshot {
        // Timing metrics (ms)
        double fcc_execution_time_ms = 0.0;
        double sensor_pipeline_latency_ms = 0.0;
        double fep_response_time_ms = 0.0;
        double sps_response_time_ms = 0.0;
        double loop_latency_ms = 0.0;
        
        // Throughput metrics
        double sensor_update_rate_hz = 0.0;
        double control_loop_rate_hz = 0.0;
        double data_logging_rate_hz = 0.0;
        
        // CPU utilization
        double cpu_utilization_percent = 0.0;
        
        // Memory usage (if available)
        double memory_usage_mb = 0.0;
        
        // Timestamp
        std::chrono::high_resolution_clock::time_point timestamp;
    };
    
    /**
     * @brief Certification compliance metrics
     */
    struct ComplianceMetrics {
        // DO-178C DAL A/B timing requirements
        bool fcc_timing_compliant = true;          // < 20ms execution time
        bool sensor_latency_compliant = true;      // < 50ms pipeline latency
        bool fep_response_compliant = true;        // < 200ms response time
        bool sps_shaker_compliant = true;          // < 100ms response time
        bool sps_pusher_compliant = true;          // < 1000ms response time
        bool cpu_utilization_compliant = true;    // < 70% utilization
        
        // Performance requirements
        bool altitude_accuracy_compliant = true;   // ±50 ft
        bool heading_accuracy_compliant = true;    // ±2°
        bool speed_accuracy_compliant = true;      // ±3 knots
        
        // Fault detection requirements
        bool fault_detection_compliant = true;     // < 200ms detection time
        
        // Overall compliance
        bool overall_compliant = true;
        
        // Violation counts
        int timing_violations = 0;
        int performance_violations = 0;
        int safety_violations = 0;
        
        // Test duration and coverage
        double test_duration_sec = 0.0;
        double coverage_percent = 0.0;
    };

public:
    HILPerformanceMetrics();
    ~HILPerformanceMetrics();
    
    // Initialize metrics collection
    bool initialize(const std::string& log_directory, const std::string& test_name);
    
    // Record timing measurements
    void recordFCCExecutionTime(double time_ms);
    void recordSensorPipelineLatency(double latency_ms);
    void recordFEPResponseTime(double response_ms);
    void recordSPSResponseTime(double response_ms);
    void recordLoopLatency(double latency_ms);
    
    // Record throughput measurements
    void recordSensorUpdateRate(double rate_hz);
    void recordControlLoopRate(double rate_hz);
    void recordDataLoggingRate(double rate_hz);
    
    // Record system resource usage
    void recordCPUUtilization(double cpu_percent);
    void recordMemoryUsage(double memory_mb);
    
    // Record performance errors
    void recordAltitudeError(double error_ft);
    void recordHeadingError(double error_deg);
    void recordSpeedError(double error_kts);
    
    // Record fault detection timing
    void recordFaultDetectionTime(double detection_time_ms);
    
    // Get current metrics snapshot
    MetricsSnapshot getCurrentMetrics() const;
    
    // Get compliance status
    ComplianceMetrics getComplianceStatus() const;
    
    // Generate performance reports
    void generateTimingReport(const std::string& output_file) const;
    void generateThroughputReport(const std::string& output_file) const;
    void generateComplianceReport(const std::string& output_file) const;
    void generateSummaryReport(const std::string& output_file) const;
    
    // Real-time monitoring
    void startRealtimeMonitoring(double sample_rate_hz = 10.0);
    void stopRealtimeMonitoring();
    
    // Statistical analysis
    struct Statistics {
        double min = 0.0;
        double max = 0.0;
        double mean = 0.0;
        double std_dev = 0.0;
        double percentile_95 = 0.0;
        double percentile_99 = 0.0;
        int sample_count = 0;
    };
    
    Statistics getTimingStatistics(const std::string& metric_name) const;
    Statistics getThroughputStatistics(const std::string& metric_name) const;
    
    // Reset all metrics
    void reset();
    
    // Finalize and save all data
    void finalize();

private:
    // Metric storage
    struct MetricData {
        std::vector<double> values;
        std::vector<std::chrono::high_resolution_clock::time_point> timestamps;
        double min_value = std::numeric_limits<double>::max();
        double max_value = std::numeric_limits<double>::lowest();
        double sum = 0.0;
        int count = 0;
        
        void addValue(double value) {
            values.push_back(value);
            timestamps.push_back(std::chrono::high_resolution_clock::now());
            min_value = std::min(min_value, value);
            max_value = std::max(max_value, value);
            sum += value;
            count++;
        }
        
        Statistics getStatistics() const;
    };
    
    mutable std::mutex metrics_mutex_;
    
    // Timing metrics
    MetricData fcc_execution_times_;
    MetricData sensor_pipeline_latencies_;
    MetricData fep_response_times_;
    MetricData sps_response_times_;
    MetricData loop_latencies_;
    
    // Throughput metrics
    MetricData sensor_update_rates_;
    MetricData control_loop_rates_;
    MetricData data_logging_rates_;
    
    // System resource metrics
    MetricData cpu_utilization_;
    MetricData memory_usage_;
    
    // Performance error metrics
    MetricData altitude_errors_;
    MetricData heading_errors_;
    MetricData speed_errors_;
    
    // Fault detection metrics
    MetricData fault_detection_times_;
    
    // Configuration and requirements
    struct Requirements {
        double max_fcc_execution_ms = 20.0;
        double max_sensor_latency_ms = 50.0;
        double max_fep_response_ms = 200.0;
        double max_sps_shaker_ms = 100.0;
        double max_sps_pusher_ms = 1000.0;
        double max_cpu_utilization = 70.0;
        double max_altitude_error_ft = 50.0;
        double max_heading_error_deg = 2.0;
        double max_speed_error_kts = 3.0;
        double max_fault_detection_ms = 200.0;
    } requirements_;
    
    // Logging
    std::string log_directory_;
    std::string test_name_;
    std::ofstream metrics_log_;
    bool logging_enabled_ = false;
    
    // Real-time monitoring
    std::atomic<bool> monitoring_active_{false};
    std::thread monitoring_thread_;
    double monitoring_rate_hz_ = 10.0;
    
    // Test timing
    std::chrono::high_resolution_clock::time_point test_start_time_;
    
    // Internal methods
    void monitoringLoop();
    void logMetricsSnapshot(const MetricsSnapshot& snapshot);
    bool checkCompliance(const std::string& metric_name, double value, double limit) const;
    void writeCSVHeader(std::ofstream& file) const;
    void writeCSVData(std::ofstream& file, const MetricsSnapshot& snapshot) const;
    Statistics calculateStatistics(const std::vector<double>& values) const;
};

/**
 * @brief Performance benchmark utilities
 */
class HILPerformanceBenchmark {
public:
    // Benchmark specific component performance
    static void benchmarkFCCPerformance(HILPerformanceMetrics& metrics, 
                                       std::shared_ptr<FlightControlComputer> fcc,
                                       int iterations = 1000);
    
    static void benchmarkSensorPipeline(HILPerformanceMetrics& metrics,
                                       std::shared_ptr<DataFusionManager> dfm,
                                       int iterations = 1000);
    
    static void benchmarkFEPResponse(HILPerformanceMetrics& metrics,
                                   std::shared_ptr<FlightEnvelopeProtection> fep,
                                   int iterations = 100);
    
    static void benchmarkSPSResponse(HILPerformanceMetrics& metrics,
                                   std::shared_ptr<StallProtectionSystem> sps,
                                   int iterations = 100);
    
    // Stress testing
    static void stressTestCPUUtilization(HILPerformanceMetrics& metrics,
                                        double target_utilization = 80.0,
                                        double duration_sec = 60.0);
    
    static void stressTestMemoryUsage(HILPerformanceMetrics& metrics,
                                    double max_memory_mb = 1024.0,
                                    double duration_sec = 60.0);
    
    // Certification compliance validation
    static bool validateDO178CCompliance(const HILPerformanceMetrics& metrics);
    static bool validateARP4754ACompliance(const HILPerformanceMetrics& metrics);
    static bool validatePerformanceRequirements(const HILPerformanceMetrics& metrics);
    
    // Generate certification evidence
    static void generateCertificationEvidence(const HILPerformanceMetrics& metrics,
                                             const std::string& output_directory);
};

} // namespace test
} // namespace ap

#endif // HIL_PERFORMANCE_METRICS_H