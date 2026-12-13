#include "performance_metrics.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <thread>
#include <chrono>
#include <cstdint>
#include <vector>
#include <memory>

namespace ap {
namespace test {

class PerformanceMetricsTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize the performance metrics manager
        PerformanceMetricsManager::getInstance().initialize();
    }
    
    void TearDown() override {
        // Clean up any resources
    }
    
    // Helper method to simulate work for a specified duration
    void simulateWork(std::chrono::milliseconds duration) {
        auto start_time = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start_time < duration) {
            // Busy wait to simulate CPU load
            volatile std::uint64_t sum = 0;
            for (std::uint64_t i = 0; i < 1'000'000; ++i) {
                sum = sum + i;
            }
        }
    }
};

// Test MetricsStatistics class
TEST_F(PerformanceMetricsTest, MetricsStatistics) {
    MetricsStatistics stats(10);
    
    // Add some samples
    stats.addSample(5.0);
    stats.addSample(10.0);
    stats.addSample(15.0);
    stats.addSample(20.0);
    stats.addSample(25.0);
    
    // Check statistics calculations
    EXPECT_EQ(stats.getSampleCount(), 5);
    EXPECT_DOUBLE_EQ(stats.getAverage(), 15.0);
    EXPECT_DOUBLE_EQ(stats.getMinimum(), 5.0);
    EXPECT_DOUBLE_EQ(stats.getMaximum(), 25.0);
    
    // Check that statistics are properly recalculated when exceeding max_samples
    for (int i = 0; i < 10; i++) {
        stats.addSample(100.0);
    }
    
    EXPECT_EQ(stats.getSampleCount(), 10);
    EXPECT_DOUBLE_EQ(stats.getMinimum(), 100.0);
    EXPECT_DOUBLE_EQ(stats.getMaximum(), 100.0);
    EXPECT_DOUBLE_EQ(stats.getAverage(), 100.0);
    
    // Test reset
    stats.reset();
    EXPECT_EQ(stats.getSampleCount(), 0);
}

TEST_F(PerformanceMetricsTest, RetainsRecentMeasurementsInOrderAtCapacity) {
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 PR-SIF-04 DR-SIF-04");
    PerformanceMonitorImpl monitor;
    ASSERT_EQ(monitor.initialize(), StatusCode::OK);
    for (std::size_t n = 0; n < 10003; ++n) {
        ASSERT_EQ(monitor.recordMetric(MetricType::LATENCY, static_cast<double>(n),
                                       MetricUnit::MILLISECONDS, "SensorPipeline", "Bus"),
                  StatusCode::OK);
    }
    const auto entries = monitor.getMetricHistory(10003);
    ASSERT_EQ(entries.size(), 10000U);
    EXPECT_DOUBLE_EQ(entries.front().value, 3.0);
    EXPECT_DOUBLE_EQ(entries.back().value, 10002.0);
    const auto latest = monitor.getMetricHistory(2);
    ASSERT_EQ(latest.size(), 2U);
    EXPECT_DOUBLE_EQ(latest.front().value, 10001.0);
    EXPECT_EQ(latest.back().component, "SensorPipeline");
    EXPECT_EQ(latest.back().operation, "Bus");
    EXPECT_TRUE(monitor.getMetricHistory(0).empty());
}

// Test PerformanceMonitor interface
TEST_F(PerformanceMetricsTest, PerformanceMonitor) {
    PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
    
    // Test recording metrics
    monitor.recordMetric(
        MetricType::EXECUTION_TIME, 
        10.5, 
        MetricUnit::MILLISECONDS, 
        "TestComponent",
        "TestOperation"
    );
    
    // Check that the metric was recorded correctly
    const MetricsStatistics* stats = monitor.getStatistics(
        MetricType::EXECUTION_TIME,
        "TestComponent",
        "TestOperation"
    );
    
    ASSERT_NE(stats, nullptr);
    EXPECT_EQ(stats->getSampleCount(), 1);
    EXPECT_DOUBLE_EQ(stats->getAverage(), 10.5);
    
    // Test operation tracking
    int operation_id = monitor.startOperation("TrackedOperation", "TestComponent");
    simulateWork(std::chrono::milliseconds(50));
    monitor.stopOperation(operation_id);
    
    // Check that the operation was tracked correctly
    stats = monitor.getStatistics(
        MetricType::EXECUTION_TIME,
        "TestComponent",
        "TrackedOperation"
    );
    
    ASSERT_NE(stats, nullptr);
    EXPECT_GE(stats->getSampleCount(), 1);
    EXPECT_GE(stats->getAverage(), 50.0);
}

// Test threshold detection
TEST_F(PerformanceMetricsTest, ThresholdDetection) {
    PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
    
    // Add a threshold
    MetricThreshold threshold;
    threshold.type = MetricType::EXECUTION_TIME;
    threshold.threshold_type = ThresholdType::MAXIMUM;
    threshold.value = 30.0;
    threshold.severity = ErrorSeverity::WARNING;
    threshold.message = "Execution time threshold exceeded";
    
    monitor.addThreshold(threshold, "ThresholdTest", "Operation");
    
    // Record a value below the threshold
    monitor.recordMetric(
        MetricType::EXECUTION_TIME,
        20.0,
        MetricUnit::MILLISECONDS,
        "ThresholdTest",
        "Operation"
    );
    
    // Check thresholds - should not breach
    StatusCode status = monitor.checkThresholds();
    EXPECT_EQ(status, StatusCode::OK);
    
    // Record a value above the threshold
    monitor.recordMetric(
        MetricType::EXECUTION_TIME,
        40.0,
        MetricUnit::MILLISECONDS,
        "ThresholdTest",
        "Operation"
    );
    
    // Check thresholds - should breach
    status = monitor.checkThresholds();
    EXPECT_NE(status, StatusCode::OK);
}

// Test ExecutionTracker
TEST_F(PerformanceMetricsTest, ExecutionTracker) {
    PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
    
    {
        // Create an execution tracker
        std::unique_ptr<ExecutionTracker> tracker = 
            PerformanceMetricsManager::getInstance().trackExecution(
                "TrackedFunction", "TrackerTest");
        
        // Simulate work
        simulateWork(std::chrono::milliseconds(75));
        
        // Record an additional metric within the operation
        tracker->recordMetric(MetricType::CPU_UTILIZATION, 25.0, MetricUnit::PERCENTAGE);
    } // Tracker should stop when it goes out of scope
    
    // Verify execution time was recorded
    const MetricsStatistics* exec_stats = monitor.getStatistics(
        MetricType::EXECUTION_TIME,
        "TrackerTest",
        "TrackedFunction"
    );
    
    ASSERT_NE(exec_stats, nullptr);
    EXPECT_GE(exec_stats->getSampleCount(), 1);
    EXPECT_GE(exec_stats->getAverage(), 75.0);
    
    // Verify CPU utilization was recorded
    const MetricsStatistics* cpu_stats = monitor.getStatistics(
        MetricType::CPU_UTILIZATION,
        "TrackerTest",
        ""
    );
    
    ASSERT_NE(cpu_stats, nullptr);
    EXPECT_GE(cpu_stats->getSampleCount(), 1);
    EXPECT_DOUBLE_EQ(cpu_stats->getAverage(), 25.0);
}

// Test report generation
TEST_F(PerformanceMetricsTest, ReportGeneration) {
    PerformanceMetricsManager& manager = PerformanceMetricsManager::getInstance();
    PerformanceMonitor& monitor = manager.getMonitor();
    
    // Record various metrics
    monitor.recordMetric(
        MetricType::EXECUTION_TIME, 
        15.0, 
        MetricUnit::MILLISECONDS, 
        "FlightControlComputer", 
        "controlLoop"
    );
    
    monitor.recordMetric(
        MetricType::LATENCY, 
        25.0, 
        MetricUnit::MILLISECONDS, 
        "FlightControlComputer", 
        "inputToOutput"
    );
    
    monitor.recordMetric(
        MetricType::CPU_UTILIZATION, 
        45.0, 
        MetricUnit::PERCENTAGE, 
        "FlightControlComputer"
    );
    
    monitor.recordMetric(
        MetricType::TRACKING_ACCURACY, 
        10.0, 
        MetricUnit::FEET, 
        "FlightControlComputer", 
        "altitudeTracking"
    );
    
    // Generate report
    std::string report = manager.generateReport();
    
    // Check that the report contains our metrics
    EXPECT_NE(report.find("controlLoop"), std::string::npos);
    EXPECT_NE(report.find("inputToOutput"), std::string::npos);
    EXPECT_NE(report.find("CPU Utilization"), std::string::npos);
    EXPECT_NE(report.find("Altitude Tracking"), std::string::npos);
}

// Test convenience macros
TEST_F(PerformanceMetricsTest, ConvenienceMacros) {
    // Test AP_RECORD_METRIC macro
    AP_RECORD_METRIC(
        MetricType::EXECUTION_TIME, 
        30.0, 
        MetricUnit::MILLISECONDS, 
        "MacroTest", 
        "GenericMetric"
    );
    
    // Test AP_RECORD_EXECUTION_TIME macro
    AP_RECORD_EXECUTION_TIME(40.0, "MacroTest", "ExecutionTime");
    
    // Test AP_RECORD_CPU_UTILIZATION macro
    AP_RECORD_CPU_UTILIZATION(50.0, "MacroTest");
    
    // Test AP_RECORD_LATENCY macro
    AP_RECORD_LATENCY(60.0, "MacroTest", "Latency");
    
    // Verify the metrics were recorded correctly
    PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
    
    // Check generic metric
    const MetricsStatistics* generic_stats = monitor.getStatistics(
        MetricType::EXECUTION_TIME,
        "MacroTest",
        "GenericMetric"
    );
    
    ASSERT_NE(generic_stats, nullptr);
    EXPECT_EQ(generic_stats->getSampleCount(), 1);
    EXPECT_DOUBLE_EQ(generic_stats->getAverage(), 30.0);
    
    // Check execution time metric
    const MetricsStatistics* exec_stats = monitor.getStatistics(
        MetricType::EXECUTION_TIME,
        "MacroTest",
        "ExecutionTime"
    );
    
    ASSERT_NE(exec_stats, nullptr);
    EXPECT_EQ(exec_stats->getSampleCount(), 1);
    EXPECT_DOUBLE_EQ(exec_stats->getAverage(), 40.0);
    
    // Check CPU utilization metric
    const MetricsStatistics* cpu_stats = monitor.getStatistics(
        MetricType::CPU_UTILIZATION,
        "MacroTest",
        ""
    );
    
    ASSERT_NE(cpu_stats, nullptr);
    EXPECT_EQ(cpu_stats->getSampleCount(), 1);
    EXPECT_DOUBLE_EQ(cpu_stats->getAverage(), 50.0);
    
    // Check latency metric
    const MetricsStatistics* latency_stats = monitor.getStatistics(
        MetricType::LATENCY,
        "MacroTest",
        "Latency"
    );
    
    ASSERT_NE(latency_stats, nullptr);
    EXPECT_EQ(latency_stats->getSampleCount(), 1);
    EXPECT_DOUBLE_EQ(latency_stats->getAverage(), 60.0);
}

// Test with real-time performance tracking on FCC
TEST_F(PerformanceMetricsTest, FCCPerformanceTracking) {
    // Initialize FCC with performance tracking
    PerformanceMetricsManager::getInstance().initialize();
    
    // Create a simulated execution cycle with tracking
    {
        auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
            "controlLoop", "FlightControlComputer");
        
        // Simulate control loop execution with various operations
        {
            auto sensor_tracker = PerformanceMetricsManager::getInstance().trackExecution(
                "processSensorData", "FlightControlComputer");
            simulateWork(std::chrono::milliseconds(5));
        }
        
        {
            auto health_tracker = PerformanceMetricsManager::getInstance().trackExecution(
                "performHealthCheck", "FlightControlComputer");
            simulateWork(std::chrono::milliseconds(2));
        }
        
        {
            auto commands_tracker = PerformanceMetricsManager::getInstance().trackExecution(
                "generateControlCommands", "FlightControlComputer");
            simulateWork(std::chrono::milliseconds(10));
        }
        
        // Record additional metrics
        AP_RECORD_CPU_UTILIZATION(30.0, "FlightControlComputer");
        AP_RECORD_LATENCY(25.0, "FlightControlComputer", "inputToOutput");
    }
    
    // Verify that metrics were captured for all operations
    PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
    
    const MetricsStatistics* control_loop_stats = monitor.getStatistics(
        MetricType::EXECUTION_TIME,
        "FlightControlComputer",
        "controlLoop"
    );
    
    ASSERT_NE(control_loop_stats, nullptr);
    EXPECT_GE(control_loop_stats->getSampleCount(), 1);
    EXPECT_GE(control_loop_stats->getAverage(), 17.0); // At least 17ms (sum of all substeps)
    
    const MetricsStatistics* sensor_stats = monitor.getStatistics(
        MetricType::EXECUTION_TIME,
        "FlightControlComputer",
        "processSensorData"
    );
    
    ASSERT_NE(sensor_stats, nullptr);
    EXPECT_GE(sensor_stats->getSampleCount(), 1);
    EXPECT_GE(sensor_stats->getAverage(), 5.0);
    
    const MetricsStatistics* cpu_stats = monitor.getStatistics(
        MetricType::CPU_UTILIZATION,
        "FlightControlComputer",
        ""
    );
    
    ASSERT_NE(cpu_stats, nullptr);
    EXPECT_GE(cpu_stats->getSampleCount(), 1);
    EXPECT_DOUBLE_EQ(cpu_stats->getAverage(), 30.0);
}

} // namespace test
} // namespace ap
