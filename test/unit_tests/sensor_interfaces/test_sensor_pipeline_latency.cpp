/**
 * @file test_sensor_pipeline_latency.cpp
 * @brief Unit tests for end-to-end sensor pipeline latency measurement
 */

#include <gtest/gtest.h>
#include "sensor_pipeline_end_to_end_latency.h"
#include <thread>
#include <chrono>
#include <random>

namespace autopilot {
namespace sensors {
namespace test {

class SensorPipelineLatencyTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure for testing
        config_.max_end_to_end_latency_ms = 50.0;  // DO-178C requirement
        config_.max_sensor_to_fusion_ms = 30.0;
        config_.max_fusion_to_output_ms = 20.0;
        config_.warning_threshold_percent = 80.0;
        config_.error_threshold_percent = 100.0;
        config_.enable_detailed_breakdown = true;
        config_.measurement_history_size = 1000;

        tracker_ = std::make_unique<EndToEndSensorPipelineLatency>(config_);
    }

    void TearDown() override {
        tracker_.reset();
    }

    // Helper to simulate sensor processing with controlled timing
    void simulateSensorCycle(const std::string& sensor_type,
                           double hw_read_ms,
                           double driver_ms,
                           double validation_ms,
                           double fault_detection_ms,
                           double fusion_ms,
                           double output_ms) {

        uint64_t cycle_id = tracker_->startSensorCycle(sensor_type);

        std::this_thread::sleep_for(std::chrono::microseconds(
            static_cast<int>(hw_read_ms * 1000)));
        tracker_->markRawSensorReadComplete(cycle_id);

        std::this_thread::sleep_for(std::chrono::microseconds(
            static_cast<int>(driver_ms * 1000)));
        tracker_->markDriverProcessingComplete(cycle_id);

        std::this_thread::sleep_for(std::chrono::microseconds(
            static_cast<int>(validation_ms * 1000)));
        tracker_->markValidationComplete(cycle_id);

        std::this_thread::sleep_for(std::chrono::microseconds(
            static_cast<int>(fault_detection_ms * 1000)));
        tracker_->markFaultDetectionComplete(cycle_id);

        std::this_thread::sleep_for(std::chrono::microseconds(
            static_cast<int>(fusion_ms * 1000)));
        tracker_->markFusionInputReady(cycle_id);
        tracker_->markFusionProcessingComplete(cycle_id);

        std::this_thread::sleep_for(std::chrono::microseconds(
            static_cast<int>(output_ms * 1000)));
        tracker_->markOutputAvailable(cycle_id);

        tracker_->completeSensorCycle(cycle_id);
    }

protected:
    EndToEndLatencyConfig config_;
    std::unique_ptr<EndToEndSensorPipelineLatency> tracker_;
};

// Test 1: Basic cycle tracking
TEST_F(SensorPipelineLatencyTest, BasicCycleTracking) {
    // Start a sensor cycle
    uint64_t cycle_id = tracker_->startSensorCycle("GPS");

    // Mark stages with minimal delays
    std::this_thread::sleep_for(std::chrono::microseconds(100));
    tracker_->markRawSensorReadComplete(cycle_id);

    std::this_thread::sleep_for(std::chrono::microseconds(200));
    tracker_->markDriverProcessingComplete(cycle_id);

    std::this_thread::sleep_for(std::chrono::microseconds(150));
    tracker_->markValidationComplete(cycle_id);

    std::this_thread::sleep_for(std::chrono::microseconds(100));
    tracker_->markFaultDetectionComplete(cycle_id);

    std::this_thread::sleep_for(std::chrono::microseconds(300));
    tracker_->markFusionInputReady(cycle_id);
    tracker_->markFusionProcessingComplete(cycle_id);

    std::this_thread::sleep_for(std::chrono::microseconds(100));
    tracker_->markOutputAvailable(cycle_id);

    // Complete the cycle
    double total_latency = tracker_->completeSensorCycle(cycle_id);

    // Verify total is reasonable (accounting for timing overhead)
    EXPECT_GT(total_latency, 0.5);  // At least 0.5ms
    EXPECT_LT(total_latency, 5.0);  // Less than 5ms
}

// Test 2: Latency within requirements
TEST_F(SensorPipelineLatencyTest, LatencyWithinRequirements) {
    // Simulate cycles well within 50ms requirement
    std::vector<std::string> sensor_types = {"GPS", "INS", "AirData"};

    for (const auto& sensor : sensor_types) {
        simulateSensorCycle(sensor, 2.0, 3.0, 2.0, 1.0, 5.0, 1.0);  // Total ~14ms
    }

    // Verify all meet requirements
    EXPECT_TRUE(tracker_->meetsTimingRequirements());

    // Check statistics
    auto stats = tracker_->getLatencyStatistics();
    EXPECT_EQ(stats.total_samples, 3);
    EXPECT_EQ(stats.violations_count, 0);
    EXPECT_DOUBLE_EQ(stats.compliance_percentage, 100.0);
}

// Test 3: Latency violations
TEST_F(SensorPipelineLatencyTest, LatencyViolations) {
    size_t violation_count = 0;

    // Set up violation callback
    tracker_->setViolationCallback(
        [&violation_count](const SensorCycleLatency& cycle) {
            violation_count++;
            EXPECT_FALSE(cycle.meets_requirement);
            EXPECT_GT(cycle.total_end_to_end_latency_ms, 50.0);
        }
    );

    // Simulate cycles exceeding 50ms requirement
    simulateSensorCycle("GPS", 10.0, 15.0, 10.0, 8.0, 12.0, 5.0);  // Total ~60ms
    simulateSensorCycle("INS", 12.0, 18.0, 12.0, 10.0, 15.0, 8.0);  // Total ~75ms

    // Verify violations
    EXPECT_EQ(violation_count, 2);
    EXPECT_FALSE(tracker_->meetsTimingRequirements());

    auto stats = tracker_->getLatencyStatistics();
    EXPECT_EQ(stats.violations_count, 2);
    EXPECT_LT(stats.compliance_percentage, 100.0);
}

// Test 4: Per-sensor statistics
TEST_F(SensorPipelineLatencyTest, PerSensorStatistics) {
    // Generate different latency profiles for each sensor
    for (int i = 0; i < 10; ++i) {
        simulateSensorCycle("GPS", 1.0, 2.0, 1.0, 0.5, 3.0, 0.5);     // ~8ms
        simulateSensorCycle("INS", 0.5, 1.0, 0.5, 0.3, 2.0, 0.2);     // ~4.5ms
        simulateSensorCycle("AirData", 2.0, 3.0, 2.0, 1.0, 4.0, 1.0); // ~13ms
    }

    // Check per-sensor statistics
    auto gps_stats = tracker_->getLatencyStatistics("GPS");
    auto ins_stats = tracker_->getLatencyStatistics("INS");
    auto airdata_stats = tracker_->getLatencyStatistics("AirData");

    EXPECT_EQ(gps_stats.total_samples, 10);
    EXPECT_EQ(ins_stats.total_samples, 10);
    EXPECT_EQ(airdata_stats.total_samples, 10);

    // INS should have lowest latency
    EXPECT_LT(ins_stats.mean_latency_ms, gps_stats.mean_latency_ms);
    EXPECT_LT(ins_stats.mean_latency_ms, airdata_stats.mean_latency_ms);
}

// Test 5: Worst-case analysis
TEST_F(SensorPipelineLatencyTest, WorstCaseAnalysis) {
    // Generate cycles with increasing latency
    for (int i = 0; i < 20; ++i) {
        double base_latency = 5.0 + i * 2.0;  // 5ms to 43ms
        simulateSensorCycle("GPS",
            base_latency * 0.1,   // hw_read
            base_latency * 0.2,   // driver
            base_latency * 0.15,  // validation
            base_latency * 0.1,   // fault_detection
            base_latency * 0.35,  // fusion
            base_latency * 0.1    // output
        );
    }

    auto wcet = tracker_->getWorstCaseAnalysis();

    EXPECT_TRUE(wcet.find("GPS") != wcet.end());
    EXPECT_TRUE(wcet.find("OVERALL") != wcet.end());

    // Worst case should be around 43ms
    EXPECT_GT(wcet["GPS"], 40.0);
    EXPECT_LT(wcet["GPS"], 50.0);
}

// Test 6: Fusion cycle tracking
TEST_F(SensorPipelineLatencyTest, FusionCycleTracking) {
    // Start fusion cycle
    uint64_t fusion_id = tracker_->startFusionCycle();

    // Track fusion stages
    tracker_->markTimeSynchronizationComplete(fusion_id, 0.5);
    tracker_->markKalmanPredictionComplete(fusion_id, 2.0);
    tracker_->markMeasurementUpdateComplete(fusion_id, 3.5);
    tracker_->markStateCorrectionComplete(fusion_id, 1.0);

    // Complete fusion
    double total_fusion = tracker_->completeFusionCycle(fusion_id);

    // Verify total matches sum of stages
    EXPECT_DOUBLE_EQ(total_fusion, 7.0);  // 0.5 + 2.0 + 3.5 + 1.0
}

// Test 7: Certification evidence
TEST_F(SensorPipelineLatencyTest, CertificationEvidence) {
    // Generate mix of good and bad cycles
    for (int i = 0; i < 100; ++i) {
        if (i % 20 == 0) {
            // 5% violations
            simulateSensorCycle("GPS", 10.0, 15.0, 10.0, 8.0, 12.0, 5.0);  // ~60ms
        } else {
            // Within requirement
            simulateSensorCycle("GPS", 2.0, 3.0, 2.0, 1.0, 5.0, 1.0);  // ~14ms
        }
    }

    auto evidence = tracker_->getCertificationEvidence();

    // Verify evidence
    EXPECT_EQ(evidence.overall_statistics.total_samples, 100);
    EXPECT_EQ(evidence.overall_statistics.violations_count, 5);
    EXPECT_DOUBLE_EQ(evidence.overall_statistics.compliance_percentage, 95.0);
    EXPECT_FALSE(evidence.meets_latency_requirement);  // Due to violations
    EXPECT_GT(evidence.worst_case_latency_ms, 50.0);
}

// Test 8: Timing analysis report
TEST_F(SensorPipelineLatencyTest, TimingAnalysisReport) {
    // Generate some test data
    simulateSensorCycle("GPS", 2.0, 3.0, 2.0, 1.0, 5.0, 1.0);
    simulateSensorCycle("INS", 1.0, 2.0, 1.0, 0.5, 3.0, 0.5);
    simulateSensorCycle("GPS", 60.0, 0.0, 0.0, 0.0, 0.0, 0.0);  // Violation

    std::string report = tracker_->generateTimingAnalysisReport();

    // Verify report contains key elements
    EXPECT_NE(report.find("DO-178C Section 3.2"), std::string::npos);
    EXPECT_NE(report.find("OVERALL COMPLIANCE:"), std::string::npos);
    EXPECT_NE(report.find("PER-SENSOR ANALYSIS:"), std::string::npos);
    EXPECT_NE(report.find("WORST CASE ANALYSIS:"), std::string::npos);
    EXPECT_NE(report.find("RECENT VIOLATIONS:"), std::string::npos);
}

// Test 9: RAII cycle tracker
TEST_F(SensorPipelineLatencyTest, ScopedCycleTracker) {
    double total_latency = 0.0;

    {
        ScopedSensorCycleTracker cycle_tracker(*tracker_, "GPS");

        std::this_thread::sleep_for(std::chrono::microseconds(100));
        cycle_tracker.markRawSensorReadComplete();

        std::this_thread::sleep_for(std::chrono::microseconds(200));
        cycle_tracker.markDriverProcessingComplete();

        std::this_thread::sleep_for(std::chrono::microseconds(150));
        cycle_tracker.markValidationComplete();

        std::this_thread::sleep_for(std::chrono::microseconds(100));
        cycle_tracker.markFaultDetectionComplete();

        std::this_thread::sleep_for(std::chrono::microseconds(300));
        cycle_tracker.markFusionInputReady();
        cycle_tracker.markFusionProcessingComplete();

        std::this_thread::sleep_for(std::chrono::microseconds(100));
        cycle_tracker.markOutputAvailable();

        total_latency = cycle_tracker.complete();
    }

    // Verify cycle was completed
    EXPECT_GT(total_latency, 0.0);

    auto cycles = tracker_->getRecentCycles(1, "GPS");
    EXPECT_EQ(cycles.size(), 1);
}

// Test 10: Latency trend monitoring
TEST_F(SensorPipelineLatencyTest, LatencyTrendMonitoring) {
    LatencyTrendMonitor trend_monitor(config_);

    // Simulate increasing latency trend
    for (int i = 0; i < 50; ++i) {
        double latency = 20.0 + i * 0.5;  // 20ms to 44.5ms
        trend_monitor.recordLatency("GPS", latency);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // Analyze trend
    auto trend = trend_monitor.analyzeTrend("GPS");

    EXPECT_TRUE(trend.trending_toward_violation);
    EXPECT_GT(trend.trend_slope_ms_per_sample, 0.0);
    EXPECT_GT(trend.confidence_level, 0.8);  // Should have high confidence
    EXPECT_GT(trend.estimated_time_to_violation_s, 0.0);

    // Predict future latency
    double future_latency = trend_monitor.predictLatency("GPS", std::chrono::seconds(10));
    EXPECT_GT(future_latency, trend.current_value_ms);
}

// Test 11: Performance timing
TEST_F(SensorPipelineLatencyTest, PerformanceTiming) {
    const size_t num_cycles = 1000;

    auto start_time = std::chrono::high_resolution_clock::now();

    for (size_t i = 0; i < num_cycles; ++i) {
        uint64_t cycle_id = tracker_->startSensorCycle("GPS");

        // Mark all stages immediately (no delays)
        tracker_->markRawSensorReadComplete(cycle_id);
        tracker_->markDriverProcessingComplete(cycle_id);
        tracker_->markValidationComplete(cycle_id);
        tracker_->markFaultDetectionComplete(cycle_id);
        tracker_->markFusionInputReady(cycle_id);
        tracker_->markFusionProcessingComplete(cycle_id);
        tracker_->markOutputAvailable(cycle_id);

        tracker_->completeSensorCycle(cycle_id);
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time).count();

    double avg_time_us = static_cast<double>(duration) / num_cycles;

    // Tracking should be fast (< 100 microseconds per cycle)
    EXPECT_LT(avg_time_us, 100.0)
        << "Average tracking time: " << avg_time_us << " microseconds";

    std::cout << "Latency tracking performance: "
              << avg_time_us << " microseconds per cycle" << std::endl;
}

// Test 12: Export timing data
TEST_F(SensorPipelineLatencyTest, ExportTimingData) {
    // Generate test data
    simulateSensorCycle("GPS", 2.0, 3.0, 2.0, 1.0, 5.0, 1.0);
    simulateSensorCycle("INS", 1.0, 2.0, 1.0, 0.5, 3.0, 0.5);

    // Export as CSV
    std::string csv_data = tracker_->exportTimingData("CSV");
    EXPECT_NE(csv_data.find("cycle_id,sensor_type,total_latency_ms"), std::string::npos);
    EXPECT_NE(csv_data.find("GPS"), std::string::npos);
    EXPECT_NE(csv_data.find("INS"), std::string::npos);

    // Export as JSON
    std::string json_data = tracker_->exportTimingData("JSON");
    EXPECT_NE(json_data.find("\"cycles\":"), std::string::npos);
    EXPECT_NE(json_data.find("\"sensor_type\":"), std::string::npos);
    EXPECT_NE(json_data.find("\"total_latency_ms\":"), std::string::npos);
}

// Test 13: Self-test
TEST_F(SensorPipelineLatencyTest, SelfTest) {
    EXPECT_TRUE(tracker_->performSelfTest());
}

// Test 14: Reset statistics
TEST_F(SensorPipelineLatencyTest, ResetStatistics) {
    // Generate some data
    simulateSensorCycle("GPS", 2.0, 3.0, 2.0, 1.0, 5.0, 1.0);
    simulateSensorCycle("INS", 1.0, 2.0, 1.0, 0.5, 3.0, 0.5);

    // Verify data exists
    auto stats_before = tracker_->getLatencyStatistics();
    EXPECT_GT(stats_before.total_samples, 0);

    // Reset
    tracker_->resetStatistics();

    // Verify cleared
    auto stats_after = tracker_->getLatencyStatistics();
    EXPECT_EQ(stats_after.total_samples, 0);
}

// Test 15: Concurrent sensor processing
TEST_F(SensorPipelineLatencyTest, ConcurrentSensorProcessing) {
    std::vector<std::thread> threads;
    std::atomic<size_t> completed_cycles{0};

    // Launch multiple sensor threads
    for (int i = 0; i < 5; ++i) {
        threads.emplace_back([this, i, &completed_cycles]() {
            std::string sensor_name = "SENSOR_" + std::to_string(i);

            for (int j = 0; j < 10; ++j) {
                simulateSensorCycle(sensor_name, 1.0, 2.0, 1.0, 0.5, 3.0, 0.5);
                completed_cycles++;
            }
        });
    }

    // Wait for all threads
    for (auto& t : threads) {
        t.join();
    }

    // Verify all cycles were tracked
    EXPECT_EQ(completed_cycles.load(), 50);

    auto stats = tracker_->getLatencyStatistics();
    EXPECT_EQ(stats.total_samples, 50);
}

} // namespace test
} // namespace sensors
} // namespace autopilot

// Test main
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}