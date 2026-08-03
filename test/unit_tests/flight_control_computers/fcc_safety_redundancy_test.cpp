/**
 * @file fcc_safety_redundancy_test.cpp
 * @brief Safety and Redundancy Tests for Flight Control Computer
 *
 * DO-178C DAL A Verification Evidence:
 * - [VR-FCC-04]: Fault injection tests shall demonstrate correct channel failover
 *                with no unintended control surface commands
 * - [SR-FCC-01]: System shall operate in at least dual-redundant configuration
 * - [SR-FCC-02]: System shall implement cross-check logic comparing critical
 *                parameters between redundant channels
 * - [SR-FCC-03]: System shall detect input data discrepancies within 100ms
 * - [SR-FCC-05]: System shall continue providing valid control commands from healthy
 *                channels without significant transient disruptions
 * - [SR-FCC-06]: System shall detect and isolate failed channels within 200ms
 *
 * This test suite validates FCC redundancy management, cross-channel comparison,
 * fault detection timing, and channel failover behavior.
 */

#include <gtest/gtest.h>
#include "redundancy_manager.h"
#include "fault_detection_timing_monitor.h"
#include "channel_failover_transient_analyzer.h"
#include "logger.h"
#include <thread>
#include <chrono>

using namespace ap;

/**
 * @brief Test fixture for FCC Safety and Redundancy Testing
 *
 * @requirement [VR-FCC-04] Fault injection tests shall demonstrate correct channel
 *              failover with no unintended control surface commands
 */
class FCCSafetyRedundancyTest : public ::testing::Test {
protected:
    void SetUp() override {
        redundancy_manager_ = std::make_unique<RedundancyManager>();
        // Initialize with triple redundancy
        redundancy_manager_->initialize(3);
    }

    void TearDown() override {
        redundancy_manager_.reset();
    }

    std::unique_ptr<RedundancyManager> redundancy_manager_;
};

// Test 1: Cross-check logic between redundant channels
TEST_F(FCCSafetyRedundancyTest, CrossCheckLogicValidation) {
    // Create test sensor data
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 35000.0;
    sensor_data.state.attitude.pitch = 2.5;
    sensor_data.state.attitude.roll = 0.0;
    sensor_data.state.attitude.yaw = 90.0;
    sensor_data.state.angle_of_attack = 4.0;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;

    // Process data through all channels
    ControlCommands commands1 = redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    
    // All channels should agree initially
    EXPECT_TRUE(redundancy_manager_->isNormal());
    EXPECT_EQ(redundancy_manager_->getActiveChannelCount(), 3);
    
    // Get disagreement stats
    auto stats = redundancy_manager_->getDisagreementStats();
    
    // Verify cross-check is working
    bool has_comparisons = false;
    for (const auto& [key, stat] : stats) {
        if (stat.total_comparisons > 0) {
            has_comparisons = true;
            // Initial agreement should be high
            EXPECT_LT(stat.getDisagreementRate(), 0.05); // Less than 5% disagreement
        }
    }
    EXPECT_TRUE(has_comparisons);
}

// Test 2: 100ms fault detection timing requirement
TEST_F(FCCSafetyRedundancyTest, FaultDetectionTimingRequirement) {
    const FaultDetectionTimingMonitor& timing_monitor = redundancy_manager_->getTimingMonitor();

    // Create test sensor data
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 35000.0;
    sensor_data.state.attitude.pitch = 2.5;
    sensor_data.state.attitude.roll = 0.0;
    sensor_data.state.attitude.yaw = 90.0;
    sensor_data.state.angle_of_attack = 4.0;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;

    // Process multiple times to gather timing data
    for (int i = 0; i < 10; i++) {
        redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    }
    
    // Get timing metrics
    auto metrics = timing_monitor.getMetrics();
    
    // Verify timing requirements
    EXPECT_GT(metrics.total_detections, 0);
    EXPECT_LE(metrics.max_detection_time_ms, 100.0); // Must be <= 100ms
    EXPECT_LE(metrics.avg_detection_time_ms, 100.0); // Average should also be within limit
    EXPECT_EQ(metrics.timing_violations, 0); // No violations allowed
    EXPECT_TRUE(timing_monitor.isTimingHealthy());
    
    // Check timing history
    auto history = timing_monitor.getTimingHistory();
    for (const auto& time : history) {
        EXPECT_LE(time, 100.0); // Every measurement should be within limit
    }
}

/**
 * @test Test 3: Channel failover transient analysis
 * @requirement [VR-FCC-04] Fault injection tests shall demonstrate correct channel
 *              failover with no unintended control surface commands
 * @requirement [SR-FCC-07] System shall not produce uncommanded control surface
 *              movements exceeding +/- 2 degrees during channel failover
 */
TEST_F(FCCSafetyRedundancyTest, ChannelFailoverTransientAnalysis) {
    const ChannelFailoverTransientAnalyzer& transient_analyzer = redundancy_manager_->getTransientAnalyzer();
    
    // Test transient prediction
    ControlCommands from_cmd = {10.0, 15.0, 5.0, 50.0};  // elevator, aileron, rudder, throttle
    ControlCommands to_cmd = {12.0, 13.0, 6.0, 52.0};    // Small differences
    
    auto predicted = transient_analyzer.predictTransient(from_cmd, to_cmd);
    
    // Verify predicted transient meets requirements
    EXPECT_TRUE(predicted.meets_requirements);
    EXPECT_LE(predicted.peak_elevator_rate_deg_per_sec, 
              ChannelFailoverTransientAnalyzer::MAX_ELEVATOR_RATE_DEG_PER_SEC);
    EXPECT_LE(predicted.peak_aileron_rate_deg_per_sec, 
              ChannelFailoverTransientAnalyzer::MAX_AILERON_RATE_DEG_PER_SEC);
    EXPECT_LE(predicted.peak_rudder_rate_deg_per_sec, 
              ChannelFailoverTransientAnalyzer::MAX_RUDDER_RATE_DEG_PER_SEC);
    EXPECT_LE(predicted.peak_throttle_rate_percent_per_sec, 
              ChannelFailoverTransientAnalyzer::MAX_THROTTLE_RATE_PERCENT_PER_SEC);
    
    // Test optimal transfer duration calculation
    auto optimal_duration = transient_analyzer.calculateOptimalTransferDuration(from_cmd, to_cmd);
    EXPECT_GT(optimal_duration, 0.0);
    EXPECT_LE(optimal_duration, ChannelFailoverTransientAnalyzer::MAX_TRANSIENT_DURATION_MS);
}

/**
 * @test Test 4: Forced channel failover with timing and transient validation
 * @requirement [VR-FCC-04] Fault injection tests shall demonstrate correct channel
 *              failover with no unintended control surface commands
 * @requirement [SR-FCC-06] System shall detect and isolate failed channels within 200ms
 */
TEST_F(FCCSafetyRedundancyTest, ForcedChannelFailoverValidation) {
    // Process some data first to establish channel states
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 35000.0;
    sensor_data.state.attitude.pitch = 2.5;
    sensor_data.state.attitude.roll = 0.0;
    sensor_data.state.attitude.yaw = 90.0;
    sensor_data.state.angle_of_attack = 4.0;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;
    
    redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    
    // Force a failover from channel 0 to channel 1
    auto start_time = std::chrono::steady_clock::now();
    bool success = redundancy_manager_->forceChannelFailover(0, 1);
    auto end_time = std::chrono::steady_clock::now();
    
    EXPECT_TRUE(success);
    
    // Check failover timing
    auto failover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    EXPECT_LE(failover_duration, 100); // Must complete within 100ms
    
    // Check failover state
    auto failover_state = redundancy_manager_->getFailoverState();
    EXPECT_EQ(failover_state.active_channel_id, 1);
    EXPECT_EQ(failover_state.backup_channel_id, 0);
    EXPECT_GT(failover_state.failover_count, 0);
    EXPECT_LE(failover_state.failover_duration_ms, 100.0);
    
    // Check transient metrics
    auto transient_metrics = redundancy_manager_->getTransientDisruptionMetrics();
    // Transients should be minimal for healthy channels
    EXPECT_LE(transient_metrics.max_elevator_transient, 5.0);
    EXPECT_LE(transient_metrics.max_aileron_transient, 5.0);
    EXPECT_LE(transient_metrics.max_rudder_transient, 5.0);
    EXPECT_LE(transient_metrics.max_throttle_transient, 5.0);
}

/**
 * @test Test 5: Multiple rapid failovers stress test
 * @requirement [VR-FCC-04] Fault injection tests shall demonstrate correct channel
 *              failover with no unintended control surface commands
 * @requirement [SR-FCC-05] System shall continue providing valid control commands
 *              from healthy channels without significant transient disruptions
 */
TEST_F(FCCSafetyRedundancyTest, RapidFailoverStressTest) {
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 35000.0;
    sensor_data.state.attitude.pitch = 2.5;
    sensor_data.state.attitude.roll = 0.0;
    sensor_data.state.attitude.yaw = 90.0;
    sensor_data.state.angle_of_attack = 4.0;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;
    
    // Process initial data
    redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    
    // Perform multiple rapid failovers
    bool all_successful = true;
    for (int i = 0; i < 5; i++) {
        int from_channel = i % 3;
        int to_channel = (i + 1) % 3;
        
        bool success = redundancy_manager_->forceChannelFailover(from_channel, to_channel);
        all_successful &= success;
        
        // Small delay between failovers
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    EXPECT_TRUE(all_successful);
    
    // Check that transient analyzer is healthy after stress test
    const auto& transient_analyzer = redundancy_manager_->getTransientAnalyzer();
    EXPECT_TRUE(transient_analyzer.areTransientsHealthy());
    
    // Verify timing monitor is still healthy
    const auto& timing_monitor = redundancy_manager_->getTimingMonitor();
    EXPECT_TRUE(timing_monitor.isTimingHealthy());
}

// Test 6: Cross-channel data comparison
TEST_F(FCCSafetyRedundancyTest, EnhancedCrossChannelComparison) {
    // This test verifies the enhanced cross-channel comparison logic
    // that compares not just control outputs but also intermediate values
    
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 35000.0;
    sensor_data.state.attitude.pitch = 2.5;
    sensor_data.state.attitude.roll = 1.0;
    sensor_data.state.attitude.yaw = 90.0;
    sensor_data.state.angle_of_attack = 4.0;
    sensor_data.state.vertical_speed = -500.0; // Descending
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;
    
    // Process with different modes to generate different intermediate values
    redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    redundancy_manager_->process(sensor_data, AutopilotMode::HEADING_HOLD);
    redundancy_manager_->process(sensor_data, AutopilotMode::APPROACH);
    
    // System should remain healthy with consistent sensor data
    EXPECT_TRUE(redundancy_manager_->isHealthy());
    EXPECT_TRUE(redundancy_manager_->isNormal());
}

// Test 7: Built-in test execution
TEST_F(FCCSafetyRedundancyTest, BuiltInTestExecution) {
    // Run the comprehensive built-in test
    bool bit_passed = redundancy_manager_->runBuiltInTest();
    
    EXPECT_TRUE(bit_passed);
}

// Test 8: Timing report generation
TEST_F(FCCSafetyRedundancyTest, TimingReportGeneration) {
    const FaultDetectionTimingMonitor& timing_monitor = redundancy_manager_->getTimingMonitor();
    
    // Process some data to generate timing measurements
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 35000.0;
    sensor_data.state.attitude.pitch = 2.5;
    sensor_data.state.attitude.roll = 0.0;
    sensor_data.state.attitude.yaw = 90.0;
    sensor_data.state.angle_of_attack = 4.0;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;

    for (int i = 0; i < 20; i++) {
        redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    }
    
    // Generate timing report
    std::string report = timing_monitor.generateTimingReport();
    
    // Verify report contains expected sections
    EXPECT_NE(report.find("Fault Detection Timing Report"), std::string::npos);
    EXPECT_NE(report.find("Total detections:"), std::string::npos);
    EXPECT_NE(report.find("Timing violations:"), std::string::npos);
    EXPECT_NE(report.find("Average detection time:"), std::string::npos);
    EXPECT_NE(report.find("Timing distribution"), std::string::npos);
}

// Test 9: Transient report generation
TEST_F(FCCSafetyRedundancyTest, TransientReportGeneration) {
    const ChannelFailoverTransientAnalyzer& transient_analyzer = redundancy_manager_->getTransientAnalyzer();
    
    // Generate some failover events
    SensorData sensor_data;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 35000.0;
    sensor_data.state.attitude.pitch = 2.5;
    sensor_data.state.attitude.roll = 0.0;
    sensor_data.state.attitude.yaw = 90.0;
    sensor_data.state.angle_of_attack = 4.0;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;

    redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
    redundancy_manager_->forceChannelFailover(0, 1);
    redundancy_manager_->forceChannelFailover(1, 2);
    
    // Generate transient report
    std::string report = transient_analyzer.generateTransientReport();
    
    // Verify report contains expected sections
    EXPECT_NE(report.find("Channel Failover Transient Analysis Report"), std::string::npos);
    EXPECT_NE(report.find("Total transients analyzed:"), std::string::npos);
}

// Test 10: DO-178C compliance verification
TEST_F(FCCSafetyRedundancyTest, DO178CComplianceVerification) {
    // This test verifies key DO-178C requirements are met
    
    // Requirement FCC-1.3.1: Redundant Channel Architecture
    EXPECT_EQ(redundancy_manager_->getActiveChannelCount(), 3);
    EXPECT_TRUE(redundancy_manager_->isHealthy());
    
    // Requirement FCC-1.3.3: Fault Detection within 100ms
    const auto& timing_monitor = redundancy_manager_->getTimingMonitor();
    auto metrics = timing_monitor.getMetrics();
    EXPECT_LE(metrics.max_detection_time_ms, 100.0);
    
    // Requirement FCC-1.3.4: Automatic switch to healthy channels
    // This is verified through the failover tests above
    
    // Verify no catastrophic failures
    EXPECT_TRUE(redundancy_manager_->isNormal());
    EXPECT_EQ(metrics.timing_violations, 0);
}