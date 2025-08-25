#include <gtest/gtest.h>
#include "cross_channel_monitor.h"
#include "automatic_channel_switching.h"
#include "worst_case_execution_validator.h"
#include "redundancy_manager.h"
#include <chrono>
#include <thread>
#include <random>

namespace ap {
namespace test {

class FCCRedundancyEnhancementsTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize components
        cross_channel_monitor_ = std::make_unique<CrossChannelMonitor>();
        channel_switcher_ = std::make_unique<AutomaticChannelSwitching>();
        wcet_validator_ = std::make_unique<WorstCaseExecutionValidator>();
        
        cross_channel_monitor_->initialize();
        channel_switcher_->initialize(3);  // 3 channels
        wcet_validator_->initialize();
    }
    
    // Helper to create test cross-channel data
    CrossChannelData createTestChannelData(int channel_id, double deviation = 0.0) {
        CrossChannelData data;
        
        // Base control commands
        data.commands.elevator = 5.0 + deviation;
        data.commands.aileron = -2.0 + deviation * 0.5;
        data.commands.rudder = 0.5 + deviation * 0.2;
        data.commands.throttle = 75.0 + deviation * 2.0;
        
        // Error signals
        data.pitch_error = 2.0 + deviation * 0.3;
        data.roll_error = -1.0 + deviation * 0.2;
        data.yaw_error = 0.5 + deviation * 0.1;
        data.altitude_error = 10.0 + deviation;
        data.airspeed_error = 5.0 + deviation * 0.5;
        
        // Integrator states
        data.integrator_pitch = 1.0 + deviation * 0.1;
        data.integrator_roll = -0.5 + deviation * 0.05;
        data.integrator_altitude = 2.0 + deviation * 0.2;
        
        // Performance metrics
        data.computation_time = 15.0 + deviation * 2.0;
        data.cpu_load = 45.0 + deviation * 5.0;
        
        data.timestamp = std::chrono::steady_clock::now();
        data.valid = true;
        
        return data;
    }
    
    // Helper to create channel health info
    ChannelHealthInfo createChannelHealthInfo(int channel_id, 
                                            ChannelStatus status = ChannelStatus::ACTIVE,
                                            double health = 100.0) {
        ChannelHealthInfo info;
        info.channel_id = channel_id;
        info.status = status;
        info.health_percentage = health;
        info.last_cycle_time = 15.0;
        info.recent_fault_count = 0;
        return info;
    }
    
    std::unique_ptr<CrossChannelMonitor> cross_channel_monitor_;
    std::unique_ptr<AutomaticChannelSwitching> channel_switcher_;
    std::unique_ptr<WorstCaseExecutionValidator> wcet_validator_;
};

// Test cross-channel comparison with matching channels
TEST_F(FCCRedundancyEnhancementsTest, CrossChannelComparison_MatchingChannels) {
    // Create identical channel data
    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1, 2};
    
    for (int id : channel_ids) {
        channel_data.push_back(createTestChannelData(id, 0.0));  // No deviation
    }
    
    // Perform comparison
    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);
    
    // Verify all channels agree
    EXPECT_TRUE(result.all_channels_agree);
    EXPECT_EQ(result.channels_compared, 3);
    EXPECT_NEAR(result.max_deviation, 0.0, 0.001);
    
    // Verify no mismatched parameters
    for (const auto& pair_result : result.pair_results) {
        EXPECT_TRUE(pair_result.channels_agree);
        EXPECT_TRUE(pair_result.mismatched_parameters.empty());
    }
}

// Test cross-channel comparison with deviating channel
TEST_F(FCCRedundancyEnhancementsTest, CrossChannelComparison_DeviatingChannel) {
    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1, 2};
    
    // Channels 0 and 1 match, channel 2 deviates
    channel_data.push_back(createTestChannelData(0, 0.0));
    channel_data.push_back(createTestChannelData(1, 0.0));
    channel_data.push_back(createTestChannelData(2, 0.5));  // Significant deviation
    
    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);
    
    // Verify disagreement detected
    EXPECT_FALSE(result.all_channels_agree);
    EXPECT_GT(result.max_deviation, 0.0);
    
    // Find which pairs disagree
    int disagreement_count = 0;
    for (const auto& pair_result : result.pair_results) {
        if (!pair_result.channels_agree) {
            disagreement_count++;
            // Channel 2 should be involved in all disagreements
            EXPECT_TRUE(pair_result.channel_a == 2 || pair_result.channel_b == 2);
        }
    }
    
    // Channels 0-2 and 1-2 should disagree
    EXPECT_EQ(disagreement_count, 2);
}

// Test automatic channel switching decision making
TEST_F(FCCRedundancyEnhancementsTest, AutomaticChannelSwitch_HealthDegradation) {
    std::vector<ChannelHealthInfo> channel_info;
    std::vector<ControlCommands> commands;
    
    // Channel 0 is degraded, channels 1 and 2 are healthy
    channel_info.push_back(createChannelHealthInfo(0, ChannelStatus::DEGRADED, 25.0));
    channel_info.push_back(createChannelHealthInfo(1, ChannelStatus::ACTIVE, 95.0));
    channel_info.push_back(createChannelHealthInfo(2, ChannelStatus::ACTIVE, 90.0));
    
    // Create matching commands (no disagreement)
    for (int i = 0; i < 3; i++) {
        ControlCommands cmd;
        cmd.elevator = 5.0;
        cmd.aileron = -2.0;
        cmd.rudder = 0.5;
        cmd.throttle = 75.0;
        commands.push_back(cmd);
    }
    
    // Create comparison result (all agree)
    CrossChannelComparisonResult comp_result;
    comp_result.all_channels_agree = true;
    comp_result.max_deviation = 0.0;
    
    // Evaluate switch decision
    auto decision = channel_switcher_->evaluateChannelSwitch(
        channel_info, commands, comp_result);
    
    // Should recommend switching from channel 0
    EXPECT_TRUE(decision.switch_required);
    EXPECT_EQ(decision.current_primary, 0);
    EXPECT_EQ(decision.recommended_primary, 1);  // Highest health
    EXPECT_EQ(decision.recommended_backup, 2);   // Second highest
    EXPECT_GT(decision.urgency, SwitchUrgency::LOW);
}

// Test channel switching with consecutive faults
TEST_F(FCCRedundancyEnhancementsTest, AutomaticChannelSwitch_ConsecutiveFaults) {
    // Record multiple faults on channel 0
    for (int i = 0; i < 3; i++) {
        channel_switcher_->recordChannelFault(0, FaultSeverity::MAJOR, 
                                            "Test fault " + std::to_string(i));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    std::vector<ChannelHealthInfo> channel_info;
    channel_info.push_back(createChannelHealthInfo(0, ChannelStatus::ACTIVE, 70.0));
    channel_info.push_back(createChannelHealthInfo(1, ChannelStatus::ACTIVE, 100.0));
    channel_info.push_back(createChannelHealthInfo(2, ChannelStatus::ACTIVE, 95.0));
    
    std::vector<ControlCommands> commands(3);
    CrossChannelComparisonResult comp_result;
    comp_result.all_channels_agree = true;
    
    auto decision = channel_switcher_->evaluateChannelSwitch(
        channel_info, commands, comp_result);
    
    // Should trigger switch due to consecutive faults
    EXPECT_TRUE(decision.switch_required);
    EXPECT_EQ(decision.recommended_primary, 1);
}

// Test channel switch execution timing
TEST_F(FCCRedundancyEnhancementsTest, ChannelSwitchTiming_Within100ms) {
    std::vector<ChannelHealthInfo> channel_info;
    channel_info.push_back(createChannelHealthInfo(0, ChannelStatus::FAILED, 0.0));
    channel_info.push_back(createChannelHealthInfo(1, ChannelStatus::ACTIVE, 100.0));
    channel_info.push_back(createChannelHealthInfo(2, ChannelStatus::ACTIVE, 95.0));
    
    std::vector<ControlCommands> commands(3);
    CrossChannelComparisonResult comp_result;
    comp_result.all_channels_agree = true;
    
    // Evaluate decision
    auto decision = channel_switcher_->evaluateChannelSwitch(
        channel_info, commands, comp_result);
    
    EXPECT_TRUE(decision.switch_required);
    EXPECT_EQ(decision.urgency, SwitchUrgency::IMMEDIATE);
    
    // Execute switch with timing
    bool switch_executed = false;
    auto status = channel_switcher_->executeChannelSwitch(decision,
        [&switch_executed](int from, int to) {
            // Simulate some switch processing time
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            switch_executed = true;
            return true;
        });
    
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(switch_executed);
    
    // Verify total time was within 100ms
    auto stats = channel_switcher_->getStatistics();
    EXPECT_GT(stats.total_switches, 0);
    
    // Get last switch event
    auto history = channel_switcher_->getSwitchHistory();
    ASSERT_FALSE(history.empty());
    
    auto last_switch = history.back();
    double total_time = decision.evaluation_time_ms + last_switch.switch_duration_ms;
    EXPECT_LE(total_time, 100.0);  // Must be within 100ms
}

// Test worst-case execution time tracking
TEST_F(FCCRedundancyEnhancementsTest, WCETValidation_CycleTime) {
    // Record various cycle times
    std::vector<double> cycle_times = {15.0, 18.0, 19.5, 21.0, 17.0, 16.0};
    
    for (double cycle_time : cycle_times) {
        wcet_validator_->recordCycleTime(cycle_time, 
                                        FlightPhase::CRUISE, 
                                        AutopilotMode::ALTITUDE_HOLD);
    }
    
    // Get worst-case metrics
    auto metrics = wcet_validator_->getWorstCaseMetrics();
    
    // Worst case should be 21.0ms (violation)
    EXPECT_NEAR(metrics.cycle_time_ms, 21.0, 0.001);
    EXPECT_EQ(metrics.cycle_time_phase, FlightPhase::CRUISE);
    EXPECT_EQ(metrics.cycle_time_mode, AutopilotMode::ALTITUDE_HOLD);
    
    // Check statistics
    auto stats = wcet_validator_->getStatistics();
    EXPECT_EQ(stats.cycle_time_violations, 1);  // Only 21.0ms violates 20ms limit
}

// Test latency tracking and validation
TEST_F(FCCRedundancyEnhancementsTest, WCETValidation_Latency) {
    // Record various latencies
    std::vector<double> latencies = {35.0, 38.0, 42.0, 39.0, 37.0};
    
    for (double latency : latencies) {
        wcet_validator_->recordSensorToActuatorLatency(latency, FlightPhase::APPROACH);
    }
    
    auto metrics = wcet_validator_->getWorstCaseMetrics();
    EXPECT_NEAR(metrics.sensor_to_actuator_ms, 42.0, 0.001);  // Worst case
    
    auto stats = wcet_validator_->getStatistics();
    EXPECT_EQ(stats.latency_violations, 1);  // Only 42.0ms violates 40ms limit
}

// Test fault detection timing validation
TEST_F(FCCRedundancyEnhancementsTest, WCETValidation_FaultDetection) {
    // Record fault detection times
    wcet_validator_->recordFaultDetectionTime(95.0, FaultSeverity::MAJOR);
    wcet_validator_->recordFaultDetectionTime(105.0, FaultSeverity::CRITICAL);  // Violation
    wcet_validator_->recordFaultDetectionTime(85.0, FaultSeverity::CAUTION);
    
    auto metrics = wcet_validator_->getWorstCaseMetrics();
    EXPECT_NEAR(metrics.fault_detection_ms, 105.0, 0.001);
    EXPECT_EQ(metrics.fault_severity, FaultSeverity::CRITICAL);
    
    auto stats = wcet_validator_->getStatistics();
    EXPECT_EQ(stats.fault_detection_violations, 1);
}

// Test WCET analysis and reporting
TEST_F(FCCRedundancyEnhancementsTest, WCETAnalysis_ComprehensiveReport) {
    // Generate various measurements
    for (int i = 0; i < 100; i++) {
        double cycle_time = 15.0 + (i % 10) * 0.5;
        wcet_validator_->recordCycleTime(cycle_time, 
                                        FlightPhase::CRUISE,
                                        AutopilotMode::ALTITUDE_HOLD);
        
        double latency = 35.0 + (i % 8) * 0.5;
        wcet_validator_->recordSensorToActuatorLatency(latency, FlightPhase::CRUISE);
        
        double cpu = 60.0 + (i % 15);
        wcet_validator_->recordCpuUtilization(cpu, FlightPhase::CRUISE);
    }
    
    // Perform analysis
    auto analysis = wcet_validator_->performAnalysis();
    
    EXPECT_FALSE(analysis.all_requirements_met);  // Some violations expected
    EXPECT_FALSE(analysis.critical_flight_phases.empty());
    EXPECT_FALSE(analysis.recommendations.empty());
    
    // Generate report
    std::string report = wcet_validator_->generateReport();
    
    // Verify report contains key sections
    EXPECT_NE(report.find("DO-178C Timing Requirements"), std::string::npos);
    EXPECT_NE(report.find("Worst-Case Measurements"), std::string::npos);
    EXPECT_NE(report.find("Statistical Analysis"), std::string::npos);
    EXPECT_NE(report.find("Recommendations"), std::string::npos);
}

// Test cross-channel statistics tracking
TEST_F(FCCRedundancyEnhancementsTest, CrossChannelStatistics) {
    // Perform multiple comparisons with varying agreement
    for (int i = 0; i < 50; i++) {
        std::vector<CrossChannelData> channel_data;
        std::vector<int> channel_ids = {0, 1, 2};
        
        // Create data with occasional disagreements
        double deviation = (i % 10 == 0) ? 0.5 : 0.0;  // 10% disagreement rate
        
        for (int id : channel_ids) {
            channel_data.push_back(createTestChannelData(id, id == 2 ? deviation : 0.0));
        }
        
        cross_channel_monitor_->compareChannels(channel_data, channel_ids);
    }
    
    // Get statistics
    auto stats = cross_channel_monitor_->getStatistics();
    
    EXPECT_EQ(stats.total_comparisons, 50);
    EXPECT_EQ(stats.total_mismatches, 5);  // 10% of 50
    EXPECT_NEAR(stats.mismatch_rate, 0.1, 0.001);
    EXPECT_GT(stats.max_deviation_detected, 0.0);
    
    // Check parameter-specific statistics
    EXPECT_FALSE(stats.parameter_summaries.empty());
    
    // Parameters with violations should be listed first
    if (!stats.parameter_summaries.empty()) {
        auto& top_param = stats.parameter_summaries[0];
        EXPECT_GT(top_param.violation_rate, 0.0);
    }
}

// Test channel switch history and statistics
TEST_F(FCCRedundancyEnhancementsTest, ChannelSwitchHistory) {
    // Perform multiple channel switches
    for (int i = 0; i < 5; i++) {
        std::vector<ChannelHealthInfo> channel_info;
        
        // Rotate which channel is unhealthy
        for (int j = 0; j < 3; j++) {
            bool is_unhealthy = (j == (i % 3));
            channel_info.push_back(createChannelHealthInfo(j, 
                is_unhealthy ? ChannelStatus::FAILED : ChannelStatus::ACTIVE,
                is_unhealthy ? 0.0 : 100.0));
        }
        
        std::vector<ControlCommands> commands(3);
        CrossChannelComparisonResult comp_result;
        comp_result.all_channels_agree = true;
        
        auto decision = channel_switcher_->evaluateChannelSwitch(
            channel_info, commands, comp_result);
        
        if (decision.switch_required) {
            channel_switcher_->executeChannelSwitch(decision,
                [](int from, int to) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(30));
                    return true;
                });
        }
        
        // Wait before next switch
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
    }
    
    // Check statistics
    auto stats = channel_switcher_->getStatistics();
    EXPECT_GT(stats.total_switches, 0);
    EXPECT_GT(stats.average_switch_time_ms, 0.0);
    EXPECT_LE(stats.average_switch_time_ms, 100.0);
    
    // Check history
    auto history = channel_switcher_->getSwitchHistory();
    EXPECT_FALSE(history.empty());
    
    for (const auto& event : history) {
        EXPECT_TRUE(event.success);
        EXPECT_LE(event.switch_duration_ms, 100.0);
    }
}

// Test parameter comparison edge cases
TEST_F(FCCRedundancyEnhancementsTest, ParameterComparison_EdgeCases) {
    std::vector<CrossChannelData> channel_data;
    std::vector<int> channel_ids = {0, 1};
    
    // Test with extreme values
    auto data1 = createTestChannelData(0);
    auto data2 = createTestChannelData(1);
    
    // Test angular wraparound
    data1.commands.rudder = 179.0;
    data2.commands.rudder = -179.0;  // Should be close due to wraparound
    
    // Test near-zero values
    data1.airspeed_error = 0.0001;
    data2.airspeed_error = -0.0001;
    
    // Test large values
    data1.altitude_error = 10000.0;
    data2.altitude_error = 10050.0;
    
    channel_data.push_back(data1);
    channel_data.push_back(data2);
    
    auto result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);
    
    // Should handle edge cases gracefully
    EXPECT_EQ(result.channels_compared, 2);
    EXPECT_FALSE(result.pair_results.empty());
}

// Integration test: Full redundancy scenario
TEST_F(FCCRedundancyEnhancementsTest, Integration_FullRedundancyScenario) {
    // Simulate a complete fault detection and switch scenario
    
    // Phase 1: Normal operation
    for (int i = 0; i < 10; i++) {
        std::vector<CrossChannelData> channel_data;
        std::vector<int> channel_ids = {0, 1, 2};
        
        for (int id : channel_ids) {
            channel_data.push_back(createTestChannelData(id, 0.0));
        }
        
        auto comp_result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);
        EXPECT_TRUE(comp_result.all_channels_agree);
        
        // Record normal cycle time
        wcet_validator_->recordCycleTime(15.0 + i * 0.1, 
                                        FlightPhase::CRUISE,
                                        AutopilotMode::ALTITUDE_HOLD);
    }
    
    // Phase 2: Channel 0 starts degrading
    for (int i = 0; i < 5; i++) {
        // Record faults on channel 0
        channel_switcher_->recordChannelFault(0, FaultSeverity::CAUTION, "Degradation");
        
        std::vector<CrossChannelData> channel_data;
        std::vector<int> channel_ids = {0, 1, 2};
        
        // Channel 0 starts deviating
        channel_data.push_back(createTestChannelData(0, 0.1 * i));
        channel_data.push_back(createTestChannelData(1, 0.0));
        channel_data.push_back(createTestChannelData(2, 0.0));
        
        auto comp_result = cross_channel_monitor_->compareChannels(channel_data, channel_ids);
        
        // Record degraded performance
        wcet_validator_->recordFaultDetectionTime(80.0 + i * 5, FaultSeverity::CAUTION);
    }
    
    // Phase 3: Critical fault and switch
    channel_switcher_->recordChannelFault(0, FaultSeverity::CRITICAL, "Critical failure");
    
    std::vector<ChannelHealthInfo> channel_info;
    channel_info.push_back(createChannelHealthInfo(0, ChannelStatus::FAILED, 10.0));
    channel_info.push_back(createChannelHealthInfo(1, ChannelStatus::ACTIVE, 100.0));
    channel_info.push_back(createChannelHealthInfo(2, ChannelStatus::ACTIVE, 95.0));
    
    std::vector<ControlCommands> commands(3);
    
    // Get comparison result with failed channel
    std::vector<CrossChannelData> channel_data;
    channel_data.push_back(createTestChannelData(0, 1.0));  // Large deviation
    channel_data.push_back(createTestChannelData(1, 0.0));
    channel_data.push_back(createTestChannelData(2, 0.0));
    
    auto comp_result = cross_channel_monitor_->compareChannels(channel_data, {0, 1, 2});
    EXPECT_FALSE(comp_result.all_channels_agree);
    
    // Evaluate and execute switch
    auto decision = channel_switcher_->evaluateChannelSwitch(
        channel_info, commands, comp_result);
    
    EXPECT_TRUE(decision.switch_required);
    EXPECT_EQ(decision.urgency, SwitchUrgency::IMMEDIATE);
    
    // Record switch timing
    auto switch_start = std::chrono::steady_clock::now();
    
    auto status = channel_switcher_->executeChannelSwitch(decision,
        [](int from, int to) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            return true;
        });
    
    auto switch_end = std::chrono::steady_clock::now();
    auto switch_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        switch_end - switch_start).count();
    
    wcet_validator_->recordChannelSwitchTime(switch_duration, SwitchUrgency::IMMEDIATE);
    
    EXPECT_EQ(status, StatusCode::OK);
    
    // Verify system state after switch
    EXPECT_EQ(channel_switcher_->getPrimaryChannel(), 1);
    EXPECT_EQ(channel_switcher_->getBackupChannel(), 2);
    
    // Generate final analysis
    auto analysis = wcet_validator_->performAnalysis();
    auto report = wcet_validator_->generateReport();
    
    // System should have handled the scenario within requirements
    EXPECT_LE(analysis.worst_case_metrics.channel_switch_ms, 100.0);
    EXPECT_FALSE(report.empty());
}

} // namespace test
} // namespace ap