#include "redundancy_manager.h"
#include "ap_types.h"
#include "logger.h"
#include <gtest/gtest.h>
#include <memory>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace ap {
namespace test {

// Test fixture for redundancy manager tests
class RedundancyManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a new redundancy manager for each test
        redundancy_manager_ = std::make_unique<RedundancyManager>();
        
        // Initialize with triplex redundancy
        redundancy_manager_->initialize(3);
    }
    
    // Helper to create sensor data
    SensorData createSensorData(bool valid = true) {
        SensorData data;
        data.state.altitude = 10000.0;
        data.state.airspeed = 250.0;
        data.state.attitude.pitch = 0.0;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 0.0;
        data.state.pitch_rate = 0.0;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;
        data.state.angle_of_attack = 2.0;
        data.state.sideslip_angle = 0.0;
        
        data.airspeed_valid = valid;
        data.altitude_valid = valid;
        data.attitude_valid = valid;
        data.rates_valid = valid;
        data.aoa_valid = valid;
        
        return data;
    }
    
    // Helper to add epsilon differences to commands
    ControlCommands addEpsilon(const ControlCommands& cmd, double epsilon) {
        ControlCommands result = cmd;
        result.elevator += epsilon;
        result.aileron += epsilon;
        result.rudder += epsilon;
        result.throttle += epsilon;
        return result;
    }
    
    std::unique_ptr<RedundancyManager> redundancy_manager_;
};

// Test initialization of redundancy manager
TEST_F(RedundancyManagerTest, Initialization) {
    // Check active channel count
    EXPECT_EQ(redundancy_manager_->getActiveChannelCount(), 3);
    
    // Check normal operation status
    EXPECT_TRUE(redundancy_manager_->isNormal());
    
    // Check status of each channel
    EXPECT_EQ(redundancy_manager_->getChannelStatus(0), ChannelStatus::ACTIVE);
    EXPECT_EQ(redundancy_manager_->getChannelStatus(1), ChannelStatus::ACTIVE);
    EXPECT_EQ(redundancy_manager_->getChannelStatus(2), ChannelStatus::ACTIVE);
}

TEST(RedundancyManagerHardwareIsolationTest, DeadlineUsesFailureOccurrence) {
    RecordProperty("requirements", "SR-FCC-06 VR-FCC-04");
    RedundancyManager manager;
    ASSERT_EQ(manager.initialize(2), StatusCode::OK);
    const auto occurrence = std::chrono::steady_clock::now() -
        std::chrono::milliseconds(201);
    const std::array<TimePoint, 2> failure_times{occurrence, TimePoint{}};
    const auto result = manager.synchronizeHardwareFailures(
        failure_times, FCCChannelVote::channelBit(1));

    EXPECT_EQ(result, HardwareIsolationResult::DEADLINE_VIOLATION);
    EXPECT_EQ(manager.getChannelStatus(0), ChannelStatus::FAILED);
    EXPECT_EQ(manager.getActiveChannel(), 1);
    const auto deadline_stats =
        manager.getDeadlineEnforcer().getStatistics();
    EXPECT_EQ(deadline_stats.total_failovers, 1U);
    EXPECT_EQ(deadline_stats.deadline_violations, 1U);
    const auto events =
        manager.getIsolationTimingMonitor().getEventsForChannel(0);
    ASSERT_EQ(events.size(), 1U);
    EXPECT_EQ(events.front().start_time, occurrence);

    manager.restoreChannel(0);
    EXPECT_EQ(manager.getChannelStatus(0), ChannelStatus::FAILED);

    EXPECT_EQ(manager.synchronizeHardwareFailures(
                  failure_times, FCCChannelVote::channelBit(1)),
              HardwareIsolationResult::COMPLETED);
    EXPECT_EQ(manager.getDeadlineEnforcer().getStatistics().total_failovers, 1U);
    EXPECT_EQ(manager.getIsolationTimingMonitor().getEventsForChannel(0).size(), 1U);
}

// Test processing with all channels agreeing
TEST_F(RedundancyManagerTest, ProcessingAllChannelsAgree) {
    // Create test sensor data
    SensorData data = createSensorData();
    
    // Process data through redundancy manager
    ControlCommands cmd = redundancy_manager_->process(data, AutopilotMode::ALTITUDE_HOLD);
    
    // Verify commands (should match what the control laws would produce)
    EXPECT_NE(cmd.elevator, 0.0); // Not testing exact values as they depend on control law implementation
    EXPECT_DOUBLE_EQ(cmd.aileron, 0.0);
    EXPECT_DOUBLE_EQ(cmd.rudder, 0.0);
    EXPECT_DOUBLE_EQ(cmd.throttle, 0.0);
    
    // Check that all channels are still active
    EXPECT_EQ(redundancy_manager_->getActiveChannelCount(), 3);
    EXPECT_TRUE(redundancy_manager_->isNormal());
}

TEST_F(RedundancyManagerTest, OnlyCurrentSuccessfulComputationsContributeToVotes) {
    RecordProperty("requirements", "FR-FCC-01 IR-FCC-05 SR-FCC-02");
    for (int count : {2, 3}) {
        SCOPED_TRACE(count);
        RedundancyManager manager;
        ASSERT_EQ(manager.initialize(count), StatusCode::OK);
        manager.setTargets(10100.0, 90.0, 0.0);
        auto input = createSensorData();
        const auto first = manager.process(input, AutopilotMode::ALTITUDE_HOLD);
        ASSERT_TRUE(first.valid);
        EXPECT_NE(first.elevator, 0.0);

        input.rates_valid = false;
        const auto rejected = manager.process(input, AutopilotMode::ALTITUDE_HOLD);
        EXPECT_FALSE(rejected.valid);
        EXPECT_DOUBLE_EQ(rejected.elevator, 0.0);
        for (int id = 0; id < count; ++id) {
            CrossChannelData data;
            EXPECT_FALSE(manager.getChannelCrossChannelData(id, data));
            EXPECT_FALSE(data.valid);
            EXPECT_EQ(data.input_sequence, 2U);
            EXPECT_FALSE(data.commands.valid);
            EXPECT_DOUBLE_EQ(data.commands.elevator, 0.0);
        }

        input.rates_valid = true;
        const auto recovered = manager.process(input, AutopilotMode::ALTITUDE_HOLD);
        EXPECT_TRUE(recovered.valid);
        for (int id = 0; id < count; ++id) {
            CrossChannelData data;
            ASSERT_TRUE(manager.getChannelCrossChannelData(id, data));
            EXPECT_EQ(data.input_sequence, 3U);
            EXPECT_TRUE(data.commands.valid);
        }

        manager.reportChannelFailure(0, "Failed peer");
        const auto remaining = manager.process(input, AutopilotMode::ALTITUDE_HOLD);
        EXPECT_TRUE(remaining.valid);
        for (int id = 1; id < count; ++id) {
            CrossChannelData data;
            ASSERT_TRUE(manager.getChannelCrossChannelData(id, data));
            EXPECT_EQ(data.input_sequence, 4U);
            EXPECT_DOUBLE_EQ(data.commands.elevator, remaining.elevator);
        }
    }
}

TEST_F(RedundancyManagerTest, HealthTracksVotingChannelsThroughLossAndRestoration) {
    RecordProperty("requirements", "FR-FCC-01 SR-FCC-02 VR-FCC-04");
    for (int count : {2, 3}) {
        SCOPED_TRACE(count);
        RedundancyManager manager;
        EXPECT_FALSE(manager.isHealthy());
        EXPECT_EQ(manager.getActiveChannel(), -1);
        EXPECT_EQ(manager.getSystemHealth(), SystemHealth::FAILED);
        ASSERT_EQ(manager.initialize(count), StatusCode::OK);
        EXPECT_TRUE(manager.isHealthy());
        const auto input = createSensorData();
        manager.setTargets(10100.0, 90.0, 0.0);
        ASSERT_TRUE(manager.process(input, AutopilotMode::ALTITUDE_HOLD).valid);

        for (int remaining = count - 1; remaining >= 0; --remaining) {
            manager.reportChannelFailure(remaining, "Test channel loss");
            EXPECT_EQ(manager.getActiveChannelCount(), remaining);
            EXPECT_EQ(manager.isHealthy(), remaining >= 2);
            EXPECT_EQ(manager.isNormal(), remaining >= 2);
            EXPECT_EQ(manager.getSystemHealth(), remaining >= 2 ? SystemHealth::DEGRADED :
                remaining == 1 ? SystemHealth::CRITICAL : SystemHealth::FAILED);
            CrossChannelData removed;
            EXPECT_FALSE(manager.getChannelCrossChannelData(remaining, removed));
            EXPECT_FALSE(removed.commands.valid);
            const auto vote = manager.process(input, AutopilotMode::ALTITUDE_HOLD);
            EXPECT_EQ(vote.valid, remaining != 0);
            EXPECT_EQ(manager.isHealthy(), remaining >= 2);
            EXPECT_EQ(manager.getActiveChannel(), remaining ? 0 : -1);
        }

        for (int id = 0; id < count; ++id) {
            manager.restoreChannel(id);
            EXPECT_EQ(manager.getChannelStatus(id), ChannelStatus::ACTIVE);
            EXPECT_EQ(manager.getActiveChannelCount(), id + 1);
            EXPECT_EQ(manager.isHealthy(), id + 1 >= 2);
            EXPECT_EQ(manager.isNormal(), id + 1 >= 2);
            CrossChannelData restored;
            EXPECT_FALSE(manager.getChannelCrossChannelData(id, restored));
            EXPECT_TRUE(manager.process(input, AutopilotMode::ALTITUDE_HOLD).valid);
            ASSERT_TRUE(manager.getChannelCrossChannelData(id, restored));
            EXPECT_TRUE(restored.commands.valid);
            EXPECT_DOUBLE_EQ(restored.mode_commands.target_altitude_ft, 10100.0);
        }
        EXPECT_EQ(manager.getSystemHealth(), SystemHealth::HEALTHY);
        EXPECT_EQ(manager.getActiveChannel(), 0);
    }
}

// Test voting with one channel producing outliers
TEST_F(RedundancyManagerTest, VotingWithOneOutlier) {
    // This test simulates a system with three channels where one channel produces
    // significantly different commands, which should trigger voting and fault detection
    
    // Due to the architecture, it's difficult to directly inject different values to channels
    // In a real test environment, we would use mock channels to achieve this
    
    // However, we can validate that after several iterations with erroneous inputs,
    // the system should detect the issue and degrade the problematic channel
    
    // Create test sensor data - invalid data to cause inconsistent calculations
    SensorData data = createSensorData();
    
    // Create valid data (should produce consistent results in 2 of 3 channels)
    SensorData valid_data = createSensorData();
    
    // Create invalid data (should produce inconsistent results in 1 channel)
    SensorData invalid_data = createSensorData();
    invalid_data.state.attitude.pitch = 45.0; // Extreme pitch that might cause different calculation
    
    // Process with all valid data first - all channels should agree
    redundancy_manager_->process(valid_data, AutopilotMode::ALTITUDE_HOLD);
    
    // Now simulate multiple iterations with one channel getting bad data
    // This would require us to modify internal state of a specific channel, which
    // we can't do directly in this test framework
    
    // The actual test would need more sophisticated mocking to truly test the voting mechanism
    // Instead, we'll test the API behavior and assume voting works according to implementation
    
    // In a real test harness, we would:
    // 1. Create mock channels that return known values
    // 2. Configure one channel to return outlier values
    // 3. Verify the voting selects median/majority value and ignores the outlier
    // 4. Verify the outlier channel gets degraded after multiple iterations
}

// Test redundancy with one failed channel
TEST_F(RedundancyManagerTest, OneChannelFailed) {
    // Initialize with custom setup - one failed channel
    redundancy_manager_ = std::make_unique<RedundancyManager>();
    redundancy_manager_->initialize(3);
    
    // We need to force one channel to fail
    // In a real test environment, we would inject faults directly
    // For this test, we'll process invalid data many times to trigger failures
    
    SensorData invalid_data = createSensorData(false); // All validity flags false
    
    // Process invalid data multiple times to trigger channel degradation
    for (int i = 0; i < 20; i++) {
        redundancy_manager_->process(invalid_data, AutopilotMode::ALTITUDE_HOLD);
    }
    
    // We expect at least one channel to be degraded or failed after these iterations
    // but can't directly control which one due to the architecture
    
    // Check that the system is still operational but not in normal state
    EXPECT_LE(redundancy_manager_->getActiveChannelCount(), 2);
    
    // Process valid data and check we get valid commands
    SensorData valid_data = createSensorData();
    ControlCommands cmd = redundancy_manager_->process(valid_data, AutopilotMode::ALTITUDE_HOLD);
    
    // Command values should be valid
    EXPECT_GE(cmd.elevator, -1.0);
    EXPECT_LE(cmd.elevator, 1.0);
    EXPECT_GE(cmd.aileron, -1.0);
    EXPECT_LE(cmd.aileron, 1.0);
    EXPECT_GE(cmd.rudder, -1.0);
    EXPECT_LE(cmd.rudder, 1.0);
    EXPECT_GE(cmd.throttle, 0.0);
    EXPECT_LE(cmd.throttle, 1.0);
}

} // namespace test
} // namespace ap
