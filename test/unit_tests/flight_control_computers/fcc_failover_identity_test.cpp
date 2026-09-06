#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "automatic_channel_switching.h"
#include "redundancy_manager.h"

namespace {

ap::SensorData makeValidSensorData() {
    ap::SensorData data;
    data.state.airspeed = 250.0;
    data.state.altitude = 30000.0;
    data.state.angle_of_attack = 4.0;
    data.state.attitude.pitch = 0.0;
    data.state.attitude.roll = 0.0;
    data.state.attitude.yaw = 90.0;
    data.state.pitch_rate = 0.0;
    data.state.roll_rate = 0.0;
    data.state.yaw_rate = 0.0;
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    data.airspeed_knots = data.state.airspeed;
    data.altitude_ft = data.state.altitude;
    data.attitude = data.state.attitude;
    data.aoa_deg = data.state.angle_of_attack;
    return data;
}

ap::ChannelHealthInfo makeChannelInfo(
    int channel_id,
    ap::ChannelStatus status,
    double health) {
    ap::ChannelHealthInfo info;
    info.channel_id = channel_id;
    info.status = status;
    info.health_percentage = health;
    return info;
}

}

TEST(FCCFailoverIdentityTest, AutomaticSwitchUsesChannelIdentityWhenRecordsAreReordered) {
    ap::AutomaticChannelSwitching switching;
    ASSERT_EQ(switching.initialize(3), ap::StatusCode::OK);

    auto criteria = switching.getSwitchingCriteria();
    criteria.min_time_between_switches_ms = 0.0;
    switching.setSwitchingCriteria(criteria);

    ap::CrossChannelComparisonResult comparison{};
    comparison.all_channels_agree = true;

    const std::vector<ap::ChannelHealthInfo> channel_info = {
        makeChannelInfo(2, ap::ChannelStatus::ACTIVE, 100.0),
        makeChannelInfo(0, ap::ChannelStatus::FAILED, 0.0),
        makeChannelInfo(1, ap::ChannelStatus::ACTIVE, 80.0)
    };

    const auto decision = switching.evaluateChannelSwitch(channel_info, {}, comparison);

    EXPECT_TRUE(decision.switch_required);
    EXPECT_EQ(decision.current_primary, 0);
    EXPECT_EQ(decision.recommended_primary, 2);
    EXPECT_EQ(decision.recommended_backup, 1);
    EXPECT_EQ(decision.urgency, ap::SwitchUrgency::IMMEDIATE);
}

TEST(FCCFailoverIdentityTest, AutomaticSwitchRejectsDuplicateChannelIdentity) {
    ap::AutomaticChannelSwitching switching;
    ASSERT_EQ(switching.initialize(2), ap::StatusCode::OK);

    ap::CrossChannelComparisonResult comparison{};
    comparison.all_channels_agree = true;

    const std::vector<ap::ChannelHealthInfo> channel_info = {
        makeChannelInfo(0, ap::ChannelStatus::FAILED, 0.0),
        makeChannelInfo(0, ap::ChannelStatus::ACTIVE, 100.0)
    };

    const auto decision = switching.evaluateChannelSwitch(channel_info, {}, comparison);

    EXPECT_FALSE(decision.switch_required);
    EXPECT_EQ(decision.recommended_primary, -1);
    EXPECT_EQ(decision.reason, "Duplicate channel identity in health data");
}

TEST(FCCFailoverIdentityTest, AutomaticFailoverFindsTargetAfterMiddleChannelFailure) {
    ap::RedundancyManager manager;
    ASSERT_EQ(manager.initialize(3), ap::StatusCode::OK);

    manager.reportChannelFailure(1, "middle channel failure");
    manager.reportChannelFailure(0, "active channel failure");

    const auto commands = manager.process(
        makeValidSensorData(), ap::AutopilotMode::ALTITUDE_HOLD);
    const auto state = manager.getFailoverState();

    EXPECT_TRUE(std::isfinite(commands.elevator));
    EXPECT_TRUE(std::isfinite(commands.aileron));
    EXPECT_TRUE(std::isfinite(commands.rudder));
    EXPECT_EQ(manager.getActiveChannel(), 2);
    EXPECT_EQ(state.active_channel_id, 2);
    EXPECT_EQ(state.backup_channel_id, 0);
    EXPECT_EQ(state.failover_count, 1);
}

TEST(FCCFailoverIdentityTest, ForcedFailoverRejectsSameChannelIdentity) {
    ap::RedundancyManager manager;
    ASSERT_EQ(manager.initialize(2), ap::StatusCode::OK);

    EXPECT_FALSE(manager.forceChannelFailover(1, 1));
    EXPECT_EQ(manager.getActiveChannel(), 0);
}
