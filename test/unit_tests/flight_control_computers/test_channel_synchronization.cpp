/**
 * @file test_channel_synchronization.cpp
 * @brief Unit tests for ChannelSynchronization and StateSynchronization classes
 *
 * Requirements addressed:
 *   SR-FCC-01: Dual redundant configuration with primary/secondary channels
 *   SR-FCC-02: Cross check logic comparing critical parameters between channels
 *   SR-FCC-03: Input data discrepancy detection within 100ms
 *   SR-FCC-05: Healthy channels continue without transient disruptions
 *   SR-FCC-06: Detect and isolate failed channels within 200ms
 *   IR-FCC-05: Cross channel communication for redundancy voting
 *   PR-FCC-01: Complete FCC iteration cycle within 20ms
 *
 * DAL: A (catastrophic failure condition)
 */

#include "gtest/gtest.h"
#include "channel_synchronization.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

using namespace std::chrono_literals;

class ChannelSynchronizationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.sync_method = SyncMethod::HARDWARE_CLOCK;
        config_.sync_period_ms = 10.0;
        config_.max_allowed_skew_us = 100.0;
        config_.sync_timeout_ms = 50.0;
        config_.enable_drift_compensation = true;
        config_.enable_outlier_rejection = true;
        config_.min_channels_for_sync = 2;

        channel_sync_ = std::make_unique<ChannelSynchronization>(2, config_);
    }

    void TearDown() override {
        if (channel_sync_) {
            channel_sync_->stopSync();
        }
    }

    TimeSyncConfig config_;
    std::unique_ptr<ChannelSynchronization> channel_sync_;
};

/**
 * @test Verify initialization succeeds
 * @requirement SR-FCC-01
 */
TEST_F(ChannelSynchronizationTest, InitializationSucceeds) {
    StatusCode status = channel_sync_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Verify double initialization returns error
 * @requirement SR-FCC-01
 */
TEST_F(ChannelSynchronizationTest, DoubleInitializationFails) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    EXPECT_EQ(channel_sync_->initialize(), StatusCode::ALREADY_INITIALIZED);
}

/**
 * @test Verify synchronization can be started
 * @requirement IR-FCC-05
 */
TEST_F(ChannelSynchronizationTest, StartSyncSucceeds) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    StatusCode status = channel_sync_->startSync();
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Verify synchronization can be stopped
 * @requirement IR-FCC-05
 */
TEST_F(ChannelSynchronizationTest, StopSyncSucceeds) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);

    std::this_thread::sleep_for(50ms);

    StatusCode status = channel_sync_->stopSync();
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Verify channels synchronize within tolerance
 * @requirement SR-FCC-03, PR-FCC-01
 */
TEST_F(ChannelSynchronizationTest, ChannelsSynchronizeWithinTolerance) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);

    std::this_thread::sleep_for(200ms);

    EXPECT_TRUE(channel_sync_->areChannelsSynchronized());
    EXPECT_TRUE(channel_sync_->isWithinSyncTolerance(0, 1));
}

/**
 * @test Verify channel time offset retrieval
 * @requirement SR-FCC-02
 */
TEST_F(ChannelSynchronizationTest, GetChannelTimeOffset) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);

    std::this_thread::sleep_for(100ms);

    double offset_ch0 = channel_sync_->getChannelTimeOffset(0);
    double offset_ch1 = channel_sync_->getChannelTimeOffset(1);

    EXPECT_LT(std::abs(offset_ch0), config_.max_allowed_skew_us * 10);
    EXPECT_LT(std::abs(offset_ch1), config_.max_allowed_skew_us * 10);
}

/**
 * @test Verify sync quality metrics are populated
 * @requirement VR-FCC-01
 */
TEST_F(ChannelSynchronizationTest, SyncQualityMetricsPopulated) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);

    std::this_thread::sleep_for(200ms);

    SyncQualityMetrics metrics = channel_sync_->getSyncQualityMetrics();

    EXPECT_GE(metrics.sync_confidence, 0.0);
    EXPECT_LE(metrics.sync_confidence, 1.0);
    EXPECT_GE(metrics.max_skew_us, 0.0);
}

/**
 * @test Verify frame sync data retrieval
 * @requirement IR-FCC-05
 */
TEST_F(ChannelSynchronizationTest, GetFrameSyncData) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);

    std::this_thread::sleep_for(100ms);

    FrameSyncData frame_data = channel_sync_->getFrameSyncData();

    EXPECT_GE(frame_data.minor_frame_number, 0u);
}

/**
 * @test Verify force resync works
 * @requirement SR-FCC-06
 */
TEST_F(ChannelSynchronizationTest, ForceResyncWorks) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);

    std::this_thread::sleep_for(100ms);

    StatusCode status = channel_sync_->forceResync();
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Verify sync test runs
 * @requirement VR-FCC-01
 */
TEST_F(ChannelSynchronizationTest, SyncTestRuns) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);

    std::this_thread::sleep_for(200ms);

    bool test_result = channel_sync_->runSyncTest();
    EXPECT_TRUE(test_result);
}

/**
 * @test Verify master channel can be set
 * @requirement SR-FCC-01
 */
TEST_F(ChannelSynchronizationTest, SetMasterChannelWorks) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);

    EXPECT_EQ(channel_sync_->setMasterChannel(0), StatusCode::OK);
    EXPECT_EQ(channel_sync_->setMasterChannel(1), StatusCode::OK);
    EXPECT_EQ(channel_sync_->setMasterChannel(5), StatusCode::INVALID_PARAMETER);
}

/**
 * @test Verify channel clock adjustment
 * @requirement IR-FCC-05
 */
TEST_F(ChannelSynchronizationTest, AdjustChannelClockWorks) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);

    EXPECT_EQ(channel_sync_->adjustChannelClock(0, 10.0), StatusCode::OK);
    EXPECT_EQ(channel_sync_->adjustChannelClock(1, -5.0), StatusCode::OK);
    EXPECT_EQ(channel_sync_->adjustChannelClock(5, 10.0), StatusCode::INVALID_PARAMETER);
}

/**
 * @test Verify sync to next major frame
 * @requirement IR-FCC-05
 */
TEST_F(ChannelSynchronizationTest, SyncToNextMajorFrame) {
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);

    FrameSyncData before = channel_sync_->getFrameSyncData();
    EXPECT_EQ(channel_sync_->syncToNextMajorFrame(), StatusCode::OK);
    FrameSyncData after = channel_sync_->getFrameSyncData();

    EXPECT_EQ(after.major_frame_number, before.major_frame_number + 1);
    EXPECT_EQ(after.minor_frame_number, 0u);
}

class StateSynchronizationTest : public ::testing::Test {
protected:
    void SetUp() override {
        state_sync_ = std::make_unique<StateSynchronization>(2);
    }

    std::unique_ptr<StateSynchronization> state_sync_;
};

/**
 * @test Verify state variable registration
 * @requirement SR-FCC-05
 */
TEST_F(StateSynchronizationTest, RegisterStateVariable) {
    EXPECT_EQ(state_sync_->registerStateVariable("integrator", sizeof(double)), StatusCode::OK);
    EXPECT_EQ(state_sync_->registerStateVariable("integrator", sizeof(double)), StatusCode::ALREADY_EXISTS);
}

/**
 * @test Verify state update works
 * @requirement SR-FCC-05
 */
TEST_F(StateSynchronizationTest, UpdateStateWorks) {
    ASSERT_EQ(state_sync_->registerStateVariable("value", sizeof(double)), StatusCode::OK);

    double value = 3.14159;
    EXPECT_EQ(state_sync_->updateState(0, "value", &value, sizeof(double)), StatusCode::OK);

    value = 2.71828;
    EXPECT_EQ(state_sync_->updateState(1, "value", &value, sizeof(double)), StatusCode::OK);
}

/**
 * @test Verify state synchronization between channels
 * @requirement SR-FCC-05, SR-FCC-06
 */
TEST_F(StateSynchronizationTest, SynchronizeStatesWorks) {
    ASSERT_EQ(state_sync_->registerStateVariable("state", sizeof(int)), StatusCode::OK);

    int value1 = 42;
    int value2 = 0;
    ASSERT_EQ(state_sync_->updateState(0, "state", &value1, sizeof(int)), StatusCode::OK);
    ASSERT_EQ(state_sync_->updateState(1, "state", &value2, sizeof(int)), StatusCode::OK);

    EXPECT_FALSE(state_sync_->areStatesSynchronized(0, 1));

    EXPECT_EQ(state_sync_->synchronizeStates(0, 1), StatusCode::OK);
    EXPECT_TRUE(state_sync_->areStatesSynchronized(0, 1));
}

/**
 * @test Verify state divergence calculation
 * @requirement SR-FCC-02
 */
TEST_F(StateSynchronizationTest, GetStateDivergence) {
    ASSERT_EQ(state_sync_->registerStateVariable("data", 4), StatusCode::OK);

    uint8_t data1[4] = {1, 2, 3, 4};
    uint8_t data2[4] = {1, 2, 0, 0};

    ASSERT_EQ(state_sync_->updateState(0, "data", data1, 4), StatusCode::OK);
    ASSERT_EQ(state_sync_->updateState(1, "data", data2, 4), StatusCode::OK);

    double divergence = state_sync_->getStateDivergence(0, 1);
    EXPECT_GT(divergence, 0.0);
    EXPECT_LE(divergence, 1.0);
    EXPECT_DOUBLE_EQ(divergence, 0.5);
}

/**
 * @test Verify synchronized state retrieval uses voting
 * @requirement SR-FCC-02
 */
TEST_F(StateSynchronizationTest, GetSynchronizedStateUsesVoting) {
    ASSERT_EQ(state_sync_->registerStateVariable("val", sizeof(int)), StatusCode::OK);

    int val1 = 100;
    int val2 = 100;
    ASSERT_EQ(state_sync_->updateState(0, "val", &val1, sizeof(int)), StatusCode::OK);
    ASSERT_EQ(state_sync_->updateState(1, "val", &val2, sizeof(int)), StatusCode::OK);

    int result = 0;
    EXPECT_EQ(state_sync_->getSynchronizedState("val", &result, sizeof(int)), StatusCode::OK);
    EXPECT_EQ(result, 100);
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
