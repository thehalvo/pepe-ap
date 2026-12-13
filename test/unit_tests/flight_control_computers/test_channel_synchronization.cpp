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
#include "logger.h"
#include <atomic>
#include <cmath>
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

TEST_F(ChannelSynchronizationTest, StartRequiresInitializedChannels) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-05 SR-FCC-01");
    EXPECT_EQ(channel_sync_->startSync(), StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_EQ(channel_sync_->updateChannelSync(ChannelSyncData{}), StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_EQ(channel_sync_->forceResync(), StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_EQ(channel_sync_->stopSync(), StatusCode::NOT_ACTIVE);
    EXPECT_EQ(channel_sync_->getFrameSyncData().minor_frame_number, 0U);
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);
    EXPECT_EQ(channel_sync_->stopSync(), StatusCode::OK);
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

TEST_F(ChannelSynchronizationTest, DriftCorrectionSharesFramesWithChannelUpdatesAndObservers) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-05 SR-FCC-02 SR-FCC-05 PR-FCC-01");
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    const auto update = [&](int channel) {
        ChannelSyncData data{};
        data.channel_id = channel;
        data.local_time = data.global_time = std::chrono::steady_clock::now();
        data.sync_state = SyncState::SYNCHRONIZED;
        data.clock_drift_ppm = channel == 0 ? 15.0 : -15.0;
        return channel_sync_->updateChannelSync(data);
    };
    ASSERT_EQ(update(0), StatusCode::OK);
    ASSERT_EQ(update(1), StatusCode::OK);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);

    std::atomic<bool> finished{false};
    unsigned observations = 0;
    bool consistent = true;
    std::thread observer([&] {
        do {
            const auto first = channel_sync_->getChannelTimeOffset(0);
            const auto second = channel_sync_->getChannelTimeOffset(1);
            const auto metrics = channel_sync_->getSyncQualityMetrics();
            consistent = consistent && std::isfinite(first) && first <= 0.0 &&
                std::isfinite(second) && second >= 0.0 && metrics.drift_rate_ppm == 15.0 &&
                std::isfinite(metrics.max_skew_us) && metrics.max_skew_us == metrics.avg_skew_us &&
                metrics.sync_confidence >= 0.0 && metrics.sync_confidence <= 1.0;
            ++observations;
            std::this_thread::sleep_for(100us);
        } while (!finished.load());
    });
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (channel_sync_->getFrameSyncData().minor_frame_number < 5U &&
           std::chrono::steady_clock::now() < deadline) {
        EXPECT_EQ(update(0), StatusCode::OK);
        EXPECT_EQ(update(1), StatusCode::OK);
        std::this_thread::sleep_for(200us);
    }
    finished = true;
    observer.join();
    EXPECT_TRUE(consistent);
    EXPECT_GT(observations, 0U);
    EXPECT_GE(channel_sync_->getFrameSyncData().minor_frame_number, 5U);
    EXPECT_EQ(channel_sync_->stopSync(), StatusCode::OK);
}

TEST_F(ChannelSynchronizationTest, CallbacksCanInspectStateButCannotReplaceStoppingWorker) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-05 SR-FCC-05 DR-FCC-04");
    ASSERT_EQ(channel_sync_->initialize(), StatusCode::OK);
    auto& logger = Logger::getInstance();
    std::atomic<StatusCode> attempted_self_join{StatusCode::ERROR_GENERAL};
    std::atomic<StatusCode> attempted_restart{StatusCode::ERROR_GENERAL};
    std::atomic<StatusCode> attempted_final_restart{StatusCode::ERROR_GENERAL};
    std::atomic<StatusCode> repeated_stop{StatusCode::ERROR_GENERAL};
    std::atomic<StatusCode> attempted_update{StatusCode::ERROR_GENERAL};
    std::atomic<StatusCode> attempted_resync{StatusCode::ERROR_GENERAL};
    std::atomic<bool> stopped_clock{false};
    std::atomic<bool> inspected{false};
    const int handler = logger.addLogHandler([&](const LogMessage& message) {
        if (message.function == "forceResync") {
            inspected = channel_sync_->getSyncQualityMetrics().sync_recoveries > 0;
        } else if (message.function == "syncThreadFunction" &&
                   message.message == "Sync thread started") {
            attempted_self_join = channel_sync_->stopSync();
        } else if (message.function == "syncThreadFunction" &&
                   message.message == "Sync thread stopped") {
            stopped_clock = !channel_sync_->areChannelsSynchronized() &&
                !channel_sync_->getFrameSyncData().frame_synchronized &&
                channel_sync_->getChannelSyncState(0) == SyncState::NOT_SYNCHRONIZED;
            attempted_update = channel_sync_->updateChannelSync(ChannelSyncData{});
            attempted_resync = channel_sync_->forceResync();
            attempted_restart = channel_sync_->startSync();
        } else if (message.function == "stopSync") {
            repeated_stop = channel_sync_->stopSync();
            attempted_final_restart = channel_sync_->startSync();
        }
    });
    ASSERT_GE(handler, 0);
    EXPECT_EQ(channel_sync_->startSync(), StatusCode::OK);
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (channel_sync_->getFrameSyncData().minor_frame_number == 0U &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
    }
    EXPECT_EQ(channel_sync_->forceResync(), StatusCode::OK);
    const auto recovery = std::chrono::steady_clock::now() + 500ms;
    while (!channel_sync_->areChannelsSynchronized() && std::chrono::steady_clock::now() < recovery) {
        std::this_thread::sleep_for(1ms);
    }
    EXPECT_EQ(channel_sync_->syncToNextMajorFrame(), StatusCode::OK);
    EXPECT_TRUE(channel_sync_->getFrameSyncData().frame_synchronized);
    EXPECT_EQ(channel_sync_->stopSync(), StatusCode::OK);
    EXPECT_TRUE(logger.removeLogHandler(handler));
    EXPECT_TRUE(inspected.load());
    EXPECT_TRUE(stopped_clock.load());
    EXPECT_EQ(attempted_update.load(), StatusCode::NOT_ACTIVE);
    EXPECT_EQ(attempted_resync.load(), StatusCode::NOT_ACTIVE);
    EXPECT_EQ(attempted_self_join.load(), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(attempted_restart.load(), StatusCode::ALREADY_ACTIVE);
    EXPECT_EQ(attempted_final_restart.load(), StatusCode::ALREADY_ACTIVE);
    EXPECT_EQ(repeated_stop.load(), StatusCode::NOT_ACTIVE);
    EXPECT_EQ(channel_sync_->getChannelSyncState(0), SyncState::NOT_SYNCHRONIZED);
    ASSERT_EQ(channel_sync_->startSync(), StatusCode::OK);
    EXPECT_EQ(channel_sync_->stopSync(), StatusCode::OK);
}

TEST_F(ChannelSynchronizationTest, EachWorkerMethodCompletesAndRecoversWithoutNestedLocking) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-05 SR-FCC-03 SR-FCC-06 VR-FCC-04");
    for (const auto method : {SyncMethod::HARDWARE_CLOCK, SyncMethod::SOFTWARE_PTP,
                              SyncMethod::DISTRIBUTED_ALGO, SyncMethod::MASTER_SLAVE,
                              SyncMethod::DEMOCRATIC}) {
        SCOPED_TRACE(static_cast<int>(method));
        config_.sync_method = method;
        ChannelSynchronization clock(2, config_);
        ASSERT_EQ(clock.initialize(), StatusCode::OK);
        if (method == SyncMethod::DISTRIBUTED_ALGO) {
            for (int channel : {0, 1}) {
                ChannelSyncData sample{};
                sample.channel_id = channel;
                sample.local_time = sample.global_time = std::chrono::steady_clock::now();
                sample.phase_offset_us = 4.0 * config_.max_allowed_skew_us;
                sample.sync_state = SyncState::SYNCHRONIZING;
                ASSERT_EQ(clock.updateChannelSync(sample), StatusCode::OK);
            }
        }
        for (int run = 0; run < 2; ++run) {
            const auto before = clock.getFrameSyncData().minor_frame_number;
            ASSERT_EQ(clock.startSync(), StatusCode::OK);
            const auto deadline = std::chrono::steady_clock::now() + 200ms;
            while (clock.getFrameSyncData().minor_frame_number == before &&
                   std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(1ms);
            }
            EXPECT_GT(clock.getFrameSyncData().minor_frame_number, before);
            EXPECT_EQ(clock.stopSync(), StatusCode::OK);
            EXPECT_FALSE(clock.areChannelsSynchronized());
        }
        if (method == SyncMethod::DISTRIBUTED_ALGO) {
            const auto metrics = clock.getSyncQualityMetrics();
            EXPECT_EQ(metrics.sync_losses, 2U);
            EXPECT_EQ(metrics.sync_recoveries, 2U);
        }
    }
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
