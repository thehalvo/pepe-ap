#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "watchdog_monitor.h"
#include "redundancy_manager.h"
#include "autopilot_rtos_scheduler.h"
#include "rtos_integration.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <cmath>
#include <atomic>

namespace ap {
namespace test {

/**
 * @brief Test fixture for watchdog monitor functionality
 *
 * Tests cover requirement [SR-FCC-08]: The system shall implement watchdog
 * monitoring to detect software lockup conditions within 50 ms.
 */
class WatchdogMonitorTest : public ::testing::Test {
protected:
    void SetUp() override {
        watchdog_ = std::make_unique<SoftwareWatchdogMonitor>();
    }

    void TearDown() override {
        if (watchdog_ && watchdog_->isEnabled()) {
            watchdog_->disable();
        }
    }

    std::unique_ptr<SoftwareWatchdogMonitor> watchdog_;
};

/**
 * @brief Test fixture for FCC with watchdog integration
 */
class FCCWatchdogIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create FCC with 100Hz for faster tests
        fcc_ = std::make_unique<FlightControlComputer>(100.0);
        ASSERT_TRUE(fcc_ != nullptr);
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc_));

        StatusCode status = fcc_->initialize();
        ASSERT_EQ(status, StatusCode::OK);

        // Create and inject watchdog monitor
        watchdog_ = std::make_shared<SoftwareWatchdogMonitor>();
        fcc_->setWatchdogMonitor(watchdog_);
    }

    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }

    static SensorData createValidSensorData() {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;

        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 2.5;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 45.0;
        data.state.angle_of_attack = 2.0;

        return data;
    }

    std::unique_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<SoftwareWatchdogMonitor> watchdog_;
};

class DelayedWatchdogMonitor final : public SoftwareWatchdogMonitor {
public:
    explicit DelayedWatchdogMonitor(std::chrono::milliseconds delay)
        : delay_(delay) {}

    WatchdogResult kick() override {
        std::this_thread::sleep_for(delay_);
        return SoftwareWatchdogMonitor::kick();
    }

private:
    std::chrono::milliseconds delay_;
};

class FailedEnableWatchdogMonitor final : public SoftwareWatchdogMonitor {
public:
    WatchdogResult enable(uint32_t) override {
        return WatchdogResult::ERROR_HARDWARE_FAULT;
    }
};

class InactiveWatchdogMonitor final : public SoftwareWatchdogMonitor {
public:
    WatchdogResult enable(uint32_t) override {
        return WatchdogResult::SUCCESS;
    }
};

class FailedKickWatchdogMonitor final : public SoftwareWatchdogMonitor {
public:
    WatchdogResult kick() override {
        return WatchdogResult::ERROR_HARDWARE_FAULT;
    }
};

// Only the RTOS task can observe a missing heartbeat with this monitor.
class PassiveWatchdogMonitor final : public WatchdogMonitor {
public:
    WatchdogResult enable(uint32_t timeout_ms) override {
        timeout_ms_.store(timeout_ms, std::memory_order_relaxed);
        kick_count_.store(0, std::memory_order_relaxed);
        enabled_.store(true, std::memory_order_release);
        return WatchdogResult::SUCCESS;
    }

    WatchdogResult kick() override {
        if (!enabled_.load(std::memory_order_acquire)) {
            return WatchdogResult::ERROR_NOT_ENABLED;
        }
        kick_count_.fetch_add(1, std::memory_order_relaxed);
        return WatchdogResult::SUCCESS;
    }

    WatchdogResult disable() override {
        if (!enabled_.exchange(false, std::memory_order_acq_rel)) {
            return WatchdogResult::ERROR_NOT_ENABLED;
        }
        return WatchdogResult::SUCCESS;
    }

    bool isEnabled() const override {
        return enabled_.load(std::memory_order_acquire);
    }

    WatchdogStatus getStatus() const override {
        WatchdogStatus status;
        status.enabled = isEnabled();
        status.timeout_ms = timeout_ms_.load(std::memory_order_relaxed);
        status.kick_count = kick_count_.load(std::memory_order_relaxed);
        return status;
    }

    uint32_t getTimeoutMs() const override {
        return timeout_ms_.load(std::memory_order_relaxed);
    }

    bool wasDeadlineMissed() const override {
        return false;
    }

private:
    std::atomic<bool> enabled_{false};
    std::atomic<uint32_t> timeout_ms_{0};
    std::atomic<uint64_t> kick_count_{0};
};

// ============================================================================
// SoftwareWatchdogMonitor Unit Tests
// ============================================================================

/**
 * @brief Test watchdog enable with valid timeout
 * Requirement: [SR-FCC-08] Watchdog monitoring with 50ms detection
 */
TEST_F(WatchdogMonitorTest, EnableWithValidTimeout) {
    // Enable with FCC standard timeout (50ms)
    WatchdogResult result = watchdog_->enable(FCC_WATCHDOG_TIMEOUT_MS);
    EXPECT_EQ(result, WatchdogResult::SUCCESS);
    EXPECT_TRUE(watchdog_->isEnabled());
    EXPECT_EQ(watchdog_->getTimeoutMs(), FCC_WATCHDOG_TIMEOUT_MS);
}

/**
 * @brief Test watchdog enable with minimum valid timeout
 */
TEST_F(WatchdogMonitorTest, EnableWithMinimumTimeout) {
    WatchdogResult result = watchdog_->enable(10);
    EXPECT_EQ(result, WatchdogResult::SUCCESS);
    EXPECT_TRUE(watchdog_->isEnabled());
    EXPECT_EQ(watchdog_->getTimeoutMs(), 10u);
}

/**
 * @brief Test watchdog enable with maximum valid timeout
 */
TEST_F(WatchdogMonitorTest, EnableWithMaximumTimeout) {
    WatchdogResult result = watchdog_->enable(1000);
    EXPECT_EQ(result, WatchdogResult::SUCCESS);
    EXPECT_TRUE(watchdog_->isEnabled());
    EXPECT_EQ(watchdog_->getTimeoutMs(), 1000u);
}

/**
 * @brief Test watchdog rejects invalid timeout (too low)
 */
TEST_F(WatchdogMonitorTest, RejectsInvalidTimeoutTooLow) {
    WatchdogResult result = watchdog_->enable(5);  // Below 10ms minimum
    EXPECT_EQ(result, WatchdogResult::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(watchdog_->isEnabled());
}

/**
 * @brief Test watchdog rejects invalid timeout (too high)
 */
TEST_F(WatchdogMonitorTest, RejectsInvalidTimeoutTooHigh) {
    WatchdogResult result = watchdog_->enable(2000);  // Above 1000ms maximum
    EXPECT_EQ(result, WatchdogResult::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(watchdog_->isEnabled());
}

/**
 * @brief Test watchdog prevents double-enable
 */
TEST_F(WatchdogMonitorTest, PreventsDoubleEnable) {
    ASSERT_EQ(watchdog_->enable(50), WatchdogResult::SUCCESS);
    WatchdogResult result = watchdog_->enable(50);
    EXPECT_EQ(result, WatchdogResult::ERROR_ALREADY_ENABLED);
}

/**
 * @brief Test watchdog kick succeeds when enabled
 */
TEST_F(WatchdogMonitorTest, KickSucceedsWhenEnabled) {
    ASSERT_EQ(watchdog_->enable(50), WatchdogResult::SUCCESS);

    WatchdogResult result = watchdog_->kick();
    EXPECT_EQ(result, WatchdogResult::SUCCESS);

    WatchdogStatus status = watchdog_->getStatus();
    EXPECT_EQ(status.kick_count, 1u);
}

/**
 * @brief Test watchdog kick fails when not enabled
 */
TEST_F(WatchdogMonitorTest, KickFailsWhenNotEnabled) {
    WatchdogResult result = watchdog_->kick();
    EXPECT_EQ(result, WatchdogResult::ERROR_NOT_ENABLED);
}

/**
 * @brief Test watchdog disable succeeds
 */
TEST_F(WatchdogMonitorTest, DisableSucceeds) {
    ASSERT_EQ(watchdog_->enable(50), WatchdogResult::SUCCESS);

    WatchdogResult result = watchdog_->disable();
    EXPECT_EQ(result, WatchdogResult::SUCCESS);
    EXPECT_FALSE(watchdog_->isEnabled());
}

/**
 * @brief Test watchdog disable fails when not enabled
 */
TEST_F(WatchdogMonitorTest, DisableFailsWhenNotEnabled) {
    WatchdogResult result = watchdog_->disable();
    EXPECT_EQ(result, WatchdogResult::ERROR_NOT_ENABLED);
}

/**
 * @brief Test deadline miss detection
 * Requirement: [SR-FCC-08] Detect software lockup within 50ms
 */
TEST_F(WatchdogMonitorTest, DeadlineMissDetection) {
    ASSERT_EQ(watchdog_->enable(30), WatchdogResult::SUCCESS);  // 30ms timeout

    // First kick
    watchdog_->kick();
    EXPECT_FALSE(watchdog_->wasDeadlineMissed());

    // Wait longer than timeout
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Next kick should detect deadline miss
    watchdog_->kick();
    EXPECT_TRUE(watchdog_->wasDeadlineMissed());

    WatchdogStatus status = watchdog_->getStatus();
    EXPECT_EQ(status.missed_deadline_count, 1u);
}

/**
 * @brief Test no deadline miss when kicking in time
 */
TEST_F(WatchdogMonitorTest, NoDeadlineMissWhenKickingInTime) {
    ASSERT_EQ(watchdog_->enable(250), WatchdogResult::SUCCESS);  // 250ms timeout

    // Kick multiple times within timeout
    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        watchdog_->kick();
        EXPECT_FALSE(watchdog_->wasDeadlineMissed());
    }

    WatchdogStatus status = watchdog_->getStatus();
    EXPECT_EQ(status.kick_count, 5u);
    EXPECT_EQ(status.missed_deadline_count, 0u);
}

/**
 * @brief Test timeout callback invocation
 */
TEST_F(WatchdogMonitorTest, TimeoutCallbackInvocation) {
    std::atomic<bool> callback_invoked{false};
    watchdog_->setTimeoutCallback([&callback_invoked]() {
        callback_invoked.store(true, std::memory_order_release);
    });

    ASSERT_EQ(watchdog_->enable(20), WatchdogResult::SUCCESS);
    watchdog_->kick();

    // Wait for deadline to be missed
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    EXPECT_TRUE(callback_invoked.load(std::memory_order_acquire));
    watchdog_->kick();
    EXPECT_TRUE(callback_invoked.load(std::memory_order_acquire));
}

TEST_F(WatchdogMonitorTest, DetectsMissWithoutAnotherKick) {
    std::atomic<bool> callback_invoked{false};
    watchdog_->setTimeoutCallback([&callback_invoked]() {
        callback_invoked.store(true, std::memory_order_release);
    });

    ASSERT_EQ(watchdog_->enable(20), WatchdogResult::SUCCESS);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (!callback_invoked.load(std::memory_order_acquire) &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    EXPECT_TRUE(callback_invoked.load(std::memory_order_acquire));
    EXPECT_TRUE(watchdog_->wasDeadlineMissed());
    EXPECT_EQ(watchdog_->getStatus().missed_deadline_count, 1u);
}

/**
 * @brief Test watchdog status reporting
 */
TEST_F(WatchdogMonitorTest, StatusReporting) {
    ASSERT_EQ(watchdog_->enable(FCC_WATCHDOG_TIMEOUT_MS), WatchdogResult::SUCCESS);

    // Kick several times
    for (int i = 0; i < 10; ++i) {
        watchdog_->kick();
    }

    WatchdogStatus status = watchdog_->getStatus();
    EXPECT_TRUE(status.enabled);
    EXPECT_EQ(status.timeout_ms, FCC_WATCHDOG_TIMEOUT_MS);
    EXPECT_EQ(status.kick_count, 10u);
    EXPECT_EQ(status.missed_deadline_count, 0u);
}

// ============================================================================
// FCC Watchdog Integration Tests
// ============================================================================

/**
 * @brief Test FCC starts with watchdog enabled
 * Requirement: [SR-FCC-08] Watchdog monitoring in FCC control loop
 */
TEST_F(FCCWatchdogIntegrationTest, FCCStartsWithWatchdogEnabled) {
    EXPECT_FALSE(watchdog_->isEnabled());

    // Start FCC - watchdog should be enabled
    StatusCode status = fcc_->start();
    EXPECT_EQ(status, StatusCode::OK);

    // Allow control loop to execute
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    EXPECT_TRUE(watchdog_->isEnabled());
    EXPECT_EQ(watchdog_->getTimeoutMs(), FCC_WATCHDOG_TIMEOUT_MS);
}

TEST(ActiveFCCStartupTest, StartsWithoutInjectedWatchdog) {
    RecordProperty("requirements", "SR-FCC-08");
    FlightControlComputer fcc(100.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);

    const WatchdogStatus before_start = fcc.getWatchdogStatus();
    EXPECT_FALSE(before_start.enabled);
    EXPECT_EQ(before_start.timeout_ms, 0u);

    ASSERT_EQ(fcc.start(), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    const WatchdogStatus during_start = fcc.getWatchdogStatus();
    EXPECT_TRUE(during_start.enabled);
    EXPECT_EQ(during_start.timeout_ms, FCC_WATCHDOG_TIMEOUT_MS);
    EXPECT_GT(during_start.kick_count, 0u);
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_FALSE(fcc.getWatchdogStatus().enabled);
}

TEST(ActiveFCCStartupTest, FailsWhenWatchdogEnableFails) {
    RecordProperty("requirements", "SR-FCC-08");
    FlightControlComputer fcc(100.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    auto watchdog = std::make_shared<FailedEnableWatchdogMonitor>();
    fcc.setWatchdogMonitor(watchdog);

    EXPECT_EQ(fcc.start(), StatusCode::ERROR_GENERAL);
    EXPECT_FALSE(watchdog->isEnabled());
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());
}

TEST(ActiveFCCStartupTest, RejectsWatchdogThatDoesNotBecomeEnabled) {
    RecordProperty("requirements", "SR-FCC-08");
    FlightControlComputer fcc(100.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    auto watchdog = std::make_shared<InactiveWatchdogMonitor>();
    fcc.setWatchdogMonitor(watchdog);

    EXPECT_EQ(fcc.start(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(watchdog->isEnabled());
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());
}

TEST(ActiveFCCStartupTest, DoesNotDisableAnAlreadyEnabledInjectedMonitor) {
    RecordProperty("requirements", "SR-FCC-08");
    FlightControlComputer fcc(100.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    auto watchdog = std::make_shared<SoftwareWatchdogMonitor>();
    ASSERT_EQ(watchdog->enable(75), WatchdogResult::SUCCESS);
    fcc.setWatchdogMonitor(watchdog);

    EXPECT_EQ(fcc.start(), StatusCode::ERROR_GENERAL);
    EXPECT_TRUE(watchdog->isEnabled());
    EXPECT_EQ(watchdog->getTimeoutMs(), 75u);
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());

    EXPECT_EQ(watchdog->disable(), WatchdogResult::SUCCESS);
}

TEST(ActiveFCCStartupTest, FailsWithoutMemoryProtection) {
    FlightControlComputer fcc(100.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    EXPECT_EQ(fcc.getMemoryProtectionController(), nullptr);

    EXPECT_EQ(fcc.start(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());
    EXPECT_TRUE(fcc.isHealthy());
}

TEST(ActiveFCCStartupTest, FailsWhenMemoryProtectionIsNotInitialized) {
    FlightControlComputer fcc(100.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);

    auto controller = std::make_shared<FCCMemoryProtectionController>();
    fcc.setMemoryProtectionController(controller);

    ASSERT_FALSE(controller->isInitialized());
    EXPECT_EQ(fcc.start(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());
    EXPECT_TRUE(fcc.isHealthy());
}

/**
 * @brief Test FCC stops with watchdog disabled
 */
TEST_F(FCCWatchdogIntegrationTest, FCCStopsWithWatchdogDisabled) {
    fcc_->start();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_TRUE(watchdog_->isEnabled());

    fcc_->stop();
    EXPECT_FALSE(watchdog_->isEnabled());
}

/**
 * @brief Test watchdog is kicked during control loop execution
 * Requirement: [SR-FCC-08] Watchdog kick in each control cycle
 */
TEST_F(FCCWatchdogIntegrationTest, WatchdogKickedDuringControlLoop) {
    fcc_->start();

    // Run for several cycles (100Hz = 10ms per cycle, run for ~100ms = 10 cycles)
    std::this_thread::sleep_for(std::chrono::milliseconds(120));

    WatchdogStatus status = watchdog_->getStatus();
    EXPECT_GE(status.kick_count, 5u);  // Should have at least 5 kicks
    EXPECT_EQ(status.missed_deadline_count, 0u);  // No deadline misses in normal operation

    fcc_->stop();
}

/**
 * @brief Test FCC watchdog status retrieval
 */
TEST_F(FCCWatchdogIntegrationTest, FCCWatchdogStatusRetrieval) {
    fcc_->start();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    WatchdogStatus status = fcc_->getWatchdogStatus();
    EXPECT_TRUE(status.enabled);
    EXPECT_EQ(status.timeout_ms, FCC_WATCHDOG_TIMEOUT_MS);
    EXPECT_GT(status.kick_count, 0u);

    fcc_->stop();
}

/**
 * @brief Verify the default watchdog when no monitor is injected
 */
TEST_F(FCCWatchdogIntegrationTest, FCCOperatesWithDefaultWatchdog) {
    RecordProperty("requirements", "SR-FCC-08");
    // Create FCC without an injected watchdog
    auto fcc_no_wd = std::make_unique<FlightControlComputer>(100.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc_no_wd));
    fcc_no_wd->initialize();

    // Start should succeed
    StatusCode status = fcc_no_wd->start();
    EXPECT_EQ(status, StatusCode::OK);

    // Run for a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Verify FCC is healthy
    EXPECT_TRUE(fcc_no_wd->isHealthy());
    EXPECT_TRUE(fcc_no_wd->getWatchdogStatus().enabled);
    EXPECT_EQ(fcc_no_wd->getWatchdogStatus().timeout_ms, FCC_WATCHDOG_TIMEOUT_MS);

    fcc_no_wd->stop();
}

TEST_F(FCCWatchdogIntegrationTest, WatchdogCanBeRemovedBeforeStartup) {
    RecordProperty("requirements", "SR-FCC-08");
    fcc_->setWatchdogMonitor(nullptr);

    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    EXPECT_FALSE(watchdog_->isEnabled());
    ASSERT_EQ(watchdog_->enable(10), WatchdogResult::SUCCESS);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (!watchdog_->wasDeadlineMissed() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(watchdog_->wasDeadlineMissed());
    EXPECT_EQ(watchdog_->disable(), WatchdogResult::SUCCESS);
    EXPECT_TRUE(fcc_->getWatchdogStatus().enabled);
    EXPECT_EQ(fcc_->getWatchdogStatus().timeout_ms, FCC_WATCHDOG_TIMEOUT_MS);
    EXPECT_TRUE(fcc_->isHealthy());
    EXPECT_EQ(fcc_->stop(), StatusCode::OK);
}

TEST_F(FCCWatchdogIntegrationTest, FailedKickInhibitsControlAndEntersSafeState) {
    RecordProperty("requirements", "SR-FCC-08 VR-FCC-04");
    fcc_->setWatchdogMonitor(std::make_shared<FailedKickWatchdogMonitor>());
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
    while (!fcc_->isInSafeState() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_EQ(fcc_->getSafeStateEntryCondition(), SafeStateEntryCondition::WATCHDOG_TIMEOUT);
    EXPECT_FALSE(fcc_->isHealthy());
    EXPECT_FALSE(fcc_->getControlCommands().valid);
    EXPECT_NE(fcc_->getActuatorDelivery().source, FCCActuatorSource::CHANNEL_VOTE);
}

TEST(ActiveFCCWatchdogProgressTest, DetectsStalledProgressAtLowControlRate) {
    RecordProperty("requirements", "SR-FCC-08");
    FlightControlComputer fcc(10.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.start(), StatusCode::OK);

    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(100);
    WatchdogStatus status;
    while (std::chrono::steady_clock::now() < deadline) {
        status = fcc.getWatchdogStatus();
        if (status.missed_deadline_count > 0) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    EXPECT_GE(status.missed_deadline_count, 1u);
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
}

TEST(ActiveFCCRTOSWatchdogTest, RegistersRunsAndUnregistersProgressTask) {
    RecordProperty("requirements", "SR-FCC-08 DR-FCC-04");
    auto& manager = getRTOSIntegrationManager();
    ASSERT_FALSE(manager.isRunning());
    ASSERT_TRUE(initializeRTOS());

    FlightControlComputer fcc(5.0);
    struct RuntimeCleanup {
        FlightControlComputer& fcc;
        ~RuntimeCleanup() {
            fcc.stop();
            if (getRTOSIntegrationManager().isRunning()) {
                stopRTOS();
            }
        }
    } cleanup{fcc};

    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    auto watchdog = std::make_shared<PassiveWatchdogMonitor>();
    fcc.setWatchdogMonitor(watchdog);
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_EQ(scheduler.registerTaskFunction("watchdog_monitor", [] {}),
              TaskRegistrationStatus::SUCCESS);
    EXPECT_EQ(fcc.startWithRTOS(), StatusCode::ERROR_GENERAL);
    EXPECT_FALSE(scheduler.hasTaskFunction("flight_control_computer"));
    EXPECT_FALSE(scheduler.hasTaskFunction("cockpit_display_status"));
    EXPECT_TRUE(scheduler.hasTaskFunction("watchdog_monitor"));
    ASSERT_TRUE(scheduler.unregisterTaskFunction("watchdog_monitor"));

    ASSERT_EQ(fcc.startWithRTOS(), StatusCode::OK);
    EXPECT_TRUE(scheduler.hasTaskFunction("watchdog_monitor"));
    auto* rtos = getRTOSInterface();
    ASSERT_NE(rtos, nullptr);
    auto* task_interface = rtos->getTaskInterface();
    ASSERT_NE(task_interface, nullptr);
    EXPECT_EQ(task_interface->getTaskStatus("watchdog_monitor"),
              RTOSTaskStatus::RUNNING);
    EXPECT_EQ(task_interface->getTaskStatus("cockpit_display_status"),
              RTOSTaskStatus::RUNNING);

    FCCSafetyEvent event;
    bool watchdog_timeout_recorded = false;
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(250);
    while (std::chrono::steady_clock::now() < deadline && !watchdog_timeout_recorded) {
        while (fcc.tryReadSafetyEvent(event)) {
            if (event.code == FCCSafetyEventCode::WATCHDOG_DEADLINE_MISSED) {
                watchdog_timeout_recorded = true;
            }
        }
        if (!watchdog_timeout_recorded) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    EXPECT_TRUE(watchdog_timeout_recorded);
    EXPECT_GT(watchdog->getStatus().kick_count, 0u);

    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_FALSE(scheduler.hasTaskFunction("watchdog_monitor"));
    EXPECT_FALSE(scheduler.hasTaskFunction("cockpit_display_status"));
    EXPECT_TRUE(stopRTOS());
    EXPECT_EQ(task_interface->getTaskStatus("watchdog_monitor"),
              RTOSTaskStatus::DELETED);
}

TEST_F(FCCWatchdogIntegrationTest, TimingOverrunEntersSafeStateAndInhibitsAutopilotCommands) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-01 SR-FCC-08 SR-FCC-09 VR-FCC-04");
    auto delayed_watchdog = std::make_shared<DelayedWatchdogMonitor>(
        std::chrono::milliseconds(25));
    fcc_->setWatchdogMonitor(delayed_watchdog);

    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(11000.0, 45.0, 0.0);
    ASSERT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    const auto safe_state_deadline = std::chrono::steady_clock::now() +
        std::chrono::seconds(2);
    while (!fcc_->isInSafeState() &&
           std::chrono::steady_clock::now() < safe_state_deadline) {
        EXPECT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    ASSERT_TRUE(fcc_->isInSafeState());
    EXPECT_EQ(fcc_->getSafeStateEntryCondition(), SafeStateEntryCondition::TIMING_VIOLATION);
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::NONE);
    EXPECT_FALSE(fcc_->attemptSafeStateRecovery());

    const auto safe_command_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(500);
    ControlCommands commands;
    do {
        commands = fcc_->getControlCommands();
        if (std::abs(commands.elevator) + std::abs(commands.aileron) +
                std::abs(commands.rudder) <= 1.0e-6) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (std::chrono::steady_clock::now() < safe_command_deadline);

    EXPECT_NEAR(commands.elevator, 0.0, 1.0e-6);
    EXPECT_NEAR(commands.aileron, 0.0, 1.0e-6);
    EXPECT_NEAR(commands.rudder, 0.0, 1.0e-6);
    FCCActuatorDelivery delivered;
    while (std::chrono::steady_clock::now() < safe_command_deadline) {
        delivered = fcc_->getActuatorDelivery();
        if (delivered.source == FCCActuatorSource::SAFE_STATE) break;
        ASSERT_EQ(fcc_->updateSensorData(createValidSensorData()), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_EQ(delivered.source, FCCActuatorSource::SAFE_STATE);
    EXPECT_EQ(delivered.input_sequence, 0U);
    EXPECT_FALSE(fcc_->getAutopilotCommands().valid);
    EXPECT_EQ(fcc_->getRedundancyManager()->getActiveChannelCount(), 2);
}

/**
 * @brief Test watchdog status returns empty when not configured
 */
TEST_F(FCCWatchdogIntegrationTest, WatchdogStatusEmptyWhenNotConfigured) {
    auto fcc_no_wd = std::make_unique<FlightControlComputer>(100.0);
    fcc_no_wd->initialize();

    WatchdogStatus status = fcc_no_wd->getWatchdogStatus();
    EXPECT_FALSE(status.enabled);
    EXPECT_EQ(status.timeout_ms, 0u);
    EXPECT_EQ(status.kick_count, 0u);
}

// ============================================================================
// Watchdog Factory Tests
// ============================================================================

TEST(WatchdogMonitorFactoryTest, CreateSoftwareWatchdog) {
    auto watchdog = WatchdogMonitorFactory::createSoftwareWatchdog();
    ASSERT_NE(watchdog, nullptr);
    EXPECT_FALSE(watchdog->isEnabled());

    EXPECT_EQ(watchdog->enable(50), WatchdogResult::SUCCESS);
    EXPECT_TRUE(watchdog->isEnabled());
}

// ============================================================================
// FCC Watchdog Timeout Constant Tests
// ============================================================================

/**
 * @brief Verify FCC watchdog timeout meets SR-FCC-08 requirement
 * Requirement: [SR-FCC-08] Detect software lockup within 50ms
 */
TEST(FCCWatchdogConstantsTest, TimeoutMeetsRequirement) {
    // SR-FCC-08 requires detection within 50ms
    EXPECT_EQ(FCC_WATCHDOG_TIMEOUT_MS, 50u);
}

} // namespace test
} // namespace ap
