#include <gtest/gtest.h>
#include "failover_deadline_enforcer.h"
#include <thread>
#include <chrono>
#include <atomic>

namespace ap {
namespace test {

class FailoverDeadlineEnforcerTest : public ::testing::Test {
protected:
    void SetUp() override {
        enforcer_ = std::make_unique<FailoverDeadlineEnforcer>();
        enforcer_->initialize();
    }

    void TearDown() override {
        enforcer_->abortAllSessions();
    }

    std::unique_ptr<FailoverDeadlineEnforcer> enforcer_;
};

TEST_F(FailoverDeadlineEnforcerTest, InitializationDefaults) {
    auto config = enforcer_->getConfig();

    EXPECT_DOUBLE_EQ(config.hard_deadline_ms, 200.0);
    EXPECT_DOUBLE_EQ(config.warning_threshold_ms, 160.0);
    EXPECT_DOUBLE_EQ(config.emergency_threshold_ms, 180.0);
    EXPECT_TRUE(config.enable_emergency_completion);
    EXPECT_TRUE(config.enable_abort_on_exceed);
}

TEST_F(FailoverDeadlineEnforcerTest, StartEnforcementReturnsValidHandle) {
    uint64_t handle = enforcer_->startEnforcement(0, 1, "Test failover");

    EXPECT_GT(handle, 0u);
    EXPECT_EQ(enforcer_->getActiveSessionCount(), 1u);
}

TEST_F(FailoverDeadlineEnforcerTest, CheckDeadlineReturnsCorrectActionBeforeWarning) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);

    auto result = enforcer_->checkDeadline(handle);

    EXPECT_EQ(result.action, DeadlineAction::CONTINUE);
    EXPECT_FALSE(result.deadline_exceeded);
    EXPECT_FALSE(result.emergency_triggered);
    EXPECT_LT(result.elapsed_ms, 160.0);
}

TEST_F(FailoverDeadlineEnforcerTest, CheckDeadlineReturnsWarningAfterThreshold) {
    DeadlineEnforcementConfig config;
    config.hard_deadline_ms = 200.0;
    config.warning_threshold_ms = 10.0;
    config.emergency_threshold_ms = 50.0;
    config.enable_rtos_timer = false;
    enforcer_->setConfig(config);

    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(15));

    auto result = enforcer_->checkDeadline(handle);

    EXPECT_EQ(result.action, DeadlineAction::WARN_APPROACHING);
    EXPECT_GE(result.elapsed_ms, 10.0);
}

TEST_F(FailoverDeadlineEnforcerTest, CheckDeadlineTriggersEmergencyAfterThreshold) {
    DeadlineEnforcementConfig config;
    config.hard_deadline_ms = 200.0;
    config.warning_threshold_ms = 10.0;
    config.emergency_threshold_ms = 20.0;
    config.enable_rtos_timer = false;
    enforcer_->setConfig(config);

    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(25));

    auto result = enforcer_->checkDeadline(handle);

    EXPECT_EQ(result.action, DeadlineAction::EMERGENCY_COMPLETE);
    EXPECT_TRUE(result.emergency_triggered);
    EXPECT_GE(result.elapsed_ms, 20.0);
}

TEST_F(FailoverDeadlineEnforcerTest, CheckDeadlineAbortsAfterHardDeadline) {
    DeadlineEnforcementConfig config;
    config.hard_deadline_ms = 30.0;
    config.warning_threshold_ms = 10.0;
    config.emergency_threshold_ms = 20.0;
    config.enable_rtos_timer = false;
    enforcer_->setConfig(config);

    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(35));

    auto result = enforcer_->checkDeadline(handle);

    EXPECT_EQ(result.action, DeadlineAction::ABORT_AND_ESCALATE);
    EXPECT_TRUE(result.deadline_exceeded);
    EXPECT_GE(result.elapsed_ms, 30.0);
}

TEST_F(FailoverDeadlineEnforcerTest, EndEnforcementRemovesSession) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);
    EXPECT_EQ(enforcer_->getActiveSessionCount(), 1u);

    enforcer_->endEnforcement(handle, true);

    EXPECT_EQ(enforcer_->getActiveSessionCount(), 0u);
}

TEST_F(FailoverDeadlineEnforcerTest, EndEnforcementRecordsSuccess) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);

    auto result = enforcer_->endEnforcement(handle, true);

    EXPECT_EQ(result.action, DeadlineAction::CONTINUE);
    EXPECT_FALSE(result.deadline_exceeded);

    auto stats = enforcer_->getStatistics();
    EXPECT_EQ(stats.total_failovers, 1u);
    EXPECT_EQ(stats.successful_within_deadline, 1u);
    EXPECT_EQ(stats.deadline_violations, 0u);
}

TEST_F(FailoverDeadlineEnforcerTest, EndEnforcementRecordsViolation) {
    DeadlineEnforcementConfig config;
    config.hard_deadline_ms = 20.0;
    config.warning_threshold_ms = 5.0;
    config.emergency_threshold_ms = 10.0;
    config.enable_rtos_timer = false;
    enforcer_->setConfig(config);

    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(25));

    auto result = enforcer_->endEnforcement(handle, false);

    EXPECT_EQ(result.action, DeadlineAction::ABORT_AND_ESCALATE);
    EXPECT_TRUE(result.deadline_exceeded);

    auto stats = enforcer_->getStatistics();
    EXPECT_EQ(stats.total_failovers, 1u);
    EXPECT_EQ(stats.deadline_violations, 1u);
}

TEST_F(FailoverDeadlineEnforcerTest, IsDeadlineExceededReturnsFalseBeforeDeadline) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);

    EXPECT_FALSE(enforcer_->isDeadlineExceeded(handle));
}

TEST_F(FailoverDeadlineEnforcerTest, IsDeadlineExceededReturnsTrueAfterDeadline) {
    DeadlineEnforcementConfig config;
    config.hard_deadline_ms = 10.0;
    config.enable_rtos_timer = false;
    enforcer_->setConfig(config);

    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(15));

    EXPECT_TRUE(enforcer_->isDeadlineExceeded(handle));
}

TEST_F(FailoverDeadlineEnforcerTest, ShouldTriggerEmergencyReturnsFalseBeforeThreshold) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);

    EXPECT_FALSE(enforcer_->shouldTriggerEmergency(handle));
}

TEST_F(FailoverDeadlineEnforcerTest, ShouldTriggerEmergencyReturnsTrueAfterThreshold) {
    DeadlineEnforcementConfig config;
    config.hard_deadline_ms = 200.0;
    config.emergency_threshold_ms = 10.0;
    config.enable_rtos_timer = false;
    enforcer_->setConfig(config);

    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(15));

    EXPECT_TRUE(enforcer_->shouldTriggerEmergency(handle));
}

TEST_F(FailoverDeadlineEnforcerTest, GetElapsedTimeReturnsCorrectValue) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    Milliseconds elapsed = enforcer_->getElapsedTime(handle);

    EXPECT_GE(elapsed, 50.0);
    EXPECT_LT(elapsed, 100.0);
}

TEST_F(FailoverDeadlineEnforcerTest, GetRemainingTimeReturnsCorrectValue) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    Milliseconds remaining = enforcer_->getRemainingTime(handle);

    EXPECT_GT(remaining, 100.0);
    EXPECT_LE(remaining, 150.0);
}

TEST_F(FailoverDeadlineEnforcerTest, ViolationCallbackIsInvoked) {
    std::atomic<bool> callback_invoked{false};

    enforcer_->setViolationCallback([&callback_invoked](const DeadlineEnforcementResult& result) {
        callback_invoked = true;
        return true;
    });

    DeadlineEnforcementConfig config;
    config.hard_deadline_ms = 10.0;
    config.enable_rtos_timer = false;
    enforcer_->setConfig(config);

    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(15));

    enforcer_->checkDeadline(handle);

    EXPECT_TRUE(callback_invoked);
}

TEST_F(FailoverDeadlineEnforcerTest, EmergencyCallbackIsInvoked) {
    std::atomic<bool> callback_invoked{false};

    enforcer_->setEmergencyCallback([&callback_invoked]() {
        callback_invoked = true;
    });

    DeadlineEnforcementConfig config;
    config.hard_deadline_ms = 200.0;
    config.emergency_threshold_ms = 10.0;
    config.enable_rtos_timer = false;
    enforcer_->setConfig(config);

    uint64_t handle = enforcer_->startEnforcement(0, 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(15));

    enforcer_->checkDeadline(handle);

    EXPECT_TRUE(callback_invoked);
}

TEST_F(FailoverDeadlineEnforcerTest, StatisticsTrackMultipleFailovers) {
    for (int i = 0; i < 5; i++) {
        uint64_t handle = enforcer_->startEnforcement(0, 1);
        enforcer_->endEnforcement(handle, true);
    }

    auto stats = enforcer_->getStatistics();

    EXPECT_EQ(stats.total_failovers, 5u);
    EXPECT_EQ(stats.successful_within_deadline, 5u);
    EXPECT_EQ(stats.deadline_violations, 0u);
    EXPECT_DOUBLE_EQ(stats.getSuccessRate(), 1.0);
}

TEST_F(FailoverDeadlineEnforcerTest, ResetStatisticsClearsData) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);
    enforcer_->endEnforcement(handle, true);

    auto stats_before = enforcer_->getStatistics();
    EXPECT_EQ(stats_before.total_failovers, 1u);

    enforcer_->resetStatistics();

    auto stats_after = enforcer_->getStatistics();
    EXPECT_EQ(stats_after.total_failovers, 0u);
}

TEST_F(FailoverDeadlineEnforcerTest, AbortAllSessionsClearsActiveSessions) {
    enforcer_->startEnforcement(0, 1);
    enforcer_->startEnforcement(1, 2);
    enforcer_->startEnforcement(2, 0);

    EXPECT_EQ(enforcer_->getActiveSessionCount(), 3u);

    enforcer_->abortAllSessions();

    EXPECT_EQ(enforcer_->getActiveSessionCount(), 0u);
}

TEST_F(FailoverDeadlineEnforcerTest, ComplianceReportGeneration) {
    uint64_t handle = enforcer_->startEnforcement(0, 1);
    enforcer_->endEnforcement(handle, true);

    std::string report = enforcer_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("SR-FCC-06"), std::string::npos);
    EXPECT_NE(report.find("200ms"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANT"), std::string::npos);
}

TEST_F(FailoverDeadlineEnforcerTest, InvalidHandleReturnsAbort) {
    auto result = enforcer_->checkDeadline(999);

    EXPECT_EQ(result.action, DeadlineAction::ABORT_AND_ESCALATE);
}

TEST_F(FailoverDeadlineEnforcerTest, InvalidHandleElapsedTimeReturnsNegative) {
    Milliseconds elapsed = enforcer_->getElapsedTime(999);

    EXPECT_LT(elapsed, 0.0);
}

class DeadlineEnforcementGuardTest : public ::testing::Test {
protected:
    void SetUp() override {
        enforcer_ = std::make_unique<FailoverDeadlineEnforcer>();
        enforcer_->initialize();
    }

    void TearDown() override {
        enforcer_->abortAllSessions();
    }

    std::unique_ptr<FailoverDeadlineEnforcer> enforcer_;
};

TEST_F(DeadlineEnforcementGuardTest, GuardStartsEnforcement) {
    {
        DeadlineEnforcementGuard guard(*enforcer_, 0, 1, "Test guard");
        EXPECT_EQ(enforcer_->getActiveSessionCount(), 1u);
    }

    EXPECT_EQ(enforcer_->getActiveSessionCount(), 0u);
}

TEST_F(DeadlineEnforcementGuardTest, GuardCheckReturnsResult) {
    DeadlineEnforcementGuard guard(*enforcer_, 0, 1);

    auto result = guard.check();

    EXPECT_EQ(result.action, DeadlineAction::CONTINUE);
}

TEST_F(DeadlineEnforcementGuardTest, GuardRemainingMsReturnsCorrectValue) {
    DeadlineEnforcementGuard guard(*enforcer_, 0, 1);

    Milliseconds remaining = guard.remainingMs();

    EXPECT_GT(remaining, 190.0);
    EXPECT_LE(remaining, 200.0);
}

TEST_F(DeadlineEnforcementGuardTest, GuardMarkSuccessRecordsSuccess) {
    {
        DeadlineEnforcementGuard guard(*enforcer_, 0, 1);
        guard.markSuccess();
    }

    auto stats = enforcer_->getStatistics();
    EXPECT_EQ(stats.successful_within_deadline, 1u);
}

TEST_F(DeadlineEnforcementGuardTest, GuardWithoutMarkSuccessRecordsFailure) {
    {
        DeadlineEnforcementGuard guard(*enforcer_, 0, 1);
    }

    auto stats = enforcer_->getStatistics();
    EXPECT_EQ(stats.total_failovers, 1u);
}

TEST_F(DeadlineEnforcementGuardTest, GuardShouldEmergencyCompleteReturnsFalseInitially) {
    DeadlineEnforcementGuard guard(*enforcer_, 0, 1);

    EXPECT_FALSE(guard.shouldEmergencyComplete());
}

TEST_F(DeadlineEnforcementGuardTest, GuardIsExceededReturnsFalseInitially) {
    DeadlineEnforcementGuard guard(*enforcer_, 0, 1);

    EXPECT_FALSE(guard.isExceeded());
}

TEST_F(DeadlineEnforcementGuardTest, GuardHandleIsValid) {
    DeadlineEnforcementGuard guard(*enforcer_, 0, 1);

    EXPECT_GT(guard.handle(), 0u);
}

} // namespace test
} // namespace ap
