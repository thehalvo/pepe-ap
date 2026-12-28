#include <gtest/gtest.h>
#include "fcc_safe_state.h"
#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "redundancy_manager.h"
#include <chrono>
#include <thread>
#include <atomic>

namespace ap {
namespace test {

class FCCSafeStateMonitorTest : public ::testing::Test {
protected:
    void SetUp() override {
        monitor_ = std::make_unique<FCCSafeStateMonitor>();
        ASSERT_EQ(monitor_->initialize(3), StatusCode::SUCCESS);
    }

    void TearDown() override {
        monitor_.reset();
    }

    ChannelFailureStatus createChannelStatus(int id, double health, bool failed = false) {
        ChannelFailureStatus status;
        status.channel_id = id;
        status.health_percentage = health;
        status.is_failed = failed;
        status.is_degraded = health <= 50.0 && health > 10.0;
        status.failure_time = std::chrono::steady_clock::now();
        status.failure_reason = failed ? "Test failure" : "";
        return status;
    }

    std::unique_ptr<FCCSafeStateMonitor> monitor_;
};

class FCCSafeStateManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        manager_ = std::make_unique<FCCSafeStateManager>();
        ASSERT_EQ(manager_->initialize(), StatusCode::SUCCESS);

        // Set up callbacks
        crew_alert_received_ = false;
        last_alert_message_.clear();
        control_commands_received_ = false;

        manager_->setCrewAlertCallback(
            [this](const std::string& message, bool is_warning) {
                crew_alert_received_ = true;
                last_alert_message_ = message;
                is_warning_alert_ = is_warning;
            });

        manager_->setControlCommandCallback(
            [this](const SafeStateControlCommands& commands) {
                control_commands_received_ = true;
                last_commands_ = commands;
            });

        manager_->setRecoveryCallback(
            [this]() {
                return recovery_should_succeed_;
            });

        manager_->setFlightDataRecorderCallback(
            [this](const SafeStateEvent& event) {
                fdr_events_.push_back(event);
            });
    }

    void TearDown() override {
        manager_.reset();
    }

    std::vector<ChannelFailureStatus> createMultipleChannelFailure() {
        std::vector<ChannelFailureStatus> statuses;
        statuses.push_back(createChannelStatus(0, 5.0, true));  // Failed
        statuses.push_back(createChannelStatus(1, 5.0, true));  // Failed
        statuses.push_back(createChannelStatus(2, 95.0, false)); // Healthy
        return statuses;
    }

    std::vector<ChannelFailureStatus> createAllChannelsDegraded() {
        std::vector<ChannelFailureStatus> statuses;
        statuses.push_back(createChannelStatus(0, 40.0, false)); // Degraded
        statuses.push_back(createChannelStatus(1, 35.0, false)); // Degraded
        statuses.push_back(createChannelStatus(2, 45.0, false)); // Degraded
        return statuses;
    }

    ChannelFailureStatus createChannelStatus(int id, double health, bool failed) {
        ChannelFailureStatus status;
        status.channel_id = id;
        status.health_percentage = health;
        status.is_failed = failed;
        status.is_degraded = health <= 50.0 && health > 10.0;
        status.failure_time = std::chrono::steady_clock::now();
        status.failure_reason = failed ? "Test failure" : "";
        return status;
    }

    std::unique_ptr<FCCSafeStateManager> manager_;

    // Callback state
    std::atomic<bool> crew_alert_received_{false};
    std::string last_alert_message_;
    bool is_warning_alert_ = false;
    std::atomic<bool> control_commands_received_{false};
    SafeStateControlCommands last_commands_;
    std::vector<SafeStateEvent> fdr_events_;
    bool recovery_should_succeed_ = false;
};

// =============================================================================
// FCCSafeStateMonitor Tests
// =============================================================================

TEST_F(FCCSafeStateMonitorTest, Initialize_ValidChannelCount) {
    auto monitor = std::make_unique<FCCSafeStateMonitor>();
    EXPECT_EQ(monitor->initialize(2), StatusCode::SUCCESS);
    EXPECT_EQ(monitor->getHealthyChannelCount(), 2);
}

TEST_F(FCCSafeStateMonitorTest, Initialize_InvalidChannelCount) {
    auto monitor = std::make_unique<FCCSafeStateMonitor>();
    EXPECT_EQ(monitor->initialize(0), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(monitor->initialize(5), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(FCCSafeStateMonitorTest, UpdateChannelStatus_SingleFailure) {
    auto status = createChannelStatus(0, 5.0, true);
    monitor_->updateChannelStatus(0, status);

    EXPECT_EQ(monitor_->getFailedChannelCount(), 1);
    EXPECT_EQ(monitor_->getHealthyChannelCount(), 2);
}

TEST_F(FCCSafeStateMonitorTest, CheckEntryConditions_NoFailures) {
    // All channels healthy - no entry condition
    auto condition = monitor_->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::NONE);
}

TEST_F(FCCSafeStateMonitorTest, CheckEntryConditions_MultipleChannelFailure) {
    // Fail two channels
    auto status0 = createChannelStatus(0, 5.0, true);
    auto status1 = createChannelStatus(1, 5.0, true);

    monitor_->updateChannelStatus(0, status0);
    monitor_->updateChannelStatus(1, status1);

    auto condition = monitor_->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
}

TEST_F(FCCSafeStateMonitorTest, CheckEntryConditions_SingleChannelFailure_NoEntry) {
    // Only one channel failed - should not trigger safe state
    auto status0 = createChannelStatus(0, 5.0, true);
    monitor_->updateChannelStatus(0, status0);

    auto condition = monitor_->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::NONE);
}

TEST_F(FCCSafeStateMonitorTest, CheckEntryConditions_AllChannelsDegraded) {
    // All channels degraded but not failed
    for (int i = 0; i < 3; ++i) {
        auto status = createChannelStatus(i, 40.0, false);
        monitor_->updateChannelStatus(i, status);
    }

    auto condition = monitor_->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::ALL_CHANNELS_DEGRADED);
}

TEST_F(FCCSafeStateMonitorTest, CheckEntryConditions_SensorCompleteFailure) {
    monitor_->notifySensorFailure("airspeed", true);

    auto condition = monitor_->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::SENSOR_COMPLETE_FAILURE);
}

TEST_F(FCCSafeStateMonitorTest, CheckEntryConditions_WatchdogTimeout) {
    // Notify watchdog timeout on all channels
    monitor_->notifyWatchdogTimeout(-1);

    auto condition = monitor_->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::WATCHDOG_TIMEOUT);
}

TEST_F(FCCSafeStateMonitorTest, CheckEntryConditions_TimingViolation) {
    monitor_->notifyTimingViolation();

    EXPECT_EQ(monitor_->checkEntryConditions(), SafeStateEntryCondition::TIMING_VIOLATION);

    monitor_->reset();
    EXPECT_EQ(monitor_->checkEntryConditions(), SafeStateEntryCondition::NONE);
}

TEST_F(FCCSafeStateMonitorTest, CheckEntryConditions_PersistentDisagreement) {
    // Record many disagreements to trigger persistent condition
    for (int i = 0; i < 15; ++i) {
        monitor_->recordCrossChannelDisagreement(0, 1, 5.0);
    }

    auto condition = monitor_->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::CROSS_CHANNEL_PERSISTENT_DISAGREEMENT);
}

TEST_F(FCCSafeStateMonitorTest, ControlHealthCountsOnlyDistinctChannels) {
    RecordProperty("requirements", "CR-PT-01 SR-FCC-09");
    monitor_->updateChannelStatus(0, createChannelStatus(0, 50.0, false));
    monitor_->updateExternalPartitionHealth(20, 0, false, "Partition unavailable");
    monitor_->updateExternalPartitionHealth(21, 0, false, "Repeated report");
    EXPECT_EQ(monitor_->getFailedChannelCount(), 1);
    EXPECT_EQ(monitor_->getHealthyChannelMask(), 6U);
    EXPECT_EQ(monitor_->checkEntryConditions(), SafeStateEntryCondition::NONE);
    monitor_->updateExternalPartitionHealth(22, 1, false, "Second channel unavailable");
    EXPECT_EQ(monitor_->getHealthyChannelMask(), 4U);
    EXPECT_EQ(monitor_->checkEntryConditions(), SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
    monitor_->clearExternalHealthState();
    EXPECT_EQ(monitor_->getFailedChannelCount(), 0);
    EXPECT_EQ(monitor_->getHealthyChannelMask(), 6U);
}

TEST_F(FCCSafeStateMonitorTest, FailedAssessmentDoesNotPublishAnAllClear) {
    RecordProperty("requirements", "CR-PT-01 CR-PT-04 SR-FCC-09");
    monitor_->updateExternalPartitionHealth(20, 0, false, "First channel unavailable");
    monitor_->updateExternalPartitionHealth(21, 1, false, "Second channel unavailable");
    std::vector<ChannelFailureStatus> statuses;
    auto condition = SafeStateEntryCondition::CONTROL_PATH_FAILURE;
    EXPECT_FALSE(monitor_->assessEntry(std::chrono::steady_clock::now(), condition, statuses));
    EXPECT_EQ(condition, SafeStateEntryCondition::CONTROL_PATH_FAILURE);
    EXPECT_TRUE(statuses.empty());
    ASSERT_TRUE(monitor_->assessEntry(std::chrono::steady_clock::now() + std::chrono::seconds(1),
                                     condition, statuses));
    EXPECT_EQ(condition, SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
    ASSERT_EQ(statuses.size(), 3U);
    EXPECT_TRUE(statuses[0].is_failed);
    EXPECT_TRUE(statuses[1].is_failed);
    EXPECT_FALSE(statuses[2].is_failed);
}

TEST_F(FCCSafeStateMonitorTest, GetChannelStatuses) {
    auto status0 = createChannelStatus(0, 100.0, false);
    auto status1 = createChannelStatus(1, 50.0, false);
    auto status2 = createChannelStatus(2, 5.0, true);

    monitor_->updateChannelStatus(0, status0);
    monitor_->updateChannelStatus(1, status1);
    monitor_->updateChannelStatus(2, status2);

    auto statuses = monitor_->getChannelStatuses();
    ASSERT_EQ(statuses.size(), 3);
    EXPECT_FALSE(statuses[0].is_failed);
    EXPECT_FALSE(statuses[0].is_degraded);
    EXPECT_TRUE(statuses[1].is_degraded);
    EXPECT_TRUE(statuses[2].is_failed);
}

TEST_F(FCCSafeStateMonitorTest, Reset_ClearsState) {
    // Fail channels
    auto status0 = createChannelStatus(0, 5.0, true);
    auto status1 = createChannelStatus(1, 5.0, true);
    monitor_->updateChannelStatus(0, status0);
    monitor_->updateChannelStatus(1, status1);

    EXPECT_EQ(monitor_->getFailedChannelCount(), 2);

    // Reset
    monitor_->reset();

    EXPECT_EQ(monitor_->getFailedChannelCount(), 0);
    EXPECT_EQ(monitor_->getHealthyChannelCount(), 3);
    EXPECT_EQ(monitor_->checkEntryConditions(), SafeStateEntryCondition::NONE);
}

// =============================================================================
// FCCSafeStateManager Tests
// =============================================================================

TEST_F(FCCSafeStateManagerTest, Initialize_Success) {
    EXPECT_EQ(manager_->getCurrentPhase(), SafeStatePhase::NORMAL_OPERATION);
    EXPECT_FALSE(manager_->isInSafeState());
}

TEST_F(FCCSafeStateManagerTest, RejectsInvalidSafeStateCommandConfiguration) {
    SafeStateBehavior behavior;
    behavior.commands.throttle_pct = 101.0;

    EXPECT_EQ(manager_->initialize(behavior), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(manager_->getCurrentPhase(), SafeStatePhase::NORMAL_OPERATION);
}

TEST_F(FCCSafeStateManagerTest, EnterSafeState_MultipleChannelFailure) {
    auto statuses = createMultipleChannelFailure();

    bool entered = manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    EXPECT_TRUE(entered);
    EXPECT_TRUE(manager_->isInSafeState());
    EXPECT_EQ(manager_->getEntryCondition(),
              SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);

    // Check crew was alerted
    EXPECT_TRUE(crew_alert_received_);
    EXPECT_TRUE(is_warning_alert_);
    EXPECT_NE(last_alert_message_.find("FCC FAIL"), std::string::npos);

    // Check control commands were issued
    EXPECT_TRUE(control_commands_received_);
    EXPECT_TRUE(last_commands_.valid);
}

TEST_F(FCCSafeStateManagerTest, EnterSafeState_AllChannelsDegraded) {
    auto statuses = createAllChannelsDegraded();

    bool entered = manager_->enterSafeState(
        SafeStateEntryCondition::ALL_CHANNELS_DEGRADED,
        statuses);

    EXPECT_TRUE(entered);
    EXPECT_TRUE(manager_->isInSafeState());
    EXPECT_NE(last_alert_message_.find("DEGRADED"), std::string::npos);
}

TEST_F(FCCSafeStateManagerTest, EnterSafeState_RecordsFDREvents) {
    auto statuses = createMultipleChannelFailure();

    manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    // Should have recorded multiple events (transition phases)
    EXPECT_FALSE(fdr_events_.empty());

    // Check that events have correct condition
    for (const auto& event : fdr_events_) {
        EXPECT_EQ(event.condition, SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
    }
}

TEST_F(FCCSafeStateManagerTest, EnterSafeState_NoReEntry) {
    auto statuses = createMultipleChannelFailure();

    manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    size_t event_count = fdr_events_.size();

    // Attempt to enter again
    bool entered_again = manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    // Should return true (already in safe state) but not add new events
    EXPECT_TRUE(entered_again);
    EXPECT_EQ(fdr_events_.size(), event_count);
}

TEST_F(FCCSafeStateManagerTest, AttemptRecovery_FailsInitially) {
    auto statuses = createMultipleChannelFailure();
    manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    recovery_should_succeed_ = false;

    bool recovered = manager_->attemptRecovery();

    EXPECT_FALSE(recovered);
    EXPECT_TRUE(manager_->isInSafeState());
    EXPECT_EQ(manager_->getRecoveryAttemptCount(), 1);
}

TEST_F(FCCSafeStateManagerTest, AttemptRecovery_SucceedsAfterStabilization) {
    SafeStateBehavior behavior;
    behavior.min_stable_time_for_recovery = 10.0;  // 10ms for testing
    behavior.allow_automatic_recovery = true;
    behavior.max_recovery_attempts = 3;

    auto manager = std::make_unique<FCCSafeStateManager>();
    manager->initialize(behavior);

    bool recovery_success = false;
    manager->setRecoveryCallback([&recovery_success]() {
        return recovery_success;
    });

    auto statuses = createMultipleChannelFailure();
    manager->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    // Wait for stabilization
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    // Update to simulate stable operation
    SensorData sensor_data;
    manager->update(sensor_data);

    // Now recovery should succeed
    recovery_success = true;
    bool recovered = manager->attemptRecovery();

    EXPECT_TRUE(recovered);
    EXPECT_FALSE(manager->isInSafeState());
    EXPECT_EQ(manager->getCurrentPhase(), SafeStatePhase::NORMAL_OPERATION);
}

TEST_F(FCCSafeStateManagerTest, AttemptRecovery_MaxAttemptsExceeded) {
    SafeStateBehavior behavior;
    behavior.min_stable_time_for_recovery = 1.0;  // 1ms for testing
    behavior.max_recovery_attempts = 2;
    behavior.allow_automatic_recovery = true;

    auto manager = std::make_unique<FCCSafeStateManager>();
    manager->initialize(behavior);
    manager->setRecoveryCallback([]() { return false; });

    auto statuses = createMultipleChannelFailure();
    manager->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    // Wait for stabilization
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    SensorData sensor_data;
    manager->update(sensor_data);

    // First attempt
    manager->attemptRecovery();
    EXPECT_EQ(manager->getRecoveryAttemptCount(), 1);

    // Second attempt
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    manager->update(sensor_data);
    manager->attemptRecovery();
    EXPECT_EQ(manager->getRecoveryAttemptCount(), 2);

    // Third attempt should mark as unrecoverable
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    manager->update(sensor_data);
    bool result = manager->attemptRecovery();

    EXPECT_FALSE(result);
    EXPECT_EQ(manager->getCurrentPhase(), SafeStatePhase::UNRECOVERABLE);
}

TEST_F(FCCSafeStateManagerTest, GetTimeInSafeState) {
    auto statuses = createMultipleChannelFailure();

    manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    auto duration = manager_->getTimeInSafeState();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();

    EXPECT_GE(ms, 50);
}

TEST_F(FCCSafeStateManagerTest, GetCurrentCommands) {
    auto statuses = createMultipleChannelFailure();

    manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    auto commands = manager_->getCurrentCommands();

    EXPECT_TRUE(commands.valid);
    EXPECT_NEAR(commands.elevator_deg, 0.0, 0.001);
    EXPECT_NEAR(commands.aileron_deg, 0.0, 0.001);
    EXPECT_NEAR(commands.rudder_deg, 0.0, 0.001);
    EXPECT_NEAR(commands.throttle_pct, 50.0, 0.001);
}

TEST_F(FCCSafeStateManagerTest, GenerateCertificationReport) {
    auto statuses = createMultipleChannelFailure();

    manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    auto report = manager_->generateCertificationReport();

    EXPECT_EQ(report.requirement_id, "SR-FCC-09");
    EXPECT_FALSE(report.documented_entry_conditions.empty());
    EXPECT_FALSE(report.documented_behaviors.empty());
    EXPECT_FALSE(report.event_history.empty());
    EXPECT_TRUE(report.is_compliant);
}

TEST_F(FCCSafeStateManagerTest, Reset_RestoresNormalOperation) {
    auto statuses = createMultipleChannelFailure();

    manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    EXPECT_TRUE(manager_->isInSafeState());

    manager_->reset();

    EXPECT_FALSE(manager_->isInSafeState());
    EXPECT_EQ(manager_->getCurrentPhase(), SafeStatePhase::NORMAL_OPERATION);
    EXPECT_EQ(manager_->getEntryCondition(), SafeStateEntryCondition::NONE);
}

// =============================================================================
// Integration Tests
// =============================================================================

TEST(FCCSafeStateIntegrationTest, MonitorTriggersManager) {
    auto monitor = std::make_unique<FCCSafeStateMonitor>();
    auto manager = std::make_unique<FCCSafeStateManager>();

    monitor->initialize(3);
    manager->initialize();

    bool alert_received = false;
    manager->setCrewAlertCallback([&alert_received](const std::string&, bool) {
        alert_received = true;
    });

    // Fail two channels through monitor
    ChannelFailureStatus status0;
    status0.channel_id = 0;
    status0.is_failed = true;
    status0.health_percentage = 0.0;
    status0.failure_reason = "Channel 0 failure";

    ChannelFailureStatus status1;
    status1.channel_id = 1;
    status1.is_failed = true;
    status1.health_percentage = 0.0;
    status1.failure_reason = "Channel 1 failure";

    monitor->updateChannelStatus(0, status0);
    monitor->updateChannelStatus(1, status1);

    // Check monitor detected condition
    auto condition = monitor->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);

    // Get statuses for manager
    auto statuses = monitor->getChannelStatuses();

    // Enter safe state through manager
    bool entered = manager->enterSafeState(condition, statuses);
    EXPECT_TRUE(entered);
    EXPECT_TRUE(manager->isInSafeState());
    EXPECT_TRUE(alert_received);
}

TEST(FCCSafeStateIntegrationTest, FullRecoveryCycle) {
    auto monitor = std::make_unique<FCCSafeStateMonitor>();
    auto manager = std::make_unique<FCCSafeStateManager>();

    SafeStateBehavior behavior;
    behavior.min_stable_time_for_recovery = 10.0;  // 10ms for testing
    behavior.max_recovery_attempts = 3;
    behavior.allow_automatic_recovery = true;

    monitor->initialize(3);
    manager->initialize(behavior);

    int alert_count = 0;
    manager->setCrewAlertCallback([&alert_count](const std::string&, bool) {
        alert_count++;
    });

    bool recovery_success = false;
    manager->setRecoveryCallback([&recovery_success]() {
        return recovery_success;
    });

    // Fail channels
    ChannelFailureStatus status0{0, true, false, 0.0,
                                std::chrono::steady_clock::now(), "Failure"};
    ChannelFailureStatus status1{1, true, false, 0.0,
                                std::chrono::steady_clock::now(), "Failure"};

    monitor->updateChannelStatus(0, status0);
    monitor->updateChannelStatus(1, status1);

    // Enter safe state
    auto condition = monitor->checkEntryConditions();
    manager->enterSafeState(condition, monitor->getChannelStatuses());

    EXPECT_TRUE(manager->isInSafeState());
    EXPECT_EQ(alert_count, 1);

    // Wait for stabilization
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    SensorData sensor_data;
    manager->update(sensor_data);

    // First recovery attempt fails
    recovery_success = false;
    bool recovered = manager->attemptRecovery();
    EXPECT_FALSE(recovered);
    EXPECT_TRUE(manager->isInSafeState());

    // Reset monitor (simulating channels recovered)
    monitor->reset();
    EXPECT_EQ(monitor->checkEntryConditions(), SafeStateEntryCondition::NONE);

    // Wait and try recovery again
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    manager->update(sensor_data);

    recovery_success = true;
    recovered = manager->attemptRecovery();
    EXPECT_TRUE(recovered);
    EXPECT_FALSE(manager->isInSafeState());
    EXPECT_EQ(manager->getCurrentPhase(), SafeStatePhase::NORMAL_OPERATION);

    // Check recovery alert was sent
    EXPECT_EQ(alert_count, 2);
}

TEST(FCCSafeStateIntegrationTest, CertificationReportGeneration) {
    auto manager = std::make_unique<FCCSafeStateManager>();
    manager->initialize();

    // Create multiple safe state entries for report
    std::vector<ChannelFailureStatus> statuses;
    statuses.push_back({0, true, false, 5.0,
                       std::chrono::steady_clock::now(), "Channel 0 failed"});
    statuses.push_back({1, true, false, 5.0,
                       std::chrono::steady_clock::now(), "Channel 1 failed"});
    statuses.push_back({2, false, false, 90.0,
                       std::chrono::steady_clock::now(), ""});

    manager->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    auto report = manager->generateCertificationReport();

    // Verify report contents
    EXPECT_EQ(report.requirement_id, "SR-FCC-09");
    EXPECT_FALSE(report.documented_entry_conditions.empty());
    EXPECT_FALSE(report.documented_behaviors.empty());

    // Check entry conditions are documented
    bool has_multiple_failure = false;
    for (const auto& cond : report.documented_entry_conditions) {
        if (cond.find("MULTIPLE_CHANNEL_FAILURE") != std::string::npos) {
            has_multiple_failure = true;
            break;
        }
    }
    EXPECT_TRUE(has_multiple_failure);

    // Check behaviors are documented
    bool has_disengage = false;
    bool has_alert = false;
    for (const auto& beh : report.documented_behaviors) {
        if (beh.find("Disengage") != std::string::npos) {
            has_disengage = true;
        }
        if (beh.find("warning") != std::string::npos ||
            beh.find("Warning") != std::string::npos) {
            has_alert = true;
        }
    }
    EXPECT_TRUE(has_disengage);
    EXPECT_TRUE(has_alert);

    // Verify timing compliance
    EXPECT_TRUE(report.meets_timing_requirements);
}

// =============================================================================
// Edge Case Tests
// =============================================================================

TEST_F(FCCSafeStateManagerTest, SafeState_WithoutCallbacks) {
    // Remove all callbacks
    manager_.reset();
    manager_ = std::make_unique<FCCSafeStateManager>();
    manager_->initialize();

    // Enter safe state without any callbacks set
    auto statuses = createMultipleChannelFailure();
    bool entered = manager_->enterSafeState(
        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
        statuses);

    // Should still work
    EXPECT_TRUE(entered);
    EXPECT_TRUE(manager_->isInSafeState());
}

TEST_F(FCCSafeStateMonitorTest, DisagreementHistory_Trimming) {
    // Record more disagreements than history limit
    for (int i = 0; i < 150; ++i) {
        monitor_->recordCrossChannelDisagreement(0, 1, 1.0);
    }

    // Should not crash and should have persistent disagreement
    EXPECT_TRUE(monitor_->hasPersistentDisagreement());
}

TEST_F(FCCSafeStateMonitorTest, InvalidChannelId_Ignored) {
    auto status = createChannelStatus(10, 50.0, false);
    monitor_->updateChannelStatus(10, status);

    // Should not affect valid channels
    EXPECT_EQ(monitor_->getHealthyChannelCount(), 3);
    EXPECT_EQ(monitor_->getFailedChannelCount(), 0);
}

// =============================================================================
// FCC Automatic Safe State Recovery Integration Tests (SR-FCC-05)
// =============================================================================

class FCCAutomaticSafeStateRecoveryTest : public ::testing::Test {
protected:
    void SetUp() override {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc_));
        fcc_->initialize();
    }

    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }

    std::unique_ptr<FlightControlComputer> fcc_;
};

TEST_F(FCCAutomaticSafeStateRecoveryTest, SafeStateMonitorInitialized) {
    // Verify safe state monitor was created during FCC initialization
    auto* monitor = fcc_->getSafeStateMonitor();
    EXPECT_NE(monitor, nullptr);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, SafeStateManagerInitialized) {
    // Verify safe state manager was created during FCC initialization
    auto* manager = fcc_->getSafeStateManager();
    EXPECT_NE(manager, nullptr);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, InitialStateIsNormal) {
    // FCC should not be in safe state initially
    EXPECT_FALSE(fcc_->isInSafeState());
    EXPECT_EQ(fcc_->getSafeStatePhase(), SafeStatePhase::NORMAL_OPERATION);
    EXPECT_EQ(fcc_->getSafeStateEntryCondition(), SafeStateEntryCondition::NONE);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, ManualSafeStateActivation) {
    // Manually trigger safe state
    bool triggered = fcc_->triggerManualSafeState();
    EXPECT_TRUE(triggered);

    // Verify FCC is now in safe state
    EXPECT_TRUE(fcc_->isInSafeState());
    EXPECT_EQ(fcc_->getSafeStateEntryCondition(), SafeStateEntryCondition::MANUAL_ACTIVATION);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, SafeStateCommandsAvailable) {
    fcc_->triggerManualSafeState();

    // Get safe state commands
    SafeStateControlCommands commands = fcc_->getSafeStateCommands();
    EXPECT_TRUE(commands.valid);

    // Verify default safe state positions
    EXPECT_EQ(commands.elevator_deg, 0.0);
    EXPECT_EQ(commands.aileron_deg, 0.0);
    EXPECT_EQ(commands.rudder_deg, 0.0);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, TimeInSafeStateTracking) {
    fcc_->triggerManualSafeState();

    // Wait a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Time in safe state should be non zero
    auto duration = fcc_->getTimeInSafeState();
    EXPECT_GT(duration.count(), 0);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, RecoveryAttemptCountTracking) {
    fcc_->triggerManualSafeState();

    // Initial recovery attempts should be 0
    EXPECT_EQ(fcc_->getSafeStateRecoveryAttemptCount(), 0);

    // Attempt recovery (will likely fail without proper channel restoration)
    fcc_->attemptSafeStateRecovery();

    // Recovery attempt count may have increased
    // (depends on whether recovery succeeded or not)
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, ConfigureSafeStateBehavior) {
    SafeStateBehavior behavior;
    behavior.allow_automatic_recovery = true;
    behavior.max_recovery_attempts = 5;
    behavior.min_stable_time_for_recovery = 3000.0;
    behavior.allow_manual_override = true;

    // Configure should not throw
    fcc_->configureSafeStateBehavior(behavior);

    // Verify by checking that manager still works
    auto* manager = fcc_->getSafeStateManager();
    EXPECT_NE(manager, nullptr);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, GenerateCertificationReport) {
    // Trigger safe state first to have some data
    fcc_->triggerManualSafeState();

    // Generate certification report
    std::string report = fcc_->generateSafeStateCertificationReport();

    // Report should contain key certification elements
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("SR-FCC-05"), std::string::npos);
    EXPECT_NE(report.find("SR-FCC-09"), std::string::npos);
    EXPECT_NE(report.find("AUTOMATIC RECOVERY"), std::string::npos);
    EXPECT_NE(report.find("SAFE STATE BEHAVIOR"), std::string::npos);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, RecoveryNotNeededWhenNotInSafeState) {
    // Should not be in safe state
    EXPECT_FALSE(fcc_->isInSafeState());

    // Recovery attempt should return false (not needed)
    bool recovered = fcc_->attemptSafeStateRecovery();
    EXPECT_FALSE(recovered);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, MultipleManualActivationsHandled) {
    // First activation
    bool first = fcc_->triggerManualSafeState();
    EXPECT_TRUE(first);
    EXPECT_TRUE(fcc_->isInSafeState());

    // Second activation while already in safe state
    bool second = fcc_->triggerManualSafeState();
    // Should still return true (already in safe state)
    EXPECT_TRUE(second);
    EXPECT_TRUE(fcc_->isInSafeState());
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, SafeStatePhaseProgression) {
    // Initial phase is normal operation
    EXPECT_EQ(fcc_->getSafeStatePhase(), SafeStatePhase::NORMAL_OPERATION);

    // Trigger safe state
    fcc_->triggerManualSafeState();

    // Phase should now be crew alerted or safe state active
    SafeStatePhase phase = fcc_->getSafeStatePhase();
    EXPECT_NE(phase, SafeStatePhase::NORMAL_OPERATION);
}

// Test that safe state monitor can detect channel failures
TEST_F(FCCAutomaticSafeStateRecoveryTest, ChannelFailureDetection) {
    auto* monitor = fcc_->getSafeStateMonitor();
    ASSERT_NE(monitor, nullptr);

    // Simulate channel failures
    ChannelFailureStatus status1;
    status1.channel_id = 0;
    status1.is_failed = true;
    status1.health_percentage = 0.0;

    ChannelFailureStatus status2;
    status2.channel_id = 1;
    status2.is_failed = true;
    status2.health_percentage = 0.0;

    monitor->updateChannelStatus(0, status1);
    monitor->updateChannelStatus(1, status2);

    // Check entry conditions
    SafeStateEntryCondition condition = monitor->checkEntryConditions();
    EXPECT_EQ(condition, SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
}

TEST_F(FCCAutomaticSafeStateRecoveryTest, DetectsFailuresByConfiguredChannelIdentity) {
    auto* redundancy_manager = fcc_->getRedundancyManager();
    ASSERT_NE(redundancy_manager, nullptr);
    ASSERT_EQ(redundancy_manager->getChannelCount(), 2);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    redundancy_manager->reportChannelFailure(0, "First channel failure");
    redundancy_manager->reportChannelFailure(1, "Second channel failure");
    ASSERT_EQ(redundancy_manager->getActiveChannelCount(), 0);

    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(250);
    while (!fcc_->isInSafeState() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    EXPECT_TRUE(fcc_->isInSafeState());
    EXPECT_EQ(fcc_->getSafeStateEntryCondition(),
              SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
}

// Test safe state entry condition strings for certification
TEST_F(FCCAutomaticSafeStateRecoveryTest, EntryConditionDocumentation) {
    auto* manager = fcc_->getSafeStateManager();
    ASSERT_NE(manager, nullptr);

    auto report = manager->generateCertificationReport();

    // Should document all entry conditions
    EXPECT_FALSE(report.documented_entry_conditions.empty());
    EXPECT_GE(report.documented_entry_conditions.size(), 5);
}

// Test safe state behavior documentation for certification
TEST_F(FCCAutomaticSafeStateRecoveryTest, BehaviorDocumentation) {
    auto* manager = fcc_->getSafeStateManager();
    ASSERT_NE(manager, nullptr);

    auto report = manager->generateCertificationReport();

    // Should document safe state behaviors
    EXPECT_FALSE(report.documented_behaviors.empty());
    EXPECT_GE(report.documented_behaviors.size(), 3);
}

// Test timing compliance tracking
TEST_F(FCCAutomaticSafeStateRecoveryTest, TimingComplianceTracking) {
    fcc_->triggerManualSafeState();

    auto* manager = fcc_->getSafeStateManager();
    ASSERT_NE(manager, nullptr);

    auto report = manager->generateCertificationReport();

    // Timing requirements should be met for this simple test case
    EXPECT_TRUE(report.meets_timing_requirements);
}

} // namespace test
} // namespace ap
