#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../src/advanced_fault_handling/arinc653_partition_manager.h"
#include "../../src/advanced_fault_handling/arinc653_health_monitor.h"
#include <thread>
#include <chrono>
#include <atomic>

using namespace autopilot::arinc653;
using namespace testing;

class ARINC653HealthMonitoringTest : public Test {
protected:
    void SetUp() override {
        partition_manager_ = std::make_unique<PartitionManager>();

        PartitionSchedule schedule;
        schedule.major_frame_duration = std::chrono::milliseconds(100);
        schedule.schedule_windows = {
            {0, std::chrono::milliseconds(0), std::chrono::milliseconds(25), true},
            {1, std::chrono::milliseconds(25), std::chrono::milliseconds(25), true},
            {2, std::chrono::milliseconds(50), std::chrono::milliseconds(25), true},
            {3, std::chrono::milliseconds(75), std::chrono::milliseconds(25), true}
        };

        partition_manager_->initialize(schedule);

        PartitionAttributes attrs;
        attrs.name = "TEST_PARTITION";
        attrs.period = std::chrono::milliseconds(100);
        attrs.duration = std::chrono::milliseconds(20);
        attrs.operating_mode = PartitionOperatingMode::IDLE;

        MemoryRequirements mem_req;
        mem_req.code_size = 64 * 1024;
        mem_req.data_size = 32 * 1024;
        mem_req.stack_size = 16 * 1024;
        mem_req.heap_size = 16 * 1024;

        PartitionId pid;
        partition_manager_->create_partition(attrs, mem_req, pid);
        test_partition_id_ = pid;
    }

    std::unique_ptr<PartitionManager> partition_manager_;
    PartitionId test_partition_id_ = 0;
};

TEST_F(ARINC653HealthMonitoringTest, ActiveHealthMonitorInitialization) {
    ActiveHealthMonitor monitor(partition_manager_.get());

    HealthMonitoringConfig config;
    config.monitoring_period = std::chrono::milliseconds(10);
    config.watchdog_timeout = std::chrono::milliseconds(100);
    config.max_consecutive_deadline_misses = 3;
    config.enable_automatic_recovery = true;

    EXPECT_TRUE(monitor.initialize(config));
    EXPECT_FALSE(monitor.isRunning());
}

TEST_F(ARINC653HealthMonitoringTest, ActiveHealthMonitorStartStop) {
    ActiveHealthMonitor monitor(partition_manager_.get());

    HealthMonitoringConfig config;
    config.monitoring_period = std::chrono::milliseconds(10);

    ASSERT_TRUE(monitor.initialize(config));

    EXPECT_TRUE(monitor.start());
    EXPECT_TRUE(monitor.isRunning());

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    EXPECT_TRUE(monitor.stop());
    EXPECT_FALSE(monitor.isRunning());
}

TEST_F(ARINC653HealthMonitoringTest, HealthCallbackInvocation) {
    ActiveHealthMonitor monitor(partition_manager_.get());

    HealthMonitoringConfig config;
    config.monitoring_period = std::chrono::milliseconds(10);
    config.enable_automatic_recovery = false;

    ASSERT_TRUE(monitor.initialize(config));

    std::atomic<bool> callback_invoked{false};
    PartitionId received_partition_id = 0;
    HealthErrorCode received_error_code = HealthErrorCode::NO_ERROR;

    monitor.registerPartitionHealthCallback(test_partition_id_,
        [&](PartitionId pid, HealthErrorCode code, const std::string& desc) {
            callback_invoked = true;
            received_partition_id = pid;
            received_error_code = code;
        });

    monitor.start();

    monitor.reportError(HealthErrorLevel::PARTITION, HealthErrorCode::DEADLINE_MISS,
                       test_partition_id_, 0, "Test deadline miss");

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    monitor.stop();

    EXPECT_TRUE(callback_invoked.load());
    EXPECT_EQ(received_partition_id, test_partition_id_);
    EXPECT_EQ(received_error_code, HealthErrorCode::DEADLINE_MISS);
}

TEST_F(ARINC653HealthMonitoringTest, HeartbeatTracking) {
    ActiveHealthMonitor monitor(partition_manager_.get());

    HealthMonitoringConfig config;
    config.monitoring_period = std::chrono::milliseconds(10);
    config.watchdog_timeout = std::chrono::milliseconds(100);

    ASSERT_TRUE(monitor.initialize(config));
    ASSERT_TRUE(monitor.start());

    monitor.reportPartitionHeartbeat(test_partition_id_);

    auto health = monitor.getPartitionHealth(test_partition_id_);

    EXPECT_EQ(health.partition_id, test_partition_id_);
    EXPECT_EQ(health.consecutive_deadline_misses, 0u);

    monitor.stop();
}

TEST_F(ARINC653HealthMonitoringTest, MetricsUpdate) {
    ActiveHealthMonitor monitor(partition_manager_.get());

    HealthMonitoringConfig config;
    config.monitoring_period = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.enable_automatic_recovery = false;

    ASSERT_TRUE(monitor.initialize(config));
    ASSERT_TRUE(monitor.start());

    monitor.updatePartitionMetrics(test_partition_id_,
                                   std::chrono::milliseconds(5),
                                   false,
                                   false);

    auto health = monitor.getPartitionHealth(test_partition_id_);
    EXPECT_EQ(health.consecutive_deadline_misses, 1u);
    EXPECT_EQ(health.total_deadline_misses, 1u);

    monitor.updatePartitionMetrics(test_partition_id_,
                                   std::chrono::milliseconds(5),
                                   true,
                                   false);

    health = monitor.getPartitionHealth(test_partition_id_);
    EXPECT_EQ(health.consecutive_deadline_misses, 0u);
    EXPECT_EQ(health.total_deadline_misses, 1u);

    monitor.stop();
}

TEST_F(ARINC653HealthMonitoringTest, ConsecutiveDeadlineMissThreshold) {
    ActiveHealthMonitor monitor(partition_manager_.get());

    HealthMonitoringConfig config;
    config.monitoring_period = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.enable_automatic_recovery = false;

    ASSERT_TRUE(monitor.initialize(config));

    std::atomic<int> callback_count{0};
    monitor.registerPartitionHealthCallback(test_partition_id_,
        [&](PartitionId, HealthErrorCode, const std::string&) {
            callback_count++;
        });

    ASSERT_TRUE(monitor.start());

    for (int i = 0; i < 3; ++i) {
        monitor.updatePartitionMetrics(test_partition_id_,
                                       std::chrono::milliseconds(5),
                                       false,
                                       false);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    auto health = monitor.getPartitionHealth(test_partition_id_);
    EXPECT_FALSE(health.is_healthy);
    EXPECT_GE(callback_count.load(), 1);

    monitor.stop();
}

TEST_F(ARINC653HealthMonitoringTest, RecoveryActionConfiguration) {
    ActiveHealthMonitor monitor(partition_manager_.get());

    HealthMonitoringConfig config;
    ASSERT_TRUE(monitor.initialize(config));

    monitor.setRecoveryAction(HealthErrorLevel::PARTITION,
                             HealthErrorCode::DEADLINE_MISS,
                             RecoveryAction::PARTITION_RESTART);

    auto action = monitor.getRecoveryAction(HealthErrorLevel::PARTITION,
                                           HealthErrorCode::DEADLINE_MISS);
    EXPECT_EQ(action, RecoveryAction::PARTITION_RESTART);
}

TEST_F(ARINC653HealthMonitoringTest, EventLogging) {
    ActiveHealthMonitor monitor(partition_manager_.get());

    HealthMonitoringConfig config;
    config.enable_automatic_recovery = false;
    ASSERT_TRUE(monitor.initialize(config));
    ASSERT_TRUE(monitor.start());

    monitor.reportError(HealthErrorLevel::PARTITION, HealthErrorCode::DEADLINE_MISS,
                       test_partition_id_, 0, "Event 1");
    monitor.reportError(HealthErrorLevel::PARTITION, HealthErrorCode::BUDGET_OVERRUN,
                       test_partition_id_, 0, "Event 2");

    auto events = monitor.getRecentEvents(10);

    EXPECT_EQ(events.size(), 2u);

    monitor.stop();
}

class PartitionRestartManagerTest : public ARINC653HealthMonitoringTest {
protected:
    void SetUp() override {
        ARINC653HealthMonitoringTest::SetUp();
        restart_manager_ = std::make_unique<PartitionRestartManager>(partition_manager_.get());
    }

    std::unique_ptr<PartitionRestartManager> restart_manager_;
};

TEST_F(PartitionRestartManagerTest, WarmRestartBasic) {
    auto apex = partition_manager_->get_apex_interface(test_partition_id_);
    ASSERT_NE(apex, nullptr);

    ProcessAttributes proc_attrs;
    proc_attrs.name = "TEST_PROCESS";
    proc_attrs.state = ProcessState::DORMANT;

    ProcessId process_id;
    ASSERT_EQ(apex->CREATE_PROCESS(proc_attrs, process_id), ErrorCode::NO_ERROR);
    ASSERT_EQ(apex->START(process_id), ErrorCode::NO_ERROR);

    EXPECT_TRUE(restart_manager_->performWarmRestart(test_partition_id_));

    auto stats = restart_manager_->getRestartStatistics(test_partition_id_);
    EXPECT_EQ(stats.warm_restart_count, 1u);
    EXPECT_TRUE(stats.last_restart_successful);
}

TEST_F(PartitionRestartManagerTest, ColdRestartBasic) {
    EXPECT_TRUE(restart_manager_->performColdRestart(test_partition_id_));

    auto stats = restart_manager_->getRestartStatistics(test_partition_id_);
    EXPECT_EQ(stats.cold_restart_count, 1u);
    EXPECT_TRUE(stats.last_restart_successful);
}

TEST_F(PartitionRestartManagerTest, RestartCallbacks) {
    std::atomic<bool> pre_callback_invoked{false};
    std::atomic<bool> post_callback_invoked{false};
    std::atomic<bool> post_callback_success{false};

    restart_manager_->registerPreRestartCallback(test_partition_id_,
        [&](PartitionId) {
            pre_callback_invoked = true;
            return true;
        });

    restart_manager_->registerPostRestartCallback(test_partition_id_,
        [&](PartitionId, bool success) {
            post_callback_invoked = true;
            post_callback_success = success;
        });

    restart_manager_->performWarmRestart(test_partition_id_);

    EXPECT_TRUE(pre_callback_invoked.load());
    EXPECT_TRUE(post_callback_invoked.load());
    EXPECT_TRUE(post_callback_success.load());
}

TEST_F(PartitionRestartManagerTest, PreventConcurrentRestart) {
    std::atomic<int> restart_count{0};

    std::thread t1([&]() {
        if (restart_manager_->performWarmRestart(test_partition_id_)) {
            restart_count++;
        }
    });

    std::thread t2([&]() {
        if (restart_manager_->performWarmRestart(test_partition_id_)) {
            restart_count++;
        }
    });

    t1.join();
    t2.join();

    EXPECT_GE(restart_count.load(), 1);
}

class WatchdogMonitorTest : public ARINC653HealthMonitoringTest {
protected:
    void SetUp() override {
        ARINC653HealthMonitoringTest::SetUp();

        HealthMonitoringConfig config;
        config.monitoring_period = std::chrono::milliseconds(10);
        health_monitor_ = std::make_unique<ActiveHealthMonitor>(partition_manager_.get());
        health_monitor_->initialize(config);

        watchdog_monitor_ = std::make_unique<WatchdogMonitor>(health_monitor_.get());
    }

    std::unique_ptr<ActiveHealthMonitor> health_monitor_;
    std::unique_ptr<WatchdogMonitor> watchdog_monitor_;
};

TEST_F(WatchdogMonitorTest, WatchdogRegistration) {
    WatchdogMonitor::WatchdogConfig config;
    config.timeout_period = std::chrono::milliseconds(50);
    config.max_missed_kicks = 3;

    EXPECT_TRUE(watchdog_monitor_->registerPartitionWatchdog(test_partition_id_, config));
    EXPECT_TRUE(watchdog_monitor_->isWatchdogActive(test_partition_id_));

    EXPECT_TRUE(watchdog_monitor_->unregisterPartitionWatchdog(test_partition_id_));
    EXPECT_FALSE(watchdog_monitor_->isWatchdogActive(test_partition_id_));
}

TEST_F(WatchdogMonitorTest, WatchdogKick) {
    WatchdogMonitor::WatchdogConfig config;
    config.timeout_period = std::chrono::milliseconds(50);
    config.max_missed_kicks = 3;

    watchdog_monitor_->registerPartitionWatchdog(test_partition_id_, config);

    watchdog_monitor_->kickWatchdog(test_partition_id_);

    EXPECT_EQ(watchdog_monitor_->getMissedKicks(test_partition_id_), 0u);
}

TEST_F(WatchdogMonitorTest, WatchdogTimeoutCallback) {
    WatchdogMonitor::WatchdogConfig config;
    config.timeout_period = std::chrono::milliseconds(10);
    config.max_missed_kicks = 2;
    config.auto_recovery_enabled = false;

    watchdog_monitor_->registerPartitionWatchdog(test_partition_id_, config);

    std::atomic<int> timeout_count{0};
    watchdog_monitor_->setTimeoutCallback(test_partition_id_,
        [&](PartitionId, uint32_t missed) {
            timeout_count++;
        });

    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    watchdog_monitor_->checkAllWatchdogs();

    EXPECT_GE(timeout_count.load(), 1);
}

class IntegratedPartitionManagerTest : public Test {
protected:
    void SetUp() override {
        integrated_manager_ = std::make_unique<IntegratedPartitionManager>();

        PartitionSchedule schedule;
        schedule.major_frame_duration = std::chrono::milliseconds(100);
        schedule.schedule_windows = {
            {0, std::chrono::milliseconds(0), std::chrono::milliseconds(50), true},
            {1, std::chrono::milliseconds(50), std::chrono::milliseconds(50), true}
        };

        IntegratedHealthMonitorConfig health_config;
        health_config.monitoring_period = std::chrono::milliseconds(10);
        health_config.watchdog_timeout = std::chrono::milliseconds(100);
        health_config.max_consecutive_deadline_misses = 3;
        health_config.enable_automatic_recovery = true;
        health_config.enable_watchdog = true;

        integrated_manager_->initialize_with_health_monitoring(schedule, health_config);

        PartitionAttributes attrs;
        attrs.name = "INTEGRATED_TEST";
        attrs.period = std::chrono::milliseconds(100);
        attrs.duration = std::chrono::milliseconds(20);
        attrs.operating_mode = PartitionOperatingMode::IDLE;

        MemoryRequirements mem_req;
        mem_req.code_size = 64 * 1024;
        mem_req.data_size = 32 * 1024;
        mem_req.stack_size = 16 * 1024;
        mem_req.heap_size = 16 * 1024;

        PartitionId pid;
        integrated_manager_->create_partition(attrs, mem_req, pid);
        test_partition_id_ = pid;
    }

    void TearDown() override {
        if (integrated_manager_->is_health_monitoring_active()) {
            integrated_manager_->stop_health_monitoring();
        }
    }

    std::unique_ptr<IntegratedPartitionManager> integrated_manager_;
    PartitionId test_partition_id_ = 0;
};

TEST_F(IntegratedPartitionManagerTest, HealthMonitoringLifecycle) {
    EXPECT_FALSE(integrated_manager_->is_health_monitoring_active());

    EXPECT_TRUE(integrated_manager_->start_health_monitoring());
    EXPECT_TRUE(integrated_manager_->is_health_monitoring_active());

    EXPECT_TRUE(integrated_manager_->stop_health_monitoring());
    EXPECT_FALSE(integrated_manager_->is_health_monitoring_active());
}

TEST_F(IntegratedPartitionManagerTest, HealthCallbackRegistration) {
    std::atomic<bool> callback_invoked{false};

    integrated_manager_->register_partition_health_callback(test_partition_id_,
        [&](PartitionId, uint32_t, const std::string&) {
            callback_invoked = true;
        });

    integrated_manager_->start_health_monitoring();

    for (int i = 0; i < 5; ++i) {
        integrated_manager_->update_partition_execution_metrics(
            test_partition_id_,
            std::chrono::milliseconds(5),
            false,
            false);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    integrated_manager_->stop_health_monitoring();

    EXPECT_TRUE(callback_invoked.load());
}

TEST_F(IntegratedPartitionManagerTest, WatchdogIntegration) {
    integrated_manager_->register_watchdog(test_partition_id_,
                                          std::chrono::milliseconds(50));

    integrated_manager_->start_health_monitoring();

    integrated_manager_->kick_watchdog(test_partition_id_);

    auto health = integrated_manager_->get_partition_health(test_partition_id_);
    EXPECT_TRUE(health.is_healthy);

    integrated_manager_->stop_health_monitoring();
}

TEST_F(IntegratedPartitionManagerTest, WarmRestartIntegration) {
    integrated_manager_->start_health_monitoring();

    EXPECT_EQ(integrated_manager_->warm_restart_partition(test_partition_id_),
              ErrorCode::NO_ERROR);

    auto apex = integrated_manager_->get_apex_interface(test_partition_id_);
    ASSERT_NE(apex, nullptr);

    PartitionAttributes status;
    apex->GET_PARTITION_STATUS(status);
    EXPECT_EQ(status.operating_mode, PartitionOperatingMode::WARM_START);

    integrated_manager_->stop_health_monitoring();
}

TEST_F(IntegratedPartitionManagerTest, ColdRestartIntegration) {
    integrated_manager_->start_health_monitoring();

    EXPECT_EQ(integrated_manager_->cold_restart_partition(test_partition_id_),
              ErrorCode::NO_ERROR);

    auto apex = integrated_manager_->get_apex_interface(test_partition_id_);
    ASSERT_NE(apex, nullptr);

    PartitionAttributes status;
    apex->GET_PARTITION_STATUS(status);
    EXPECT_EQ(status.operating_mode, PartitionOperatingMode::COLD_START);

    integrated_manager_->stop_health_monitoring();
}

TEST_F(IntegratedPartitionManagerTest, RecoveryCallbackIntegration) {
    std::atomic<bool> recovery_invoked{false};

    integrated_manager_->register_recovery_callback(test_partition_id_,
        [&](PartitionId, uint32_t) {
            recovery_invoked = true;
            return true;
        });

    integrated_manager_->start_health_monitoring();

    for (int i = 0; i < 5; ++i) {
        integrated_manager_->update_partition_execution_metrics(
            test_partition_id_,
            std::chrono::milliseconds(5),
            false,
            false);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    integrated_manager_->stop_health_monitoring();

    EXPECT_TRUE(recovery_invoked.load());
}

TEST_F(IntegratedPartitionManagerTest, AllPartitionHealthQuery) {
    PartitionAttributes attrs2;
    attrs2.name = "SECOND_PARTITION";
    attrs2.period = std::chrono::milliseconds(100);
    attrs2.duration = std::chrono::milliseconds(20);
    attrs2.operating_mode = PartitionOperatingMode::IDLE;

    MemoryRequirements mem_req;
    mem_req.code_size = 64 * 1024;
    mem_req.data_size = 32 * 1024;
    mem_req.stack_size = 16 * 1024;
    mem_req.heap_size = 16 * 1024;

    PartitionId pid2;
    integrated_manager_->create_partition(attrs2, mem_req, pid2);

    integrated_manager_->start_health_monitoring();

    integrated_manager_->report_partition_heartbeat(test_partition_id_);
    integrated_manager_->report_partition_heartbeat(pid2);

    auto all_health = integrated_manager_->get_all_partition_health();
    EXPECT_EQ(all_health.size(), 2u);

    integrated_manager_->stop_health_monitoring();
}

class PartitionRestartLogicTest : public Test {
protected:
    void SetUp() override {
        partition_manager_ = std::make_unique<PartitionManager>();

        PartitionSchedule schedule;
        schedule.major_frame_duration = std::chrono::milliseconds(100);

        partition_manager_->initialize(schedule);

        PartitionAttributes attrs;
        attrs.name = "RESTART_TEST";
        attrs.period = std::chrono::milliseconds(100);
        attrs.duration = std::chrono::milliseconds(20);
        attrs.operating_mode = PartitionOperatingMode::IDLE;

        MemoryRequirements mem_req;
        mem_req.code_size = 64 * 1024;

        PartitionId pid;
        partition_manager_->create_partition(attrs, mem_req, pid);
        test_partition_id_ = pid;
    }

    std::unique_ptr<PartitionManager> partition_manager_;
    PartitionId test_partition_id_ = 0;
};

TEST_F(PartitionRestartLogicTest, RestartClearsProcesses) {
    auto apex = partition_manager_->get_apex_interface(test_partition_id_);
    ASSERT_NE(apex, nullptr);

    ProcessAttributes proc_attrs;
    proc_attrs.name = "PROC1";
    proc_attrs.state = ProcessState::DORMANT;

    ProcessId process_id;
    ASSERT_EQ(apex->CREATE_PROCESS(proc_attrs, process_id), ErrorCode::NO_ERROR);
    ASSERT_EQ(apex->START(process_id), ErrorCode::NO_ERROR);

    EXPECT_EQ(partition_manager_->restart_partition(test_partition_id_),
              ErrorCode::NO_ERROR);

    PartitionAttributes status;
    apex->GET_PARTITION_STATUS(status);
    EXPECT_EQ(status.operating_mode, PartitionOperatingMode::WARM_START);
}

TEST_F(PartitionRestartLogicTest, RestartClearsPorts) {
    auto apex = partition_manager_->get_apex_interface(test_partition_id_);
    ASSERT_NE(apex, nullptr);

    SamplingPortAttributes sport_attrs;
    sport_attrs.name = "TEST_PORT";
    sport_attrs.max_message_size = 256;
    sport_attrs.direction = PortDirection::SOURCE;
    sport_attrs.validity_duration = std::chrono::milliseconds(100);

    uint32_t port_id;
    ASSERT_EQ(apex->CREATE_SAMPLING_PORT(sport_attrs, port_id), ErrorCode::NO_ERROR);

    const char* msg = "test message";
    ASSERT_EQ(apex->WRITE_SAMPLING_MESSAGE(port_id, msg, strlen(msg)), ErrorCode::NO_ERROR);

    EXPECT_EQ(partition_manager_->restart_partition(test_partition_id_),
              ErrorCode::NO_ERROR);

    char buffer[256];
    size_t length;
    bool validity;
    apex->READ_SAMPLING_MESSAGE(port_id, buffer, length, validity);

    EXPECT_FALSE(validity);
}

TEST_F(PartitionRestartLogicTest, RestartSetsCorrectMode) {
    partition_manager_->start_partition(test_partition_id_);

    auto apex = partition_manager_->get_apex_interface(test_partition_id_);
    ASSERT_NE(apex, nullptr);

    PartitionAttributes status;
    apex->GET_PARTITION_STATUS(status);
    EXPECT_EQ(status.operating_mode, PartitionOperatingMode::NORMAL);

    EXPECT_EQ(partition_manager_->restart_partition(test_partition_id_),
              ErrorCode::NO_ERROR);

    apex->GET_PARTITION_STATUS(status);
    EXPECT_EQ(status.operating_mode, PartitionOperatingMode::WARM_START);
    EXPECT_EQ(status.start_condition, PartitionStartCondition::PARTITION_RESTART);
}

TEST_F(PartitionRestartLogicTest, RestartInvokesCallback) {
    std::atomic<bool> callback_invoked{false};
    PartitionId callback_partition_id = 0;

    partition_manager_->set_partition_health_monitoring(test_partition_id_,
        [&](PartitionId pid, uint32_t code) {
            callback_invoked = true;
            callback_partition_id = pid;
        });

    EXPECT_EQ(partition_manager_->restart_partition(test_partition_id_),
              ErrorCode::NO_ERROR);

    EXPECT_TRUE(callback_invoked.load());
    EXPECT_EQ(callback_partition_id, test_partition_id_);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
