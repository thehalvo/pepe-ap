#include "autopilot_rtos_scheduler.h"
#include "autopilot_flight_director.h"
#include "afd_arinc653_partition_adapter.h"
#include "advanced_fault_handling/arinc653_partition_manager.h"
#include "afdm_fcc_command_interface.h"
#include "rtos_integration_specification.h"
#include "rtos_integration.h"
#include "logger.h"
#include "error_management.h"
#include "autopilot_flight_director_test_support.h"
#include <gtest/gtest.h>
#include <chrono>
#include <atomic>
#include <future>
#include <memory>
#include <map>
#include <string>
#include <functional>
#include <stdexcept>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Mock RTOS Task Interface for testing
 */
class MockRTOSTaskInterface : public RTOSTaskInterface {
public:
    std::map<std::string, RTOSTaskPartitionStatus> partitions;
    std::function<void(RTOSTaskPartitionStatus&)> alter_readback;
    bool support_partitions = false;

    bool createPartitionedTask(const RTOSTaskConfig& config,
                               std::function<void()> task) override {
        if (!support_partitions) return false;
        const auto id = static_cast<uint32_t>(config.partition);
        partitions[config.name] = {config.partition, id, id + 100U,
                                   config.period_ms, config.max_execution_time_ms};
        return createTask(config.name, config.priority, config.stack_size, std::move(task));
    }

    bool getTaskPartition(const std::string& name, RTOSTaskPartitionStatus& out) const override {
        const auto it = partitions.find(name);
        if (it == partitions.end()) return false;
        out = it->second;
        if (alter_readback) alter_readback(out);
        return true;
    }

    bool createTask(const std::string& name,
                   RTOSPriority priority,
                   uint32_t stack_size,
                   std::function<void()> task_function) override {
        auto action = std::move(next_create_action_);
        next_create_action_ = {};
        if (action) {
            action();
        }
        created_tasks_[name] = priority;
        wrappers_[name] = std::move(task_function);
        return true;
    }

    bool deleteTask(const std::string& name) override {
        if (!delete_task_success_) {
            return false;
        }
        created_tasks_.erase(name);
        partitions.erase(name);
        wrappers_.erase(name);
        return true;
    }

    bool suspendTask(const std::string& name) override {
        return created_tasks_.find(name) != created_tasks_.end();
    }

    bool resumeTask(const std::string& name) override {
        return created_tasks_.find(name) != created_tasks_.end();
    }

    RTOSTaskStats getTaskStats(const std::string& name) const override {
        RTOSTaskStats stats;
        stats.total_runtime_us = 0;
        stats.last_runtime_us = 0;
        stats.max_runtime_us = 0;
        stats.deadline_misses = 0;
        stats.execution_count = 0;
        stats.cpu_usage_percent = 0.0f;
        stats.stack_high_water_mark = 0;
        return stats;
    }

    RTOSTaskStatus getTaskStatus(const std::string& name) const override {
        if (created_tasks_.find(name) != created_tasks_.end()) {
            return RTOSTaskStatus::RUNNING;
        }
        return RTOSTaskStatus::DELETED;
    }

    size_t getCreatedTaskCount() const { return created_tasks_.size(); }
    void setDeleteTaskSuccess(bool success) { delete_task_success_ = success; }
    void setNextCreateAction(std::function<void()> action) {
        next_create_action_ = std::move(action);
    }
    bool hasTask(const std::string& name) const {
        return created_tasks_.find(name) != created_tasks_.end();
    }

    void runTask(const std::string& name) {
        auto wrapper = wrappers_.at(name);
        wrapper();
    }

private:
    std::map<std::string, std::function<void()>> wrappers_;
    std::map<std::string, RTOSPriority> created_tasks_;
    std::function<void()> next_create_action_;
    bool delete_task_success_{true};
};

/**
 * @brief Mock RTOS Time Interface for testing
 */
class MockRTOSTimeInterface : public RTOSTimeInterface {
public:
    uint32_t getTickCount() const override { return tick_count_; }
    uint32_t getTickFrequency() const override { return 1000; }
    uint32_t millisecondsToTicks(uint32_t ms) const override { return ms; }
    uint32_t ticksToMilliseconds(uint32_t ticks) const override { return ticks; }
    void delayMilliseconds(uint32_t ms) override { tick_count_ += ms; }
    void delayUntilTick(uint32_t tick_count) override {
        tick_count_ = tick_count;
        auto action = std::move(next_delay_action_);
        next_delay_action_ = {};
        if (action) {
            action();
        }
    }

    void setTickCount(uint32_t count) { tick_count_ = count; }
    void setNextDelayAction(std::function<void()> action) {
        next_delay_action_ = std::move(action);
    }

private:
    mutable uint32_t tick_count_ = 0;
    std::function<void()> next_delay_action_;
};

/**
 * @brief Mock RTOS Interrupt Interface for testing
 */
class MockRTOSInterruptInterface : public RTOSInterruptInterface {
public:
    uint32_t enterCriticalSection() override { return 0; }
    void exitCriticalSection(uint32_t state) override {}
    void disableInterrupts() override {}
    void enableInterrupts() override {}
    bool areInterruptsEnabled() const override { return true; }
};

/**
 * @brief Mock RTOS Memory Interface for testing
 */
class MockRTOSMemoryInterface : public RTOSMemoryInterface {
public:
    void* allocate(uint32_t size) override { return nullptr; }
    void free(void* ptr) override {}
    uint32_t getHeapSize() const override { return 1048576; }
    uint32_t getFreeHeapSize() const override { return 512000; }
    uint32_t getMinimumFreeHeapSize() const override { return 256000; }
};

/**
 * @brief Mock RTOS Semaphore Interface for testing
 */
class MockRTOSSemaphoreInterface : public RTOSSemaphoreInterface {
public:
    bool createBinarySemaphore(const std::string& name, uint32_t initial_count) override { return true; }
    bool createCountingSemaphore(const std::string& name, uint32_t initial_count, uint32_t max_count) override { return true; }
    bool takeSemaphore(const std::string& name, uint32_t timeout_ms) override { return true; }
    bool giveSemaphore(const std::string& name) override { return true; }
    bool deleteSemaphore(const std::string& name) override { return true; }
};

/**
 * @brief Mock RTOS Mutex Interface for testing
 */
class MockRTOSMutexInterface : public RTOSMutexInterface {
public:
    bool createMutex(const std::string& name) override { return true; }
    bool takeMutex(const std::string& name, uint32_t timeout_ms) override { return true; }
    bool giveMutex(const std::string& name) override { return true; }
    bool deleteMutex(const std::string& name) override { return true; }
};

/**
 * @brief Mock RTOS Queue Interface for testing
 */
class MockRTOSQueueInterface : public RTOSQueueInterface {
public:
    bool createQueue(const std::string& name, uint32_t item_size, uint32_t queue_length) override { return true; }
    bool sendToQueue(const std::string& name, const void* item, uint32_t timeout_ms) override { return true; }
    bool receiveFromQueue(const std::string& name, void* buffer, uint32_t timeout_ms) override { return true; }
    bool peekQueue(const std::string& name, void* buffer) override { return true; }
    uint32_t getQueueCount(const std::string& name) const override { return 0; }
    bool deleteQueue(const std::string& name) override { return true; }
};

/**
 * @brief Mock RTOS Event Group Interface for testing
 */
class MockRTOSEventGroupInterface : public RTOSEventGroupInterface {
public:
    bool createEventGroup(const std::string& name) override { return true; }
    bool setBits(const std::string& name, uint32_t bits) override { return true; }
    bool clearBits(const std::string& name, uint32_t bits) override { return true; }
    uint32_t waitBits(const std::string& name, uint32_t bits, bool clear_on_exit, bool wait_for_all, uint32_t timeout_ms) override { return bits; }
    uint32_t getBits(const std::string& name) const override { return 0; }
    bool deleteEventGroup(const std::string& name) override { return true; }
};

/**
 * @brief Mock RTOS Timer Interface for testing
 */
class MockRTOSTimerInterface : public RTOSTimerInterface {
public:
    bool createTimer(const std::string& name, uint32_t period_ms, bool is_periodic, std::function<void()> callback) override { return true; }
    bool startTimer(const std::string& name) override { return true; }
    bool stopTimer(const std::string& name) override { return true; }
    bool resetTimer(const std::string& name) override { return true; }
    bool deleteTimer(const std::string& name) override { return true; }
};

/**
 * @brief Mock RTOS System Interface for testing
 *
 * This mock implements the RTOSSystemInterface that would be provided
 * by an external RTOS per DR-AFDM-03 requirements.
 */
class MockRTOSSystemInterface : public RTOSSystemInterface {
public:
    MockRTOSSystemInterface()
        : task_interface_(std::make_unique<MockRTOSTaskInterface>())
        , timer_interface_(std::make_unique<MockRTOSTimerInterface>())
        , semaphore_interface_(std::make_unique<MockRTOSSemaphoreInterface>())
        , queue_interface_(std::make_unique<MockRTOSQueueInterface>())
        , mutex_interface_(std::make_unique<MockRTOSMutexInterface>())
        , event_interface_(std::make_unique<MockRTOSEventGroupInterface>())
        , memory_interface_(std::make_unique<MockRTOSMemoryInterface>())
        , interrupt_interface_(std::make_unique<MockRTOSInterruptInterface>())
        , time_interface_(std::make_unique<MockRTOSTimeInterface>()) {}

    bool initialize() override { return true; }
    bool startScheduler() override { return true; }
    bool stopScheduler() override { return true; }
    std::string getRTOSName() const override { return "MockRTOS"; }
    std::string getRTOSVersion() const override { return "1.0.0"; }

    RTOSTaskInterface* getTaskInterface() override { return task_interface_.get(); }
    RTOSTimerInterface* getTimerInterface() override { return timer_interface_.get(); }
    RTOSSemaphoreInterface* getSemaphoreInterface() override { return semaphore_interface_.get(); }
    RTOSQueueInterface* getQueueInterface() override { return queue_interface_.get(); }
    RTOSMutexInterface* getMutexInterface() override { return mutex_interface_.get(); }
    RTOSEventGroupInterface* getEventGroupInterface() override { return event_interface_.get(); }
    RTOSMemoryInterface* getMemoryInterface() override { return memory_interface_.get(); }
    RTOSInterruptInterface* getInterruptInterface() override { return interrupt_interface_.get(); }
    RTOSTimeInterface* getTimeInterface() override { return time_interface_.get(); }
    void removeTimeInterface() { time_interface_.reset(); }

    MockRTOSTaskInterface* getMockTaskInterface() {
        return static_cast<MockRTOSTaskInterface*>(task_interface_.get());
    }
    MockRTOSTimeInterface* getMockTimeInterface() {
        return static_cast<MockRTOSTimeInterface*>(time_interface_.get());
    }

private:
    std::unique_ptr<MockRTOSTaskInterface> task_interface_;
    std::unique_ptr<MockRTOSTimerInterface> timer_interface_;
    std::unique_ptr<MockRTOSSemaphoreInterface> semaphore_interface_;
    std::unique_ptr<MockRTOSQueueInterface> queue_interface_;
    std::unique_ptr<MockRTOSMutexInterface> mutex_interface_;
    std::unique_ptr<MockRTOSEventGroupInterface> event_interface_;
    std::unique_ptr<MockRTOSMemoryInterface> memory_interface_;
    std::unique_ptr<MockRTOSInterruptInterface> interrupt_interface_;
    std::unique_ptr<MockRTOSTimeInterface> time_interface_;
};

/**
 * @brief Partial Mock RTOS with missing interfaces for testing failure cases
 */
class PartialMockRTOSSystemInterface : public RTOSSystemInterface {
public:
    bool initialize() override { return true; }
    bool startScheduler() override { return true; }
    bool stopScheduler() override { return true; }
    std::string getRTOSName() const override { return "PartialMockRTOS"; }
    std::string getRTOSVersion() const override { return "0.1.0"; }

    RTOSTaskInterface* getTaskInterface() override { return nullptr; }
    RTOSTimerInterface* getTimerInterface() override { return nullptr; }
    RTOSSemaphoreInterface* getSemaphoreInterface() override { return nullptr; }
    RTOSQueueInterface* getQueueInterface() override { return nullptr; }
    RTOSMutexInterface* getMutexInterface() override { return nullptr; }
    RTOSEventGroupInterface* getEventGroupInterface() override { return nullptr; }
    RTOSMemoryInterface* getMemoryInterface() override { return nullptr; }
    RTOSInterruptInterface* getInterruptInterface() override { return nullptr; }
    RTOSTimeInterface* getTimeInterface() override { return nullptr; }
};

/**
 * @brief Test fixture for AutopilotRTOSScheduler tests
 */
class AutopilotRTOSSchedulerTest : public ::testing::Test {
protected:
    void SetUp() override {
        ErrorManager::getInstance().initialize();
        Logger::getInstance().initialize(LogLevel::DEBUG, LogLevel::DEBUG, "");

        mock_rtos_ = std::make_unique<MockRTOSSystemInterface>();
    }

    void TearDown() override {
    }

    std::unique_ptr<MockRTOSSystemInterface> mock_rtos_;
};

/**
 * @brief Test DR-AFDM-03: Scheduler requires external RTOS interface
 */
TEST_F(AutopilotRTOSSchedulerTest, DR_AFDM_03_RequiresExternalRTOS) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();

    bool result = scheduler.initialize(nullptr);
    EXPECT_FALSE(result) << "Scheduler should fail initialization without external RTOS";
}

/**
 * @brief Test DR-AFDM-03: Scheduler initializes with valid external RTOS
 */
TEST_F(AutopilotRTOSSchedulerTest, DR_AFDM_03_InitializesWithExternalRTOS) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();

    bool result = scheduler.initialize(mock_rtos_.get());
    EXPECT_TRUE(result) << "Scheduler should initialize with valid external RTOS";

    EXPECT_EQ(scheduler.getRTOSInterface(), mock_rtos_.get())
        << "Scheduler should store reference to external RTOS";
}

/**
 * @brief Test DR-AFDM-03: Verify all required RTOS interfaces present
 */
TEST_F(AutopilotRTOSSchedulerTest, DR_AFDM_03_VerifyRTOSDelegation) {
    RTOSDelegationVerification verification = verifyRTOSDelegation(mock_rtos_.get());

    EXPECT_TRUE(verification.has_task_interface)
        << "External RTOS must provide task interface for preemption";
    EXPECT_TRUE(verification.has_time_interface)
        << "External RTOS must provide time interface for timing enforcement";
    EXPECT_TRUE(verification.has_interrupt_interface)
        << "External RTOS must provide interrupt interface for interrupt handling";
    EXPECT_TRUE(verification.all_required_interfaces_present)
        << "All required interfaces must be present for DR-AFDM-03 compliance";
    EXPECT_TRUE(verification.missing_interfaces.empty())
        << "No interfaces should be missing";
}

/**
 * @brief Test DR-AFDM-03: Detect missing RTOS interfaces
 */
TEST_F(AutopilotRTOSSchedulerTest, DR_AFDM_03_DetectMissingInterfaces) {
    auto partial_rtos = std::make_unique<PartialMockRTOSSystemInterface>();

    RTOSDelegationVerification verification = verifyRTOSDelegation(partial_rtos.get());

    EXPECT_FALSE(verification.has_task_interface);
    EXPECT_FALSE(verification.has_time_interface);
    EXPECT_FALSE(verification.has_interrupt_interface);
    EXPECT_FALSE(verification.all_required_interfaces_present);
    EXPECT_FALSE(verification.missing_interfaces.empty());
}

/**
 * @brief Test DR-AFDM-03: Scheduler fails with incomplete RTOS
 */
TEST_F(AutopilotRTOSSchedulerTest, DR_AFDM_03_FailsWithIncompleteRTOS) {
    auto partial_rtos = std::make_unique<PartialMockRTOSSystemInterface>();
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();

    bool result = scheduler.initialize(partial_rtos.get());
    EXPECT_FALSE(result)
        << "Scheduler should fail with incomplete external RTOS";
}

/**
 * @brief Test PR-FCC-05: Utilization within 70% limit
 */
TEST_F(AutopilotRTOSSchedulerTest, PR_FCC_05_UtilizationLimit) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());
    scheduler.configureTasks();

    double utilization = scheduler.getUtilization();
    EXPECT_LE(utilization, 0.70)
        << "CPU utilization must not exceed 70% per PR-FCC-05";

    EXPECT_TRUE(scheduler.isUtilizationWithinLimit())
        << "isUtilizationWithinLimit should return true when under 70%";
}

/**
 * @brief Test PR-FCC-01: 20ms FCC cycle time
 */
TEST_F(AutopilotRTOSSchedulerTest, PR_FCC_01_CycleTime) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());
    scheduler.configureTasks();

    std::vector<RTOSTaskConfig> configs = scheduler.getAllTaskConfigs();

    bool has_20ms_task = false;
    for (const auto& config : configs) {
        if (config.timing_category == RTOSTimingCategory::CRITICAL_CONTROL) {
            EXPECT_EQ(config.period_ms, 20)
                << "Control law tasks must have 20ms period per PR-FCC-01";
            has_20ms_task = true;
        }
    }

    EXPECT_TRUE(has_20ms_task)
        << "At least one control law task must be configured per PR-FCC-01";
}

/**
 * @brief Test task configuration creates correct task set
 */
TEST_F(AutopilotRTOSSchedulerTest, TaskConfigurationCreatesTaskSet) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());

    bool result = scheduler.configureTasks();
    EXPECT_TRUE(result) << "Task configuration should succeed";

    std::vector<RTOSTaskConfig> configs = scheduler.getAllTaskConfigs();
    EXPECT_GT(configs.size(), 0) << "Should have configured tasks";

    bool has_control_law = false;
    bool has_sensor = false;
    bool has_protection = false;
    bool has_mode_management = false;
    bool has_monitoring = false;

    for (const auto& config : configs) {
        if (config.timing_category == RTOSTimingCategory::CRITICAL_CONTROL) {
            has_control_law = true;
        }
        if (config.timing_category == RTOSTimingCategory::SENSOR_PROCESSING) {
            has_sensor = true;
        }
        if (config.timing_category == RTOSTimingCategory::PROTECTION_SYSTEMS) {
            has_protection = true;
        }
        if (config.timing_category == RTOSTimingCategory::MODE_MANAGEMENT) {
            has_mode_management = true;
        }
        if (config.timing_category == RTOSTimingCategory::MONITORING) {
            has_monitoring = true;
        }
    }

    EXPECT_TRUE(has_control_law) << "Should have control law tasks";
    EXPECT_TRUE(has_sensor) << "Should have sensor tasks";
    EXPECT_TRUE(has_protection) << "Should have protection tasks";
    EXPECT_TRUE(has_mode_management) << "Should have mode management tasks";
    EXPECT_TRUE(has_monitoring) << "Should have monitoring tasks";
}

TEST_F(AutopilotRTOSSchedulerTest, RequiresIndependentBoardPartitionsBeforeDispatch) {
    RecordProperty("requirements", "CR-SYS-01 CR-SYS-02 DR-FCC-05 SR-AFDM-02 DR-AFDM-03");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get(), true));
    ASSERT_TRUE(scheduler.configureTasks());
    auto* tasks = mock_rtos_->getMockTaskInterface();
    const std::map<std::string, RTOSPartition> expected{
        {"flight_control_computer", RTOSPartition::FLIGHT_CONTROL},
        {"autopilot_mode_manager", RTOSPartition::MODE_MANAGEMENT},
        {"flight_director", RTOSPartition::MODE_MANAGEMENT},
        {"mode_transition_manager", RTOSPartition::MODE_MANAGEMENT},
        {"pilot_input_processing", RTOSPartition::MODE_MANAGEMENT},
        {"data_fusion", RTOSPartition::SENSOR_PROCESSING},
        {"flight_envelope_protection", RTOSPartition::ENVELOPE_PROTECTION},
        {"stall_protection", RTOSPartition::STALL_PROTECTION},
        {"watchdog_monitor", RTOSPartition::MONITORING},
        {"cockpit_display_status", RTOSPartition::DISPLAY}
    };
    int calls = 0;
    for (const auto& entry : expected) {
        ASSERT_EQ(scheduler.registerTaskFunction(entry.first, [&] { ++calls; }),
                  TaskRegistrationStatus::SUCCESS);
    }
    const auto reject = [&] {
        EXPECT_FALSE(scheduler.createRTOSTasks());
        EXPECT_FALSE(scheduler.areTasksRunning());
        EXPECT_EQ(tasks->getCreatedTaskCount(), 0U);
        EXPECT_TRUE(tasks->partitions.empty());
        EXPECT_EQ(calls, 0);
    };
    reject();
    tasks->support_partitions = true;
    tasks->alter_readback = [](auto& status) { status.memory_domain = 1; };
    reject();
    tasks->alter_readback = [](auto& status) { status.fault_domain = 1; };
    reject();
    tasks->alter_readback = [](auto& status) { ++status.execution_budget_ms; };
    reject();
    tasks->alter_readback = [](auto& status) { ++status.period_ms; };
    reject();
    tasks->alter_readback = [](auto& status) { status.partition = RTOSPartition::UNASSIGNED; };
    reject();
    tasks->alter_readback = {};
    ASSERT_TRUE(scheduler.createRTOSTasks());
    EXPECT_EQ(tasks->partitions.size(), expected.size());
    for (const auto& entry : expected) {
        EXPECT_EQ(tasks->partitions.at(entry.first).partition, entry.second);
    }
    tasks->runTask("flight_control_computer");
    EXPECT_EQ(calls, 1);
    scheduler.stopTasks();
}

TEST_F(AutopilotRTOSSchedulerTest, AnchorsControlToAcquisitionAndClearsItOnRemoval) {
    RecordProperty("requirements", "FR-FCC-02 PR-FCC-02 PR-SIF-04 DR-FCC-04");
    using Clock = std::chrono::steady_clock;
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    auto* clock = mock_rtos_->getTimeInterface();
    auto* tasks = mock_rtos_->getMockTaskInterface();
    uint32_t control = 0;
    uint32_t fusion = 0;
    const auto sample = [&] {
        fusion = clock->getTickCount();
        scheduler.stopTasks();
    };
    const auto command = [&] { control = clock->getTickCount(); };
    EXPECT_EQ(scheduler.registerTaskFunction("data_fusion", sample, Clock::time_point{}),
              TaskRegistrationStatus::INVALID_PARAMETERS);
    EXPECT_EQ(scheduler.registerTaskFunction("data_fusion", sample,
                                             Clock::now() + std::chrono::hours(1)),
              TaskRegistrationStatus::INVALID_PARAMETERS);
    EXPECT_EQ(scheduler.registerTaskFunction("flight_control_computer", command, Clock::now()),
              TaskRegistrationStatus::INVALID_PARAMETERS);
    ASSERT_EQ(scheduler.registerTaskFunction("flight_control_computer", command),
              TaskRegistrationStatus::SUCCESS);
    const auto execute = [&] {
        clock->delayUntilTick(0);
        tasks->runTask("flight_control_computer");
        clock->delayUntilTick(0);
        tasks->runTask("data_fusion");
    };
    const auto acquisition = Clock::now() - std::chrono::milliseconds(22);
    ASSERT_EQ(scheduler.registerTaskFunction("data_fusion", sample, acquisition),
              TaskRegistrationStatus::SUCCESS);
    ASSERT_TRUE(scheduler.createRTOSTasks());
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - acquisition).count();
    execute();
    EXPECT_LT(fusion, 20U);
    // The 22 word frame takes 7.92 ms. With a 22 ms old acquisition,
    // the next fusion release is at 28 ms, less any registration time.
    constexpr uint32_t until_fusion_ms = 28U - 22U;
    const auto registration_ms = (20U + until_fusion_ms - fusion) % 20U;
    EXPECT_LE(22U + registration_ms, static_cast<uint64_t>(elapsed));
    EXPECT_EQ(control, (fusion + 10U) % 20U);
    ASSERT_TRUE(scheduler.unregisterTaskFunction("data_fusion"));
    ASSERT_EQ(scheduler.registerTaskFunction("data_fusion", sample),
              TaskRegistrationStatus::SUCCESS);
    clock->delayUntilTick(0);
    ASSERT_TRUE(scheduler.createRTOSTasks());
    execute();
    EXPECT_EQ(fusion, 0U);
    EXPECT_EQ(control, 10U);
    EXPECT_TRUE(scheduler.unregisterTaskFunction("data_fusion"));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("flight_control_computer"));
}

TEST_F(AutopilotRTOSSchedulerTest, AlignsFusionAndControlAcrossTickRollover) {
    RecordProperty("requirements", "FR-FCC-02 FR-FCC-03 PR-FCC-01 PR-FCC-02 DR-FCC-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    auto* clock = mock_rtos_->getTimeInterface();
    auto* tasks = mock_rtos_->getMockTaskInterface();
    constexpr uint32_t epoch = UINT32_MAX - 3U;
    clock->delayUntilTick(epoch);

    uint32_t control = 0;
    std::vector<uint32_t> fusion;
    ASSERT_EQ(scheduler.registerTaskFunction("flight_control_computer", [&] {
        control = clock->getTickCount();
    }), TaskRegistrationStatus::SUCCESS);
    ASSERT_EQ(scheduler.registerTaskFunction("data_fusion", [&] {
        fusion.push_back(clock->getTickCount());
        if (fusion.size() == 3) scheduler.stopTasks();
    }), TaskRegistrationStatus::SUCCESS);
    ASSERT_TRUE(scheduler.createRTOSTasks());
    ASSERT_NE(scheduler.getTaskConfig("data_fusion"), nullptr);
    EXPECT_EQ(scheduler.getTaskConfig("data_fusion")->period_ms, 20U);
    EXPECT_LE(scheduler.getUtilization(), 0.7);

    // Dispatch both tasks against the same epoch with different startup costs.
    clock->delayUntilTick(epoch + 2U);
    tasks->runTask("flight_control_computer");
    EXPECT_EQ(control - epoch, 10U);
    clock->delayUntilTick(epoch);
    tasks->runTask("data_fusion");
    EXPECT_EQ(fusion, (std::vector<uint32_t>{epoch, epoch + 20U, epoch + 40U}));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("data_fusion"));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("flight_control_computer"));
}

TEST_F(AutopilotRTOSSchedulerTest, ContainsEnvelopeTaskFaultAcrossTickRollover) {
    RecordProperty("requirements", "CR-SYS-01 CR-SYS-02 CR-SYS-03 CR-SYS-05 DR-FEP-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    auto* clock = mock_rtos_->getMockTimeInterface();
    auto* tasks = mock_rtos_->getMockTaskInterface();
    constexpr uint32_t epoch = UINT32_MAX - 2U;
    clock->setTickCount(epoch);
    uint32_t envelope_calls = 0;
    uint32_t stall_calls = 0;
    uint32_t control_calls = 0;
    uint32_t fusion_calls = 0;
    const auto envelope = [&] {
        ++envelope_calls;
        EXPECT_EQ(clock->getTickCount() - epoch, 8U);
        throw std::runtime_error("Injected envelope fault");
    };
    const auto fusion = [&] {
        EXPECT_EQ(clock->getTickCount() - epoch, 20U * fusion_calls);
        if (++fusion_calls == 2) scheduler.stopTasks();
    };
    ASSERT_EQ(scheduler.registerTaskFunctions(
                  {{"flight_envelope_protection", envelope}, {"data_fusion", fusion}},
                  std::nullopt, this), TaskRegistrationStatus::SUCCESS);
    ASSERT_EQ(scheduler.registerTaskFunction("stall_protection", [&] {
        EXPECT_EQ(clock->getTickCount() - epoch, 4U);
        ++stall_calls;
        throw std::runtime_error("Injected stall fault");
    }), TaskRegistrationStatus::SUCCESS);
    ASSERT_EQ(scheduler.registerTaskFunction("flight_control_computer", [&] {
        EXPECT_EQ(clock->getTickCount() - epoch, 10U);
        ++control_calls;
    }), TaskRegistrationStatus::SUCCESS);
    ASSERT_TRUE(scheduler.createRTOSTasks());
    ASSERT_TRUE(scheduler.ownsTaskFunctions({"flight_envelope_protection"}, this, true));
    EXPECT_EQ(scheduler.getTaskConfig("flight_envelope_protection")->period_ms, 20U);
    tasks->runTask("flight_envelope_protection");
    EXPECT_FALSE(scheduler.ownsTaskFunctions({"flight_envelope_protection"}, this, true));
    EXPECT_TRUE(scheduler.ownsTaskFunctions({"data_fusion"}, this, true));
    tasks->runTask("flight_envelope_protection");
    EXPECT_EQ(envelope_calls, 1U);
    EXPECT_EQ(scheduler.getTaskConfig("stall_protection")->period_ms, 20U);
    clock->setTickCount(epoch);
    tasks->runTask("stall_protection");
    EXPECT_EQ(stall_calls, 1U);
    EXPECT_TRUE(scheduler.ownsTaskFunctions({"data_fusion"}, this, true));
    clock->setTickCount(epoch);
    tasks->runTask("flight_control_computer");
    EXPECT_EQ(control_calls, 1U);
    clock->setTickCount(epoch);
    tasks->runTask("data_fusion");
    EXPECT_EQ(fusion_calls, 2U);
    EXPECT_TRUE(scheduler.unregisterTaskFunctions(
        {"data_fusion", "flight_envelope_protection"}, this));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("stall_protection"));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("flight_control_computer"));
}

/**
 * @brief Test task creation delegates to external RTOS
 */
TEST_F(AutopilotRTOSSchedulerTest, TaskCreationDelegatesToExternalRTOS) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());
    scheduler.configureTasks();

    ASSERT_EQ(
        scheduler.registerTaskFunction("flight_control_computer", []() {}),
        TaskRegistrationStatus::SUCCESS);

    bool result = scheduler.createRTOSTasks();
    EXPECT_TRUE(result) << "Task creation should succeed";

    MockRTOSTaskInterface* mock_task = mock_rtos_->getMockTaskInterface();
    EXPECT_GT(mock_task->getCreatedTaskCount(), 0)
        << "Tasks should be created in external RTOS";

    EXPECT_TRUE(mock_task->hasTask("flight_control_computer"))
        << "FCC task should be created in external RTOS";
    EXPECT_FALSE(mock_task->hasTask("pitch_control_law"));
    EXPECT_FALSE(mock_task->hasTask("roll_control_law"));
    EXPECT_FALSE(mock_task->hasTask("yaw_control_law"));

    scheduler.stopTasks();
}

/**
 * @brief Test compliance status reports correct values
 */
TEST_F(AutopilotRTOSSchedulerTest, ComplianceStatusReporting) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());
    scheduler.configureTasks();

    SchedulerComplianceStatus status = scheduler.checkComplianceStatus();

    EXPECT_TRUE(status.dr_afdm_03_compliant)
        << "DR-AFDM-03 should be compliant with valid external RTOS";
    EXPECT_TRUE(status.pr_fcc_05_compliant)
        << "PR-FCC-05 should be compliant with utilization under 70%";
    EXPECT_EQ(status.rtos_name, "MockRTOS")
        << "Should report external RTOS name";
    EXPECT_EQ(status.rtos_version, "1.0.0")
        << "Should report external RTOS version";
    EXPECT_EQ(status.maximum_allowed_utilization, 0.70)
        << "Maximum utilization should be 70%";
}

/**
 * @brief Test schedulability analysis
 */
TEST_F(AutopilotRTOSSchedulerTest, SchedulabilityAnalysis) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());
    scheduler.configureTasks();

    ScheduleAnalysisResult result = scheduler.analyzeSchedulability();

    EXPECT_TRUE(result.is_schedulable)
        << "Default task set should be schedulable";
    EXPECT_LE(result.cpu_utilization, 1.0)
        << "CPU utilization should be <= 100%";
    EXPECT_EQ(result.analysis_method, "Fixed priority response time analysis");
    EXPECT_TRUE(result.unschedulable_tasks.empty());
}

/**
 * @brief Test task registration with schedulability check
 */
TEST_F(AutopilotRTOSSchedulerTest, TaskRegistrationSchedulabilityCheck) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());

    auto result = scheduler.registerTask(
        "test_task",
        RTOSPriority::MONITORING,
        RTOSTimingCategory::MONITORING,
        100,
        10,
        4096,
        []() {}
    );

    EXPECT_EQ(result, TaskRegistrationStatus::SUCCESS)
        << "Valid task registration should succeed";

    auto duplicate_result = scheduler.registerTask(
        "test_task",
        RTOSPriority::MONITORING,
        RTOSTimingCategory::MONITORING,
        100,
        10,
        4096,
        []() {}
    );

    EXPECT_EQ(duplicate_result, TaskRegistrationStatus::ALREADY_EXISTS)
        << "Duplicate task registration should fail";
}

TEST_F(AutopilotRTOSSchedulerTest, AFDMTasksAreRegisteredWithActiveScheduler) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());

    AircraftConfiguration aircraft_config;
    aircraft_config.name = "Scheduler registration test";
    const char* task_names[] = {
        "autopilot_mode_manager",
        "flight_director",
        "pilot_input_processing",
        "mode_transition_manager"
    };
    MockRTOSTaskInterface* tasks = mock_rtos_->getMockTaskInterface();

    {
        AutopilotFlightDirector afdm(aircraft_config);
        ASSERT_EQ(afdm.initialize(), StatusCode::OK);
        EXPECT_TRUE(afdm.areSchedulerTasksRegistered());
        for (const char* name : task_names) {
            EXPECT_TRUE(scheduler.hasTaskFunction(name));
        }

        ASSERT_TRUE(scheduler.createRTOSTasks());
        for (const char* name : task_names) {
            EXPECT_TRUE(tasks->hasTask(name));
        }
        scheduler.stopTasks();
    }

    for (const char* name : task_names) {
        EXPECT_FALSE(scheduler.hasTaskFunction(name));
    }

    {
        AutopilotFlightDirector afdm(aircraft_config);
        ASSERT_EQ(afdm.initialize(), StatusCode::OK);
        EXPECT_TRUE(afdm.areSchedulerTasksRegistered());
        ASSERT_TRUE(scheduler.createRTOSTasks());
        for (const char* name : task_names) {
            EXPECT_TRUE(tasks->hasTask(name));
        }
        scheduler.stopTasks();
    }
}

TEST_F(AutopilotRTOSSchedulerTest, DirectorStartupRegistersAndExecutesAfterRTOSSetup) {
    RecordProperty("requirements", "DR-AFDM-03 DR-AFDM-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_FALSE(scheduler.initialize(nullptr));

    AircraftConfiguration aircraft_config;
    aircraft_config.name = "Director startup order test";
    AutopilotFlightDirector director(aircraft_config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    EXPECT_FALSE(director.areSchedulerTasksRegistered());

    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    EXPECT_EQ(director.registerWithScheduler(), StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_FALSE(director.areSchedulerTasksRegistered());
    ASSERT_TRUE(scheduler.configureTasks());
    ASSERT_EQ(director.registerWithScheduler(), StatusCode::OK);
    ASSERT_TRUE(director.areSchedulerTasksRegistered());

    const std::vector<std::pair<std::string, std::string>> director_tasks = {
        {"autopilot_mode_manager", "mode_manager"},
        {"flight_director", "flight_director"},
        {"pilot_input_processing", "pilot_input_processing"},
        {"mode_transition_manager", "mode_transition"}
    };
    auto* tasks = mock_rtos_->getMockTaskInterface();
    auto* time = mock_rtos_->getMockTimeInterface();
    const auto metricValue = [&director](const std::string& key) {
        const auto metrics = director.getTimingMetrics();
        const auto metric = metrics.find(key);
        return metric == metrics.end() ? 0.0 : metric->second;
    };

    for (const auto& [task_name, partition_name] : director_tasks) {
        const std::string attempts_key =
            "scheduled_partition_" + partition_name + "_attempts";
        const double attempts_before = metricValue(attempts_key);

        ASSERT_TRUE(scheduler.createRTOSTasks());
        ASSERT_TRUE(director.areSchedulerTasksRunning());
        for (const auto& task : director_tasks) {
            EXPECT_TRUE(tasks->hasTask(task.first));
        }

        time->setNextDelayAction([&scheduler] { scheduler.stopTasks(); });
        tasks->runTask(task_name);

        EXPECT_DOUBLE_EQ(metricValue(attempts_key), attempts_before + 1.0);
        EXPECT_FALSE(director.areSchedulerTasksRunning());
    }
}

TEST_F(AutopilotRTOSSchedulerTest, AFDMCallbacksExecuteFromCreatedFCCRuntimeTasks) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-03 FR-AFDM-04 FR-AFDM-06 FR-AFDM-07 DR-AFDM-04 IR-AFDM-06");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());

    uint32_t control_runs = 0U;
    uint32_t fusion_runs = 0U;
    ASSERT_EQ(scheduler.registerTaskFunction("flight_control_computer", [&] {
                  ++control_runs;
              }), TaskRegistrationStatus::SUCCESS);
    ASSERT_EQ(scheduler.registerTaskFunction("data_fusion", [&] {
                  ++fusion_runs;
              }), TaskRegistrationStatus::SUCCESS);

    AircraftConfiguration aircraft_config;
    aircraft_config.name = "Scheduled AFDM execution test";
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    MockRTOSTaskInterface* tasks = mock_rtos_->getMockTaskInterface();
    MockRTOSTimeInterface* time = mock_rtos_->getMockTimeInterface();

    {
        AutopilotFlightDirector director(aircraft_config);
        ASSERT_EQ(director.initialize(), StatusCode::OK);
        ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);

        AircraftState state;
        state.airspeed = 150.0;
        state.altitude = 1350.0;
        state.attitude.pitch = 10.0;
        state.attitude.yaw = 90.0;
        state.heading = 90.0;
        state.track = 90.0;
        state.track_valid = true;
        state.angle_of_attack = 3.0;
        state.radar_altitude = 1350.0;
        state.ground_speed = 150.0;
        state.gear_down = true;
        state.sensor_validity_flags = 0x3FU;
        state.sensor_status.aoa_primary_sensor_id = "left_vane";
        state.sensor_status.aoa_secondary_sensor_id = "right_vane";
        state.sensor_status.aoa_primary_reading_available = true;
        state.sensor_status.aoa_secondary_reading_available = true;
        state.sensor_status.aoa_primary_deg = 2.9;
        state.sensor_status.aoa_secondary_deg = 3.1;
        ControlCommands pilot;
        pilot.valid = true;
        ASSERT_EQ(director.updateScheduledInputSnapshot(state, pilot), StatusCode::OK);
        ASSERT_EQ(director.requestModeEngagement(AutopilotMode::ALTITUDE_HOLD),
                  StatusCode::OK);

        const std::vector<std::string> task_names = {
            "flight_control_computer",
            "data_fusion",
            "autopilot_mode_manager",
            "flight_director",
            "pilot_input_processing",
            "mode_transition_manager"
        };
        const auto run_periodic_task = [&](const std::string& name) {
            ASSERT_TRUE(scheduler.createRTOSTasks());
            for (const std::string& task_name : task_names) {
                EXPECT_TRUE(tasks->hasTask(task_name));
            }
            time->setNextDelayAction([&scheduler] { scheduler.stopTasks(); });
            tasks->runTask(name);
            EXPECT_FALSE(scheduler.areTasksRunning());
        };

        ASSERT_TRUE(scheduler.createRTOSTasks());
        for (const std::string& task_name : task_names) {
            EXPECT_TRUE(tasks->hasTask(task_name));
        }
        tasks->runTask("flight_control_computer");
        EXPECT_EQ(control_runs, 1U);
        scheduler.stopTasks();

        run_periodic_task("data_fusion");
        EXPECT_EQ(fusion_runs, 1U);
        run_periodic_task("autopilot_mode_manager");
        EXPECT_EQ(director.getActiveMode(), AutopilotMode::ALTITUDE_HOLD);

        // Several measurements can arrive before the next guidance cycle.
        const auto* fusion = scheduler.getTaskConfig("data_fusion");
        const auto* guidance = scheduler.getTaskConfig("flight_director");
        ASSERT_NE(fusion, nullptr);
        ASSERT_NE(guidance, nullptr);
        ASSERT_GT(fusion->period_ms, 0U);
        ASSERT_GT(guidance->period_ms, fusion->period_ms);
        auto validations = director.getSensorValidationStatistics().total_validations;
        for (uint32_t elapsed = 0; elapsed < guidance->period_ms; elapsed += fusion->period_ms) {
            state.timestamp = std::chrono::steady_clock::now();
            ASSERT_EQ(director.updateScheduledInputSnapshot(state, pilot), StatusCode::OK);
            EXPECT_TRUE(director.areSensorInputsValid());
            ++validations;
        }
        const auto sent = link->getStatistics().published_messages;
        run_periodic_task("flight_director");
        EXPECT_GT(link->getStatistics().published_messages, sent);
        EXPECT_EQ(director.getSensorValidationStatistics().total_validations, validations);

        auto invalid = state;
        invalid.timestamp = std::chrono::steady_clock::now();
        invalid.airspeed = 700.0;
        ASSERT_EQ(director.updateScheduledInputSnapshot(invalid, pilot), StatusCode::OK);
        EXPECT_FALSE(director.areSensorInputsValid());
        const auto before_rejection = link->getStatistics().published_messages;
        run_periodic_task("flight_director");
        EXPECT_EQ(link->getStatistics().published_messages, before_rejection);
        EXPECT_EQ(director.getSensorValidationStatistics().total_validations, validations + 1);

        state.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(director.updateScheduledInputSnapshot(state, pilot), StatusCode::OK);
        run_periodic_task("flight_director");
        EXPECT_GT(link->getStatistics().published_messages, before_rejection);
        EXPECT_EQ(director.getSensorValidationStatistics().total_validations, validations + 2);

        pilot.elevator = 0.9;
        ASSERT_EQ(director.updateScheduledPilotInput(pilot), StatusCode::OK);
        run_periodic_task("pilot_input_processing");
        EXPECT_TRUE(director.isPilotOverrideActive());

        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, FlightPhase::TAKEOFF_ROLL),
                  StatusCode::OK);
        state.on_ground = false;
        state.vertical_speed = 200.0;
        state.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(director.updateScheduledInputSnapshot(state, pilot), StatusCode::OK);
        run_periodic_task("mode_transition_manager");
        EXPECT_EQ(director.getCurrentFlightPhase(), FlightPhase::INITIAL_CLIMB);
    }

    EXPECT_FALSE(scheduler.hasTaskFunction("autopilot_mode_manager"));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("flight_control_computer"));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("data_fusion"));
}

TEST_F(AutopilotRTOSSchedulerTest, DR_AFDM_03_ScheduledCallbacksUseRequiredPartitions) {
    RecordProperty("requirements", "DR-AFDM-03 IR-AFDM-03 SR-AFDM-05");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());

    AircraftConfiguration aircraft_config;
    aircraft_config.name = "Partitioned scheduled callback test";
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    MockRTOSTaskInterface* tasks = mock_rtos_->getMockTaskInterface();
    MockRTOSTimeInterface* time = mock_rtos_->getMockTimeInterface();

    {
        AutopilotFlightDirector director(aircraft_config);
        ASSERT_EQ(director.initialize(), StatusCode::OK);
        ASSERT_EQ(director.initializeARINC653Partitioning(true), StatusCode::OK);
        ASSERT_TRUE(director.isARINC653ModeEnabled());
        ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
        auto* adapter = director.getARINC653Adapter();
        ASSERT_NE(adapter, nullptr);
        std::map<AFDPartitionType, size_t> notifications;
        adapter->registerHealthCallback([&](AFDPartitionType type,
                                            const AFDPartitionHealthStatus& health) {
            EXPECT_EQ(adapter->getPartitionHealth(type).is_healthy, health.is_healthy);
            ++notifications[type];
        });

        AircraftState state;
        state.airspeed = 150.0;
        state.altitude = 1350.0;
        state.attitude.pitch = 10.0;
        state.attitude.yaw = 90.0;
        state.heading = 90.0;
        state.track = 90.0;
        state.track_valid = true;
        state.angle_of_attack = 3.0;
        state.radar_altitude = 1350.0;
        state.ground_speed = 150.0;
        state.gear_down = true;
        state.sensor_validity_flags = 0x3FU;
        state.sensor_status.aoa_primary_sensor_id = "left_vane";
        state.sensor_status.aoa_secondary_sensor_id = "right_vane";
        state.sensor_status.aoa_primary_reading_available = true;
        state.sensor_status.aoa_secondary_reading_available = true;
        state.sensor_status.aoa_primary_deg = 2.9;
        state.sensor_status.aoa_secondary_deg = 3.1;
        ControlCommands pilot;
        pilot.valid = true;
        ASSERT_EQ(director.updateScheduledInputSnapshot(state, pilot), StatusCode::OK);
        EXPECT_EQ(notifications[AFDPartitionType::PILOT_INPUT], 1U);
        ASSERT_EQ(director.requestModeEngagement(AutopilotMode::ALTITUDE_HOLD),
                  StatusCode::OK);
        EXPECT_EQ(notifications[AFDPartitionType::MODE_MANAGEMENT], 1U);

        const auto run_periodic_task = [&](const std::string& name) {
            ASSERT_TRUE(scheduler.createRTOSTasks());
            time->setNextDelayAction([&scheduler] { scheduler.stopTasks(); });
            tasks->runTask(name);
            EXPECT_FALSE(scheduler.areTasksRunning());
        };

        run_periodic_task("autopilot_mode_manager");
        EXPECT_EQ(director.getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
        // No FCC has applied this selection. The sampling port must not show a hold.
        AFDModeStatusMessage indication{};
        bool valid = true;
        EXPECT_EQ(adapter->readModeStatus(indication, valid), StatusCode::INVALID_DATA);
        EXPECT_FALSE(valid);
        EXPECT_EQ(indication.current_mode, AutopilotMode::NONE);
        EXPECT_FALSE(indication.autopilot_engaged);
        run_periodic_task("flight_director");
        run_periodic_task("pilot_input_processing");
        run_periodic_task("mode_transition_manager");

        auto metrics = director.getTimingMetrics();
        EXPECT_EQ(metrics["scheduled_partition_mode_manager_successes"], 1.0);
        EXPECT_EQ(metrics["scheduled_partition_flight_director_successes"], 1.0);
        EXPECT_EQ(metrics["scheduled_partition_pilot_input_processing_successes"], 1.0);
        EXPECT_EQ(metrics["scheduled_partition_mode_transition_successes"], 1.0);

        EXPECT_EQ(notifications[AFDPartitionType::MODE_MANAGEMENT], 3U);
        EXPECT_EQ(notifications[AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE], 1U);
        EXPECT_EQ(notifications[AFDPartitionType::PILOT_INPUT], 2U);
        ASSERT_EQ(adapter->setPartitionMode(
                      AFDPartitionType::MODE_MANAGEMENT,
                      autopilot::arinc653::PartitionOperatingMode::IDLE),
                  StatusCode::OK);
        run_periodic_task("autopilot_mode_manager");
        EXPECT_EQ(director.engageModeARINC653(AutopilotMode::HEADING_HOLD),
                  StatusCode::ERROR_INVALID_STATE);
        EXPECT_EQ(director.getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
        EXPECT_EQ(notifications[AFDPartitionType::MODE_MANAGEMENT], 3U);
        metrics = director.getTimingMetrics();
        EXPECT_EQ(metrics["scheduled_partition_mode_manager_failures"], 1.0);
        ASSERT_EQ(adapter->setPartitionMode(
                      AFDPartitionType::MODE_MANAGEMENT,
                      autopilot::arinc653::PartitionOperatingMode::WARM_START),
                  StatusCode::OK);
        ASSERT_EQ(adapter->setPartitionMode(
                      AFDPartitionType::MODE_MANAGEMENT,
                      autopilot::arinc653::PartitionOperatingMode::NORMAL),
                  StatusCode::OK);
        run_periodic_task("autopilot_mode_manager");
        run_periodic_task("mode_transition_manager");
        EXPECT_EQ(director.getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
        EXPECT_EQ(notifications[AFDPartitionType::MODE_MANAGEMENT], 5U);

        ASSERT_EQ(director.handlePartitionFault(
                      LogicalPartitionManager::MODE_MANAGEMENT,
                      "scheduled callback isolation regression"),
                  StatusCode::OK);
        run_periodic_task("autopilot_mode_manager");
        run_periodic_task("mode_transition_manager");

        pilot.elevator = 0.9;
        ASSERT_EQ(director.updateScheduledPilotInput(pilot), StatusCode::OK);
        EXPECT_EQ(notifications[AFDPartitionType::PILOT_INPUT], 3U);
        run_periodic_task("pilot_input_processing");
        EXPECT_EQ(notifications[AFDPartitionType::PILOT_INPUT], 4U);
        EXPECT_TRUE(director.isPilotOverrideActive());
        EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);

        metrics = director.getTimingMetrics();
        EXPECT_EQ(metrics["scheduled_partition_mode_manager_failures"], 2.0);
        EXPECT_EQ(metrics["scheduled_partition_mode_transition_failures"], 1.0);
        EXPECT_EQ(metrics["scheduled_partition_pilot_input_processing_successes"], 2.0);
        EXPECT_EQ(metrics["scheduled_partition_mode_manager_successes"], 2.0);
        EXPECT_EQ(metrics["scheduled_partition_mode_manager_attempts"], 4.0);
        ASSERT_EQ(adapter->setPartitionMode(
                      AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE,
                      autopilot::arinc653::PartitionOperatingMode::IDLE),
                  StatusCode::OK);
        const auto sent = link->getStatistics().published_messages;
        run_periodic_task("flight_director");
        EXPECT_EQ(link->getStatistics().published_messages, sent);
        EXPECT_EQ(director.getTimingMetrics()["scheduled_partition_flight_director_failures"], 1.0);
        adapter->registerHealthCallback({});
    }
}

TEST_F(AutopilotRTOSSchedulerTest, DirectorRegistrationLeavesExistingCallbackIntactOnConflict) {
    RecordProperty("requirements", "DR-AFDM-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    ASSERT_EQ(scheduler.registerTaskFunction("mode_transition_manager", [] {}),
              TaskRegistrationStatus::SUCCESS);
    {
        AutopilotFlightDirector director(AircraftConfiguration{});
        EXPECT_NE(director.initialize(), StatusCode::OK);
        EXPECT_FALSE(director.areSchedulerTasksRegistered());
        EXPECT_FALSE(scheduler.hasTaskFunction("autopilot_mode_manager"));
        EXPECT_FALSE(scheduler.hasTaskFunction("flight_director"));
        EXPECT_FALSE(scheduler.hasTaskFunction("pilot_input_processing"));
    }
    EXPECT_TRUE(scheduler.unregisterTaskFunction("mode_transition_manager"));
}

TEST_F(AutopilotRTOSSchedulerTest, DirectorRegistrationTracksSchedulerReinitializationAndOwnership) {
    RecordProperty("requirements", "DR-AFDM-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());

    auto first_director = std::make_unique<AutopilotFlightDirector>(AircraftConfiguration{});
    ASSERT_EQ(first_director->initialize(), StatusCode::OK);
    ASSERT_TRUE(first_director->areSchedulerTasksRegistered());

    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());

    AutopilotFlightDirector second_director(AircraftConfiguration{});
    ASSERT_EQ(second_director.initialize(), StatusCode::OK);
    ASSERT_TRUE(second_director.areSchedulerTasksRegistered());
    EXPECT_FALSE(first_director->areSchedulerTasksRegistered());

    first_director.reset();
    EXPECT_TRUE(second_director.areSchedulerTasksRegistered());
    EXPECT_FALSE(second_director.areSchedulerTasksRunning());
    EXPECT_FALSE(scheduler.unregisterTaskFunction("flight_director"));
    EXPECT_FALSE(scheduler.unregisterTask("flight_director"));
    ASSERT_TRUE(scheduler.createRTOSTasks());
    EXPECT_TRUE(second_director.areSchedulerTasksRunning());
    for (const char* name : {
             "autopilot_mode_manager",
             "flight_director",
             "pilot_input_processing",
             "mode_transition_manager"}) {
        EXPECT_TRUE(mock_rtos_->getMockTaskInterface()->hasTask(name));
    }
    scheduler.stopTasks();
    EXPECT_FALSE(second_director.areSchedulerTasksRunning());
    EXPECT_TRUE(second_director.areSchedulerTasksRegistered());
}

TEST_F(AutopilotRTOSSchedulerTest, DirectorRequiresClockServiceAtTaskStartup) {
    RecordProperty("requirements", "DR-AFDM-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_TRUE(scheduler.createRTOSTasks());
    ASSERT_TRUE(director.areSchedulerTasksRunning());

    mock_rtos_->removeTimeInterface();
    mock_rtos_->getMockTaskInterface()->runTask("flight_director");
    EXPECT_FALSE(director.areSchedulerTasksRunning());
    scheduler.stopTasks();
    EXPECT_FALSE(scheduler.createRTOSTasks());
    EXPECT_EQ(mock_rtos_->getMockTaskInterface()->getCreatedTaskCount(), 0U);
}

TEST_F(AutopilotRTOSSchedulerTest, RemovingTheDirectorDuringStartupCancelsCreation) {
    RecordProperty("requirements", "DR-AFDM-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    auto director = std::make_unique<AutopilotFlightDirector>(AircraftConfiguration{});
    ASSERT_EQ(director->initialize(), StatusCode::OK);
    auto* tasks = mock_rtos_->getMockTaskInterface();
    tasks->setNextCreateAction([&] { director.reset(); });

    EXPECT_FALSE(scheduler.createRTOSTasks());
    EXPECT_FALSE(scheduler.areTasksRunning());
    EXPECT_EQ(tasks->getCreatedTaskCount(), 0U);
    EXPECT_FALSE(scheduler.hasTaskFunction("flight_director"));
    AutopilotFlightDirector replacement(AircraftConfiguration{});
    ASSERT_EQ(replacement.initialize(), StatusCode::OK);
    ASSERT_TRUE(scheduler.createRTOSTasks());
    EXPECT_TRUE(replacement.areSchedulerTasksRunning());
    scheduler.stopTasks();
}

TEST_F(AutopilotRTOSSchedulerTest, StopDuringTaskCreationRejectsLateRegistration) {
    RecordProperty("requirements", "DR-AFDM-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    ASSERT_EQ(scheduler.registerTaskFunction("mode_transition_manager", [] {}),
              TaskRegistrationStatus::SUCCESS);

    std::promise<void> create_entered;
    std::promise<void> continue_create;
    const auto continue_create_future = continue_create.get_future().share();
    auto* const tasks = mock_rtos_->getMockTaskInterface();
    tasks->setNextCreateAction([&] {
        create_entered.set_value();
        EXPECT_EQ(continue_create_future.wait_for(std::chrono::seconds(3)), std::future_status::ready);
    });

    auto creation = std::async(std::launch::async, [&] {
        return scheduler.createRTOSTasks();
    });
    ASSERT_EQ(create_entered.get_future().wait_for(std::chrono::seconds(1)),
              std::future_status::ready);

    auto stopping = std::async(std::launch::async, [&] { scheduler.stopTasks(); });
    ASSERT_EQ(stopping.wait_for(std::chrono::seconds(1)), std::future_status::ready);
    stopping.get();
    EXPECT_EQ(scheduler.registerTaskFunction("flight_control_computer", [] {}),
              TaskRegistrationStatus::TASK_SET_ALREADY_CREATED);

    continue_create.set_value();
    EXPECT_FALSE(creation.get());
    EXPECT_FALSE(tasks->hasTask("mode_transition_manager"));
    EXPECT_FALSE(tasks->hasTask("flight_control_computer"));
    EXPECT_FALSE(scheduler.hasTaskFunction("flight_control_computer"));
}

TEST_F(AutopilotRTOSSchedulerTest, TaskCreationExceptionLeavesSchedulerSafeForRetry) {
    RecordProperty("requirements", "DR-AFDM-04");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    ASSERT_EQ(scheduler.registerTaskFunction("mode_transition_manager", [] {}),
              TaskRegistrationStatus::SUCCESS);
    auto* const tasks = mock_rtos_->getMockTaskInterface();
    tasks->setNextCreateAction([] { throw std::runtime_error("injected create failure"); });

    EXPECT_FALSE(scheduler.createRTOSTasks());
    EXPECT_FALSE(scheduler.areTasksRunning());
    EXPECT_FALSE(tasks->hasTask("mode_transition_manager"));
    EXPECT_EQ(scheduler.registerTaskFunction("flight_control_computer", [] {}),
              TaskRegistrationStatus::SUCCESS);
    EXPECT_TRUE(scheduler.unregisterTaskFunction("mode_transition_manager"));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("flight_control_computer"));
}

TEST_F(AutopilotRTOSSchedulerTest, RejectsTaskRegistrationAfterTaskSetCreation) {
    RecordProperty("requirements", "DR-AFDM-04 DR-FCC-04");
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    ASSERT_EQ(scheduler.registerTaskFunction("data_fusion", [] {}),
              TaskRegistrationStatus::SUCCESS);
    ASSERT_TRUE(scheduler.createRTOSTasks());

    EXPECT_FALSE(scheduler.configureTasks());
    EXPECT_FALSE(scheduler.initialize(mock_rtos_.get()));
    EXPECT_TRUE(scheduler.hasTaskFunction("data_fusion"));
    EXPECT_TRUE(scheduler.areTasksRunning());
    AutopilotFlightDirector late_director(AircraftConfiguration{});
    EXPECT_NE(late_director.initialize(), StatusCode::OK);
    EXPECT_FALSE(late_director.areSchedulerTasksRegistered());
    EXPECT_EQ(scheduler.registerTaskFunction("autopilot_mode_manager", [] {}),
              TaskRegistrationStatus::TASK_SET_ALREADY_CREATED);
    EXPECT_EQ(scheduler.registerTask(
                  "late_registration_task",
                  RTOSPriority::MODE_MANAGER,
                  RTOSTimingCategory::MODE_MANAGEMENT,
                  100,
                  1,
                  2048,
                  [] {}),
              TaskRegistrationStatus::TASK_SET_ALREADY_CREATED);
    EXPECT_FALSE(scheduler.hasTaskFunction("autopilot_mode_manager"));
    EXPECT_EQ(scheduler.getTaskConfig("late_registration_task"), nullptr);

    MockRTOSTaskInterface* tasks = mock_rtos_->getMockTaskInterface();
    tasks->setDeleteTaskSuccess(false);
    scheduler.stopTasks();
    EXPECT_TRUE(tasks->hasTask("data_fusion"));
    EXPECT_EQ(scheduler.registerTaskFunction("autopilot_mode_manager", [] {}),
              TaskRegistrationStatus::TASK_SET_ALREADY_CREATED);
    tasks->setDeleteTaskSuccess(true);
    scheduler.stopTasks();
    EXPECT_FALSE(tasks->hasTask("data_fusion"));

    ASSERT_EQ(scheduler.registerTaskFunction("autopilot_mode_manager", [] {}),
              TaskRegistrationStatus::SUCCESS);
    // Replace the logging reservation after the task set has stopped.
    EXPECT_EQ(scheduler.registerTask(
                  "late_registration_task", RTOSPriority::MODE_MANAGER,
                  RTOSTimingCategory::MODE_MANAGEMENT, 100, 1, 2048, [] {}),
              TaskRegistrationStatus::SCHEDULABILITY_VIOLATION);
    ASSERT_TRUE(scheduler.unregisterTask("logging"));
    ASSERT_EQ(scheduler.registerTask(
                  "late_registration_task",
                  RTOSPriority::MODE_MANAGER,
                  RTOSTimingCategory::MODE_MANAGEMENT,
                  100,
                  1,
                  2048,
                  [] {}),
              TaskRegistrationStatus::SUCCESS);
    ASSERT_TRUE(scheduler.createRTOSTasks());
    EXPECT_TRUE(tasks->hasTask("data_fusion"));
    EXPECT_TRUE(tasks->hasTask("autopilot_mode_manager"));
    EXPECT_TRUE(tasks->hasTask("late_registration_task"));

    scheduler.stopTasks();
    EXPECT_TRUE(scheduler.unregisterTaskFunction("data_fusion"));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("autopilot_mode_manager"));
    EXPECT_TRUE(scheduler.unregisterTaskFunction("late_registration_task"));
    EXPECT_TRUE(scheduler.unregisterTask("late_registration_task"));
}

/**
 * @brief Test task registration rejects invalid parameters
 */
TEST_F(AutopilotRTOSSchedulerTest, TaskRegistrationInvalidParameters) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());

    auto result_zero_period = scheduler.registerTask(
        "invalid_task_1",
        RTOSPriority::MONITORING,
        RTOSTimingCategory::MONITORING,
        0,
        10,
        4096,
        []() {}
    );

    EXPECT_EQ(result_zero_period, TaskRegistrationStatus::INVALID_PARAMETERS)
        << "Zero period should be rejected";

    auto result_wcet_exceeds_period = scheduler.registerTask(
        "invalid_task_2",
        RTOSPriority::MONITORING,
        RTOSTimingCategory::MONITORING,
        10,
        20,
        4096,
        []() {}
    );

    EXPECT_EQ(result_wcet_exceeds_period, TaskRegistrationStatus::INVALID_PARAMETERS)
        << "WCET exceeding period should be rejected";
}

/**
 * @brief Test compliance report generation
 */
TEST_F(AutopilotRTOSSchedulerTest, ComplianceReportGeneration) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());
    scheduler.configureTasks();

    std::string report = scheduler.generateComplianceReport();

    EXPECT_FALSE(report.empty()) << "Compliance report should not be empty";
    EXPECT_NE(report.find("DR-AFDM-03"), std::string::npos)
        << "Report should mention DR-AFDM-03";
    EXPECT_NE(report.find("PR-FCC-05"), std::string::npos)
        << "Report should mention PR-FCC-05";
    EXPECT_NE(report.find("MockRTOS"), std::string::npos)
        << "Report should include external RTOS name";
}

/**
 * @brief Test delegation evidence generation
 */
TEST_F(AutopilotRTOSSchedulerTest, DelegationEvidenceGeneration) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());

    std::string evidence = scheduler.generateDelegationEvidence();

    EXPECT_FALSE(evidence.empty()) << "Delegation evidence should not be empty";
    EXPECT_NE(evidence.find("DR-AFDM-03"), std::string::npos)
        << "Evidence should reference DR-AFDM-03";
    EXPECT_NE(evidence.find("preemption"), std::string::npos)
        << "Evidence should mention preemption delegation";
    EXPECT_NE(evidence.find("context switching"), std::string::npos)
        << "Evidence should mention context switching delegation";
    EXPECT_NE(evidence.find("interrupt handling"), std::string::npos)
        << "Evidence should mention interrupt handling delegation";
    EXPECT_NE(evidence.find("RTOSTaskInterface"), std::string::npos)
        << "Evidence should list task interface";
    EXPECT_NE(evidence.find("RTOSTimeInterface"), std::string::npos)
        << "Evidence should list time interface";
}

/**
 * @brief Test null RTOS delegation verification
 */
TEST_F(AutopilotRTOSSchedulerTest, NullRTOSDelegationVerification) {
    RTOSDelegationVerification verification = verifyRTOSDelegation(nullptr);

    EXPECT_FALSE(verification.has_task_interface);
    EXPECT_FALSE(verification.has_time_interface);
    EXPECT_FALSE(verification.has_interrupt_interface);
    EXPECT_FALSE(verification.all_required_interfaces_present);
    EXPECT_FALSE(verification.missing_interfaces.empty());
}

/**
 * @brief Test task unregistration
 */
TEST_F(AutopilotRTOSSchedulerTest, TaskUnregistration) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());

    scheduler.registerTask(
        "temp_task",
        RTOSPriority::MONITORING,
        RTOSTimingCategory::MONITORING,
        100,
        10,
        4096,
        []() {}
    );

    EXPECT_NE(scheduler.getTaskConfig("temp_task"), nullptr)
        << "Task should exist after registration";

    bool unregistered = scheduler.unregisterTask("temp_task");
    EXPECT_TRUE(unregistered) << "Unregistration should succeed";

    EXPECT_EQ(scheduler.getTaskConfig("temp_task"), nullptr)
        << "Task should not exist after unregistration";
}

/**
 * @brief Test DR-AFDM-04: Deterministic scheduling for mode management
 */
TEST_F(AutopilotRTOSSchedulerTest, DR_AFDM_04_DeterministicScheduling) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());
    scheduler.configureTasks();

    SchedulerComplianceStatus status = scheduler.checkComplianceStatus();

    EXPECT_TRUE(status.dr_afdm_04_compliant)
        << "DR-AFDM-04 should be compliant when tasks are configured";

    bool found_dr_afdm_04_note = false;
    for (const auto& note : status.compliance_notes) {
        if (note.find("DR-AFDM-04") != std::string::npos) {
            found_dr_afdm_04_note = true;
            break;
        }
    }
    EXPECT_TRUE(found_dr_afdm_04_note)
        << "Compliance notes should include DR-AFDM-04";
}

/**
 * @brief Test DR-FCC-04: Deterministic RT scheduling with WCET
 */
TEST_F(AutopilotRTOSSchedulerTest, DR_FCC_04_WCETAnalysis) {
    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    scheduler.initialize(mock_rtos_.get());
    scheduler.configureTasks();

    ScheduleAnalysisResult analysis = scheduler.analyzeSchedulability();

    for (const auto& config : scheduler.getAllTaskConfigs()) {
        EXPECT_TRUE(analysis.task_schedulability.find(config.name) != analysis.task_schedulability.end())
            << "Each task should have schedulability result";
        EXPECT_TRUE(analysis.worst_case_response_times.find(config.name) != analysis.worst_case_response_times.end())
            << "Each task should have WCRT calculation";
        EXPECT_TRUE(analysis.task_utilization.find(config.name) != analysis.task_utilization.end())
            << "Each task should have utilization calculation";
    }
}

TEST_F(AutopilotRTOSSchedulerTest, ResponseTimeIncludesHigherPriorityInterference) {
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());

    const auto analysis = scheduler.analyzeSchedulability();

    ASSERT_TRUE(analysis.task_schedulability.at("flight_control_computer"));
    EXPECT_EQ(analysis.worst_case_response_times.at("flight_control_computer"), 5U);
    EXPECT_GT(analysis.worst_case_response_times.at("flight_control_computer"),
              scheduler.getTaskConfig("flight_control_computer")->max_execution_time_ms);
}

TEST_F(AutopilotRTOSSchedulerTest, RejectsInterferenceEvenBelowTheUtilizationLimit) {
    RecordProperty("requirements", "PR-FCC-01 DR-FCC-04 CR-PT-05");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    // Free enough utilization to isolate the response time check.
    ASSERT_TRUE(scheduler.unregisterTask("pilot_input_processing"));
    const auto before = scheduler.getUtilization();
    ASSERT_LT(before + 0.025, 0.70);
    EXPECT_EQ(scheduler.registerTask("blocking_monitor", RTOSPriority::SYSTEM_MONITOR,
                                     RTOSTimingCategory::MONITORING, 1000, 25, 4096, [] {}),
              TaskRegistrationStatus::SCHEDULABILITY_VIOLATION);
    EXPECT_EQ(scheduler.getTaskConfig("blocking_monitor"), nullptr);
    EXPECT_FALSE(scheduler.hasTaskFunction("blocking_monitor"));
    EXPECT_DOUBLE_EQ(before, scheduler.getUtilization());
}

TEST_F(AutopilotRTOSSchedulerTest, CountsBudgetAndMissedReleasesWithoutStoppingHealthyTasks) {
    RecordProperty("requirements", "CR-PT-03 CR-PT-05 SR-FCC-05");
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());
    int calls = 0;
    ASSERT_EQ(scheduler.registerTaskFunction("watchdog_monitor", [&] {
        if (++calls == 1) std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }), TaskRegistrationStatus::SUCCESS);
    ASSERT_TRUE(scheduler.createRTOSTasks());

    auto* time = mock_rtos_->getMockTimeInterface();
    time->setNextDelayAction([&] {
        EXPECT_TRUE(scheduler.areTasksRunning());
        time->delayMilliseconds(100);
        time->setNextDelayAction([&] { scheduler.stopTasks(); });
    });
    mock_rtos_->getMockTaskInterface()->runTask("watchdog_monitor");

    EXPECT_EQ(calls, 2);
    const auto counts = scheduler.getTaskTimingCounts("watchdog_monitor");
    ASSERT_TRUE(counts.has_value());
    EXPECT_EQ(counts->budget_overruns, 1U);
    EXPECT_EQ(counts->deadline_misses, 2U);
    EXPECT_FALSE(scheduler.getTaskTimingCounts("unregistered").has_value());
}

TEST_F(AutopilotRTOSSchedulerTest, RejectsConcurrentInvocationOfOneTask) {
    using namespace std::chrono_literals;
    auto& scheduler = getAutopilotRTOSScheduler();
    ASSERT_TRUE(scheduler.initialize(mock_rtos_.get()));
    ASSERT_TRUE(scheduler.configureTasks());

    std::atomic<uint32_t> callback_count{0};
    std::promise<void> callback_entered;
    std::promise<void> callback_release;
    const auto release = callback_release.get_future().share();
    ASSERT_EQ(scheduler.registerTaskFunction("flight_control_computer", [&] {
        if (callback_count.fetch_add(1U) == 0U) {
            callback_entered.set_value();
            release.wait();
        }
    }), TaskRegistrationStatus::SUCCESS);
    ASSERT_TRUE(scheduler.createRTOSTasks());

    auto first_invocation = std::async(std::launch::async, [&] {
        mock_rtos_->getMockTaskInterface()->runTask("flight_control_computer");
    });
    ASSERT_EQ(callback_entered.get_future().wait_for(1s), std::future_status::ready);
    mock_rtos_->getMockTaskInterface()->runTask("flight_control_computer");
    callback_release.set_value();
    ASSERT_EQ(first_invocation.wait_for(1s), std::future_status::ready);
    first_invocation.get();

    EXPECT_EQ(callback_count.load(), 1U);
    EXPECT_TRUE(scheduler.areTasksRunning());
    scheduler.stopTasks();
}

class LifecycleRTOS : public MockRTOSSystemInterface {
public:
    std::function<bool()> start;
    std::function<bool()> stop;
    bool startScheduler() override { return start(); }
    bool stopScheduler() override { return stop(); }
};

class LifecycleRTOSFactory : public RTOSFactoryInterface {
public:
    RTOSSystemInterface* createRTOS(const AutopilotRTOSConfig&) override {
        return new LifecycleRTOS();
    }
    std::vector<RTOSInfo> getAvailableRTOSInfo() const override { return {}; }
    bool isRTOSAvailable(const std::string&) const override { return false; }
};

TEST_F(AutopilotRTOSSchedulerTest, ServicesRemainAvailableDuringBlockingStartAndStop) {
    using namespace std::chrono_literals;
    RecordProperty("requirements", "DR-FCC-04");
    auto& manager = getRTOSIntegrationManager();
    auto& scheduler = getAutopilotRTOSScheduler();
    LifecycleRTOSFactory factory;
    const auto config = RTOSIntegrationManager::getDefaultConfig();
    ASSERT_TRUE(manager.initialize(config, factory));
    auto* rtos = dynamic_cast<LifecycleRTOS*>(manager.getRTOSInterface());
    ASSERT_NE(rtos, nullptr);
    ASSERT_EQ(scheduler.registerTaskFunction("flight_control_computer", [] {}),
              TaskRegistrationStatus::SUCCESS);

    rtos->start = [] { return false; };
    EXPECT_FALSE(manager.start());
    EXPECT_FALSE(manager.isRunning());
    EXPECT_FALSE(scheduler.areTasksRunning());
    EXPECT_EQ(rtos->getMockTaskInterface()->getCreatedTaskCount(), 0U);

    // Bound both kernel waits so a regression fails without hanging the suite.
    std::promise<void> entered_start;
    std::promise<void> entered_stop;
    std::promise<void> release_start;
    std::promise<void> release_stop;
    rtos->start = [&] {
        entered_start.set_value();
        return release_start.get_future().wait_for(3s) == std::future_status::ready;
    };
    rtos->stop = [&] {
        entered_stop.set_value();
        return release_stop.get_future().wait_for(3s) == std::future_status::ready;
    };
    const auto probe = [&] {
        return manager.getRTOSInterface() == rtos && manager.isRunning() &&
               !manager.getStatusInfo().empty() && !manager.initialize(config);
    };
    auto starting = std::async(std::launch::async, [&] { return manager.start(); });
    EXPECT_EQ(entered_start.get_future().wait_for(1s), std::future_status::ready);
    auto during_start = std::async(std::launch::async, probe);
    EXPECT_EQ(during_start.wait_for(500ms), std::future_status::ready);
    EXPECT_TRUE(during_start.get());

    auto stopping = std::async(std::launch::async, [&] { return manager.stop(); });
    EXPECT_EQ(entered_stop.get_future().wait_for(1s), std::future_status::ready);
    auto during_stop = std::async(std::launch::async, [&] {
        return probe() && !manager.start() && !manager.stop();
    });
    EXPECT_EQ(during_stop.wait_for(500ms), std::future_status::ready);
    EXPECT_TRUE(during_stop.get());
    release_stop.set_value();
    EXPECT_TRUE(stopping.get());
    EXPECT_FALSE(manager.isRunning());
    EXPECT_FALSE(manager.start());
    release_start.set_value();
    EXPECT_TRUE(starting.get());
    EXPECT_FALSE(manager.isRunning());

    rtos->start = [] { return true; };
    rtos->stop = [] { return false; };
    ASSERT_TRUE(manager.start());
    EXPECT_FALSE(manager.stop());
    EXPECT_FALSE(manager.start());
    EXPECT_FALSE(manager.initialize(config));
    rtos->stop = [] { return true; };
    EXPECT_TRUE(manager.stop());
    EXPECT_FALSE(manager.isRunning());
    EXPECT_TRUE(scheduler.unregisterTaskFunction("flight_control_computer"));
}

} // namespace test
} // namespace ap
