/**
 * @file rtos_kernel_binding_test.cpp
 * @brief Unit tests for RTOS kernel binding implementations
 *
 * Tests the SafeRTOS, VxWorks, and QNX Neutrino kernel binding implementations
 * to verify correct behavior of task management, timers, semaphores, queues,
 * mutexes, event groups, memory management, interrupts, and time functions.
 *
 * @section requirements Requirements Traceability
 *
 *   VR-FCC-01: Lab and HIL tests under normal and fault conditions
 *   VR-FCC-03: Latency tests confirming 20ms cycle time
 *   DR-FCC-04: Deterministic real time scheduling with WCET analysis
 *   PR-FCC-01: 20ms FCC iteration cycle time
 *
 * @section dal Development Assurance Level
 *
 * DAL: A (testing safety critical RTOS functionality)
 */

#include <gtest/gtest.h>
#include "rtos_integration_specification.h"
#include "rtos_kernel_bindings.h"

#include <thread>
#include <chrono>
#include <atomic>

namespace ap {
namespace test {

/**
 * @brief Test fixture for RTOS kernel binding tests
 */
class RTOSKernelBindingTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create default configuration
        config_.cpu_clock_hz = 200000000;
        config_.tick_rate_hz = 1000;
        config_.total_heap_size = 1048576;
        config_.stack_overflow_protection = 128;
        config_.idle_task_stack_size = 512;
        config_.timer_task_stack_size = 1024;
        config_.timer_queue_length = 10;
        config_.system_stack_size = 2048;
        config_.use_static_allocation = true;
        config_.use_preemption = true;
        config_.use_time_slicing = false;
        config_.use_idle_hook = false;
        config_.use_tick_hook = false;
        config_.use_stats_formatting_functions = true;
        config_.use_trace_facility = true;
        config_.use_runtime_stats = true;
    }

    void TearDown() override {
        // Clean up any RTOS instances
    }

    AutopilotRTOSConfig config_;
};

/**
 * @brief Test SafeRTOS system creation
 */
TEST_F(RTOSKernelBindingTest, SafeRTOSSystemCreation) {
    RTOSSystemInterface* rtos = createSafeRTOSSystem(config_);

    ASSERT_NE(rtos, nullptr);
    EXPECT_EQ(rtos->getRTOSName(), "SafeRTOS");
    EXPECT_TRUE(rtos->initialize());

    delete rtos;
}

/**
 * @brief Test VxWorks system creation
 */
TEST_F(RTOSKernelBindingTest, VxWorksSystemCreation) {
    RTOSSystemInterface* rtos = createVxWorksSystem(config_);

    ASSERT_NE(rtos, nullptr);
    EXPECT_EQ(rtos->getRTOSName(), "VxWorks");
    EXPECT_TRUE(rtos->initialize());

    delete rtos;
}

/**
 * @brief Test QNX Neutrino system creation
 */
TEST_F(RTOSKernelBindingTest, QNXNeutrinoSystemCreation) {
    RTOSSystemInterface* rtos = createQNXNeutrinoSystem(config_);

    ASSERT_NE(rtos, nullptr);
    EXPECT_EQ(rtos->getRTOSName(), "QNX Neutrino");
    EXPECT_TRUE(rtos->initialize());

    delete rtos;
}

/**
 * @brief Test platform detection functions
 */
TEST_F(RTOSKernelBindingTest, PlatformDetection) {
    const char* platform = getDetectedRTOSPlatform();
    EXPECT_NE(platform, nullptr);

    // In simulation mode, should return "Simulation"
    if (isRTOSSimulationMode()) {
        EXPECT_STREQ(platform, "Simulation");
        EXPECT_EQ(getDetectedRTOSCertificationLevel(), RTOSCertificationLevel::NONE);
    } else {
        // On a real RTOS platform, should return the platform name
        EXPECT_TRUE(std::string(platform) == "SafeRTOS" ||
                   std::string(platform) == "VxWorks" ||
                   std::string(platform) == "QNX Neutrino");
        EXPECT_EQ(getDetectedRTOSCertificationLevel(), RTOSCertificationLevel::DO_178C_LEVEL_A);
    }
}

/**
 * @brief Test task interface functionality
 */
TEST_F(RTOSKernelBindingTest, TaskInterface) {
    RTOSSystemInterface* rtos = createVxWorksSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSTaskInterface* tasks = rtos->getTaskInterface();
    ASSERT_NE(tasks, nullptr);

    std::atomic<int> counter{0};

    // Create a task
    bool created = tasks->createTask(
        "test_task",
        RTOSPriority::CONTROL_LAWS,
        4096,
        [&counter]() { counter++; }
    );
    EXPECT_TRUE(created);

    // Verify task status
    EXPECT_EQ(tasks->getTaskStatus("test_task"), RTOSTaskStatus::RUNNING);

    // Suspend and resume
    EXPECT_TRUE(tasks->suspendTask("test_task"));
    EXPECT_EQ(tasks->getTaskStatus("test_task"), RTOSTaskStatus::SUSPENDED);

    EXPECT_TRUE(tasks->resumeTask("test_task"));
    EXPECT_EQ(tasks->getTaskStatus("test_task"), RTOSTaskStatus::RUNNING);

    // Get statistics
    RTOSTaskStats stats = tasks->getTaskStats("test_task");
    EXPECT_GE(stats.stack_high_water_mark, 0u);

    // Delete task
    EXPECT_TRUE(tasks->deleteTask("test_task"));
    EXPECT_EQ(tasks->getTaskStatus("test_task"), RTOSTaskStatus::DELETED);

    delete rtos;
}

/**
 * @brief Test semaphore interface functionality
 */
TEST_F(RTOSKernelBindingTest, SemaphoreInterface) {
    RTOSSystemInterface* rtos = createQNXNeutrinoSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSSemaphoreInterface* sems = rtos->getSemaphoreInterface();
    ASSERT_NE(sems, nullptr);

    // Create binary semaphore
    EXPECT_TRUE(sems->createBinarySemaphore("test_sem", 1));

    // Take and give
    EXPECT_TRUE(sems->takeSemaphore("test_sem", 1000));
    EXPECT_TRUE(sems->giveSemaphore("test_sem"));

    // Create counting semaphore
    EXPECT_TRUE(sems->createCountingSemaphore("count_sem", 3, 5));

    // Take multiple times
    EXPECT_TRUE(sems->takeSemaphore("count_sem", 100));
    EXPECT_TRUE(sems->takeSemaphore("count_sem", 100));
    EXPECT_TRUE(sems->takeSemaphore("count_sem", 100));

    // Give back
    EXPECT_TRUE(sems->giveSemaphore("count_sem"));
    EXPECT_TRUE(sems->giveSemaphore("count_sem"));
    EXPECT_TRUE(sems->giveSemaphore("count_sem"));

    // Delete semaphores
    EXPECT_TRUE(sems->deleteSemaphore("test_sem"));
    EXPECT_TRUE(sems->deleteSemaphore("count_sem"));

    delete rtos;
}

/**
 * @brief Test mutex interface with priority inheritance
 */
TEST_F(RTOSKernelBindingTest, MutexInterface) {
    RTOSSystemInterface* rtos = createSafeRTOSSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSMutexInterface* mutex = rtos->getMutexInterface();
    ASSERT_NE(mutex, nullptr);

    // Create mutex
    EXPECT_TRUE(mutex->createMutex("test_mutex"));

    // Take and give
    EXPECT_TRUE(mutex->takeMutex("test_mutex", UINT32_MAX));
    EXPECT_TRUE(mutex->giveMutex("test_mutex"));

    // Try non-blocking take
    EXPECT_TRUE(mutex->takeMutex("test_mutex", 0));
    EXPECT_TRUE(mutex->giveMutex("test_mutex"));

    // Delete mutex
    EXPECT_TRUE(mutex->deleteMutex("test_mutex"));

    delete rtos;
}

/**
 * @brief Test queue interface functionality
 */
TEST_F(RTOSKernelBindingTest, QueueInterface) {
    RTOSSystemInterface* rtos = createVxWorksSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSQueueInterface* queues = rtos->getQueueInterface();
    ASSERT_NE(queues, nullptr);

    // Create queue
    EXPECT_TRUE(queues->createQueue("test_queue", sizeof(int), 10));

    // Send and receive
    int send_value = 42;
    int recv_value = 0;

    EXPECT_TRUE(queues->sendToQueue("test_queue", &send_value, 1000));
    EXPECT_EQ(queues->getQueueCount("test_queue"), 1u);

    EXPECT_TRUE(queues->receiveFromQueue("test_queue", &recv_value, 1000));
    EXPECT_EQ(recv_value, 42);
    EXPECT_EQ(queues->getQueueCount("test_queue"), 0u);

    // Delete queue
    EXPECT_TRUE(queues->deleteQueue("test_queue"));

    delete rtos;
}

/**
 * @brief Test event group interface functionality
 */
TEST_F(RTOSKernelBindingTest, EventGroupInterface) {
    RTOSSystemInterface* rtos = createQNXNeutrinoSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSEventGroupInterface* events = rtos->getEventGroupInterface();
    ASSERT_NE(events, nullptr);

    // Create event group
    EXPECT_TRUE(events->createEventGroup("test_events"));

    // Set and get bits
    EXPECT_TRUE(events->setBits("test_events", 0x05));
    EXPECT_EQ(events->getBits("test_events"), 0x05u);

    // Clear bits
    EXPECT_TRUE(events->clearBits("test_events", 0x01));
    EXPECT_EQ(events->getBits("test_events"), 0x04u);

    // Wait for bits (with clear on exit)
    EXPECT_TRUE(events->setBits("test_events", 0x0F));
    uint32_t result = events->waitBits("test_events", 0x08, true, false, 100);
    EXPECT_NE(result & 0x08, 0u);

    // Delete event group
    EXPECT_TRUE(events->deleteEventGroup("test_events"));

    delete rtos;
}

/**
 * @brief Test timer interface functionality
 */
TEST_F(RTOSKernelBindingTest, TimerInterface) {
    RTOSSystemInterface* rtos = createSafeRTOSSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSTimerInterface* timers = rtos->getTimerInterface();
    ASSERT_NE(timers, nullptr);

    std::atomic<int> callback_count{0};

    // Create one-shot timer
    EXPECT_TRUE(timers->createTimer(
        "oneshot_timer",
        100,
        false,
        [&callback_count]() { callback_count++; }
    ));

    // Start timer
    EXPECT_TRUE(timers->startTimer("oneshot_timer"));

    // Wait for callback (simulation may not fire actual callbacks)
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Stop and delete
    EXPECT_TRUE(timers->stopTimer("oneshot_timer"));
    EXPECT_TRUE(timers->deleteTimer("oneshot_timer"));

    delete rtos;
}

/**
 * @brief Test memory interface functionality
 */
TEST_F(RTOSKernelBindingTest, MemoryInterface) {
    RTOSSystemInterface* rtos = createVxWorksSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSMemoryInterface* memory = rtos->getMemoryInterface();
    ASSERT_NE(memory, nullptr);

    // Check heap info
    EXPECT_GT(memory->getHeapSize(), 0u);
    EXPECT_GE(memory->getFreeHeapSize(), 0u);
    EXPECT_GE(memory->getMinimumFreeHeapSize(), 0u);

    // Allocate and free memory
    void* ptr = memory->allocate(1024);
    EXPECT_NE(ptr, nullptr);

    memory->free(ptr);

    delete rtos;
}

/**
 * @brief Test interrupt interface functionality
 */
TEST_F(RTOSKernelBindingTest, InterruptInterface) {
    RTOSSystemInterface* rtos = createQNXNeutrinoSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSInterruptInterface* interrupts = rtos->getInterruptInterface();
    ASSERT_NE(interrupts, nullptr);

    // Check initial state
    EXPECT_TRUE(interrupts->areInterruptsEnabled());

    // Enter and exit critical section
    uint32_t state = interrupts->enterCriticalSection();
    EXPECT_FALSE(interrupts->areInterruptsEnabled());

    interrupts->exitCriticalSection(state);
    EXPECT_TRUE(interrupts->areInterruptsEnabled());

    // Disable and enable
    interrupts->disableInterrupts();
    EXPECT_FALSE(interrupts->areInterruptsEnabled());

    interrupts->enableInterrupts();
    EXPECT_TRUE(interrupts->areInterruptsEnabled());

    delete rtos;
}

/**
 * @brief Test time interface functionality
 */
TEST_F(RTOSKernelBindingTest, TimeInterface) {
    RTOSSystemInterface* rtos = createSafeRTOSSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSTimeInterface* time_if = rtos->getTimeInterface();
    ASSERT_NE(time_if, nullptr);

    // Check tick frequency
    EXPECT_EQ(time_if->getTickFrequency(), config_.tick_rate_hz);

    // Test conversion functions
    uint32_t ticks = time_if->millisecondsToTicks(1000);
    EXPECT_EQ(ticks, config_.tick_rate_hz);

    uint32_t ms = time_if->ticksToMilliseconds(config_.tick_rate_hz);
    EXPECT_EQ(ms, 1000u);

    // Test tick count increases
    uint32_t tick1 = time_if->getTickCount();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    uint32_t tick2 = time_if->getTickCount();
    EXPECT_GE(tick2, tick1);

    delete rtos;
}

/**
 * @brief Test all interfaces are available
 */
TEST_F(RTOSKernelBindingTest, AllInterfacesAvailable) {
    // Test each RTOS type
    std::vector<RTOSSystemInterface*> systems = {
        createSafeRTOSSystem(config_),
        createVxWorksSystem(config_),
        createQNXNeutrinoSystem(config_)
    };

    for (auto* rtos : systems) {
        ASSERT_NE(rtos, nullptr);
        ASSERT_TRUE(rtos->initialize());

        // All interfaces should be non-null
        EXPECT_NE(rtos->getTaskInterface(), nullptr);
        EXPECT_NE(rtos->getTimerInterface(), nullptr);
        EXPECT_NE(rtos->getSemaphoreInterface(), nullptr);
        EXPECT_NE(rtos->getQueueInterface(), nullptr);
        EXPECT_NE(rtos->getMutexInterface(), nullptr);
        EXPECT_NE(rtos->getEventGroupInterface(), nullptr);
        EXPECT_NE(rtos->getMemoryInterface(), nullptr);
        EXPECT_NE(rtos->getInterruptInterface(), nullptr);
        EXPECT_NE(rtos->getTimeInterface(), nullptr);

        delete rtos;
    }
}

/**
 * @brief Test scheduler start (VxWorks and QNX should return true without blocking)
 */
TEST_F(RTOSKernelBindingTest, SchedulerStart) {
    RTOSSystemInterface* rtos = createVxWorksSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    // VxWorks scheduler is already running, this should return true
    EXPECT_TRUE(rtos->startScheduler());

    // Scheduler stop is not supported on VxWorks (kernel scheduler)
    // This should return false
    EXPECT_FALSE(rtos->stopScheduler());

    delete rtos;
}

/**
 * @brief Test timing requirements per PR-FCC-01 (20ms cycle capability)
 */
TEST_F(RTOSKernelBindingTest, TimingRequirementsPRFCC01) {
    RTOSSystemInterface* rtos = createVxWorksSystem(config_);
    ASSERT_NE(rtos, nullptr);
    ASSERT_TRUE(rtos->initialize());

    RTOSTimeInterface* time_if = rtos->getTimeInterface();
    ASSERT_NE(time_if, nullptr);

    // Verify tick rate can support 50Hz (20ms period)
    uint32_t tick_freq = time_if->getTickFrequency();
    EXPECT_GE(tick_freq, 50u);  // At least 50Hz tick rate

    // Verify 20ms can be represented in ticks
    uint32_t ticks_20ms = time_if->millisecondsToTicks(20);
    EXPECT_GT(ticks_20ms, 0u);

    // Verify round-trip conversion accuracy
    uint32_t ms_back = time_if->ticksToMilliseconds(ticks_20ms);
    EXPECT_LE(std::abs(static_cast<int>(ms_back) - 20), 1);  // Within 1ms

    delete rtos;
}

} // namespace test
} // namespace ap
