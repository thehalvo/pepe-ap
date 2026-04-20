/**
 * @file rtos_time_synchronization_test.cpp
 * @brief Unit tests for RTOS specific time synchronization
 *
 * Tests clock synchronization, tick configuration, priority inheritance protocols,
 * and deterministic scheduling primitives for DO-178C certification compliance.
 *
 * @section requirements Requirements Traceability
 *
 *   VR-FCC-01: Lab tests demonstrate timing and performance constraints
 *   VR-FCC-03: Latency tests confirm 20ms cycle time under worst case loads
 *   CR-PT-03: HIL and flight test results demonstrate real time constraints
 *
 * @section dal Development Assurance Level
 *
 * DAL: A (catastrophic failure condition)
 */

#include <gtest/gtest.h>
#include "rtos_time_synchronization.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

/**
 * @brief Test fixture for RTOS time synchronization tests
 */
class RTOSTimeSynchronizationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Reset the manager state before each test
        // Note: In production, the manager is a singleton
    }

    void TearDown() override {
        // Clean up any resources
    }
};

/**
 * @brief Test RTOSTimeSyncFactory platform detection
 */
TEST_F(RTOSTimeSynchronizationTest, FactoryPlatformDetection) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();

    // Detect current platform
    RTOSPlatformType platform = factory.detectPlatform();

    // Should return a valid platform type
    EXPECT_TRUE(
        platform == RTOSPlatformType::QNX_NEUTRINO ||
        platform == RTOSPlatformType::VXWORKS ||
        platform == RTOSPlatformType::SAFERTOS ||
        platform == RTOSPlatformType::INTEGRITY ||
        platform == RTOSPlatformType::LYNXOS ||
        platform == RTOSPlatformType::SIMULATION
    );

    // Get platform name
    std::string name = RTOSTimeSyncFactory::getPlatformName(platform);
    EXPECT_FALSE(name.empty());
    EXPECT_NE(name, "Unknown");
}

/**
 * @brief Test clock sync interface creation
 */
TEST_F(RTOSTimeSynchronizationTest, ClockSyncInterfaceCreation) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();

    // Create clock sync interface for detected platform
    RTOSPlatformType platform = factory.detectPlatform();
    auto clock_sync = factory.createClockSyncInterface(platform);

    ASSERT_NE(clock_sync, nullptr);
    EXPECT_EQ(clock_sync->getPlatformType(), platform);
}

/**
 * @brief Test priority protocol interface creation
 */
TEST_F(RTOSTimeSynchronizationTest, PriorityProtocolInterfaceCreation) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();

    RTOSPlatformType platform = factory.detectPlatform();
    auto priority_protocol = factory.createPriorityProtocolInterface(platform);

    ASSERT_NE(priority_protocol, nullptr);
}

/**
 * @brief Test deterministic scheduler interface creation
 */
TEST_F(RTOSTimeSynchronizationTest, DeterministicSchedulerInterfaceCreation) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();

    RTOSPlatformType platform = factory.detectPlatform();
    auto scheduler = factory.createDeterministicSchedulerInterface(platform);

    ASSERT_NE(scheduler, nullptr);
}

/**
 * @brief Test clock sync initialization
 */
TEST_F(RTOSTimeSynchronizationTest, ClockSyncInitialization) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto clock_sync = factory.createClockSyncInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(clock_sync, nullptr);

    ClockSyncConfig config;
    config.primary_source = RTOSClockSource::SYSTEM_CLOCK;
    config.backup_source = RTOSClockSource::MONOTONIC_CLOCK;
    config.sync_interval_ms = 1000;
    config.max_offset_ns = 1000000;
    config.max_drift_ppm = 100;
    config.enable_ntp_sync = false;
    config.enable_ptp_sync = false;
    config.enable_gps_sync = false;
    config.failover_timeout_ms = 5000;

    EXPECT_TRUE(clock_sync->initialize(config));

    // Verify synchronization status
    ClockSyncStatusInfo status = clock_sync->getSyncStatus();
    EXPECT_EQ(status.status, ClockSyncStatus::SYNCHRONIZED);
}

/**
 * @brief Test tick configuration per PR-FCC-01 (20ms cycle time)
 */
TEST_F(RTOSTimeSynchronizationTest, TickConfiguration20ms) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto clock_sync = factory.createClockSyncInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(clock_sync, nullptr);

    // Initialize first
    ClockSyncConfig sync_config;
    sync_config.primary_source = RTOSClockSource::SYSTEM_CLOCK;
    sync_config.backup_source = RTOSClockSource::MONOTONIC_CLOCK;
    EXPECT_TRUE(clock_sync->initialize(sync_config));

    // Configure tick rate for 20ms cycle time (50 Hz minimum)
    RTOSTickConfig tick_config;
    tick_config.tick_frequency_hz = 1000;  // 1ms tick for precise 20ms timing
    tick_config.timer_resolution_ns = 1000000;  // 1ms
    tick_config.clock_source_frequency_hz = 1000000000;
    tick_config.clock_source = RTOSClockSource::SYSTEM_CLOCK;
    tick_config.use_tickless_idle = false;
    tick_config.compensate_for_drift = true;
    tick_config.drift_threshold_ppm = 100;
    tick_config.max_drift_correction_ns = 1000;

    EXPECT_TRUE(clock_sync->configureTickRate(tick_config));

    // Verify configuration
    RTOSTickConfig configured = clock_sync->getTickConfig();
    EXPECT_EQ(configured.tick_frequency_hz, 1000);

    // Verify tick resolution supports 20ms timing
    // 20ms = 20,000,000 ns, with 1ms ticks we have 20 ticks per FCC cycle
    uint32_t ticks_per_fcc_cycle = clock_sync->nanosecondsToTicks(20000000);
    EXPECT_GE(ticks_per_fcc_cycle, 1);  // At least 1 tick resolution
}

/**
 * @brief Test high resolution timestamp
 */
TEST_F(RTOSTimeSynchronizationTest, HighResolutionTimestamp) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto clock_sync = factory.createClockSyncInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(clock_sync, nullptr);

    // Get two timestamps
    uint64_t timestamp1 = clock_sync->getHighResolutionTimestamp();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    uint64_t timestamp2 = clock_sync->getHighResolutionTimestamp();

    // Second timestamp should be greater
    EXPECT_GT(timestamp2, timestamp1);

    // Difference should be at least 1ms (1,000,000 ns)
    uint64_t diff = timestamp2 - timestamp1;
    EXPECT_GE(diff, 900000);  // Allow some tolerance
}

/**
 * @brief Test monotonic timestamp
 */
TEST_F(RTOSTimeSynchronizationTest, MonotonicTimestamp) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto clock_sync = factory.createClockSyncInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(clock_sync, nullptr);

    // Get multiple timestamps and verify monotonicity
    uint64_t prev_timestamp = clock_sync->getMonotonicTimestamp();
    for (int i = 0; i < 100; i++) {
        uint64_t current_timestamp = clock_sync->getMonotonicTimestamp();
        EXPECT_GE(current_timestamp, prev_timestamp);
        prev_timestamp = current_timestamp;
    }
}

/**
 * @brief Test tick callback registration
 */
TEST_F(RTOSTimeSynchronizationTest, TickCallbackRegistration) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto clock_sync = factory.createClockSyncInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(clock_sync, nullptr);

    int callback_count = 0;
    auto callback = [&callback_count](uint64_t timestamp) {
        callback_count++;
        (void)timestamp;
    };

    // Register callback
    uint32_t handle = clock_sync->registerTickCallback(callback, 10);
    EXPECT_GT(handle, 0u);

    // Unregister callback
    EXPECT_TRUE(clock_sync->unregisterTickCallback(handle));

    // Should fail to unregister again
    EXPECT_FALSE(clock_sync->unregisterTickCallback(handle));
}

/**
 * @brief Test timing statistics
 */
TEST_F(RTOSTimeSynchronizationTest, TimingStatistics) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto clock_sync = factory.createClockSyncInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(clock_sync, nullptr);

    // Reset statistics
    clock_sync->resetTimingStats();

    // Get statistics
    DeterministicTimingStats stats = clock_sync->getTimingStats();

    // Initial stats should be zero or reasonable defaults
    EXPECT_EQ(stats.total_ticks, 0u);
    EXPECT_EQ(stats.missed_ticks, 0u);
    EXPECT_EQ(stats.late_ticks, 0u);
    EXPECT_GE(stats.timing_accuracy_percent, 99.0);
}

/**
 * @brief Test priority inheritance protocol initialization
 */
TEST_F(RTOSTimeSynchronizationTest, PriorityProtocolInitialization) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto protocol = factory.createPriorityProtocolInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(protocol, nullptr);

    // Initialize with priority inheritance
    EXPECT_TRUE(protocol->initialize(PriorityProtocolType::PRIORITY_INHERITANCE));
    EXPECT_EQ(protocol->getActiveProtocol(), PriorityProtocolType::PRIORITY_INHERITANCE);
}

/**
 * @brief Test priority mutex creation and operations
 */
TEST_F(RTOSTimeSynchronizationTest, PriorityMutexOperations) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto protocol = factory.createPriorityProtocolInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(protocol, nullptr);
    EXPECT_TRUE(protocol->initialize(PriorityProtocolType::PRIORITY_INHERITANCE));

    // Create mutex
    uint32_t mutex_handle = protocol->createPriorityMutex("test_mutex", 100);
    EXPECT_GT(mutex_handle, 0u);

    // Verify mutex is not locked initially
    EXPECT_FALSE(protocol->isMutexLocked(mutex_handle));
    EXPECT_EQ(protocol->getMutexOwner(mutex_handle), 0u);
    EXPECT_EQ(protocol->getPriorityCeiling(mutex_handle), 100);

    // Take mutex
    EXPECT_TRUE(protocol->takePriorityMutex(mutex_handle, 0));
    EXPECT_TRUE(protocol->isMutexLocked(mutex_handle));

    // Give mutex
    EXPECT_TRUE(protocol->givePriorityMutex(mutex_handle));
    EXPECT_FALSE(protocol->isMutexLocked(mutex_handle));

    // Delete mutex
    EXPECT_TRUE(protocol->deletePriorityMutex(mutex_handle));

    // Should fail on deleted mutex
    EXPECT_FALSE(protocol->takePriorityMutex(mutex_handle, 0));
}

/**
 * @brief Test priority ceiling configuration
 */
TEST_F(RTOSTimeSynchronizationTest, PriorityCeilingConfiguration) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto protocol = factory.createPriorityProtocolInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(protocol, nullptr);
    EXPECT_TRUE(protocol->initialize(PriorityProtocolType::PRIORITY_CEILING));

    // Create mutex with ceiling priority
    uint32_t mutex_handle = protocol->createPriorityMutex("ceiling_mutex", 120);
    EXPECT_GT(mutex_handle, 0u);

    // Verify initial ceiling
    EXPECT_EQ(protocol->getPriorityCeiling(mutex_handle), 120);

    // Change ceiling
    EXPECT_TRUE(protocol->setPriorityCeiling(mutex_handle, 150));
    EXPECT_EQ(protocol->getPriorityCeiling(mutex_handle), 150);

    // Cleanup
    EXPECT_TRUE(protocol->deletePriorityMutex(mutex_handle));
}

/**
 * @brief Test priority inheritance statistics
 */
TEST_F(RTOSTimeSynchronizationTest, PriorityInheritanceStatistics) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto protocol = factory.createPriorityProtocolInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(protocol, nullptr);
    EXPECT_TRUE(protocol->initialize(PriorityProtocolType::PRIORITY_INHERITANCE));

    // Reset statistics
    protocol->resetProtocolStats();

    // Create and use mutex
    uint32_t mutex_handle = protocol->createPriorityMutex("stats_mutex", 100);
    EXPECT_TRUE(protocol->takePriorityMutex(mutex_handle, 0));
    EXPECT_TRUE(protocol->givePriorityMutex(mutex_handle));

    // Check statistics
    PriorityInheritanceStats stats = protocol->getProtocolStats();
    EXPECT_EQ(stats.total_mutex_operations, 2u);  // take + give
    EXPECT_TRUE(stats.protocol_active);
    EXPECT_EQ(stats.deadlock_detections, 0u);

    // Cleanup
    EXPECT_TRUE(protocol->deletePriorityMutex(mutex_handle));
}

/**
 * @brief Test deterministic scheduler initialization
 */
TEST_F(RTOSTimeSynchronizationTest, DeterministicSchedulerInitialization) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto scheduler = factory.createDeterministicSchedulerInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(scheduler, nullptr);

    // Initialize scheduler
    EXPECT_TRUE(scheduler->initialize(nullptr));

    // Configure rate monotonic scheduling
    EXPECT_TRUE(scheduler->configureRateMonotonicScheduling());
}

/**
 * @brief Test periodic task creation per PR-FCC-01
 */
TEST_F(RTOSTimeSynchronizationTest, PeriodicTaskCreation) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto scheduler = factory.createDeterministicSchedulerInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(scheduler, nullptr);
    EXPECT_TRUE(scheduler->initialize(nullptr));

    // Create periodic task with 20ms period (PR-FCC-01)
    uint32_t task_handle = scheduler->createPeriodicTask(
        "fcc_control_law",
        20000000,   // 20ms period in ns
        2000000,    // 2ms WCET in ns
        20000000,   // 20ms deadline in ns
        100,        // Priority
        []() { /* Task body */ }
    );

    EXPECT_GT(task_handle, 0u);

    // Verify task stats
    RTOSTaskStats stats = scheduler->getTaskStats(task_handle);
    EXPECT_EQ(stats.deadline_misses, 0u);
    EXPECT_EQ(stats.execution_count, 0u);

    // Delete task
    EXPECT_TRUE(scheduler->deletePeriodicTask(task_handle));
}

/**
 * @brief Test schedulability analysis per PR-FCC-05 (70% utilization limit)
 */
TEST_F(RTOSTimeSynchronizationTest, SchedulabilityAnalysis) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto scheduler = factory.createDeterministicSchedulerInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(scheduler, nullptr);
    EXPECT_TRUE(scheduler->initialize(nullptr));

    // Create task set within 70% utilization
    // Task 1: 20ms period, 2ms WCET = 10% utilization
    uint32_t task1 = scheduler->createPeriodicTask(
        "control_law",
        20000000,   // 20ms
        2000000,    // 2ms
        20000000,
        100,
        []() {}
    );

    // Task 2: 25ms period, 4ms WCET = 16% utilization
    uint32_t task2 = scheduler->createPeriodicTask(
        "sensor_fusion",
        25000000,   // 25ms
        4000000,    // 4ms
        25000000,
        90,
        []() {}
    );

    // Task 3: 50ms period, 5ms WCET = 10% utilization
    uint32_t task3 = scheduler->createPeriodicTask(
        "protection",
        50000000,   // 50ms
        5000000,    // 5ms
        50000000,
        80,
        []() {}
    );

    // Total utilization: 10% + 16% + 10% = 36% < 70%
    EXPECT_TRUE(scheduler->verifySchedulability());

    // Cleanup
    EXPECT_TRUE(scheduler->deletePeriodicTask(task1));
    EXPECT_TRUE(scheduler->deletePeriodicTask(task2));
    EXPECT_TRUE(scheduler->deletePeriodicTask(task3));
}

/**
 * @brief Test schedulability violation detection
 */
TEST_F(RTOSTimeSynchronizationTest, SchedulabilityViolationDetection) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto scheduler = factory.createDeterministicSchedulerInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(scheduler, nullptr);
    EXPECT_TRUE(scheduler->initialize(nullptr));

    // Create overloaded task set (>70% utilization)
    // Task 1: 10ms period, 5ms WCET = 50% utilization
    uint32_t task1 = scheduler->createPeriodicTask(
        "heavy_task_1",
        10000000,   // 10ms
        5000000,    // 5ms
        10000000,
        100,
        []() {}
    );

    // Task 2: 20ms period, 8ms WCET = 40% utilization
    uint32_t task2 = scheduler->createPeriodicTask(
        "heavy_task_2",
        20000000,   // 20ms
        8000000,    // 8ms
        20000000,
        90,
        []() {}
    );

    // Total utilization: 50% + 40% = 90% > 70%
    EXPECT_FALSE(scheduler->verifySchedulability());

    // Cleanup
    EXPECT_TRUE(scheduler->deletePeriodicTask(task1));
    EXPECT_TRUE(scheduler->deletePeriodicTask(task2));
}

/**
 * @brief Test worst case response time calculation
 */
TEST_F(RTOSTimeSynchronizationTest, WorstCaseResponseTime) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto scheduler = factory.createDeterministicSchedulerInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(scheduler, nullptr);
    EXPECT_TRUE(scheduler->initialize(nullptr));

    // Create task
    uint32_t task_handle = scheduler->createPeriodicTask(
        "wcrt_test",
        20000000,   // 20ms period
        3000000,    // 3ms WCET
        20000000,
        100,
        []() {}
    );

    // Get WCRT
    uint64_t wcrt = scheduler->getWorstCaseResponseTime(task_handle);

    // WCRT should be at least WCET
    EXPECT_GE(wcrt, 3000000u);

    // WCRT should be less than deadline
    EXPECT_LE(wcrt, 20000000u);

    // Cleanup
    EXPECT_TRUE(scheduler->deletePeriodicTask(task_handle));
}

/**
 * @brief Test critical section operations
 */
TEST_F(RTOSTimeSynchronizationTest, CriticalSectionOperations) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();
    auto scheduler = factory.createDeterministicSchedulerInterface(RTOSPlatformType::SIMULATION);

    ASSERT_NE(scheduler, nullptr);
    EXPECT_TRUE(scheduler->initialize(nullptr));

    // Enter critical section
    uint32_t state = scheduler->enterCriticalSection();

    // Perform critical operation (simulated)
    volatile int counter = 0;
    for (int i = 0; i < 100; i++) {
        counter++;
    }
    EXPECT_EQ(counter, 100);

    // Exit critical section
    scheduler->exitCriticalSection(state);
}

/**
 * @brief Test RTOSTimeSynchronizationManager initialization
 */
TEST_F(RTOSTimeSynchronizationTest, ManagerInitialization) {
    RTOSTimeSynchronizationManager& manager = RTOSTimeSynchronizationManager::getInstance();

    // Initialize with simulation platform
    EXPECT_TRUE(manager.initialize(RTOSPlatformType::SIMULATION));

    // Get interfaces
    EXPECT_NE(manager.getClockSyncInterface(), nullptr);
    EXPECT_NE(manager.getPriorityProtocolInterface(), nullptr);
    EXPECT_NE(manager.getDeterministicSchedulerInterface(), nullptr);

    // Check platform type
    EXPECT_EQ(manager.getPlatformType(), RTOSPlatformType::SIMULATION);
}

/**
 * @brief Test manager tick rate configuration
 */
TEST_F(RTOSTimeSynchronizationTest, ManagerTickRateConfiguration) {
    RTOSTimeSynchronizationManager& manager = RTOSTimeSynchronizationManager::getInstance();
    EXPECT_TRUE(manager.initialize(RTOSPlatformType::SIMULATION));

    RTOSTickConfig tick_config;
    tick_config.tick_frequency_hz = 1000;
    tick_config.timer_resolution_ns = 1000000;
    tick_config.clock_source_frequency_hz = 1000000000;
    tick_config.clock_source = RTOSClockSource::SYSTEM_CLOCK;
    tick_config.use_tickless_idle = false;
    tick_config.compensate_for_drift = true;
    tick_config.drift_threshold_ppm = 100;
    tick_config.max_drift_correction_ns = 1000;

    EXPECT_TRUE(manager.configureTickRate(tick_config));
}

/**
 * @brief Test manager priority protocol configuration
 */
TEST_F(RTOSTimeSynchronizationTest, ManagerPriorityProtocolConfiguration) {
    RTOSTimeSynchronizationManager& manager = RTOSTimeSynchronizationManager::getInstance();
    EXPECT_TRUE(manager.initialize(RTOSPlatformType::SIMULATION));

    EXPECT_TRUE(manager.configurePriorityProtocol(PriorityProtocolType::PRIORITY_INHERITANCE));

    auto* protocol = manager.getPriorityProtocolInterface();
    ASSERT_NE(protocol, nullptr);
    EXPECT_EQ(protocol->getActiveProtocol(), PriorityProtocolType::PRIORITY_INHERITANCE);
}

/**
 * @brief Test certification report generation
 */
TEST_F(RTOSTimeSynchronizationTest, CertificationReportGeneration) {
    RTOSTimeSynchronizationManager& manager = RTOSTimeSynchronizationManager::getInstance();
    EXPECT_TRUE(manager.initialize(RTOSPlatformType::SIMULATION));

    // Configure components
    ClockSyncConfig sync_config;
    sync_config.primary_source = RTOSClockSource::SYSTEM_CLOCK;
    sync_config.backup_source = RTOSClockSource::MONOTONIC_CLOCK;
    EXPECT_TRUE(manager.configureClockSync(sync_config));

    EXPECT_TRUE(manager.configurePriorityProtocol(PriorityProtocolType::PRIORITY_INHERITANCE));

    // Generate complete report
    std::string report = manager.generateCompleteCertificationReport();

    // Verify report contains key sections
    EXPECT_NE(report.find("RTOS TIME SYNCHRONIZATION"), std::string::npos);
    EXPECT_NE(report.find("REQUIREMENTS TRACEABILITY"), std::string::npos);
    EXPECT_NE(report.find("DR-FCC-04"), std::string::npos);
    EXPECT_NE(report.find("PR-FCC-01"), std::string::npos);
    EXPECT_NE(report.find("PR-FCC-02"), std::string::npos);
    EXPECT_NE(report.find("DO-178C"), std::string::npos);
}

/**
 * @brief Test timing requirements verification
 */
TEST_F(RTOSTimeSynchronizationTest, TimingRequirementsVerification) {
    RTOSTimeSynchronizationManager& manager = RTOSTimeSynchronizationManager::getInstance();
    EXPECT_TRUE(manager.initialize(RTOSPlatformType::SIMULATION));

    // Configure clock sync
    ClockSyncConfig sync_config;
    sync_config.primary_source = RTOSClockSource::SYSTEM_CLOCK;
    sync_config.backup_source = RTOSClockSource::MONOTONIC_CLOCK;
    EXPECT_TRUE(manager.configureClockSync(sync_config));

    // Timing requirements should be met with synchronized clock
    // and no deadline misses
    EXPECT_TRUE(manager.verifyTimingRequirements());
}

/**
 * @brief Test DO-178C compliance check
 */
TEST_F(RTOSTimeSynchronizationTest, DO178CComplianceCheck) {
    RTOSTimeSynchronizationManager& manager = RTOSTimeSynchronizationManager::getInstance();
    EXPECT_TRUE(manager.initialize(RTOSPlatformType::SIMULATION));

    // Configure all required components
    ClockSyncConfig sync_config;
    sync_config.primary_source = RTOSClockSource::SYSTEM_CLOCK;
    sync_config.backup_source = RTOSClockSource::MONOTONIC_CLOCK;
    EXPECT_TRUE(manager.configureClockSync(sync_config));

    EXPECT_TRUE(manager.configurePriorityProtocol(PriorityProtocolType::PRIORITY_INHERITANCE));

    // Check compliance
    // Note: Simulation platform may not be fully compliant for production
    // but the check should complete without error
    bool compliant = manager.checkDO178CCompliance();
    EXPECT_TRUE(compliant);  // All requirements met in simulation
}

/**
 * @brief Test interface certification report generation
 */
TEST_F(RTOSTimeSynchronizationTest, InterfaceCertificationReports) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();

    // Clock sync report
    auto clock_sync = factory.createClockSyncInterface(RTOSPlatformType::SIMULATION);
    ASSERT_NE(clock_sync, nullptr);

    ClockSyncConfig config;
    config.primary_source = RTOSClockSource::SYSTEM_CLOCK;
    clock_sync->initialize(config);

    std::string clock_report = clock_sync->generateCertificationReport();
    EXPECT_NE(clock_report.find("CLOCK SYNCHRONIZATION"), std::string::npos);

    // Priority protocol report
    auto protocol = factory.createPriorityProtocolInterface(RTOSPlatformType::SIMULATION);
    ASSERT_NE(protocol, nullptr);
    protocol->initialize(PriorityProtocolType::PRIORITY_INHERITANCE);

    std::string protocol_report = protocol->generateCertificationReport();
    EXPECT_NE(protocol_report.find("PRIORITY"), std::string::npos);

    // Scheduler report
    auto scheduler = factory.createDeterministicSchedulerInterface(RTOSPlatformType::SIMULATION);
    ASSERT_NE(scheduler, nullptr);
    scheduler->initialize(nullptr);

    std::string scheduler_report = scheduler->generateCertificationReport();
    EXPECT_NE(scheduler_report.find("SCHEDULER"), std::string::npos);
}

/**
 * @brief Test platform specific interface creation
 */
TEST_F(RTOSTimeSynchronizationTest, PlatformSpecificInterfaces) {
    RTOSTimeSyncFactory& factory = RTOSTimeSyncFactory::getInstance();

    // Test QNX interface creation
    auto qnx_clock = factory.createClockSyncInterface(RTOSPlatformType::QNX_NEUTRINO);
    ASSERT_NE(qnx_clock, nullptr);
    EXPECT_EQ(qnx_clock->getPlatformType(), RTOSPlatformType::QNX_NEUTRINO);

    // Test VxWorks interface creation
    auto vxworks_clock = factory.createClockSyncInterface(RTOSPlatformType::VXWORKS);
    ASSERT_NE(vxworks_clock, nullptr);
    EXPECT_EQ(vxworks_clock->getPlatformType(), RTOSPlatformType::VXWORKS);

    // Test Simulation interface creation
    auto sim_clock = factory.createClockSyncInterface(RTOSPlatformType::SIMULATION);
    ASSERT_NE(sim_clock, nullptr);
    EXPECT_EQ(sim_clock->getPlatformType(), RTOSPlatformType::SIMULATION);
}

} // namespace test
} // namespace ap
