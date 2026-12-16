#include <gtest/gtest.h>

#include "advanced_fault_handling/arinc653_health_monitor.h"
#include "flight_control_computer.h"

#include <map>

namespace {

autopilot::arinc653::HealthMonitoringConfig testHealthMonitorConfig() {
    autopilot::arinc653::HealthMonitoringConfig config;
    config.enable_automatic_recovery = false;
    return config;
}

void reportPartitionFailure(
    autopilot::arinc653::ActiveHealthMonitor& health_monitor,
    autopilot::arinc653::PartitionId partition_id) {
    health_monitor.reportError(
        autopilot::arinc653::HealthErrorLevel::PARTITION,
        autopilot::arinc653::HealthErrorCode::DEADLINE_MISS,
        partition_id,
        0,
        "Partition health failure");
}

}

TEST(ARINC653FCCSafeStateIntegrationTest, PartitionFailuresEnterFCCSafeState) {
    RecordProperty("requirements", "SR-FCC-01 SR-FCC-09");
    autopilot::arinc653::ActiveHealthMonitor health_monitor(nullptr);
    ASSERT_TRUE(health_monitor.initialize(testHealthMonitorConfig()));

    ap::FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), ap::StatusCode::SUCCESS);

    EXPECT_EQ(
        fcc.connectARINC653HealthMonitor(
            health_monitor, {{0, 0}, {1, 1}, {2, 2}}),
        ap::StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(fcc.isARINC653HealthMonitorConnected());

    ASSERT_EQ(
        fcc.connectARINC653HealthMonitor(health_monitor, {{0, 0}, {1, 1}}),
        ap::StatusCode::SUCCESS);
    EXPECT_TRUE(fcc.isARINC653HealthMonitorConnected());

    EXPECT_EQ(
        fcc.connectARINC653HealthMonitor(
            health_monitor, {{0, 0}, {1, 1}, {2, 2}}),
        ap::StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_TRUE(fcc.isARINC653HealthMonitorConnected());

    reportPartitionFailure(health_monitor, 2);
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_EQ(fcc.getSafeStateMonitor()->getFailedChannelCount(), 0);

    reportPartitionFailure(health_monitor, 0);
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_EQ(fcc.getSafeStateMonitor()->getFailedChannelCount(), 1);

    reportPartitionFailure(health_monitor, 1);
    EXPECT_TRUE(fcc.isInSafeState());
    EXPECT_EQ(
        fcc.getSafeStateEntryCondition(),
        ap::SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
    EXPECT_EQ(fcc.getSafeStateMonitor()->getFailedChannelCount(), 2);

    fcc.disconnectARINC653HealthMonitor();
    EXPECT_FALSE(fcc.isARINC653HealthMonitorConnected());
    EXPECT_EQ(fcc.getSafeStateMonitor()->getFailedChannelCount(), 0);
}

TEST(ARINC653FCCSafeStateIntegrationTest, ModulePowerFailureEntersPowerSafeState) {
    autopilot::arinc653::ActiveHealthMonitor health_monitor(nullptr);
    ASSERT_TRUE(health_monitor.initialize(testHealthMonitorConfig()));

    ap::FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), ap::StatusCode::SUCCESS);
    ASSERT_EQ(
        fcc.connectARINC653HealthMonitor(health_monitor, {{0, 0}}),
        ap::StatusCode::SUCCESS);

    health_monitor.reportError(
        autopilot::arinc653::HealthErrorLevel::MODULE,
        autopilot::arinc653::HealthErrorCode::POWER_FAILURE,
        0,
        0,
        "FCC module power failure");

    EXPECT_TRUE(fcc.isInSafeState());
    EXPECT_EQ(
        fcc.getSafeStateEntryCondition(),
        ap::SafeStateEntryCondition::POWER_CRITICAL_FAILURE);
    EXPECT_EQ(fcc.getSafeStateMonitor()->getFailedChannelCount(), 2);
}

TEST(ARINC653HealthMonitorCallbackTest, RetainsAndRemovesIndividualCallbacks) {
    autopilot::arinc653::ActiveHealthMonitor health_monitor(nullptr);
    ASSERT_TRUE(health_monitor.initialize(testHealthMonitorConfig()));

    int first_partition_callback_count = 0;
    int second_partition_callback_count = 0;
    int module_callback_count = 0;

    const auto first_callback_id = health_monitor.registerPartitionHealthCallback(
        4,
        [&first_partition_callback_count](autopilot::arinc653::PartitionId,
                                           autopilot::arinc653::HealthErrorCode,
                                           const std::string&) {
            ++first_partition_callback_count;
        });
    const auto second_callback_id = health_monitor.registerPartitionHealthCallback(
        4,
        [&second_partition_callback_count](autopilot::arinc653::PartitionId,
                                            autopilot::arinc653::HealthErrorCode,
                                            const std::string&) {
            ++second_partition_callback_count;
        });
    const auto module_callback_id = health_monitor.registerModuleLevelCallback(
        [&module_callback_count](autopilot::arinc653::HealthErrorCode,
                                 const std::string&) {
            ++module_callback_count;
        });

    health_monitor.reportError(
        autopilot::arinc653::HealthErrorLevel::PARTITION,
        autopilot::arinc653::HealthErrorCode::APPLICATION_ERROR,
        4,
        0,
        "Partition application error");
    EXPECT_EQ(first_partition_callback_count, 1);
    EXPECT_EQ(second_partition_callback_count, 1);
    EXPECT_EQ(module_callback_count, 0);

    ASSERT_TRUE(health_monitor.unregisterPartitionHealthCallback(4, first_callback_id));
    health_monitor.reportError(
        autopilot::arinc653::HealthErrorLevel::PARTITION,
        autopilot::arinc653::HealthErrorCode::NUMERIC_ERROR,
        4,
        0,
        "Partition numeric error");
    EXPECT_EQ(first_partition_callback_count, 1);
    EXPECT_EQ(second_partition_callback_count, 2);

    health_monitor.reportError(
        autopilot::arinc653::HealthErrorLevel::MODULE,
        autopilot::arinc653::HealthErrorCode::HARDWARE_FAULT,
        0,
        0,
        "Module hardware failure");
    EXPECT_EQ(module_callback_count, 1);
    EXPECT_EQ(second_partition_callback_count, 2);

    ASSERT_TRUE(health_monitor.unregisterPartitionHealthCallback(4, second_callback_id));
    ASSERT_TRUE(health_monitor.unregisterModuleLevelCallback(module_callback_id));
    EXPECT_FALSE(health_monitor.unregisterPartitionHealthCallback(4, second_callback_id));
    EXPECT_FALSE(health_monitor.unregisterModuleLevelCallback(module_callback_id));
}
