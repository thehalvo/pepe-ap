#include <gtest/gtest.h>

#include "application_runtime_configuration.h"
#include "arinc_429_interface.h"
#include "flight_control_computer.h"

#include <cstdlib>
#include <optional>
#include <stdexcept>

using namespace ap;

namespace {

class ScopedEnvironmentValue {
public:
    explicit ScopedEnvironmentValue(const char* name)
        : name_(name) {
        if (const char* value = std::getenv(name)) previous_ = value;
        unsetenv(name);
    }

    ~ScopedEnvironmentValue() {
        if (previous_) {
            setenv(name_.c_str(), previous_->c_str(), 1);
        } else {
            unsetenv(name_.c_str());
        }
    }

private:
    std::string name_;
    std::optional<std::string> previous_;
};

}

TEST(ApplicationRuntimeConfigurationTest, ProductionEnablesPartitioningByDefault) {
    ScopedEnvironmentValue hardware_mode("AP_HARDWARE_MODE");
    ScopedEnvironmentValue partition_mode("AP_ARINC653_MODE");
    setenv("AP_HARDWARE_MODE", "production", 1);

    const auto config = ApplicationRuntimeConfiguration::fromEnvironment(
        AircraftConfiguration{});

    EXPECT_TRUE(config.enable_arinc653_partitioning);
    EXPECT_TRUE(config.arinc653_mode_setting_valid);
}

TEST(ApplicationRuntimeConfigurationTest, ExplicitSimulationPartitionSettingIsPreserved) {
    ScopedEnvironmentValue hardware_mode("AP_HARDWARE_MODE");
    ScopedEnvironmentValue partition_mode("AP_ARINC653_MODE");
    setenv("AP_HARDWARE_MODE", "simulation", 1);
    setenv("AP_ARINC653_MODE", "disabled", 1);

    const auto config = ApplicationRuntimeConfiguration::fromEnvironment(
        AircraftConfiguration{});

    EXPECT_FALSE(config.enable_arinc653_partitioning);
    EXPECT_TRUE(config.arinc653_mode_setting_valid);
    std::string error;
    EXPECT_TRUE(config.validate(error)) << error;
}

TEST(LogicalPartitionManagerTest, ExecutionFaultIsolatesPartitionFromLaterWork) {
    LogicalPartitionManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    const auto partition = LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL;
    const auto evidence = manager.generateCertificationEvidence();
    EXPECT_EQ(evidence.at("memory_protection_enabled"), "false");

    const auto result = manager.executeInPartition(
        partition, PartitionPrivilege::CRITICAL_CONTROL,
        []() -> StatusCode { throw std::runtime_error("injected execution fault"); });

    EXPECT_EQ(result, StatusCode::ERROR_GENERAL);
    EXPECT_FALSE(manager.monitorPartitionHealth(partition).is_responsive);
    EXPECT_FALSE(manager.monitorPartitionHealth(partition).memory_usage_measured);

    bool later_work_ran = false;
    EXPECT_EQ(manager.executeInPartition(
                  partition, PartitionPrivilege::CRITICAL_CONTROL,
                  [&later_work_ran] {
                      later_work_ran = true;
                      return StatusCode::OK;
                  }),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_FALSE(later_work_ran);
}

TEST(ApplicationRuntimeConfigurationTest, ProductionRejectsMissingPhysicalHardware) {
    AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config(aircraft);
    config.primary_sensor_bus = "sensor_primary";
    config.secondary_sensor_bus = "sensor_secondary";
    config.fms_bus = "fms_bus";
    config.display_status_bus = "display_status";

    std::string error;
    EXPECT_FALSE(config.validate(error));
    EXPECT_NE(error.find("physical ARINC 429 transceivers"), std::string::npos);
}

TEST(ApplicationRuntimeConfigurationTest, ProductionAcceptsDistinctConfiguredDevices) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config(aircraft);
    config.enable_arinc653_partitioning = true;
    config.primary_sensor_bus = "hi3593:0x40000000";
    config.secondary_sensor_bus = "hi3598:0x40001000";
    config.fms_bus = "bu65170:0x40003000";
    config.display_status_bus = "bu65170:0x40002000";
    config.primary_aoa_sensor_id = "AOA_LEFT";
    config.secondary_aoa_sensor_id = "AOA_RIGHT";
    config.afdx_device = "/dev/alta0";

    std::string error;
    EXPECT_TRUE(config.validate(error)) << error;
    config.secondary_sensor_timestamp = SensorTimestampMode::STEADY_US32;
    EXPECT_TRUE(config.validate(error)) << error;
    config.primary_sensor_timestamp = SensorTimestampMode::STEADY_US32;
    EXPECT_FALSE(config.validate(error));
    config.primary_sensor_bus = "bu65170:0x40000000";
    EXPECT_TRUE(config.validate(error)) << error;
    config.secondary_sensor_timestamp = SensorTimestampMode::INVALID;
    EXPECT_FALSE(config.validate(error));
}

TEST(ApplicationRuntimeConfigurationTest, ParsesSensorTimestampModesIndependently) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    ScopedEnvironmentValue primary("AP_SENSOR_ARINC429_PRIMARY_TIMESTAMP");
    ScopedEnvironmentValue secondary("AP_SENSOR_ARINC429_SECONDARY_TIMESTAMP");
    const AircraftConfiguration aircraft;
    auto config = ApplicationRuntimeConfiguration::fromEnvironment(aircraft);
    EXPECT_EQ(config.primary_sensor_timestamp, SensorTimestampMode::FIFO_BOUND);
    EXPECT_EQ(config.secondary_sensor_timestamp, SensorTimestampMode::FIFO_BOUND);

    ASSERT_EQ(setenv("AP_SENSOR_ARINC429_SECONDARY_TIMESTAMP", "STEADY_US32", 1), 0);
    config = ApplicationRuntimeConfiguration::fromEnvironment(aircraft);
    EXPECT_EQ(config.primary_sensor_timestamp, SensorTimestampMode::FIFO_BOUND);
    EXPECT_EQ(config.secondary_sensor_timestamp, SensorTimestampMode::STEADY_US32);
    for (const char* value : {"", "unknown"}) {
        ASSERT_EQ(setenv("AP_SENSOR_ARINC429_PRIMARY_TIMESTAMP", value, 1), 0);
        config = ApplicationRuntimeConfiguration::fromEnvironment(aircraft);
        EXPECT_EQ(config.primary_sensor_timestamp, SensorTimestampMode::INVALID);
    }
}

TEST(ApplicationRuntimeConfigurationTest, ProductionRejectsExplicitPartitioningOptOut) {
    AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config(aircraft);
    config.primary_sensor_bus = "hi3593:0x40000000";
    config.secondary_sensor_bus = "hi3598:0x40001000";
    config.fms_bus = "bu65170:0x40003000";
    config.display_status_bus = "bu65170:0x40002000";
    config.primary_aoa_sensor_id = "AOA_LEFT";
    config.secondary_aoa_sensor_id = "AOA_RIGHT";
    config.afdx_device = "/dev/alta0";

    std::string error;
    EXPECT_FALSE(config.validate(error));
    EXPECT_NE(error.find("requires ARINC 653 partitioning"), std::string::npos);
}

TEST(ApplicationRuntimeConfigurationTest, SimulationRequiresExplicitMode) {
    AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config(aircraft);
    config.hardware_mode = RuntimeHardwareMode::SIMULATION;
    config.primary_sensor_bus = "simulation_sensor_bus_primary";
    config.secondary_sensor_bus = "simulation_sensor_bus_secondary";
    config.fms_bus = "simulation_fms_bus";
    config.display_status_bus = "simulation_display_status_bus";
    config.primary_aoa_sensor_id = "SIM_AOA_PRIMARY";
    config.secondary_aoa_sensor_id = "SIM_AOA_SECONDARY";

    std::string error;
    EXPECT_TRUE(config.validate(error)) << error;
}

TEST(ApplicationRuntimeConfigurationTest, ProductionRejectsSimulationBuses) {
    AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config(aircraft);
    config.primary_sensor_bus = "simulation_sensor_bus_primary";
    config.secondary_sensor_bus = "simulation_sensor_bus_secondary";
    config.fms_bus = "simulation_fms_bus";
    config.display_status_bus = "simulation_display_status_bus";
    config.primary_aoa_sensor_id = "AOA_LEFT";
    config.secondary_aoa_sensor_id = "AOA_RIGHT";
    config.afdx_device = "/dev/alta0";

    std::string error;
    EXPECT_FALSE(config.validate(error));
    EXPECT_NE(error.find("physical ARINC 429 transceivers"), std::string::npos);
}

TEST(ApplicationRuntimeConfigurationTest, ProductionRejectsAliasOfFMSHardwareAddress) {
    AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config(aircraft);
    config.primary_sensor_bus = "hi3593:0x40000000";
    config.secondary_sensor_bus = "hi3598:0x40001000";
    config.fms_bus = "bu65170:0x40000000";
    config.display_status_bus = "bu65170:0x40002000";
    config.primary_aoa_sensor_id = "AOA_LEFT";
    config.secondary_aoa_sensor_id = "AOA_RIGHT";
    config.afdx_device = "/dev/alta0";

    std::string error;
    EXPECT_FALSE(config.validate(error));
    EXPECT_NE(error.find("distinct hardware addresses"), std::string::npos);
}

TEST(ARINC429InterfaceTest, PlaceholderPortUsesSimulationBackend) {
    avionics::ARINC429Interface::Config bus_config;
    bus_config.port_name = "simulation_sensor_bus_primary";
    avionics::ARINC429Interface bus(bus_config);

    EXPECT_TRUE(bus.usesSimulationBackend());
    EXPECT_EQ(bus.initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(bus.isHealthy());
}

TEST(FlightControlComputerStartupTest, RequiredPhysicalChannelsBlockInitializationWhenMissing) {
    AircraftConfiguration aircraft;
    FlightControlComputer fcc(aircraft, 50.0);
    fcc.setHardwareRequiredAtStartup(true);

    EXPECT_EQ(fcc.initialize(), StatusCode::ERROR_INSUFFICIENT_REDUNDANCY);
    EXPECT_EQ(fcc.getHardwareHealth().hardware_status,
              HardwareStatus::CRITICAL_FAILURE);
}
