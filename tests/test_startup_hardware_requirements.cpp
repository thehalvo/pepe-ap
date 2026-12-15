#include <gtest/gtest.h>

#include "application_runtime_configuration.h"
#include "arinc_429_interface.h"
#include "flight_control_computer.h"

using namespace ap;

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
    EXPECT_TRUE(config.validate(error)) << error;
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
