#include <gtest/gtest.h>

#include "application_runtime_configuration.h"

#include <limits>
#include <string>

namespace ap {
namespace {

ApplicationRuntimeConfiguration simulationConfiguration(
    const AircraftConfiguration& aircraft) {
    ApplicationRuntimeConfiguration config(aircraft);
    config.hardware_mode = RuntimeHardwareMode::SIMULATION;
    config.primary_sensor_bus = "simulation_sensor_bus_primary";
    config.secondary_sensor_bus = "simulation_sensor_bus_secondary";
    config.fms_bus = "simulation_fms_bus";
    config.display_status_bus = "simulation_display_status_bus";
    return config;
}

TEST(ApplicationRuntimeConfigurationTest, AcceptsNominalRuntimeSettings) {
    const AircraftConfiguration aircraft;
    const ApplicationRuntimeConfiguration config = simulationConfiguration(aircraft);
    std::string error;

    EXPECT_TRUE(config.validate(error)) << error;
    EXPECT_TRUE(error.empty());
}

TEST(ApplicationRuntimeConfigurationTest, RejectsSharedOrMissingBusPaths) {
    const AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config = simulationConfiguration(aircraft);
    std::string error;

    config.secondary_sensor_bus = config.primary_sensor_bus;
    EXPECT_FALSE(config.validate(error));

    config.secondary_sensor_bus = "secondary";
    config.fms_bus = config.display_status_bus;
    EXPECT_FALSE(config.validate(error));
    config.fms_bus = "simulation_fms_bus";
    config.display_status_bus.clear();
    EXPECT_FALSE(config.validate(error));
}

TEST(ApplicationRuntimeConfigurationTest, RejectsUnpairedAngleOfAttackSource) {
    const AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config = simulationConfiguration(aircraft);
    std::string error;

    config.primary_aoa_sensor_id = "aoa_primary";
    EXPECT_FALSE(config.validate(error));

    config.secondary_aoa_sensor_id = config.primary_aoa_sensor_id;
    EXPECT_FALSE(config.validate(error));

    config.secondary_aoa_sensor_id = "aoa_secondary";
    EXPECT_TRUE(config.validate(error)) << error;
}

TEST(ApplicationRuntimeConfigurationTest, RejectsUnsafeTimingAndMonitoring) {
    const AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config = simulationConfiguration(aircraft);
    std::string error;

    config.fcc_update_rate_hz = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(config.validate(error));
    config.fcc_update_rate_hz = 40.0;
    EXPECT_FALSE(config.validate(error));
    config.fcc_update_rate_hz = 50.0;

    config.display_status_interval = std::chrono::milliseconds(101);
    EXPECT_FALSE(config.validate(error));
    config.display_status_interval = std::chrono::milliseconds(100);
    config.redundant_display_status = false;
    EXPECT_FALSE(config.validate(error));
    config.redundant_display_status = true;
    config.sensor_anomaly_detection = false;
    EXPECT_FALSE(config.validate(error));
}

TEST(ApplicationRuntimeConfigurationTest, RequiresSensorHealthReporting) {
    const AircraftConfiguration aircraft;
    ApplicationRuntimeConfiguration config = simulationConfiguration(aircraft);
    std::string error;

    config.sensor_health_prediction = false;
    EXPECT_FALSE(config.validate(error));
    EXPECT_EQ(error,
              "Sensor health reporting and prediction are required at startup");
}

}
}
