#include <gtest/gtest.h>

#include "application_runtime_configuration.h"

#include <atomic>
#include <cstdlib>
#include <limits>
#include <string>

namespace ap {
namespace {

class ScopedEnvironmentValue {
public:
    ScopedEnvironmentValue(const char* name, const char* value)
        : name_(name), was_set_(std::getenv(name) != nullptr),
          previous_(was_set_ ? std::getenv(name) : "") {
        set(value);
    }

    ~ScopedEnvironmentValue() {
        if (was_set_) {
            setenv(name_.c_str(), previous_.c_str(), 1);
        } else {
            unsetenv(name_.c_str());
        }
    }

    bool set(const char* value) {
        return setenv(name_.c_str(), value, 1) == 0;
    }

private:
    std::string name_;
    bool was_set_;
    std::string previous_;
};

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

TEST(ApplicationRuntimeConfigurationTest, ParsesARINC653ModeAtStartup) {
    const AircraftConfiguration aircraft;
    ScopedEnvironmentValue arinc653_mode("AP_ARINC653_MODE", "disabled");

    ASSERT_TRUE(arinc653_mode.set("enabled"));
    auto config = ApplicationRuntimeConfiguration::fromEnvironment(aircraft);
    EXPECT_TRUE(config.enable_arinc653_partitioning);
    EXPECT_TRUE(config.arinc653_mode_setting_valid);

    ASSERT_TRUE(arinc653_mode.set("false"));
    config = ApplicationRuntimeConfiguration::fromEnvironment(aircraft);
    EXPECT_FALSE(config.enable_arinc653_partitioning);
    EXPECT_TRUE(config.arinc653_mode_setting_valid);

    for (const char* value : {"maybe", ""}) {
        ASSERT_TRUE(arinc653_mode.set(value));
        config = ApplicationRuntimeConfiguration::fromEnvironment(aircraft);
        std::string error;
        EXPECT_FALSE(config.validate(error));
        EXPECT_EQ(error, "AP_ARINC653_MODE must be enabled or disabled");
    }
}

TEST(ApplicationRuntimeConfigurationTest, ARINC653ModeDoesNotEnablePartitionRecovery) {
    RecordProperty("requirements", "CR-PT-03 DR-AFDM-03");
    const AircraftConfiguration aircraft;
    ScopedEnvironmentValue hardware_mode("AP_HARDWARE_MODE", "simulation");
    ScopedEnvironmentValue arinc653_mode("AP_ARINC653_MODE", "enabled");

    const auto config = ApplicationRuntimeConfiguration::fromEnvironment(aircraft);

    EXPECT_EQ(config.hardware_mode, RuntimeHardwareMode::SIMULATION);
    EXPECT_TRUE(config.enable_arinc653_partitioning);
    const auto health_config = config.healthMonitorConfig();
    EXPECT_FALSE(health_config.enable_automatic_recovery);

    std::atomic<uint32_t> recovery_requests{0U};
    autopilot::arinc653::ActiveHealthMonitor monitor(nullptr);
    ASSERT_TRUE(monitor.initialize(health_config));
    monitor.registerRecoveryCallback(0, [&](auto, auto) {
        ++recovery_requests;
        return true;
    });
    ASSERT_TRUE(monitor.start());
    EXPECT_TRUE(monitor.isRunning());
    monitor.reportError(autopilot::arinc653::HealthErrorLevel::PARTITION,
                        autopilot::arinc653::HealthErrorCode::DEADLINE_MISS,
                        0, 0, "Runtime health monitor startup check");
    EXPECT_TRUE(monitor.stop());
    EXPECT_FALSE(monitor.getPartitionHealth(0).is_healthy);
    EXPECT_EQ(recovery_requests.load(), 0U);
}

}
}
