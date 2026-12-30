#ifndef APPLICATION_RUNTIME_CONFIGURATION_H
#define APPLICATION_RUNTIME_CONFIGURATION_H

#include "aircraft_configuration.h"
#include "advanced_fault_handling/arinc653_health_monitor.h"

#include <chrono>
#include <string>

namespace ap {

enum class RuntimeHardwareMode {
    PRODUCTION,
    SIMULATION,
    INVALID
};

enum class SensorTimestampMode {
    FIFO_BOUND,
    STEADY_US32,
    INVALID
};

struct ApplicationRuntimeConfiguration {
    AircraftConfiguration aircraft;

    RuntimeHardwareMode hardware_mode = RuntimeHardwareMode::PRODUCTION;
    bool enable_arinc653_partitioning = false;
    bool arinc653_mode_setting_valid = true;
    double fcc_update_rate_hz = 50.0;
    std::string primary_sensor_bus;
    std::string secondary_sensor_bus;
    SensorTimestampMode primary_sensor_timestamp = SensorTimestampMode::FIFO_BOUND;
    SensorTimestampMode secondary_sensor_timestamp = SensorTimestampMode::FIFO_BOUND;
    std::string fms_bus;
    std::string primary_aoa_sensor_id;
    std::string secondary_aoa_sensor_id;
    std::string display_status_bus;
    std::string afdx_device;

    std::chrono::milliseconds display_status_interval{80};
    bool redundant_display_status = true;
    bool sensor_anomaly_detection = true;
    bool sensor_cross_reasonableness = false;
    bool sensor_correlation_analysis = false;
    bool sensor_health_prediction = true;
    bool automatic_partition_recovery = false;
    bool navigation_weather_visible = false;

    explicit ApplicationRuntimeConfiguration(const AircraftConfiguration& aircraft_config);

    static ApplicationRuntimeConfiguration fromEnvironment(
        const AircraftConfiguration& aircraft_config);

    autopilot::arinc653::HealthMonitoringConfig healthMonitorConfig() const;
    bool validate(std::string& error) const;
};

}

#endif
