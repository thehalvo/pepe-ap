#include "application_runtime_configuration.h"

#include <cmath>
#include <cstdlib>

namespace ap {
namespace {

std::string environmentValue(const char* name, const std::string& fallback) {
    const char* value = std::getenv(name);
    return value != nullptr && value[0] != '\0' ? value : fallback;
}

}

ApplicationRuntimeConfiguration::ApplicationRuntimeConfiguration(
    const AircraftConfiguration& aircraft_config)
    : aircraft(aircraft_config) {}

ApplicationRuntimeConfiguration ApplicationRuntimeConfiguration::fromEnvironment(
    const AircraftConfiguration& aircraft_config) {
    ApplicationRuntimeConfiguration config(aircraft_config);
    config.primary_sensor_bus = environmentValue(
        "AP_SENSOR_ARINC429_PRIMARY", config.primary_sensor_bus);
    config.secondary_sensor_bus = environmentValue(
        "AP_SENSOR_ARINC429_SECONDARY", config.secondary_sensor_bus);
    config.primary_aoa_sensor_id = environmentValue("AP_SENSOR_AOA_PRIMARY_ID", "");
    config.secondary_aoa_sensor_id = environmentValue("AP_SENSOR_AOA_SECONDARY_ID", "");
    config.afdx_device = environmentValue("AP_AFDX_DEVICE", "");
    return config;
}

bool ApplicationRuntimeConfiguration::validate(std::string& error) const {
    if (!std::isfinite(fcc_update_rate_hz) || fcc_update_rate_hz < 50.0 ||
        fcc_update_rate_hz > 1000.0) {
        error = "FCC update rate must be between 50 and 1000 Hz";
        return false;
    }
    if (primary_sensor_bus.empty() || secondary_sensor_bus.empty() ||
        display_status_bus.empty() ||
        primary_sensor_bus == secondary_sensor_bus ||
        primary_sensor_bus == display_status_bus ||
        secondary_sensor_bus == display_status_bus) {
        error = "Sensor and display buses require distinct nonempty names";
        return false;
    }
    if (primary_aoa_sensor_id.empty() != secondary_aoa_sensor_id.empty() ||
        (!primary_aoa_sensor_id.empty() &&
         primary_aoa_sensor_id == secondary_aoa_sensor_id)) {
        error = "Angle of attack sensor identifiers require distinct paired sources";
        return false;
    }
    if (display_status_interval.count() <= 0 ||
        display_status_interval > std::chrono::milliseconds(100) ||
        !redundant_display_status) {
        error = "Display status requires redundant transmission at 10 Hz or faster";
        return false;
    }
    if (!sensor_anomaly_detection) {
        error = "Sensor anomaly detection is required";
        return false;
    }
    error.clear();
    return true;
}

}
