#include "application_runtime_configuration.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string_view>

namespace ap {
namespace {

std::string environmentValue(const char* name, const std::string& fallback) {
    const char* value = std::getenv(name);
    return value != nullptr && value[0] != '\0' ? value : fallback;
}

SensorTimestampMode sensorTimestampMode(const char* name) {
    const char* value = std::getenv(name);
    if (!value || std::string_view(value) == "FIFO_BOUND") return SensorTimestampMode::FIFO_BOUND;
    if (std::string_view(value) == "STEADY_US32") return SensorTimestampMode::STEADY_US32;
    return SensorTimestampMode::INVALID;
}

uintptr_t arinc429HardwareAddress(const std::string& port_name) {
    const auto separator = port_name.find(':');
    if (separator == std::string::npos ||
        port_name.find(':', separator + 1) != std::string::npos) {
        return 0;
    }

    const std::string transceiver = port_name.substr(0, separator);
    if (transceiver != "hi3593" && transceiver != "hi3598" &&
        transceiver != "bu65170") {
        return 0;
    }

    const std::string address = port_name.substr(separator + 1);
    if (address.size() <= 2 || address[0] != '0' ||
        (address[1] != 'x' && address[1] != 'X')) {
        return 0;
    }

    try {
        size_t parsed_characters = 0;
        const unsigned long long parsed_address =
            std::stoull(address, &parsed_characters, 16);
        if (parsed_characters != address.size() || parsed_address == 0 ||
            parsed_address > std::numeric_limits<uintptr_t>::max()) {
            return 0;
        }
        return static_cast<uintptr_t>(parsed_address);
    } catch (...) {
        return 0;
    }
}

bool isProductionAFDXDevice(const std::string& device) {
    constexpr const char* supported_paths[] = {
        "/dev/alta", "/dev/anet", "/dev/techsat", "/dev/condor", "/dev/cei"};
    for (const char* prefix : supported_paths) {
        if (device.compare(0, std::char_traits<char>::length(prefix), prefix) == 0 &&
            device.size() > std::char_traits<char>::length(prefix)) {
            return true;
        }
    }

    if (device.size() <= 2 || device[0] != '0' ||
        (device[1] != 'x' && device[1] != 'X')) {
        return false;
    }

    try {
        size_t parsed_characters = 0;
        const unsigned long long address = std::stoull(device, &parsed_characters, 16);
        return parsed_characters == device.size() && address != 0;
    } catch (...) {
        return false;
    }
}

}

ApplicationRuntimeConfiguration::ApplicationRuntimeConfiguration(
    const AircraftConfiguration& aircraft_config)
    : aircraft(aircraft_config) {}

autopilot::arinc653::HealthMonitoringConfig
ApplicationRuntimeConfiguration::healthMonitorConfig() const {
    autopilot::arinc653::HealthMonitoringConfig config;
    config.enable_automatic_recovery = automatic_partition_recovery;
    return config;
}

ApplicationRuntimeConfiguration ApplicationRuntimeConfiguration::fromEnvironment(
    const AircraftConfiguration& aircraft_config) {
    ApplicationRuntimeConfiguration config(aircraft_config);
    const std::string hardware_mode = environmentValue("AP_HARDWARE_MODE", "production");
    if (hardware_mode == "production") {
        config.hardware_mode = RuntimeHardwareMode::PRODUCTION;
    } else if (hardware_mode == "simulation") {
        config.hardware_mode = RuntimeHardwareMode::SIMULATION;
    } else {
        config.hardware_mode = RuntimeHardwareMode::INVALID;
    }

    const auto* partition_setting = std::getenv("AP_ARINC653_MODE");
    const std::string default_arinc653_mode =
        config.hardware_mode == RuntimeHardwareMode::PRODUCTION ? "enabled" : "disabled";
    std::string arinc653_mode = partition_setting ? partition_setting : default_arinc653_mode;
    std::transform(arinc653_mode.begin(), arinc653_mode.end(), arinc653_mode.begin(),
                   [](unsigned char character) {
                       return static_cast<char>(std::tolower(character));
                   });
    if (arinc653_mode == "enabled" || arinc653_mode == "true" ||
        arinc653_mode == "1") {
        config.enable_arinc653_partitioning = true;
    } else if (arinc653_mode == "disabled" || arinc653_mode == "false" ||
               arinc653_mode == "0") {
        config.enable_arinc653_partitioning = false;
    } else {
        config.enable_arinc653_partitioning = false;
        config.arinc653_mode_setting_valid = false;
    }

    const bool simulation = config.hardware_mode == RuntimeHardwareMode::SIMULATION;
    config.primary_sensor_bus = environmentValue(
        "AP_SENSOR_ARINC429_PRIMARY",
        simulation ? "simulation_sensor_bus_primary" : "");
    config.secondary_sensor_bus = environmentValue(
        "AP_SENSOR_ARINC429_SECONDARY",
        simulation ? "simulation_sensor_bus_secondary" : "");
    config.primary_sensor_timestamp = sensorTimestampMode("AP_SENSOR_ARINC429_PRIMARY_TIMESTAMP");
    config.secondary_sensor_timestamp = sensorTimestampMode("AP_SENSOR_ARINC429_SECONDARY_TIMESTAMP");
    config.fms_bus = environmentValue(
        "AP_FMS_ARINC429",
        simulation ? "simulation_fms_bus" : "");
    config.primary_aoa_sensor_id = environmentValue(
        "AP_SENSOR_AOA_PRIMARY_ID", simulation ? "SIM_AOA_PRIMARY" : "");
    config.secondary_aoa_sensor_id = environmentValue(
        "AP_SENSOR_AOA_SECONDARY_ID", simulation ? "SIM_AOA_SECONDARY" : "");
    config.display_status_bus = environmentValue(
        "AP_DISPLAY_ARINC429",
        simulation ? "simulation_display_status_bus" : "");
    config.afdx_device = environmentValue("AP_AFDX_DEVICE", "");
    return config;
}

bool ApplicationRuntimeConfiguration::validate(std::string& error) const {
    if (!validateControlSurfaces(aircraft, &error)) return false;
    if (hardware_mode == RuntimeHardwareMode::INVALID) {
        error = "Hardware mode must be production or simulation";
        return false;
    }

    if (!arinc653_mode_setting_valid) {
        error = "AP_ARINC653_MODE must be enabled or disabled";
        return false;
    }

    if (!std::isfinite(fcc_update_rate_hz) || fcc_update_rate_hz < 50.0 ||
        fcc_update_rate_hz > 1000.0) {
        error = "FCC update rate must be between 50 and 1000 Hz";
        return false;
    }
    if (primary_sensor_bus.empty() || secondary_sensor_bus.empty() ||
        fms_bus.empty() || display_status_bus.empty() ||
        primary_sensor_bus == secondary_sensor_bus ||
        primary_sensor_bus == fms_bus ||
        primary_sensor_bus == display_status_bus ||
        secondary_sensor_bus == fms_bus ||
        secondary_sensor_bus == display_status_bus ||
        fms_bus == display_status_bus) {
        error = "Sensor, FMS and display buses require distinct nonempty names";
        return false;
    }

    const auto supports_timestamps = [this](const std::string& bus, SensorTimestampMode mode) {
        return mode == SensorTimestampMode::FIFO_BOUND ||
               (mode == SensorTimestampMode::STEADY_US32 &&
                hardware_mode == RuntimeHardwareMode::PRODUCTION &&
                (bus.rfind("hi3598:", 0) == 0 || bus.rfind("bu65170:", 0) == 0));
    };
    if (!supports_timestamps(primary_sensor_bus, primary_sensor_timestamp) ||
        !supports_timestamps(secondary_sensor_bus, secondary_sensor_timestamp)) {
        error = "Sensor timestamp mode must be FIFO_BOUND or STEADY_US32 on a synchronized HI3598 or BU65170 board";
        return false;
    }
    if (hardware_mode == RuntimeHardwareMode::PRODUCTION) {
        const uintptr_t primary_address = arinc429HardwareAddress(primary_sensor_bus);
        const uintptr_t secondary_address = arinc429HardwareAddress(secondary_sensor_bus);
        const uintptr_t fms_address = arinc429HardwareAddress(fms_bus);
        const uintptr_t display_address = arinc429HardwareAddress(display_status_bus);
        if (primary_address == 0 || secondary_address == 0 ||
            fms_address == 0 || display_address == 0) {
            error = "Production mode requires physical ARINC 429 transceivers for both sensor buses, the FMS bus and the display bus";
            return false;
        }
        if (primary_address == secondary_address ||
            primary_address == fms_address ||
            primary_address == display_address ||
            secondary_address == fms_address ||
            secondary_address == display_address ||
            fms_address == display_address) {
            error = "Production ARINC 429 buses require distinct hardware addresses";
            return false;
        }
        if (primary_aoa_sensor_id.empty() || secondary_aoa_sensor_id.empty() ||
            primary_aoa_sensor_id == secondary_aoa_sensor_id) {
            error = "Production mode requires distinct primary and secondary angle of attack sensor identifiers";
            return false;
        }
        if (!isProductionAFDXDevice(afdx_device)) {
            error = "Production mode requires a supported AFDX device path or hardware address";
            return false;
        }
    } else {
        if (arinc429HardwareAddress(primary_sensor_bus) != 0 ||
            arinc429HardwareAddress(secondary_sensor_bus) != 0 ||
            arinc429HardwareAddress(fms_bus) != 0 ||
            arinc429HardwareAddress(display_status_bus) != 0 ||
            !afdx_device.empty()) {
            error = "Simulation mode cannot configure physical avionics devices";
            return false;
        }
    }

    if (hardware_mode == RuntimeHardwareMode::PRODUCTION &&
        !enable_arinc653_partitioning) {
        error = "Production mode requires ARINC 653 partitioning";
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
    if (!sensor_health_prediction) {
        error = "Sensor health reporting and prediction are required at startup";
        return false;
    }
    error.clear();
    return true;
}

}
