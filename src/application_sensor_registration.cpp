#include "application_sensor_registration.h"
#include "sensor_driver_factories.h"
#include "sensor_interface.h"
#include <array>
#include <utility>

namespace ap {
namespace {

constexpr const char* kPrimaryAirDataSensor = "AIR_DATA_PRIMARY";
constexpr const char* kSecondaryAirDataSensor = "AIR_DATA_SECONDARY";
constexpr const char* kPrimaryInertialSensor = "INERTIAL_PRIMARY";
constexpr const char* kSecondaryInertialSensor = "INERTIAL_SECONDARY";

}

StatusCode registerApplicationSensors(SensorInterface& sensor_interface) {
    auto primary_air_data = createSampleAirDataSensor(kPrimaryAirDataSensor, false);
    auto secondary_air_data = createSampleAirDataSensor(kSecondaryAirDataSensor, false);
    auto primary_inertial = createSampleInertialSensor(kPrimaryInertialSensor, false);
    auto secondary_inertial = createSampleInertialSensor(kSecondaryInertialSensor, false);

    if (!primary_air_data || !secondary_air_data ||
        !primary_inertial || !secondary_inertial) {
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }

    if (sensor_interface.addAirDataSensor(std::move(primary_air_data)) != StatusCode::OK ||
        sensor_interface.addAirDataSensor(std::move(secondary_air_data)) != StatusCode::OK ||
        sensor_interface.addInertialSensor(std::move(primary_inertial)) != StatusCode::OK ||
        sensor_interface.addInertialSensor(std::move(secondary_inertial)) != StatusCode::OK) {
        return StatusCode::ERROR_GENERAL;
    }

    return StatusCode::OK;
}

StatusCode initializeApplicationSensorHealthReporting(
    SensorInterface& sensor_interface,
    const std::shared_ptr<MaintenanceComputerInterface>& maintenance_interface,
    const std::shared_ptr<autopilot::SensorHealthMaintenanceInterface>&
        health_maintenance_interface,
    const MaintenanceComputerConfig& maintenance_config,
    const autopilot::SensorHealthMaintenanceConfig& health_config) {
    if (!maintenance_interface || !health_maintenance_interface) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    const auto health_system = sensor_interface.getSensorHealthPredictionSystem();
    if (!health_system) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    const StatusCode maintenance_status =
        maintenance_interface->initialize(maintenance_config);
    if (maintenance_status != StatusCode::SUCCESS) {
        return maintenance_status;
    }

    const StatusCode health_status =
        health_maintenance_interface->initialize(health_config);
    if (health_status != StatusCode::SUCCESS) {
        maintenance_interface->shutdown();
        return health_status;
    }

    const auto shutdown_reporting_path = [&]() {
        health_maintenance_interface->shutdown();
        maintenance_interface->shutdown();
    };

    const StatusCode health_system_status =
        health_maintenance_interface->setSensorHealthSystem(health_system);
    if (health_system_status != StatusCode::SUCCESS) {
        shutdown_reporting_path();
        return health_system_status;
    }

    const StatusCode maintenance_connection_status =
        health_maintenance_interface->setMaintenanceInterface(
            maintenance_interface);
    if (maintenance_connection_status != StatusCode::SUCCESS) {
        shutdown_reporting_path();
        return maintenance_connection_status;
    }

    const StatusCode bit_status =
        health_maintenance_interface->performBuiltInTest();
    if (bit_status != StatusCode::SUCCESS) {
        shutdown_reporting_path();
        return bit_status;
    }

    const std::weak_ptr<autopilot::SensorHealthMaintenanceInterface>
        weak_health_maintenance = health_maintenance_interface;
    const StatusCode callback_status =
        sensor_interface.setSensorHealthReportCallback(
            [weak_health_maintenance](
                const std::string& sensor_name,
                const autopilot::SensorHealthPredictionSystem::HealthReport& report) {
                const auto health_maintenance = weak_health_maintenance.lock();
                if (!health_maintenance) {
                    return StatusCode::NOT_INITIALIZED;
                }
                return health_maintenance->processHealthReport(sensor_name, report);
            });
    if (callback_status != StatusCode::SUCCESS) {
        shutdown_reporting_path();
        return callback_status;
    }

    return StatusCode::SUCCESS;
}

StatusCode registerApplicationBusSensors(
    SensorInterface& sensor_interface,
    const std::string& primary_bus_name,
    const std::string& secondary_bus_name,
    const std::string& primary_aoa_sensor_id,
    const std::string& secondary_aoa_sensor_id) {
    if (primary_bus_name.empty() || secondary_bus_name.empty() ||
        primary_bus_name == secondary_bus_name) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (primary_aoa_sensor_id.empty() != secondary_aoa_sensor_id.empty() ||
        (!primary_aoa_sensor_id.empty() &&
         primary_aoa_sensor_id == secondary_aoa_sensor_id)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    struct BusSourceDefinition {
        const char* suffix;
        SensorInterface::SensorSourceType type;
        const char* redundancy_group;
    };

    constexpr std::array<BusSourceDefinition, 4> source_definitions = {{
        {"AIR_DATA", SensorInterface::SensorSourceType::AIR_DATA,
         "AIR_DATA_BUS"},
        {"INERTIAL", SensorInterface::SensorSourceType::INERTIAL,
         "INERTIAL_BUS"},
        {"ANGLE_OF_ATTACK", SensorInterface::SensorSourceType::ANGLE_OF_ATTACK,
         "AOA_BUS"},
        {"POSITION", SensorInterface::SensorSourceType::POSITION,
         "POSITION_BUS"}}};

    std::array<std::string, 8> registered_ids;
    size_t registered_count = 0;
    for (const auto& definition : source_definitions) {
        for (const auto& bus_name : {primary_bus_name, secondary_bus_name}) {
            const std::string source_id =
                std::string("ARINC429_") +
                (bus_name == primary_bus_name ? "PRIMARY_" : "SECONDARY_") +
                definition.suffix;
            const std::string physical_sensor_id =
                definition.type != SensorInterface::SensorSourceType::ANGLE_OF_ATTACK
                    ? std::string()
                    : bus_name == primary_bus_name
                        ? primary_aoa_sensor_id
                        : secondary_aoa_sensor_id;
            const StatusCode status = sensor_interface.registerBusSensorSource(
                source_id,
                bus_name,
                definition.type,
                50.0,
                definition.redundancy_group,
                physical_sensor_id);
            if (status != StatusCode::OK) {
                for (size_t index = 0; index < registered_count; ++index) {
                    sensor_interface.unregisterBusSensorSource(registered_ids[index]);
                }
                return status;
            }
            registered_ids[registered_count++] = source_id;
        }
    }

    return StatusCode::OK;
}

}
