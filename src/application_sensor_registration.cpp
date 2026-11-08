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
