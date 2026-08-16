#include "application_sensor_registration.h"
#include "sensor_driver_factories.h"
#include "sensor_interface.h"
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

}
