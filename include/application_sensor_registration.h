#ifndef APPLICATION_SENSOR_REGISTRATION_H
#define APPLICATION_SENSOR_REGISTRATION_H

#include "ap_types.h"
#include <string>

namespace ap {

class SensorInterface;

StatusCode registerApplicationSensors(SensorInterface& sensor_interface);

StatusCode registerApplicationBusSensors(
    SensorInterface& sensor_interface,
    const std::string& primary_bus_name,
    const std::string& secondary_bus_name,
    const std::string& primary_aoa_sensor_id = {},
    const std::string& secondary_aoa_sensor_id = {});

}

#endif
