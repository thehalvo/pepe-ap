#ifndef SENSOR_DRIVER_FACTORIES_H
#define SENSOR_DRIVER_FACTORIES_H

#include "sensor_interface.h"
#include <memory>
#include <string>

namespace ap {

std::unique_ptr<AirDataSensor> createSampleAirDataSensor(
    const std::string& name, bool simulate_failures);

std::unique_ptr<InertialSensor> createSampleInertialSensor(
    const std::string& name, bool simulate_failures);

}

#endif
