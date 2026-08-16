#ifndef APPLICATION_SENSOR_REGISTRATION_H
#define APPLICATION_SENSOR_REGISTRATION_H

#include "ap_types.h"

namespace ap {

class SensorInterface;

StatusCode registerApplicationSensors(SensorInterface& sensor_interface);

}

#endif
