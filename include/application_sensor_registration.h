#ifndef APPLICATION_SENSOR_REGISTRATION_H
#define APPLICATION_SENSOR_REGISTRATION_H

#include "ap_types.h"
#include "maintenance_computer_interface.h"
#include "sensor_health_maintenance_interface.h"
#include <memory>
#include <string>

namespace ap {

class SensorInterface;

StatusCode registerApplicationSensors(SensorInterface& sensor_interface);

StatusCode initializeApplicationSensorHealthReporting(
    SensorInterface& sensor_interface,
    const std::shared_ptr<MaintenanceComputerInterface>& maintenance_interface,
    const std::shared_ptr<autopilot::SensorHealthMaintenanceInterface>&
        health_maintenance_interface,
    const MaintenanceComputerConfig& maintenance_config,
    const autopilot::SensorHealthMaintenanceConfig& health_config);

StatusCode registerApplicationBusSensors(
    SensorInterface& sensor_interface,
    const std::string& primary_bus_name,
    const std::string& secondary_bus_name,
    const std::string& primary_aoa_sensor_id = {},
    const std::string& secondary_aoa_sensor_id = {});

}

#endif
