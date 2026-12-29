#ifndef FCC_BOARD_ACTUATORS_H
#define FCC_BOARD_ACTUATORS_H

#include "actuator_interface.h"
#include "aircraft_configuration.h"
#include "control_surface_actuator_manager.h"
#include <memory>
#include <vector>

namespace ap {

struct FCCBoardActuatorBinding {
    ControlSurfaceType surface_type = ControlSurfaceType::CUSTOM;
    ActuatorConfig config;
    std::shared_ptr<ActuatorInterface> driver;
    bool redundant_path = false;
};

class FCCBoardActuatorManagerFactory {
public:
    static StatusCode validateChannelPair(
        const std::vector<FCCBoardActuatorBinding>& primary,
        const std::vector<FCCBoardActuatorBinding>& secondary,
        const AircraftConfiguration& aircraft_configuration);

    static StatusCode createVerifiedManager(
        const std::vector<FCCBoardActuatorBinding>& bindings,
        const AircraftConfiguration& aircraft_configuration,
        std::shared_ptr<ControlSurfaceActuatorManager>& manager);
};

}

#endif
