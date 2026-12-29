#pragma once

#include "fcc_board_actuators.h"
#include "fcc_board_processor.h"
#include "production_hardware_providers.h"

#include <array>
#include <cstddef>
#include <memory>
#include <vector>

namespace ap {

struct FCCBoardChannel {
    // The board supplies the installed resource identities, platform HAL,
    // support package, sensor wiring and local network interface and address.
    // The package owns construction of the processor, actuator manager and peers.
    FCCHardwareConfig hardware;
    std::shared_ptr<FCCBoardProcessorPort> processor_port;
    std::vector<FCCBoardActuatorBinding> actuators;
};

struct FCCBoardInventory {
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> application_platform;
    std::array<FCCBoardChannel, 2> channels;
};

// The installed driver uses the same headers and C++ ABI as the application.
// It checks the inventory size before writing, supplies resources in sensor
// bus order and leaves all actuators disabled.
extern "C" StatusCode pepe_fcc_discover_v1(FCCBoardInventory* inventory, size_t size);
using FCCBoardDiscovery = StatusCode (*)(FCCBoardInventory&);

std::unique_ptr<ProductionFCCBoardPackage> createProductionFCCBoardPackage(
    FCCBoardDiscovery discover);

}
