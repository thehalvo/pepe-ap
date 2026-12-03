#pragma once

#include "fcc_memory_protection_controller.h"
#include "flight_control_computer.h"
#include "hal/platform/platform_hal.h"

#include <memory>

namespace ap {
namespace test {

inline bool connectSimulationMemoryProtection(FlightControlComputer& fcc) {
    auto platform_hal =
        std::make_shared<autopilot::hal::platform::SimulationHAL>();
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    fcc.setPlatformHAL(platform_hal);
    fcc.setMemoryProtectionController(controller);

    const auto status = fcc.getMemoryProtectionStatus();
    return controller->isInitialized() && status.all_regions_configured &&
           status.active_region_count == 9;
}

}
}
