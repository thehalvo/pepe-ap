#include "hal/platform/platform_hal.h"
#include "../../hardware_provider_registry_state.h"

#include <utility>

namespace autopilot {
namespace hal {
namespace platform {

bool PlatformHALProviderRegistry::install(
    std::shared_ptr<PlatformHAL> platform_hal) {
    if (!platform_hal) {
        return false;
    }

    auto& registry = ap::detail::hardwareProviderRegistryState();
    std::lock_guard<std::mutex> lock(registry.mutex);
    if (registry.platform_hal) {
        return false;
    }

    registry.platform_hal = std::move(platform_hal);
    return true;
}

std::shared_ptr<PlatformHAL> PlatformHALProviderRegistry::get() {
    auto& registry = ap::detail::hardwareProviderRegistryState();
    std::lock_guard<std::mutex> lock(registry.mutex);
    return registry.platform_hal;
}

}
}
}
