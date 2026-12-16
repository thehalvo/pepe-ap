#include "hardware_provider_registry_state.h"

#include <utility>

namespace ap::detail {

HardwareProviderRegistryState& hardwareProviderRegistryState() {
    static HardwareProviderRegistryState state;
    return state;
}

bool installHardwareProviderPair(
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal,
    std::shared_ptr<FCCHardwareConfigurationProvider> fcc_provider) {
    if (!platform_hal || !fcc_provider) {
        return false;
    }

    auto& state = hardwareProviderRegistryState();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (state.platform_hal || state.fcc_provider) {
        return false;
    }

    state.platform_hal = std::move(platform_hal);
    state.fcc_provider = std::move(fcc_provider);
    return true;
}

}
