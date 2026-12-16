#pragma once

#include <memory>
#include <mutex>

namespace ap {
class FCCHardwareConfigurationProvider;
}

namespace autopilot::hal::platform {
class PlatformHAL;
}

namespace ap::detail {

struct HardwareProviderRegistryState {
    std::mutex mutex;
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal;
    std::shared_ptr<FCCHardwareConfigurationProvider> fcc_provider;
};

HardwareProviderRegistryState& hardwareProviderRegistryState();

bool installHardwareProviderPair(
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal,
    std::shared_ptr<FCCHardwareConfigurationProvider> fcc_provider);

}
