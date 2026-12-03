#include "hal/platform/platform_hal.h"

#include <mutex>
#include <utility>

namespace autopilot {
namespace hal {
namespace platform {
namespace {

std::mutex provider_mutex;
std::shared_ptr<PlatformHAL> installed_platform_hal;

}

bool PlatformHALProviderRegistry::install(
    std::shared_ptr<PlatformHAL> platform_hal) {
    if (!platform_hal) {
        return false;
    }

    std::lock_guard<std::mutex> lock(provider_mutex);
    if (installed_platform_hal) {
        return false;
    }

    installed_platform_hal = std::move(platform_hal);
    return true;
}

std::shared_ptr<PlatformHAL> PlatformHALProviderRegistry::get() {
    std::lock_guard<std::mutex> lock(provider_mutex);
    return installed_platform_hal;
}

}
}
}
