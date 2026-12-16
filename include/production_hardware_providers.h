#pragma once

#include "fcc_hardware_configuration_provider.h"
#include "hal/platform/platform_hal.h"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace ap {

class ProductionFCCBoardPackage {
public:
    virtual ~ProductionFCCBoardPackage() = default;

    // Startup calls shutdown once after any initialization attempt, including failures.
    virtual StatusCode initialize() = 0;
    virtual void shutdown() noexcept = 0;
    virtual std::shared_ptr<autopilot::hal::platform::PlatformHAL>
    getApplicationPlatformHAL() const = 0;
    // Return the primary and secondary resources in bus order with their physical identities.
    virtual StatusCode getFCCChannelResources(
        std::vector<FCCHardwareConfig>& channels) const = 0;
};

using ProductionFCCBoardPackageFactory =
    std::function<std::unique_ptr<ProductionFCCBoardPackage>()>;

std::unique_ptr<ProductionFCCBoardPackage>
createLinkedProductionFCCBoardPackage();

StatusCode installProductionHardwareProviders(
    const ProductionFCCBoardPackageFactory& factory,
    std::string& error);

}
