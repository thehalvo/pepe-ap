#pragma once

#include "ap_types.h"
#include "hal/platform/platform_hal.h"

#include <memory>

namespace ap {

constexpr uint32_t FCC_BOARD_MEMORY_PROTECTION_MINIMUM_REGION_COUNT = 11;

StatusCode preflightFCCBoardMemoryProtection(
    const std::shared_ptr<autopilot::hal::platform::PlatformHAL>& platform_hal,
    autopilot::hal::platform::FCCMemoryProtectionLayout* layout_out = nullptr);

}
