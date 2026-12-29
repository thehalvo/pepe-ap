#include "fcc_board_memory.h"

#include <algorithm>
#include <array>
#include <limits>
#include <utility>

namespace ap {
namespace {

using autopilot::hal::BoardType;
using autopilot::hal::HALState;
using autopilot::hal::HardwarePlatform;
using autopilot::hal::platform::FCCMemoryProtectionLayout;
using autopilot::hal::platform::PlatformHAL;
using autopilot::hal::platform::RuntimeMemoryRange;

bool validRange(const RuntimeMemoryRange& range) {
    return range.base_address != 0 && range.size != 0 &&
        range.size <= std::numeric_limits<uintptr_t>::max() - range.base_address;
}

bool rangesDoNotOverlap(const std::array<RuntimeMemoryRange, 5>& ranges) {
    std::array<std::pair<uintptr_t, uintptr_t>, 5> spans{};
    for (size_t index = 0; index < ranges.size(); ++index) {
        if (!validRange(ranges[index])) return false;
        spans[index] = {
            ranges[index].base_address,
            ranges[index].base_address + ranges[index].size};
    }
    std::sort(spans.begin(), spans.end());
    for (size_t index = 1; index < spans.size(); ++index) {
        if (spans[index].first < spans[index - 1].second) return false;
    }
    return true;
}

}

StatusCode preflightFCCBoardMemoryProtection(
    const std::shared_ptr<PlatformHAL>& platform_hal,
    FCCMemoryProtectionLayout* layout_out) {
    if (layout_out) *layout_out = FCCMemoryProtectionLayout{};
    if (!platform_hal) return StatusCode::INVALID_PARAMETER;

    try {
        const HALState state = platform_hal->get_state();
        if (state == HALState::ERROR || state == HALState::FAULT) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        if (state != HALState::READY && state != HALState::ACTIVE) {
            return StatusCode::NOT_INITIALIZED;
        }
        if (platform_hal->get_platform() == HardwarePlatform::SIMULATION ||
            platform_hal->get_board_type() == BoardType::SIMULATION_BOARD) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        const auto mpu = platform_hal->get_mpu();
        if (!mpu) return StatusCode::ERROR_HARDWARE_FAILURE;

        FCCMemoryProtectionLayout layout;
        if (!platform_hal->get_fcc_memory_protection_layout(layout) ||
            !layout.physical_hardware) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        const std::array<RuntimeMemoryRange, 5> ranges = {
            layout.executable_code,
            layout.stack_guard,
            layout.peripheral_registers,
            layout.writable_fcc_payloads,
            layout.read_only_configuration_payloads};
        if (!rangesDoNotOverlap(ranges) ||
            mpu->get_number_of_regions() <
                FCC_BOARD_MEMORY_PROTECTION_MINIMUM_REGION_COUNT) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        if (layout_out) *layout_out = std::move(layout);
        return StatusCode::SUCCESS;
    } catch (...) {
        if (layout_out) *layout_out = FCCMemoryProtectionLayout{};
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
}

}
