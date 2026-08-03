#include "../../include/hal/hal_base.h"
#include "../../include/hal/platform/platform_hal.h"
#include <stdexcept>

namespace autopilot {
namespace hal {

std::mutex CriticalSection::critical_mutex_;
thread_local int CriticalSection::nesting_level_ = 0;

void CriticalSection::enter() {
    critical_mutex_.lock();
    ++nesting_level_;
}

void CriticalSection::exit() {
    if (nesting_level_ > 0) {
        --nesting_level_;
        critical_mutex_.unlock();
    }
}

std::unique_ptr<HALBase> HALFactory::create_hal(HardwarePlatform platform, BoardType board) {
    switch (platform) {
        case HardwarePlatform::SIMULATION:
            if (board != BoardType::SIMULATION_BOARD) {
                throw std::invalid_argument("Simulation HAL requires SIMULATION_BOARD");
            }
            return std::make_unique<platform::SimulationHAL>();

        case HardwarePlatform::CORTEX_M7:
        case HardwarePlatform::POWERPC:
            throw std::runtime_error("Requested hardware HAL backend is not linked");

        default:
            throw std::runtime_error("Unsupported hardware platform");
    }
}

std::vector<HardwarePlatform> HALFactory::get_supported_platforms() {
    return {
        HardwarePlatform::SIMULATION
    };
}

std::vector<BoardType> HALFactory::get_supported_boards(HardwarePlatform platform) {
    switch (platform) {
        case HardwarePlatform::SIMULATION:
            return { BoardType::SIMULATION_BOARD };
            
        default:
            return {};
    }
}

} // namespace hal
} // namespace autopilot
