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
            return std::make_unique<platform::SimulationHAL>();
            
        case HardwarePlatform::CORTEX_M7:
            return std::make_unique<platform::CortexM7HAL>();
            
        case HardwarePlatform::POWERPC:
            return std::make_unique<platform::PowerPCHAL>();
            
        default:
            throw std::runtime_error("Unsupported hardware platform");
    }
}

std::vector<HardwarePlatform> HALFactory::get_supported_platforms() {
    return {
        HardwarePlatform::SIMULATION,
        HardwarePlatform::CORTEX_M7,
        HardwarePlatform::POWERPC
    };
}

std::vector<BoardType> HALFactory::get_supported_boards(HardwarePlatform platform) {
    switch (platform) {
        case HardwarePlatform::SIMULATION:
            return { BoardType::SIMULATION_BOARD };
            
        case HardwarePlatform::CORTEX_M7:
            return {
                BoardType::FCC_MAIN_BOARD_REV_A,
                BoardType::FCC_MAIN_BOARD_REV_B,
                BoardType::SENSOR_INTERFACE_BOARD,
                BoardType::ACTUATOR_CONTROL_BOARD
            };
            
        case HardwarePlatform::POWERPC:
            return {
                BoardType::FCC_MAIN_BOARD_REV_A,
                BoardType::FCC_MAIN_BOARD_REV_B,
                BoardType::COMMUNICATION_BOARD
            };
            
        default:
            return {};
    }
}

} // namespace hal
} // namespace autopilot