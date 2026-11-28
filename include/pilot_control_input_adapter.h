#ifndef PILOT_CONTROL_INPUT_ADAPTER_H
#define PILOT_CONTROL_INPUT_ADAPTER_H

#include "arinc664_display_driver.h"
#include <array>
#include <cstddef>

namespace ap {

enum class PilotControlInputUpdateStatus {
    IGNORED,
    APPLIED,
    INVALID
};

/**
 * @brief Converts validated display axis events into FCC control inputs
 */
class PilotControlInputAdapter {
public:
    static constexpr int32_t INPUT_FULL_SCALE = 1000;

    PilotControlInputUpdateStatus apply(
        const ReceivedDisplayMessage& message) noexcept;

    ControlCommands getControlCommands() const noexcept;

    bool hasReceivedInput() const noexcept;

private:
    enum class AxisIndex : std::size_t {
        ELEVATOR = 0,
        AILERON = 1,
        RUDDER = 2,
        THROTTLE = 3
    };

    ControlCommands control_commands_{};
    std::array<bool, 4> axis_received_{};
};

}  // namespace ap

#endif
