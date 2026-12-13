#ifndef PILOT_CONTROL_INPUT_ADAPTER_H
#define PILOT_CONTROL_INPUT_ADAPTER_H

#include "arinc664_display_driver.h"
#include "pilot_input_sample.h"
#include <optional>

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

    // Consume a batch once, including when a new observation repeats a value.
    std::optional<PilotInputSample> takeUpdate() noexcept;

    ControlCommands getControlCommands() const noexcept;

    bool hasReceivedInput() const noexcept;

private:
    PilotInputSample sample_{};
    bool update_pending_{false};
};

}  // namespace ap

#endif
