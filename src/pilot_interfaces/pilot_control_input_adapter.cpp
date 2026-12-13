#include "pilot_control_input_adapter.h"

namespace ap {

PilotControlInputUpdateStatus PilotControlInputAdapter::apply(
    const ReceivedDisplayMessage& message) noexcept {
    if (message.type != DisplayMessageType::PILOT_INPUT) {
        return PilotControlInputUpdateStatus::IGNORED;
    }

    if (!message.crc_valid || !message.sequence_valid) {
        return PilotControlInputUpdateStatus::INVALID;
    }

    const PilotInputPayload& input = message.payload.pilot_input;
    if (input.input_type != static_cast<uint8_t>(PilotInputType::CONTROL_AXIS)) {
        return PilotControlInputUpdateStatus::IGNORED;
    }

    PilotInputSample::Axis axis;
    switch (static_cast<PilotControlAxisCode>(input.input_code)) {
        case PilotControlAxisCode::ELEVATOR:
            axis = PilotInputSample::ELEVATOR;
            break;
        case PilotControlAxisCode::AILERON:
            axis = PilotInputSample::AILERON;
            break;
        case PilotControlAxisCode::RUDDER:
            axis = PilotInputSample::RUDDER;
            break;
        case PilotControlAxisCode::THROTTLE:
            axis = PilotInputSample::THROTTLE;
            break;
        default:
            return PilotControlInputUpdateStatus::IGNORED;
    }

    const int32_t minimum = axis == PilotInputSample::THROTTLE ? 0 : -INPUT_FULL_SCALE;
    if (input.input_value < minimum || input.input_value > INPUT_FULL_SCALE ||
        !PilotInputSample::fresh(message.reception_time, std::chrono::steady_clock::now()) ||
        message.reception_time <= sample_.received_at[axis]) {
        return PilotControlInputUpdateStatus::INVALID;
    }

    sample_.commands.*PilotInputSample::axes[axis] =
        static_cast<double>(input.input_value) / INPUT_FULL_SCALE;
    sample_.received_at[axis] = message.reception_time;
    sample_.commands.valid = true;
    update_pending_ = true;
    return PilotControlInputUpdateStatus::APPLIED;
}

std::optional<PilotInputSample> PilotControlInputAdapter::takeUpdate() noexcept {
    if (!update_pending_) return std::nullopt;
    update_pending_ = false;
    return sample_;
}

ControlCommands PilotControlInputAdapter::getControlCommands() const noexcept {
    return sample_.current(std::chrono::steady_clock::now());
}

bool PilotControlInputAdapter::hasReceivedInput() const noexcept {
    return sample_.commands.valid;
}

}  // namespace ap
