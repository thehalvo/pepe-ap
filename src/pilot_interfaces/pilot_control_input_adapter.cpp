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

    AxisIndex axis;
    double normalized_value = 0.0;
    switch (static_cast<PilotControlAxisCode>(input.input_code)) {
        case PilotControlAxisCode::ELEVATOR:
            axis = AxisIndex::ELEVATOR;
            if (input.input_value < -INPUT_FULL_SCALE ||
                input.input_value > INPUT_FULL_SCALE) {
                return PilotControlInputUpdateStatus::INVALID;
            }
            normalized_value = static_cast<double>(input.input_value) /
                               INPUT_FULL_SCALE;
            control_commands_.elevator = normalized_value;
            break;

        case PilotControlAxisCode::AILERON:
            axis = AxisIndex::AILERON;
            if (input.input_value < -INPUT_FULL_SCALE ||
                input.input_value > INPUT_FULL_SCALE) {
                return PilotControlInputUpdateStatus::INVALID;
            }
            normalized_value = static_cast<double>(input.input_value) /
                               INPUT_FULL_SCALE;
            control_commands_.aileron = normalized_value;
            break;

        case PilotControlAxisCode::RUDDER:
            axis = AxisIndex::RUDDER;
            if (input.input_value < -INPUT_FULL_SCALE ||
                input.input_value > INPUT_FULL_SCALE) {
                return PilotControlInputUpdateStatus::INVALID;
            }
            normalized_value = static_cast<double>(input.input_value) /
                               INPUT_FULL_SCALE;
            control_commands_.rudder = normalized_value;
            break;

        case PilotControlAxisCode::THROTTLE:
            axis = AxisIndex::THROTTLE;
            if (input.input_value < 0 || input.input_value > INPUT_FULL_SCALE) {
                return PilotControlInputUpdateStatus::INVALID;
            }
            normalized_value = static_cast<double>(input.input_value) /
                               INPUT_FULL_SCALE;
            control_commands_.throttle = normalized_value;
            break;

        default:
            return PilotControlInputUpdateStatus::IGNORED;
    }

    axis_received_[static_cast<std::size_t>(axis)] = true;
    control_commands_.valid = true;
    return PilotControlInputUpdateStatus::APPLIED;
}

ControlCommands PilotControlInputAdapter::getControlCommands() const noexcept {
    return control_commands_;
}

bool PilotControlInputAdapter::hasReceivedInput() const noexcept {
    for (const bool received : axis_received_) {
        if (received) {
            return true;
        }
    }
    return false;
}

}  // namespace ap
