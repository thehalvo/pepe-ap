#include "sps_autopilot_interface.h"

#include "afdm_fcc_command_interface.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"

#include <cmath>
#include <utility>

namespace ap {

AFDMFCCSPSAutopilotInterface::AFDMFCCSPSAutopilotInterface(
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<AutopilotFlightDirector> afdm,
    std::shared_ptr<FlightControlComputer> fcc)
    : sps_(std::move(sps)),
      afdm_(std::move(afdm)),
      fcc_(std::move(fcc)) {}

bool AFDMFCCSPSAutopilotInterface::isConfigured() const {
    const auto afdm = afdm_.lock();
    const auto fcc = fcc_.lock();
    if (!afdm || !fcc || !isFCCProtectionPathConnected()) {
        return false;
    }

    const auto afdm_commands = afdm->getFCCCommandInterface();
    const auto fcc_commands = fcc->getAFDMCommandInterface();
    return afdm_commands &&
           AFDMFCCCommandInterface::endpointsMatch(afdm_commands, fcc_commands) &&
           afdm_commands->isActive() &&
           afdm_commands->isModeAuthorityClaimed() &&
           fcc->getModeAuthorityOwner() == FCCModeAuthorityOwner::AFDM;
}

bool AFDMFCCSPSAutopilotInterface::isAutopilotEngaged() const {
    const auto afdm = afdm_.lock();
    const auto fcc = fcc_.lock();
    if (afdm) {
        return afdm->getCurrentState().engaged ||
               afdm->getCurrentMode() != AutopilotMode::NONE;
    }
    return fcc && fcc->getMode() != AutopilotMode::NONE;
}

AutopilotMode AFDMFCCSPSAutopilotInterface::getCurrentMode() const {
    const auto afdm = afdm_.lock();
    if (afdm) {
        return afdm->getCurrentMode();
    }

    const auto fcc = fcc_.lock();
    return fcc ? fcc->getMode() : AutopilotMode::NONE;
}

double AFDMFCCSPSAutopilotInterface::getAutopilotPitchCommand() const {
    const auto fcc = fcc_.lock();
    if (!fcc) {
        return 0.0;
    }

    const double pitch_command = fcc->getAutopilotPitchGuidance();
    return std::isfinite(pitch_command) ? pitch_command : 0.0;
}

StatusCode AFDMFCCSPSAutopilotInterface::requestDisconnect(
    AutopilotDisconnectReason reason) {
    static_cast<void>(reason);

    const auto afdm = afdm_.lock();
    const auto fcc = fcc_.lock();
    if (!afdm && !fcc) {
        return StatusCode::NOT_CONFIGURED;
    }

    if (afdm) {
        const StatusCode disengage_status = afdm->disengageAutopilot();
        if (disengage_status != StatusCode::OK) {
            return disengage_status;
        }
    }

    if (!fcc) {
        return StatusCode::OK;
    }

    const ControlCommands neutral_commands{};
    const auto command_interface = afdm ? afdm->getFCCCommandInterface() : nullptr;
    if (afdm && command_interface && command_interface->isActive()) {
        AutopilotState state = afdm->getCurrentState();
        state.engaged = false;
        state.fd_active = false;
        state.flight_director_on = false;
        state.current_mode = AutopilotMode::NONE;
        state.lateral_mode = AutopilotMode::NONE;
        state.vertical_mode = AutopilotMode::NONE;
        state.armed_lateral_mode = AutopilotMode::NONE;
        state.armed_vertical_mode = AutopilotMode::NONE;
        state.mode_transition_in_progress = false;
        return afdm->publishCommandToFCC(
            neutral_commands, AutopilotMode::NONE, state);
    }

    return fcc->setAutopilotCommands(neutral_commands, AutopilotMode::NONE);
}

StatusCode AFDMFCCSPSAutopilotInterface::notifyOverrideActivation(
    SPSOverrideAuthority authority,
    double sps_pitch_command) {
    if (authority == SPSOverrideAuthority::NONE ||
        !std::isfinite(sps_pitch_command)) {
        return StatusCode::INVALID_ARGUMENT;
    }

    // The FCC applies the active SPS instance through protectCommands in its
    // control cycle, so this acknowledgement does not publish a second command.
    return isConfigured()
        ? StatusCode::OK
        : StatusCode::NOT_CONFIGURED;
}

StatusCode AFDMFCCSPSAutopilotInterface::notifyOverrideDeactivation() {
    return isConfigured()
        ? StatusCode::OK
        : StatusCode::NOT_CONFIGURED;
}

StatusCode AFDMFCCSPSAutopilotInterface::requestModeChange(
    AutopilotMode target_mode,
    const std::string& reason) {
    static_cast<void>(reason);

    const auto afdm = afdm_.lock();
    if (afdm) {
        return afdm->requestModeChange(target_mode);
    }

    const auto fcc = fcc_.lock();
    return fcc
        ? fcc->setMode(target_mode)
        : StatusCode::NOT_CONFIGURED;
}

bool AFDMFCCSPSAutopilotInterface::isFCCProtectionPathConnected() const {
    const auto sps = sps_.lock();
    const auto fcc = fcc_.lock();
    return sps && fcc && fcc->isStallProtectionSystemConnected(sps.get());
}

} // namespace ap
