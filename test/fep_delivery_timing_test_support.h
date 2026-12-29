#pragma once

#include "control_surface_actuator_manager.h"
#include "control_surface_mixer.h"
#include "flight_envelope_protection.h"
#include "protection_command_arbiter.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <utility>

namespace ap::test {

struct FEPActuatorDeliveryResult {
    ControlCommands commands{};
    FEPInterventionDeliveryToken token{};
    StatusCode actuator_status = StatusCode::ERROR_GENERAL;
    std::optional<ControlSurfaceDeflections> accepted;
    TimePoint accepted_at{};
    bool accepted_surfaces_match = false;
};

class FEPActuatorDeliveryTestRig {
public:
    explicit FEPActuatorDeliveryTestRig(const AircraftConfiguration& config)
        : mixer_(ControlSurfaceMixerFactory::createConventionalConfiguration(config)),
          manager_(ControlSurfaceActuatorManagerFactory::createSimulatedConfiguration()) {
        if (mixer_ && manager_) {
            initialization_status_ = manager_->initialize();
        }
    }

    StatusCode initializationStatus() const {
        return initialization_status_;
    }

    FEPActuatorDeliveryResult send(FlightEnvelopeProtection& fep,
                                   const AircraftState& state,
                                   const ControlCommands& request) {
        if (!request.valid) return {};
        const auto decision = fep.evaluateCommand(request);
        if (!decision.enabled) return {};
        return deliver(fep, state, decision.commands, decision.delivery);
    }

    FEPActuatorDeliveryResult sendArbitrated(
        FlightEnvelopeProtection& fep,
        const AircraftState& state,
        const ProtectionCommandArbitrationResult& arbitration) {
        if (!arbitration.command_valid) return {};
        return deliver(fep, state, arbitration.commands, arbitration.fep_delivery);
    }

private:
    FEPActuatorDeliveryResult deliver(FlightEnvelopeProtection& fep,
                                      const AircraftState& state,
                                      const ControlCommands& commands,
                                      const FEPInterventionDeliveryToken& token) {
        FEPActuatorDeliveryResult result;
        if (initialization_status_ != StatusCode::OK || !commands.valid) return result;
        result.commands = commands;
        result.token = token;
        const auto frame = mixer_->mix(commands, state, 0.02);
        const auto send_started = std::chrono::steady_clock::now();
        result.actuator_status = manager_->sendCommands(frame);
        const auto completed = std::chrono::steady_clock::now();
        if (result.actuator_status == StatusCode::OK) {
            result.accepted = manager_->getLastAcceptedDeflections();
            result.accepted_surfaces_match = result.accepted &&
                result.accepted->timestamp >= send_started &&
                result.accepted->timestamp <= completed &&
                acceptedSurfacesMatch(*result.accepted);
        }
        if (result.accepted_surfaces_match) result.accepted_at = completed;
        if (token.limit_mask != 0U) {
            fep.recordInterventionDeliveryAttempt(token, completed, result.accepted_surfaces_match);
        }
        return result;
    }

    bool acceptedSurfacesMatch(const ControlSurfaceDeflections& frame) const {
        // The conventional simulator has one path for each of these five surfaces.
        const std::array<std::pair<ControlSurfaceType, Degrees>, 5> expected{{
            {ControlSurfaceType::ELEVATOR_LEFT, frame.elevator_left},
            {ControlSurfaceType::ELEVATOR_RIGHT, frame.elevator_right},
            {ControlSurfaceType::AILERON_LEFT, frame.aileron_left},
            {ControlSurfaceType::AILERON_RIGHT, frame.aileron_right},
            {ControlSurfaceType::RUDDER_UPPER, frame.rudder_upper}
        }};
        const auto paths = manager_->getCurrentCommands();
        if (paths.size() != expected.size()) return false;
        for (const auto& [surface, position] : expected) {
            const auto path = std::find_if(paths.begin(), paths.end(),
                [surface](const auto& entry) { return entry.surface_type == surface; });
            if (path == paths.end() || !path->command_valid || !path->actuator_healthy ||
                path->command.timestamp != frame.timestamp ||
                !std::isfinite(position) || path->command.position != position) {
                return false;
            }
        }
        return true;
    }

    std::unique_ptr<ControlSurfaceMixer> mixer_;
    std::unique_ptr<ControlSurfaceActuatorManager> manager_;
    StatusCode initialization_status_ = StatusCode::ERROR_NOT_INITIALIZED;
};

} // namespace ap::test
