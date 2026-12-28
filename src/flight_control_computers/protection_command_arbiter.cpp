#include "protection_command_arbiter.h"

#include "fcc_fep_coordinator.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ap {
namespace {

struct ProtectionAuthority {
    ProtectionStatus status;
    bool reported_active = false;
    bool aoa_limit_active = false;
    bool pitch_down_recovery_active = false;
    bool bank_limit_active = false;
};

constexpr std::array<double ControlCommands::*, 22> COMMAND_FIELDS = {
    &ControlCommands::elevator,
    &ControlCommands::aileron,
    &ControlCommands::rudder,
    &ControlCommands::throttle,
    &ControlCommands::pitch,
    &ControlCommands::roll,
    &ControlCommands::yaw,
    &ControlCommands::pitch_trim,
    &ControlCommands::yaw_trim,
    &ControlCommands::elevator_trim,
    &ControlCommands::aileron_trim,
    &ControlCommands::rudder_trim,
    &ControlCommands::flaps,
    &ControlCommands::gear,
    &ControlCommands::speedbrake,
    &ControlCommands::spoilers,
    &ControlCommands::pitch_rate_command,
    &ControlCommands::roll_rate_command,
    &ControlCommands::yaw_rate_command,
    &ControlCommands::speed_change_command,
    &ControlCommands::pitch_angle_command,
    &ControlCommands::bank_angle_command
};

bool commandsAreFinite(const ControlCommands& commands) {
    return std::all_of(COMMAND_FIELDS.begin(), COMMAND_FIELDS.end(),
        [&commands](double ControlCommands::*field) {
            return std::isfinite(commands.*field);
    });
}

bool commandsDiffer(const ControlCommands& left, const ControlCommands& right) {
    return std::any_of(COMMAND_FIELDS.begin(), COMMAND_FIELDS.end(),
        [&left, &right](double ControlCommands::*field) {
            return left.*field != right.*field;
    });
}

ProtectionAuthority getFEPAuthority(const FEPCommandDecision& decision) {
    ProtectionAuthority authority;
    // A bank limit has no authority over the elevator or throttle.
    authority.status = decision.highest_priority.system == ProtectionSystem::BANK_ANGLE_PROTECTION
        ? decision.highest_non_bank_priority : decision.highest_priority;
    authority.reported_active = authority.status.active;
    const auto active = [&](LimitType type) {
        return (decision.active_limits & interventionLimitBit(type)) != 0U;
    };
    authority.aoa_limit_active = active(LimitType::MAX_AOA) || active(LimitType::MIN_AOA);
    authority.pitch_down_recovery_active =
        active(LimitType::MAX_AOA) || active(LimitType::MIN_SPEED) ||
        active(LimitType::MAX_PITCH_UP) || active(LimitType::MAX_LOAD_FACTOR);
    authority.bank_limit_active = active(LimitType::MAX_BANK_ANGLE);
    return authority;
}

bool selectStallProtection(const ProtectionAuthority& fep_authority,
                           const ProtectionAuthority& sps_authority) {
    const int fep_priority = static_cast<int>(fep_authority.status.priority);
    const int sps_priority = static_cast<int>(sps_authority.status.priority);

    if (sps_priority > fep_priority) {
        return true;
    }
    if (fep_priority > sps_priority) {
        return false;
    }

    if (sps_authority.reported_active && !fep_authority.reported_active) {
        return true;
    }
    if (fep_authority.reported_active && !sps_authority.reported_active) {
        return false;
    }

    if (fep_authority.aoa_limit_active &&
        sps_authority.status.system == ProtectionSystem::STALL_PROTECTION) {
        return true;
    }

    if (fep_authority.reported_active && sps_authority.reported_active &&
        fep_authority.status.activation_time !=
            sps_authority.status.activation_time) {
        return sps_authority.status.activation_time <
               fep_authority.status.activation_time;
    }

    return true;
}

bool limitCommands(ControlCommands& commands) {
    bool limited = false;
    const auto apply_limit = [&limited](double& value, double minimum, double maximum) {
        const double limited_value = std::clamp(value, minimum, maximum);
        limited = limited || limited_value != value;
        value = limited_value;
    };

    apply_limit(commands.elevator, -1.0, 1.0);
    apply_limit(commands.aileron, -1.0, 1.0);
    apply_limit(commands.rudder, -1.0, 1.0);
    apply_limit(commands.pitch_trim, -1.0, 1.0);
    apply_limit(commands.yaw_trim, -1.0, 1.0);
    apply_limit(commands.elevator_trim, -1.0, 1.0);
    apply_limit(commands.aileron_trim, -1.0, 1.0);
    apply_limit(commands.rudder_trim, -1.0, 1.0);
    apply_limit(commands.throttle, 0.0, 1.0);
    apply_limit(commands.flaps, 0.0, 1.0);
    apply_limit(commands.gear, 0.0, 1.0);
    apply_limit(commands.speedbrake, 0.0, 1.0);
    apply_limit(commands.spoilers, 0.0, 1.0);

    return limited;
}

ProtectionCommandArbitrationResult failSafeResult(
    ProtectionCommandSource rejected = ProtectionCommandSource::CONTROL_LAW) {
    ProtectionCommandArbitrationResult result;
    result.commands = ControlCommands{};
    result.source = ProtectionCommandSource::FAIL_SAFE;
    result.command_valid = false;
    result.rejected_source = rejected;
    return result;
}

} // namespace

bool ProtectionCommandArbiter::validChannelCommand(const ControlCommands& commands) {
    return commands.valid && commandsAreFinite(commands) &&
           std::abs(commands.elevator) <= 1.0 && std::abs(commands.aileron) <= 1.0 &&
           std::abs(commands.rudder) <= 1.0 &&
           commands.throttle >= 0.0 && commands.throttle <= 1.0;
}

ProtectionCommandArbitrationResult ProtectionCommandArbiter::arbitrate(
    const ControlCommands& control_law_commands,
    const AircraftState& state,
    FlightEnvelopeProtection* fep,
    StallProtectionSystem* sps,
    FCCFEPCoordinationModule* fep_coordinator,
    bool protection_state_valid,
    bool allow_single_protection_failure) const {
    if (!control_law_commands.valid || !commandsAreFinite(control_law_commands)) {
        return failSafeResult();
    }

    ProtectionCommandArbitrationResult result;
    result.commands = control_law_commands;
    result.command_limited = limitCommands(result.commands);

    if (!protection_state_valid) {
        return result;
    }

    const double base_elevator = result.commands.elevator;
    const double base_aileron = result.commands.aileron;
    ControlCommands fep_commands = result.commands;
    FEPCommandDecision decision;
    decision.commands = result.commands;
    bool fep_available = fep == nullptr;
    ProtectionAuthority fep_authority;
    if (fep) {
        try {
            decision = fep->evaluateCommand(result.commands);
            if (decision.commands.valid && commandsAreFinite(decision.commands)) {
                fep_available = true;
                fep_commands = decision.commands;
                const bool coordinator_matches_fep = fep_coordinator &&
                    fep_coordinator->isConfiguredFor(fep);
                if (coordinator_matches_fep) {
                    try {
                        const auto coordinated = fep_coordinator->coordinateEvaluated(
                            result.commands, state, decision);
                        if (coordinated.valid && commandsAreFinite(coordinated)) {
                            fep_commands = coordinated;
                        } else {
                            result.coordination_failed = true;
                        }
                    } catch (...) {
                        result.coordination_failed = true;
                    }
                }
                fep_authority = getFEPAuthority(decision);
            } else {
                result.fep_failed = true;
            }
        } catch (...) {
            result.fep_failed = true;
        }
    }
    if (!fep_available && fep) {
        result.rejected_source = ProtectionCommandSource::FLIGHT_ENVELOPE;
    }
    const bool fep_changed = commandsDiffer(result.commands, fep_commands);
    const bool fep_aileron_changed =
        fep_available && fep_commands.aileron != result.commands.aileron;
    if (fep_changed && !fep_authority.status.active) {
        fep_authority.status.active = true;
        fep_authority.status.priority = ProtectionPriority::MEDIUM;
        fep_authority.status.system = ProtectionSystem::PITCH_PROTECTION;
    }

    ControlCommands sps_input = result.commands;
    if (fep_available) sps_input.aileron = fep_commands.aileron;

    ControlCommands sps_commands = sps_input;
    ProtectionAuthority sps_authority;
    bool physical_pilot_override = false;
    if (sps) {
        try {
            sps_commands = sps->protectCommands(sps_input);
            sps_authority.status = sps->getProtectionStatus();
            physical_pilot_override = sps->isPilotOverrideDetected();
        } catch (...) {
            result.sps_failed = true;
        }
        if (!result.sps_failed &&
            (!sps_commands.valid || !commandsAreFinite(sps_commands))) {
            result.sps_failed = true;
        }
        if (!result.sps_failed) {
            sps_authority.reported_active = sps_authority.status.active;
        } else if (!fep_available) {
            result.rejected_source = ProtectionCommandSource::STALL_PROTECTION;
        }
        if (result.sps_failed) sps_commands = sps_input;
    }

    const bool both_protections_failed = result.fep_failed && result.sps_failed;
    const bool any_protection_failed = result.fep_failed || result.sps_failed;
    if (any_protection_failed &&
        (!allow_single_protection_failure || both_protections_failed)) {
        const auto rejected = result.fep_failed
            ? ProtectionCommandSource::FLIGHT_ENVELOPE
            : ProtectionCommandSource::STALL_PROTECTION;
        auto failed = failSafeResult(rejected);
        failed.fep_failed = result.fep_failed;
        failed.sps_failed = result.sps_failed;
        failed.coordination_failed = result.coordination_failed;
        return failed;
    }
    if ((control_law_commands.valid && !sps_commands.valid) ||
        !commandsAreFinite(sps_commands)) {
        auto failed = failSafeResult(ProtectionCommandSource::STALL_PROTECTION);
        failed.fep_failed = result.fep_failed;
        failed.sps_failed = true;
        failed.coordination_failed = result.coordination_failed;
        return failed;
    }

    if (physical_pilot_override) {
        sps_commands.elevator = sps_input.elevator;
    }

    // The FCC can already be requesting the active recovery command.
    bool selected_fep = false;
    if (fep_aileron_changed || fep_authority.bank_limit_active) {
        const double fep_aileron = fep_commands.aileron;
        const double sps_aileron = sps_commands.aileron;
        const bool sps_reverses_fep =
            (fep_aileron > 0.0 && sps_aileron < 0.0) ||
            (fep_aileron < 0.0 && sps_aileron > 0.0);
        const bool sps_neutralizes_active_bank_command =
            fep_authority.bank_limit_active && fep_aileron != 0.0 &&
            sps_aileron == 0.0;
        sps_commands.aileron = (sps_reverses_fep || sps_neutralizes_active_bank_command)
            ? fep_aileron
            : std::clamp(sps_aileron,
                         std::min(0.0, fep_aileron),
                         std::max(0.0, fep_aileron));
        selected_fep = sps_commands.aileron != sps_aileron;
    }

    const bool sps_changed = commandsDiffer(sps_input, sps_commands);
    if (sps_changed && !sps_authority.status.active) {
        sps_authority.status.active = true;
        sps_authority.status.priority = ProtectionPriority::MEDIUM;
        sps_authority.status.system = ProtectionSystem::STALL_PROTECTION;
    }

    const bool prefer_sps = !result.sps_failed &&
        selectStallProtection(fep_authority, sps_authority);
    const bool fep_pitch_down_recovery_command =
        fep_authority.pitch_down_recovery_active &&
        (fep_commands.elevator > base_elevator ||
         (fep_commands.elevator == base_elevator &&
          fep_commands.elevator >= 0.0));
    bool selected_sps = false;
    if (fep_changed || sps_changed) {
        for (double ControlCommands::*field : COMMAND_FIELDS) {
            const double base_value = result.commands.*field;
            const double fep_value = fep_commands.*field;
            const double sps_value = sps_commands.*field;
            const double sps_input_value = sps_input.*field;
            const bool fep_changed_field = fep_value != base_value;
            const bool sps_changed_field = sps_value != sps_input_value;
            // The stall limiter has already acted on the bounded bank command.
            if (field == &ControlCommands::aileron) {
                result.commands.aileron = sps_value;
                selected_fep = selected_fep || fep_aileron_changed;
                selected_sps = selected_sps || sps_changed_field;
                continue;
            }

            if (field == &ControlCommands::elevator &&
                fep_pitch_down_recovery_command &&
                sps_value < fep_value) {
                result.commands.elevator = fep_value;
                selected_fep = true;
                continue;
            }

            if (field == &ControlCommands::elevator &&
                prefer_sps && sps_authority.reported_active &&
                sps_authority.status.priority >= ProtectionPriority::HIGH &&
                base_value > 0.0 && fep_value < base_value &&
                fep_changed_field && !sps_changed_field &&
                !physical_pilot_override) {
                result.commands.elevator = base_value;
                selected_sps = true;
                continue;
            }

            if (fep_changed_field && sps_changed_field) {
                if (fep_value == sps_value) {
                    result.commands.*field = fep_value;
                    selected_sps = selected_sps || prefer_sps;
                    selected_fep = selected_fep || !prefer_sps;
                } else if (prefer_sps) {
                    result.commands.*field = sps_value;
                    selected_sps = true;
                } else {
                    result.commands.*field = fep_value;
                    selected_fep = true;
                }
            } else if (fep_changed_field) {
                result.commands.*field = fep_value;
                selected_fep = true;
            } else if (sps_changed_field) {
                result.commands.*field = sps_value;
                selected_sps = true;
            }
        }
    }

    if (selected_fep && selected_sps) {
        result.source = ProtectionCommandSource::COMBINED;
    } else if (selected_sps) {
        result.source = ProtectionCommandSource::STALL_PROTECTION;
    } else if (selected_fep) {
        result.source = ProtectionCommandSource::FLIGHT_ENVELOPE;
    }
    result.protection_active = fep_authority.bank_limit_active ||
                               fep_authority.status.active ||
                               sps_authority.status.active;
    if (!commandsAreFinite(result.commands)) {
        return failSafeResult();
    }
    result.command_limited = limitCommands(result.commands) ||
                             result.command_limited;
    if (fep && fep_changed) {
        // Only credit an applied limit when its correction survived arbitration.
        const auto applied = decision.applied_limits;
        constexpr auto bank = interventionLimitBit(LimitType::MAX_BANK_ANGLE);
        const double fep_pitch_delta = fep_commands.elevator - base_elevator;
        const double delivered_pitch_delta = result.commands.elevator - base_elevator;
        if (fep_pitch_delta != 0.0 &&
            delivered_pitch_delta * fep_pitch_delta > 0.0 &&
            std::abs(delivered_pitch_delta) >= std::abs(fep_pitch_delta)) {
            result.fep_intervention_limit_mask |= applied & ~bank;
        }
        const double roll_delta = result.commands.aileron - base_aileron;
        if (roll_delta * (fep_commands.aileron - base_aileron) > 0.0 &&
            (result.commands.aileron == fep_commands.aileron ||
             result.commands.aileron * fep_commands.aileron > 0.0)) {
            result.fep_intervention_limit_mask |= applied & bank;
        }
        result.fep_delivery = decision.delivery;
        result.fep_delivery.limit_mask &= result.fep_intervention_limit_mask;
    }
    return result;
}

} // namespace ap
