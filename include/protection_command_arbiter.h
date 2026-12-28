#ifndef PROTECTION_COMMAND_ARBITER_H
#define PROTECTION_COMMAND_ARBITER_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include <cstdint>

namespace ap {

class StallProtectionSystem;
class FCCFEPCoordinationModule;

enum class ProtectionCommandSource : uint8_t {
    CONTROL_LAW,
    FLIGHT_ENVELOPE,
    STALL_PROTECTION,
    COMBINED,
    FAIL_SAFE
};

struct ProtectionCommandArbitrationResult {
    ControlCommands commands{};
    uint16_t fep_intervention_limit_mask = 0;
    FEPInterventionDeliveryToken fep_delivery{};
    ProtectionCommandSource source = ProtectionCommandSource::CONTROL_LAW;
    bool command_valid = true;
    bool protection_active = false;
    bool command_limited = false;
    bool fep_failed = false;
    bool sps_failed = false;
    bool coordination_failed = false;
    ProtectionCommandSource rejected_source = ProtectionCommandSource::CONTROL_LAW;
};

class ProtectionCommandArbiter {
public:
    static bool validChannelCommand(const ControlCommands& commands);
    ProtectionCommandArbitrationResult arbitrate(
        const ControlCommands& control_law_commands,
        const AircraftState& state,
        FlightEnvelopeProtection* fep,
        StallProtectionSystem* sps,
        FCCFEPCoordinationModule* fep_coordinator,
        bool protection_state_valid,
        bool allow_single_protection_failure = false) const;
};

} // namespace ap

#endif
