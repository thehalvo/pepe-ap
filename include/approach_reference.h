#ifndef AP_APPROACH_REFERENCE_H
#define AP_APPROACH_REFERENCE_H

#include "aircraft_configuration.h"

#include <algorithm>
#include <cmath>
#include <optional>

namespace ap {

inline constexpr Degrees APPROACH_BANK_LIMIT_DEG = 15.0;
inline constexpr Degrees APPROACH_SELECTED_HEADING_BANK_LIMIT_DEG = 25.0;
inline constexpr Degrees APPROACH_PITCH_LIMIT_DEG = 10.0;

struct ApproachReference {
    Degrees pitch_deg;
    Degrees bank_deg;

    bool matches(const ControlCommands& commands) const noexcept {
        return commands.valid && commands.pitch == pitch_deg &&
               commands.pitch_angle_command == pitch_deg &&
               commands.roll == bank_deg && commands.bank_angle_command == bank_deg;
    }
};

[[nodiscard]] inline std::optional<ApproachReference> limitApproachReference(
    const AircraftConfiguration& config, ApproachReference reference) noexcept {
    const auto& limits = config.envelope_limits;
    const auto& bank = limits.max_bank_angle_deg;
    const auto& up = limits.max_pitch_up_deg;
    const auto& down = limits.max_pitch_down_deg;
    for (const auto limit : {config.max_bank_angle, config.max_pitch_angle,
                             bank.soft_limit, bank.hard_limit, up.soft_limit, up.hard_limit,
                             down.soft_limit, down.hard_limit}) {
        if (!std::isfinite(limit) || limit <= 0.0) return std::nullopt;
    }
    if (!std::isfinite(reference.pitch_deg) || !std::isfinite(reference.bank_deg)) {
        return std::nullopt;
    }
    const auto bank_limit = std::min({APPROACH_SELECTED_HEADING_BANK_LIMIT_DEG,
                                      config.max_bank_angle, bank.soft_limit, bank.hard_limit});
    const auto up_limit = std::min({APPROACH_PITCH_LIMIT_DEG, config.max_pitch_angle,
                                    up.soft_limit, up.hard_limit});
    const auto down_limit = std::min({APPROACH_PITCH_LIMIT_DEG, config.max_pitch_angle,
                                      down.soft_limit, down.hard_limit});
    return ApproachReference{std::clamp(reference.pitch_deg, -down_limit, up_limit),
                             std::clamp(reference.bank_deg, -bank_limit, bank_limit)};
}

}

#endif
