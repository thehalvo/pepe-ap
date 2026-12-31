#ifndef AP_APPROACH_GUIDANCE_H
#define AP_APPROACH_GUIDANCE_H

#include "approach_lateral_guidance.h"
#include "approach_vertical_guidance.h"

namespace ap {

// The director and every control channel use the same runway frame and limits.
template <typename Guidance>
[[nodiscard]] inline std::optional<ApproachReference> basicApproachReference(
    const AircraftConfiguration& config, const Guidance& sample) noexcept {
    const auto bank = approachBankReference(sample);
    const auto pitch = approachPitchReference(sample);
    if (!bank || !pitch ||
        !std::isfinite(config.max_altitude) || !std::isfinite(config.max_climb_rate) ||
        !std::isfinite(config.max_descent_rate) || config.max_altitude <= 0.0 ||
        config.max_climb_rate <= 0.0 || config.max_descent_rate <= 0.0 ||
        sample.target_altitude_ft > std::min(config.max_altitude, 50000.0) ||
        sample.target_vertical_speed_fpm > config.max_climb_rate ||
        sample.target_vertical_speed_fpm < -config.max_descent_rate ||
        std::abs(sample.roll_steering_command_deg) > config.max_bank_angle) {
        return std::nullopt;
    }
    return limitApproachReference(config, {*pitch, *bank});
}

}

#endif
