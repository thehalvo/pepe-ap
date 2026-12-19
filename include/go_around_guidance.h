#ifndef GO_AROUND_GUIDANCE_H
#define GO_AROUND_GUIDANCE_H

#include "aircraft_configuration.h"

#include <algorithm>
#include <cmath>

namespace ap {

// The initiation target and cue limits are shared by the director and FCC.
inline constexpr Degrees GO_AROUND_INITIAL_PITCH_DEG = 15.0;
inline constexpr Degrees GO_AROUND_MIN_PITCH_DEG = 5.0;
inline constexpr Degrees GO_AROUND_MAX_PITCH_DEG = 20.0;
inline constexpr DegreesPerSecond GO_AROUND_MAX_PITCH_RATE_DPS = 3.0;

inline bool isCoupledApproachMode(AutopilotMode mode) noexcept {
    return mode == AutopilotMode::APPROACH || mode == AutopilotMode::APPROACH_LNAV ||
           mode == AutopilotMode::APPROACH_VNAV || mode == AutopilotMode::AUTOLAND ||
           mode == AutopilotMode::LANDING;
}

struct GoAroundReference {
    Degrees pitch_deg = GO_AROUND_INITIAL_PITCH_DEG;
    DegreesPerSecond pitch_rate_limit_dps = GO_AROUND_MAX_PITCH_RATE_DPS;
    DegreesPerSecond roll_rate_limit_dps = 5.0;

    bool valid() const noexcept {
        return std::isfinite(pitch_deg) && pitch_deg >= GO_AROUND_MIN_PITCH_DEG &&
               pitch_deg <= GO_AROUND_MAX_PITCH_DEG &&
               std::isfinite(pitch_rate_limit_dps) && pitch_rate_limit_dps > 0.0 &&
               std::isfinite(roll_rate_limit_dps) && roll_rate_limit_dps > 0.0;
    }
};

inline GoAroundReference limitGoAroundReference(
    const AircraftConfiguration& config, GoAroundReference reference = {}) noexcept {
    const auto& limits = config.envelope_limits.max_pitch_up_deg;
    const auto& rates = config.control_law_params;
    if (!reference.valid() || !std::isfinite(config.max_pitch_angle) ||
        !std::isfinite(limits.soft_limit) || !std::isfinite(limits.hard_limit) ||
        !std::isfinite(rates.max_pitch_rate_deg_s) || !std::isfinite(rates.max_roll_rate_deg_s)) {
        return {0.0};
    }
    reference.pitch_deg = std::min({reference.pitch_deg, config.max_pitch_angle,
                                    limits.soft_limit, limits.hard_limit});
    reference.pitch_rate_limit_dps = std::min({reference.pitch_rate_limit_dps,
        GO_AROUND_MAX_PITCH_RATE_DPS, rates.max_pitch_rate_deg_s});
    reference.roll_rate_limit_dps = std::min(reference.roll_rate_limit_dps, rates.max_roll_rate_deg_s);
    return reference.valid() ? reference : GoAroundReference{0.0};
}

inline GoAroundReference selectedGoAroundReference(
    const AircraftConfiguration& config,
    Degrees pitch,
    Degrees pitch_angle_command,
    Degrees fallback_pitch = GO_AROUND_INITIAL_PITCH_DEG) noexcept {
    // An empty selection retains the caller's reference. New engagements pass
    // the aircraft initiation target as the fallback. Both angle fields
    // describe one attitude and must agree whenever both are supplied.
    if (pitch != 0.0 && pitch_angle_command != 0.0 &&
        pitch != pitch_angle_command) {
        return {0.0};
    }
    const Degrees selected_pitch = pitch_angle_command != 0.0
        ? pitch_angle_command : pitch;
    return limitGoAroundReference(config, {
        selected_pitch != 0.0 ? selected_pitch : fallback_pitch});
}

inline GoAroundReference selectedGoAroundReference(
    const AircraftConfiguration& config, const ControlCommands& guidance) noexcept {
    return selectedGoAroundReference(
        config, guidance.pitch, guidance.pitch_angle_command);
}

inline ControlCommands goAroundGuidance(
    const AircraftState& state, const GoAroundReference& reference) noexcept {
    ControlCommands guidance;
    if (!reference.valid() || !std::isfinite(state.attitude.pitch) ||
        !std::isfinite(state.attitude.roll)) {
        return guidance;
    }
    // Positive pitch is nose up. Only the FCC maps this angle to an elevator.
    guidance.pitch = guidance.pitch_angle_command = reference.pitch_deg;
    guidance.pitch_rate_command = std::clamp(
        (reference.pitch_deg - state.attitude.pitch) * 2.0,
        -reference.pitch_rate_limit_dps, reference.pitch_rate_limit_dps);
    guidance.roll_rate_command = std::clamp(
        -state.attitude.roll * 2.0, -reference.roll_rate_limit_dps, reference.roll_rate_limit_dps);
    guidance.speed_change_command = 3.0;
    guidance.valid = true;
    return guidance;
}

}

#endif
