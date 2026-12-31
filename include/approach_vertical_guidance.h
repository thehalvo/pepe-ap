#ifndef AP_APPROACH_VERTICAL_GUIDANCE_H
#define AP_APPROACH_VERTICAL_GUIDANCE_H

#include "approach_reference.h"
#include "fms_interface.h"

#include <algorithm>
#include <cmath>
#include <optional>

namespace ap {

inline constexpr double MIN_APPROACH_TARGET_ALTITUDE_FT = -1000.0;
inline constexpr double MAX_APPROACH_TARGET_ALTITUDE_FT = 60000.0;
inline constexpr double MAX_APPROACH_PITCH_STEERING_DEG = 15.0;

template <typename Guidance>
[[nodiscard]] inline bool isApproachVerticalGuidanceValid(
    const Guidance& sample) noexcept {
    return sample.vnav_path_mode && !sample.vnav_altitude_mode &&
           std::isfinite(sample.target_altitude_ft) &&
           sample.target_altitude_ft >= MIN_APPROACH_TARGET_ALTITUDE_FT &&
           sample.target_altitude_ft <= MAX_APPROACH_TARGET_ALTITUDE_FT &&
           std::isfinite(sample.target_vertical_speed_fpm) &&
           std::abs(sample.target_vertical_speed_fpm) <=
               FMSValidationCriteria::MAX_VERTICAL_SPEED_FPM &&
           std::isfinite(sample.pitch_steering_command_deg) &&
           std::abs(sample.pitch_steering_command_deg) <=
               MAX_APPROACH_PITCH_STEERING_DEG &&
           std::isfinite(sample.vertical_deviation_ft) &&
           std::abs(sample.vertical_deviation_ft) <=
               FMSValidationCriteria::MAX_ALTITUDE_DEVIATION_FT &&
           std::isfinite(sample.flight_path_angle_deg) &&
           sample.flight_path_angle_deg < 0.0 &&
           std::abs(sample.flight_path_angle_deg) <=
               FMSValidationCriteria::MAX_FLIGHT_PATH_ANGLE_DEG;
}

template <typename Guidance>
[[nodiscard]] inline std::optional<Degrees> approachPitchReference(
    const Guidance& sample) noexcept {
    if (!isApproachVerticalGuidanceValid(sample)) {
        return std::nullopt;
    }

    const double path_deviation_correction_deg = -0.02 * sample.vertical_deviation_ft;
    const double pitch_reference = sample.flight_path_angle_deg +
                                   sample.pitch_steering_command_deg +
                                   path_deviation_correction_deg;
    return std::clamp(pitch_reference,
                      -APPROACH_PITCH_LIMIT_DEG,
                      APPROACH_PITCH_LIMIT_DEG);
}

}  // namespace ap

#endif  // AP_APPROACH_VERTICAL_GUIDANCE_H
