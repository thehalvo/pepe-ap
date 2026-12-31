#ifndef AP_APPROACH_LATERAL_GUIDANCE_H
#define AP_APPROACH_LATERAL_GUIDANCE_H

#include "approach_reference.h"
#include "fms_interface.h"

#include <algorithm>
#include <cmath>
#include <optional>

namespace ap {

inline constexpr double MAX_APPROACH_ROLL_STEERING_DEG = 30.0;

template <typename Guidance>
[[nodiscard]] inline bool isApproachLateralGuidanceValid(
    const Guidance& sample) noexcept {
    const auto validCourse = [](double course_deg) noexcept {
        return std::isfinite(course_deg) && course_deg >= 0.0 && course_deg < 360.0;
    };

    return !sample.capture_mode &&
           validCourse(sample.target_heading_deg) &&
           validCourse(sample.desired_track_deg) &&
           std::isfinite(sample.cross_track_error_nm) &&
           std::abs(sample.cross_track_error_nm) <=
               FMSValidationCriteria::MAX_CROSS_TRACK_ERROR_NM &&
           std::isfinite(sample.track_angle_error_deg) &&
           std::abs(sample.track_angle_error_deg) <=
               FMSValidationCriteria::MAX_TRACKING_ANGLE_ERROR_DEG &&
           std::isfinite(sample.roll_steering_command_deg) &&
           std::abs(sample.roll_steering_command_deg) <=
               MAX_APPROACH_ROLL_STEERING_DEG;
}

template <typename Guidance>
[[nodiscard]] inline std::optional<Degrees> approachBankReference(
    const Guidance& sample) noexcept {
    if (!isApproachLateralGuidanceValid(sample)) {
        return std::nullopt;
    }

    const double track_error_bank = 0.5 * sample.track_angle_error_deg;
    const double cross_track_bank = -10.0 * sample.cross_track_error_nm;
    const double roll_steering_bank = 0.5 * sample.roll_steering_command_deg;
    const double bank_reference = track_error_bank + cross_track_bank + roll_steering_bank;

    return std::clamp(bank_reference,
                      -APPROACH_BANK_LIMIT_DEG,
                      APPROACH_BANK_LIMIT_DEG);
}

}  // namespace ap

#endif  // AP_APPROACH_LATERAL_GUIDANCE_H
