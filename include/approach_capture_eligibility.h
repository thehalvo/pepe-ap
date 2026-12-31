#ifndef AP_APPROACH_CAPTURE_ELIGIBILITY_H
#define AP_APPROACH_CAPTURE_ELIGIBILITY_H

#include "fms_interface.h"

#include <cmath>

namespace ap {

[[nodiscard]] inline bool isApproachCaptureEligible(
    const AircraftState& state,
    const ApproachGuidanceSample& sample) noexcept {
    // The director validates state freshness and sensor coherence. Require the
    // minimal evidence that this accepted state is airborne with usable speed.
    if (state.on_ground || !state.sensor_status.any_airspeed_valid ||
        !std::isfinite(state.airspeed) || state.airspeed <= 0.0) {
        return false;
    }

    // The lateral capture bit marks an intercept still in progress.
    if (sample.capture_mode || !sample.vnav_path_mode || sample.vnav_altitude_mode ||
        !std::isfinite(sample.flight_path_angle_deg) || sample.flight_path_angle_deg >= 0.0) {
        return false;
    }

    if (!std::isfinite(sample.cross_track_error_nm) ||
        !std::isfinite(sample.track_angle_error_deg) ||
        !std::isfinite(sample.vertical_deviation_ft)) {
        return false;
    }

    return std::abs(sample.cross_track_error_nm) <=
               FMSValidationCriteria::MAX_CROSS_TRACK_ERROR_NM &&
           std::abs(sample.track_angle_error_deg) <=
               FMSValidationCriteria::MAX_TRACKING_ANGLE_ERROR_DEG &&
           std::abs(sample.vertical_deviation_ft) <=
               FMSValidationCriteria::MAX_ALTITUDE_DEVIATION_FT;
}

}  // namespace ap

#endif  // AP_APPROACH_CAPTURE_ELIGIBILITY_H
