#ifndef AP_APPROACH_CAPTURE_ELIGIBILITY_H
#define AP_APPROACH_CAPTURE_ELIGIBILITY_H

#include "approach_lateral_guidance.h"
#include "approach_vertical_guidance.h"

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

    return isApproachLateralGuidanceValid(sample) &&
           isApproachVerticalGuidanceValid(sample);
}

}  // namespace ap

#endif  // AP_APPROACH_CAPTURE_ELIGIBILITY_H
