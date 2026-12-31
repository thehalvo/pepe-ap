#ifndef APPROACH_CAPTURE_MONITOR_H
#define APPROACH_CAPTURE_MONITOR_H

#include "approach_capture_eligibility.h"

#include <optional>

namespace ap {

inline bool isApproachGuidanceMode(AutopilotMode mode) noexcept {
    return mode == AutopilotMode::APPROACH || mode == AutopilotMode::APPROACH_LNAV ||
           mode == AutopilotMode::APPROACH_VNAV;
}

class ApproachCaptureMonitor {
public:
    bool update(const AircraftState& state,
                const std::optional<ApproachGuidanceSample>& sample) noexcept {
        const bool was_captured = captured_;
        captured_ = false;
        if (sample && sample->timestamp > TimePoint{}) {
            const bool eligible = isApproachCaptureEligible(state, *sample);
            if (!observed_sample_ || sample->timestamp > observed_sample_->timestamp) {
                // A different leg must establish its own capture after loss.
                const bool same_leg = !observed_sample_ ||
                    sample->plan_version == observed_sample_->plan_version;
                captured_ = eligible && (!was_captured || same_leg);
                observed_sample_ = *sample;
            } else if (sample->timestamp == observed_sample_->timestamp) {
                // Reusing a frame can maintain capture, never restore it.
                captured_ = was_captured && eligible && sameFrame(*sample, *observed_sample_);
            }
        }
        loss_edge_ = was_captured && !captured_;
        return captured_;
    }

    bool lost() const noexcept {
        return loss_edge_;
    }

    void reset() noexcept {
        captured_ = false;
        loss_edge_ = false;
        observed_sample_.reset();
    }

private:
    static bool sameFrame(const ApproachGuidanceSample& first,
                          const ApproachGuidanceSample& second) noexcept {
        return first.plan_version == second.plan_version &&
               first.timestamp == second.timestamp &&
               first.cross_track_error_nm == second.cross_track_error_nm &&
               first.track_angle_error_deg == second.track_angle_error_deg &&
               first.vertical_deviation_ft == second.vertical_deviation_ft &&
               first.flight_path_angle_deg == second.flight_path_angle_deg &&
               first.capture_mode == second.capture_mode &&
               first.vnav_path_mode == second.vnav_path_mode &&
               first.vnav_altitude_mode == second.vnav_altitude_mode;
    }

    bool captured_ = false;
    bool loss_edge_ = false;
    std::optional<ApproachGuidanceSample> observed_sample_;
};

}

#endif
