#include "approach_capture_eligibility.h"

#include <gtest/gtest.h>

#include <initializer_list>
#include <limits>

namespace ap {
namespace test {

namespace {

AircraftState makeAirborneState() {
    AircraftState state;
    state.on_ground = false;
    state.airspeed = 120.0;
    state.sensor_status.any_airspeed_valid = true;
    return state;
}

ApproachGuidanceSample makeSettledGuidance() {
    ApproachGuidanceSample sample;
    sample.flight_path_angle_deg = -3.0;
    sample.capture_mode = false;
    sample.vnav_path_mode = true;
    sample.vnav_altitude_mode = false;
    return sample;
}

}  // namespace

TEST(ApproachCaptureEligibilityTest, AcceptsSettledGuidanceWithinLimits) {
    const auto state = makeAirborneState();
    const auto sample = makeSettledGuidance();

    EXPECT_TRUE(isApproachCaptureEligible(state, sample));
}

TEST(ApproachCaptureEligibilityTest, RejectsGroundOrMissingAirspeedEvidence) {
    auto state = makeAirborneState();
    const auto sample = makeSettledGuidance();

    state.on_ground = true;
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));

    state = makeAirborneState();
    state.sensor_status.any_airspeed_valid = false;
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));

    state = makeAirborneState();
    state.airspeed = 0.0;
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));

    state = makeAirborneState();
    state.airspeed = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));
}

TEST(ApproachCaptureEligibilityTest, RejectsActiveLateralCaptureEvenAtZeroError) {
    const auto state = makeAirborneState();
    auto sample = makeSettledGuidance();
    sample.capture_mode = true;

    EXPECT_FALSE(isApproachCaptureEligible(state, sample));
}

TEST(ApproachCaptureEligibilityTest, RequiresVerticalPathWithoutAltitudeMode) {
    const auto state = makeAirborneState();
    auto sample = makeSettledGuidance();

    sample.vnav_path_mode = false;
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));

    sample = makeSettledGuidance();
    sample.vnav_altitude_mode = true;
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));
}

TEST(ApproachCaptureEligibilityTest, RequiresADescendingPathIntoTheRunway) {
    const auto state = makeAirborneState();
    auto sample = makeSettledGuidance();
    for (const double angle : {0.0, 2.5, -std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
        sample.flight_path_angle_deg = angle;
        EXPECT_FALSE(isApproachCaptureEligible(state, sample));
    }
}

TEST(ApproachCaptureEligibilityTest, AcceptsBothCrossTrackBoundarySigns) {
    const auto state = makeAirborneState();
    const double limit = 0.3;

    for (const double error : {limit, -limit}) {
        auto sample = makeSettledGuidance();
        sample.cross_track_error_nm = error;
        EXPECT_TRUE(isApproachCaptureEligible(state, sample));
    }
}

TEST(ApproachCaptureEligibilityTest, RejectsCrossTrackBeyondEitherBoundary) {
    const auto state = makeAirborneState();
    const double limit = 0.3;

    for (const double error : {limit + 0.001, -limit - 0.001}) {
        auto sample = makeSettledGuidance();
        sample.cross_track_error_nm = error;
        EXPECT_FALSE(isApproachCaptureEligible(state, sample));
    }
}

TEST(ApproachCaptureEligibilityTest, AcceptsBothTrackAngleBoundarySigns) {
    const auto state = makeAirborneState();
    const double limit = 5.0;

    for (const double error : {limit, -limit}) {
        auto sample = makeSettledGuidance();
        sample.track_angle_error_deg = error;
        EXPECT_TRUE(isApproachCaptureEligible(state, sample));
    }
}

TEST(ApproachCaptureEligibilityTest, RejectsTrackAngleBeyondEitherBoundary) {
    const auto state = makeAirborneState();
    const double limit = 5.0;

    for (const double error : {limit + 0.001, -limit - 0.001}) {
        auto sample = makeSettledGuidance();
        sample.track_angle_error_deg = error;
        EXPECT_FALSE(isApproachCaptureEligible(state, sample));
    }
}

TEST(ApproachCaptureEligibilityTest, AcceptsBothVerticalDeviationBoundarySigns) {
    const auto state = makeAirborneState();
    const double limit = 100.0;

    for (const double deviation : {limit, -limit}) {
        auto sample = makeSettledGuidance();
        sample.vertical_deviation_ft = deviation;
        EXPECT_TRUE(isApproachCaptureEligible(state, sample));
    }
}

TEST(ApproachCaptureEligibilityTest, RejectsVerticalDeviationBeyondEitherBoundary) {
    const auto state = makeAirborneState();
    const double limit = 100.0;

    for (const double deviation : {limit + 0.001, -limit - 0.001}) {
        auto sample = makeSettledGuidance();
        sample.vertical_deviation_ft = deviation;
        EXPECT_FALSE(isApproachCaptureEligible(state, sample));
    }
}

TEST(ApproachCaptureEligibilityTest, RejectsNonFiniteGuidanceMeasurements) {
    const auto state = makeAirborneState();
    const double invalid = std::numeric_limits<double>::infinity();

    auto sample = makeSettledGuidance();
    sample.cross_track_error_nm = invalid;
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));

    sample = makeSettledGuidance();
    sample.track_angle_error_deg = -invalid;
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));

    sample = makeSettledGuidance();
    sample.vertical_deviation_ft = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));
}

}  // namespace test
}  // namespace ap
