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

TEST(ApproachCaptureEligibilityTest, ReturnsAValidZeroReferenceForCenteredGuidance) {
    const auto sample = makeSettledGuidance();

    const auto bank_reference = approachBankReference(sample);

    ASSERT_TRUE(bank_reference.has_value());
    EXPECT_DOUBLE_EQ(*bank_reference, 0.0);
}

TEST(ApproachCaptureEligibilityTest, ComputesPitchReferenceFromPathDeviationAndSteering) {
    auto sample = makeSettledGuidance();
    sample.pitch_steering_command_deg = 0.5;
    sample.vertical_deviation_ft = 20.0;

    auto pitch_reference = approachPitchReference(sample);

    ASSERT_TRUE(pitch_reference.has_value());
    EXPECT_NEAR(*pitch_reference, -2.9, 1e-12);

    sample.vertical_deviation_ft = -20.0;
    pitch_reference = approachPitchReference(sample);
    ASSERT_TRUE(pitch_reference.has_value());
    EXPECT_NEAR(*pitch_reference, -2.1, 1e-12);
}

TEST(ApproachCaptureEligibilityTest, ClampsPitchReferenceToBasicApproachLimit) {
    auto sample = makeSettledGuidance();
    sample.flight_path_angle_deg = -FMSValidationCriteria::MAX_FLIGHT_PATH_ANGLE_DEG;
    sample.pitch_steering_command_deg = -MAX_APPROACH_PITCH_STEERING_DEG;
    sample.vertical_deviation_ft = FMSValidationCriteria::MAX_ALTITUDE_DEVIATION_FT;
    auto pitch_reference = approachPitchReference(sample);
    ASSERT_TRUE(pitch_reference.has_value());
    EXPECT_DOUBLE_EQ(*pitch_reference, -APPROACH_PITCH_LIMIT_DEG);

    sample.pitch_steering_command_deg = MAX_APPROACH_PITCH_STEERING_DEG;
    sample.vertical_deviation_ft = -FMSValidationCriteria::MAX_ALTITUDE_DEVIATION_FT;
    pitch_reference = approachPitchReference(sample);
    ASSERT_TRUE(pitch_reference.has_value());
    EXPECT_DOUBLE_EQ(*pitch_reference, APPROACH_PITCH_LIMIT_DEG);
}

TEST(ApproachCaptureEligibilityTest, ValidatesVerticalModeAndFmsInputLimits) {
    auto sample = makeSettledGuidance();
    EXPECT_TRUE(isApproachVerticalGuidanceValid(sample));

    sample.vnav_path_mode = false;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));

    sample = makeSettledGuidance();
    sample.vnav_altitude_mode = true;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));

    sample = makeSettledGuidance();
    sample.target_altitude_ft = MIN_APPROACH_TARGET_ALTITUDE_FT;
    EXPECT_TRUE(isApproachVerticalGuidanceValid(sample));
    sample.target_altitude_ft = MAX_APPROACH_TARGET_ALTITUDE_FT;
    EXPECT_TRUE(isApproachVerticalGuidanceValid(sample));

    sample = makeSettledGuidance();
    sample.target_vertical_speed_fpm = FMSValidationCriteria::MAX_VERTICAL_SPEED_FPM;
    EXPECT_TRUE(isApproachVerticalGuidanceValid(sample));
    sample.target_vertical_speed_fpm = -FMSValidationCriteria::MAX_VERTICAL_SPEED_FPM;
    EXPECT_TRUE(isApproachVerticalGuidanceValid(sample));

    sample = makeSettledGuidance();
    sample.target_altitude_ft = MIN_APPROACH_TARGET_ALTITUDE_FT - 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));
    sample.target_altitude_ft = MAX_APPROACH_TARGET_ALTITUDE_FT + 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));

    sample = makeSettledGuidance();
    sample.target_vertical_speed_fpm = FMSValidationCriteria::MAX_VERTICAL_SPEED_FPM + 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));
    sample.target_vertical_speed_fpm = -FMSValidationCriteria::MAX_VERTICAL_SPEED_FPM - 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));

    sample = makeSettledGuidance();
    sample.pitch_steering_command_deg = MAX_APPROACH_PITCH_STEERING_DEG + 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));
    sample.pitch_steering_command_deg = -MAX_APPROACH_PITCH_STEERING_DEG - 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));

    sample = makeSettledGuidance();
    sample.vertical_deviation_ft = FMSValidationCriteria::MAX_ALTITUDE_DEVIATION_FT + 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));
    sample.vertical_deviation_ft = -FMSValidationCriteria::MAX_ALTITUDE_DEVIATION_FT - 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));

    sample = makeSettledGuidance();
    sample.flight_path_angle_deg = -FMSValidationCriteria::MAX_FLIGHT_PATH_ANGLE_DEG - 0.001;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));
    sample.flight_path_angle_deg = 0.0;
    EXPECT_FALSE(isApproachVerticalGuidanceValid(sample));
}

TEST(ApproachCaptureEligibilityTest, RejectsNonFiniteVerticalGuidanceInputs) {
    const double invalid = std::numeric_limits<double>::infinity();

    auto sample = makeSettledGuidance();
    sample.target_altitude_ft = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(approachPitchReference(sample).has_value());

    sample = makeSettledGuidance();
    sample.target_vertical_speed_fpm = invalid;
    EXPECT_FALSE(approachPitchReference(sample).has_value());

    sample = makeSettledGuidance();
    sample.pitch_steering_command_deg = invalid;
    EXPECT_FALSE(approachPitchReference(sample).has_value());

    sample = makeSettledGuidance();
    sample.vertical_deviation_ft = invalid;
    EXPECT_FALSE(approachPitchReference(sample).has_value());

    sample = makeSettledGuidance();
    sample.flight_path_angle_deg = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(approachPitchReference(sample).has_value());
}

TEST(ApproachCaptureEligibilityTest, AppliesTrackCrossTrackAndSteeringContributions) {
    auto sample = makeSettledGuidance();
    sample.track_angle_error_deg = 2.0;
    sample.cross_track_error_nm = 0.1;
    sample.roll_steering_command_deg = 4.0;

    const auto bank_reference = approachBankReference(sample);

    ASSERT_TRUE(bank_reference.has_value());
    EXPECT_DOUBLE_EQ(*bank_reference, 2.0);

    sample = makeSettledGuidance();
    sample.cross_track_error_nm = -0.1;
    EXPECT_DOUBLE_EQ(*approachBankReference(sample), 1.0);
    sample.cross_track_error_nm = 0.1;
    EXPECT_DOUBLE_EQ(*approachBankReference(sample), -1.0);
}

TEST(ApproachCaptureEligibilityTest, EnforcesApproachBankLimitAndRejectsExcessiveSteering) {
    auto sample = makeSettledGuidance();
    sample.track_angle_error_deg = 5.0;
    sample.cross_track_error_nm = -0.3;
    sample.roll_steering_command_deg = MAX_APPROACH_ROLL_STEERING_DEG;

    const auto bank_reference = approachBankReference(sample);

    ASSERT_TRUE(bank_reference.has_value());
    EXPECT_DOUBLE_EQ(*bank_reference, APPROACH_BANK_LIMIT_DEG);

    sample.roll_steering_command_deg = MAX_APPROACH_ROLL_STEERING_DEG + 0.001;
    EXPECT_FALSE(approachBankReference(sample).has_value());
    EXPECT_FALSE(isApproachCaptureEligible(makeAirborneState(), sample));
}

TEST(ApproachCaptureEligibilityTest, RejectsInvalidCourseAndHeadingValues) {
    const auto state = makeAirborneState();
    for (const double course : {-0.001, 360.0,
                                std::numeric_limits<double>::quiet_NaN()}) {
        auto sample = makeSettledGuidance();
        sample.target_heading_deg = course;
        EXPECT_FALSE(approachBankReference(sample).has_value());
        EXPECT_FALSE(isApproachCaptureEligible(state, sample));

        sample = makeSettledGuidance();
        sample.desired_track_deg = course;
        EXPECT_FALSE(approachBankReference(sample).has_value());
        EXPECT_FALSE(isApproachCaptureEligible(state, sample));
    }
}

TEST(ApproachCaptureEligibilityTest, RejectsNonFiniteLateralGuidance) {
    const double invalid = std::numeric_limits<double>::infinity();
    const auto state = makeAirborneState();

    auto sample = makeSettledGuidance();
    sample.cross_track_error_nm = invalid;
    EXPECT_FALSE(approachBankReference(sample).has_value());

    sample = makeSettledGuidance();
    sample.track_angle_error_deg = -invalid;
    EXPECT_FALSE(approachBankReference(sample).has_value());

    sample = makeSettledGuidance();
    sample.roll_steering_command_deg = invalid;
    EXPECT_FALSE(approachBankReference(sample).has_value());
    EXPECT_FALSE(isApproachCaptureEligible(state, sample));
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
