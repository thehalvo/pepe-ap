#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "control_laws.h"
#include "ap_types.h"
#include <cmath>

using namespace ap;
using namespace testing;

class VerticalSpeedEstimatorTest : public Test {
protected:
    void SetUp() override {
        test_state_.attitude = {0.0, 0.0, 0.0};
        test_state_.pitch_rate = 0.0;
        test_state_.roll_rate = 0.0;
        test_state_.yaw_rate = 0.0;
        test_state_.airspeed = 120.0;
        test_state_.altitude = 5000.0;
        test_state_.angle_of_attack = 3.0;
        test_state_.sideslip_angle = 0.0;
        test_state_.vertical_speed = 0.0;
    }

    AircraftState test_state_;
};

TEST_F(VerticalSpeedEstimatorTest, EstimatorNotInitializedOnConstruction) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    EXPECT_FALSE(pitch_law.isVerticalSpeedEstimatorInitialized());
}

TEST_F(VerticalSpeedEstimatorTest, EstimatorInitializesOnFirstClimbExecution) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(1000.0);

    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);

    EXPECT_TRUE(pitch_law.isVerticalSpeedEstimatorInitialized());
}

TEST_F(VerticalSpeedEstimatorTest, EstimatorReturnsStateVerticalSpeedOnFirstCall) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    test_state_.vertical_speed = 500.0;
    pitch_law.setTargetVerticalSpeed(1000.0);

    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);

    EXPECT_DOUBLE_EQ(pitch_law.getEstimatedVerticalSpeed(), 500.0);
}

TEST_F(VerticalSpeedEstimatorTest, EstimatorCalculatesFromAltitudeChange) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(1000.0);

    test_state_.altitude = 5000.0;
    test_state_.vertical_speed = 0.0;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);

    test_state_.altitude = 5001.67;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);

    double estimated_vs = pitch_law.getEstimatedVerticalSpeed();
    EXPECT_GT(estimated_vs, 0.0);
    EXPECT_LT(estimated_vs, 6000.0);
}

TEST_F(VerticalSpeedEstimatorTest, EstimatorAppliesLowPassFilter) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(1000.0);

    test_state_.altitude = 5000.0;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);
    double initial_estimate = pitch_law.getEstimatedVerticalSpeed();

    test_state_.altitude = 5050.0;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);
    double filtered_estimate_1 = pitch_law.getEstimatedVerticalSpeed();

    test_state_.altitude = 5100.0;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);
    double filtered_estimate_2 = pitch_law.getEstimatedVerticalSpeed();

    EXPECT_GT(std::abs(filtered_estimate_2 - filtered_estimate_1),
              std::abs(filtered_estimate_1 - initial_estimate) * 0.1);
}

TEST_F(VerticalSpeedEstimatorTest, EstimatorClampsToMaxClimbRate) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(1000.0);

    test_state_.altitude = 5000.0;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);

    test_state_.altitude = 10000.0;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);

    double estimated_vs = pitch_law.getEstimatedVerticalSpeed();
    EXPECT_LE(estimated_vs, 6000.0);
}

TEST_F(VerticalSpeedEstimatorTest, EstimatorClampsToMaxDescentRate) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(-1000.0);

    test_state_.altitude = 10000.0;
    pitch_law.execute(test_state_, AutopilotMode::DESCENT, ControlLawFlightPhase::DESCENT, 0.02);

    test_state_.altitude = 5000.0;
    pitch_law.execute(test_state_, AutopilotMode::DESCENT, ControlLawFlightPhase::DESCENT, 0.02);

    double estimated_vs = pitch_law.getEstimatedVerticalSpeed();
    EXPECT_GE(estimated_vs, -8000.0);
}

TEST_F(VerticalSpeedEstimatorTest, ResetClearsEstimatorState) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(1000.0);
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);
    EXPECT_TRUE(pitch_law.isVerticalSpeedEstimatorInitialized());

    pitch_law.reset();

    EXPECT_FALSE(pitch_law.isVerticalSpeedEstimatorInitialized());
    EXPECT_DOUBLE_EQ(pitch_law.getEstimatedVerticalSpeed(), 0.0);
}

TEST_F(VerticalSpeedEstimatorTest, ClimbModeProducesPositivePitchCommand) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(2000.0);

    test_state_.altitude = 5000.0;
    test_state_.vertical_speed = 0.0;

    ControlCommands commands = pitch_law.execute(test_state_, AutopilotMode::CLIMB,
                                                  ControlLawFlightPhase::CLIMB, 0.02);

    EXPECT_LT(commands.elevator, 0.0);
}

TEST_F(VerticalSpeedEstimatorTest, DescentModeProducesNegativePitchCommand) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(-2000.0);

    test_state_.altitude = 10000.0;
    test_state_.vertical_speed = 0.0;

    ControlCommands commands = pitch_law.execute(test_state_, AutopilotMode::DESCENT,
                                                  ControlLawFlightPhase::DESCENT, 0.02);

    EXPECT_GT(commands.elevator, 0.0);
}

TEST_F(VerticalSpeedEstimatorTest, GetTargetVerticalSpeedReturnsSetValue) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(1500.0);

    EXPECT_DOUBLE_EQ(pitch_law.getTargetVerticalSpeed(), 1500.0);
}

TEST_F(VerticalSpeedEstimatorTest, TargetVerticalSpeedClampedToLimits) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(5000.0);
    EXPECT_LE(pitch_law.getTargetVerticalSpeed(), 3000.0);

    pitch_law.setTargetVerticalSpeed(-5000.0);
    EXPECT_GE(pitch_law.getTargetVerticalSpeed(), -3000.0);
}

TEST_F(VerticalSpeedEstimatorTest, EstimatorHandles50HzUpdateRate) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    pitch_law.setTargetVerticalSpeed(1000.0);

    test_state_.altitude = 5000.0;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);

    for (int i = 0; i < 50; ++i) {
        test_state_.altitude += 1000.0 / 60.0 * 0.02;
        ControlCommands commands = pitch_law.execute(test_state_, AutopilotMode::CLIMB,
                                                      ControlLawFlightPhase::CLIMB, 0.02);

        EXPECT_GE(commands.elevator, -1.0);
        EXPECT_LE(commands.elevator, 1.0);
    }

    double estimated_vs = pitch_law.getEstimatedVerticalSpeed();
    EXPECT_NEAR(estimated_vs, 1000.0, 200.0);
}

TEST_F(VerticalSpeedEstimatorTest, EstimatorConvergesToSteadyState) {
    AircraftConfiguration config;
    config.max_speed = 250.0;
    config.min_speed = 65.0;
    PitchControlLaw pitch_law(config);

    const double target_vs = 1000.0;
    pitch_law.setTargetVerticalSpeed(target_vs);

    test_state_.altitude = 5000.0;
    pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, 0.02);

    double altitude_rate_per_second = target_vs / 60.0;
    double dt = 0.02;

    for (int i = 0; i < 100; ++i) {
        test_state_.altitude += altitude_rate_per_second * dt;
        pitch_law.execute(test_state_, AutopilotMode::CLIMB, ControlLawFlightPhase::CLIMB, dt);
    }

    double estimated_vs = pitch_law.getEstimatedVerticalSpeed();
    EXPECT_NEAR(estimated_vs, target_vs, 50.0);
}
