#include <gtest/gtest.h>
#include "mode_specific_control_laws.h"
#include "aircraft_configuration.h"
#include <cmath>

namespace ap {
namespace test {

class ModeSpecificControlLawsTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create default aircraft configuration
        aircraft_config_.mass = 75000.0;  // kg
        aircraft_config_.wing_area = 124.6;  // m^2
        aircraft_config_.mean_aerodynamic_chord = 4.19;  // m

        // Create advanced control law manager
        control_law_manager_ = std::make_unique<AdvancedControlLawManager>(aircraft_config_);

        // Set up default aircraft state
        default_state_.altitude = 10000.0;  // ft
        default_state_.airspeed = 250.0;    // knots
        default_state_.groundspeed = 245.0;  // knots
        default_state_.heading = 90.0;      // degrees
        default_state_.track = 88.0;        // degrees
        default_state_.bank_angle = 0.0;    // degrees
        default_state_.pitch_angle = 2.0;   // degrees
        default_state_.angle_of_attack = 3.0; // degrees
        default_state_.vertical_speed = 0.0;  // ft/s
        default_state_.valid = true;
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<AdvancedControlLawManager> control_law_manager_;
    AircraftState default_state_;
};

TEST_F(ModeSpecificControlLawsTest, AltitudeHoldMode) {
    // Set mode parameters for altitude hold
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::ALT_HOLD;
    params.target_altitude = 11000.0;  // 1000 ft above current
    control_law_manager_->setModeParameters(params);

    // Execute control law
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, 0.02);

    // Verify elevator command is positive (pitch up) to climb
    EXPECT_GT(commands.elevator, 0.0);
    EXPECT_LE(commands.elevator, 1.0);
    EXPECT_TRUE(commands.valid);

    // Test altitude hold when at target altitude
    default_state_.altitude = 11000.0;
    commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, 0.02);

    // Should maintain level flight
    EXPECT_NEAR(commands.elevator, 0.0, 0.1);
}

TEST_F(ModeSpecificControlLawsTest, VerticalSpeedMode) {
    // Set mode parameters for vertical speed mode
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::VS;
    params.target_vertical_speed = 1500.0;  // ft/min climb
    control_law_manager_->setModeParameters(params);

    // Execute control law
    default_state_.vertical_speed = 0.0;  // Currently level
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::CLIMB, FlightPhase::CLIMB, 0.02);

    // Should command pitch up to achieve vertical speed
    EXPECT_GT(commands.elevator, 0.0);
    EXPECT_TRUE(commands.valid);
}

TEST_F(ModeSpecificControlLawsTest, FlightPathAngleMode) {
    // Set mode parameters for FPA mode
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::FPA;
    params.flight_path_angle = -3.0;  // 3 degree descent
    control_law_manager_->setModeParameters(params);

    // Execute control law
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::DESCENT, FlightPhase::DESCENT, 0.02);

    // Should command pitch down
    EXPECT_LT(commands.elevator, 0.0);
    EXPECT_TRUE(commands.valid);
}

TEST_F(ModeSpecificControlLawsTest, FlightLevelChangeMode) {
    // Set mode parameters for FLCH mode
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::FLCH;
    params.target_altitude = 15000.0;  // Climb
    params.target_ias = 280.0;  // Target speed
    control_law_manager_->setModeParameters(params);

    // Execute with current speed below target
    default_state_.airspeed = 250.0;
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::CLIMB, FlightPhase::CLIMB, 0.02);

    // In climb with speed below target, should pitch down slightly to accelerate
    EXPECT_TRUE(commands.valid);

    // Test descent mode
    params.target_altitude = 5000.0;  // Descent
    params.target_ias = 220.0;
    control_law_manager_->setModeParameters(params);

    default_state_.airspeed = 250.0;  // Above target speed
    commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::DESCENT, FlightPhase::DESCENT, 0.02);

    // In descent with speed above target, should pitch up slightly to decelerate
    EXPECT_GT(commands.elevator, 0.0);
}

TEST_F(ModeSpecificControlLawsTest, VnavPathMode) {
    // Set mode parameters for VNAV path mode
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::VNAV_PATH;
    params.flight_path_angle = -3.0;  // VNAV descent path
    params.vertical_deviation = 50.0;  // 50 ft above path
    control_law_manager_->setModeParameters(params);

    // Execute control law
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::VNAV, FlightPhase::DESCENT, 0.02);

    // Should command more nose down to recapture path
    EXPECT_LT(commands.elevator, 0.0);
    EXPECT_TRUE(commands.valid);
}

TEST_F(ModeSpecificControlLawsTest, HeadingSelectMode) {
    // Set mode parameters for heading select
    ModeControlParameters params;
    params.lateral_mode = LateralMode::HDG_SEL;
    params.target_heading = 180.0;  // 90 degree turn from current
    control_law_manager_->setModeParameters(params);

    // Execute control law
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, 0.02);

    // Should command right turn (positive aileron)
    EXPECT_GT(commands.aileron, 0.0);
    EXPECT_TRUE(commands.valid);
}

TEST_F(ModeSpecificControlLawsTest, LnavMode) {
    // Set mode parameters for LNAV
    ModeControlParameters params;
    params.lateral_mode = LateralMode::LNAV;
    params.target_track = 90.0;
    params.cross_track_error = 0.5;  // 0.5 nm right of track
    control_law_manager_->setModeParameters(params);

    // Execute control law
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::LNAV, FlightPhase::CRUISE, 0.02);

    // Should command left turn to intercept track
    EXPECT_LT(commands.aileron, 0.0);
    EXPECT_TRUE(commands.valid);

    // Test status output
    std::string status = control_law_manager_->getModeStatus();
    EXPECT_FALSE(status.empty());
}

TEST_F(ModeSpecificControlLawsTest, CombinedLnavVnavMode) {
    // Set mode parameters for combined LNAV/VNAV
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::VNAV_PATH;
    params.lateral_mode = LateralMode::LNAV;
    params.flight_path_angle = -2.5;
    params.vertical_deviation = -30.0;  // Below path
    params.target_track = 120.0;
    params.cross_track_error = -0.2;  // Left of track
    control_law_manager_->setModeParameters(params);

    // Execute control law
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::LNAV_VNAV, FlightPhase::CRUISE, 0.02);

    // Should have both elevator and aileron commands
    EXPECT_NE(commands.elevator, 0.0);
    EXPECT_NE(commands.aileron, 0.0);
    EXPECT_TRUE(commands.valid);
}

TEST_F(ModeSpecificControlLawsTest, ModeTransitions) {
    // Test smooth transition between modes
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::ALT_HOLD;
    params.target_altitude = 10000.0;  // Current altitude
    control_law_manager_->setModeParameters(params);

    // Execute for steady state
    ControlCommands commands1 = control_law_manager_->executeAll(
        default_state_, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, 0.02);

    // Change to VS mode
    params.vertical_mode = VerticalMode::VS;
    params.target_vertical_speed = 1000.0;
    control_law_manager_->setModeParameters(params);

    // Execute during transition
    ControlCommands commands2 = control_law_manager_->executeAll(
        default_state_, AutopilotMode::CLIMB, FlightPhase::CLIMB, 0.02);

    // Command should change but not drastically
    double command_change = std::abs(commands2.elevator - commands1.elevator);
    EXPECT_LT(command_change, 0.5);  // Smooth transition
}

TEST_F(ModeSpecificControlLawsTest, InvalidModeConditions) {
    // Test mode validity checks
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::VNAV_PATH;
    control_law_manager_->setModeParameters(params);

    // Set invalid conditions (too low altitude for VNAV)
    default_state_.altitude = 500.0;
    ControlCommands commands = control_law_manager_->executeAll(
        default_state_, AutopilotMode::VNAV, FlightPhase::APPROACH, 0.02);

    // Should revert to basic control
    EXPECT_TRUE(commands.valid);
}

TEST_F(ModeSpecificControlLawsTest, ApproachModeMapping) {
    // Test approach mode mapping
    control_law_manager_->updateControlModes(AutopilotMode::APPROACH, default_state_);
    ModeControlParameters params = control_law_manager_->getModeParameters();

    // Should map to localizer and glideslope modes
    EXPECT_EQ(params.lateral_mode, LateralMode::LOC);
    EXPECT_EQ(params.vertical_mode, VerticalMode::GS_TRACK);
}

TEST_F(ModeSpecificControlLawsTest, GoAroundModeMapping) {
    // Test go-around mode mapping
    control_law_manager_->updateControlModes(AutopilotMode::GO_AROUND, default_state_);
    ModeControlParameters params = control_law_manager_->getModeParameters();

    // Should map to GA-specific modes
    EXPECT_EQ(params.vertical_mode, VerticalMode::GA_PITCH);
    EXPECT_EQ(params.lateral_mode, LateralMode::GA_ROLL);
    EXPECT_EQ(params.speed_mode, SpeedMode::GA_THRUST);
}

TEST_F(ModeSpecificControlLawsTest, PerformanceRequirements) {
    // Test that control law execution meets timing requirements
    ModeControlParameters params;
    params.vertical_mode = VerticalMode::VNAV_PATH;
    params.lateral_mode = LateralMode::LNAV;
    control_law_manager_->setModeParameters(params);

    auto start = std::chrono::high_resolution_clock::now();

    // Execute control law 1000 times
    for (int i = 0; i < 1000; ++i) {
        ControlCommands commands = control_law_manager_->executeAll(
            default_state_, AutopilotMode::LNAV_VNAV, FlightPhase::CRUISE, 0.02);
        EXPECT_TRUE(commands.valid);
    }

    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);

    // Average execution time should be well under 1ms (requirement is 20ms cycle time)
    double avg_time_us = duration.count() / 1000.0;
    EXPECT_LT(avg_time_us, 1000.0);  // Less than 1ms average
}

} // namespace test
} // namespace ap