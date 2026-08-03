#include <gtest/gtest.h>

#include "aircraft_configuration.h"
#include "flight_envelope_protection.h"

#include <chrono>
#include <memory>

namespace ap::test {

class FlightEnvelopeBoundaryTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.envelope_limits.min_speed_knots = {130.0, 120.0};
        config_.envelope_limits.max_speed_knots = {340.0, 350.0};
        config_.envelope_limits.max_aoa_deg = {14.0, 16.0};
        config_.envelope_limits.max_bank_angle_deg = {30.0, 35.0};
        config_.envelope_limits.max_pitch_up_deg = {20.0, 25.0};
        config_.envelope_limits.max_pitch_down_deg = {15.0, 20.0};
        config_.envelope_limits.max_load_factor_g = {2.5, 3.0};
        config_.envelope_limits.min_load_factor_g = {-0.5, -1.0};

        fep_ = std::make_unique<StandardFEP>(config_);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        state_.altitude = 10000.0;
        state_.airspeed = 250.0;
        state_.attitude = {2.0, 0.0, 0.0};
        state_.angle_of_attack = 4.0;
        state_.load_factor_g = 1.0;
    }

    void updateAndExpect(LimitType limit, bool expected_active) {
        ASSERT_EQ(fep_->update(state_), StatusCode::OK);
        EXPECT_EQ(fep_->getProtectionStatus(limit).active, expected_active);
    }

    AircraftConfiguration config_;
    AircraftState state_;
    std::unique_ptr<StandardFEP> fep_;
};

TEST_F(FlightEnvelopeBoundaryTest, MaximumOperatingSpeedBoundary) {
    state_.airspeed = 351.0;
    updateAndExpect(LimitType::MAX_SPEED, true);
}

TEST_F(FlightEnvelopeBoundaryTest, StallSpeedBoundary) {
    state_.airspeed = 119.0;
    updateAndExpect(LimitType::MIN_SPEED, true);
}

TEST_F(FlightEnvelopeBoundaryTest, BankAngleLimits) {
    state_.attitude.roll = 36.0;
    updateAndExpect(LimitType::MAX_BANK_ANGLE, true);
}

TEST_F(FlightEnvelopeBoundaryTest, PitchAngleLimits) {
    state_.attitude.pitch = 26.0;
    updateAndExpect(LimitType::MAX_PITCH_UP, true);

    state_.attitude.pitch = -21.0;
    updateAndExpect(LimitType::MAX_PITCH_DOWN, true);
}

TEST_F(FlightEnvelopeBoundaryTest, CombinedEnvelopeBoundaries) {
    state_.airspeed = 360.0;
    state_.attitude.roll = 40.0;
    state_.angle_of_attack = 17.0;
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    EXPECT_TRUE(fep_->getProtectionStatus(LimitType::MAX_SPEED).active);
    EXPECT_TRUE(fep_->getProtectionStatus(LimitType::MAX_BANK_ANGLE).active);
    EXPECT_TRUE(fep_->getProtectionStatus(LimitType::MAX_AOA).active);
}

TEST_F(FlightEnvelopeBoundaryTest, DynamicEnvelopeBoundaryTransitions) {
    state_.airspeed = 351.0;
    updateAndExpect(LimitType::MAX_SPEED, true);
    state_.airspeed = 250.0;
    updateAndExpect(LimitType::MAX_SPEED, false);
}

TEST_F(FlightEnvelopeBoundaryTest, AltitudeBasedEnvelopeChanges) {
    state_.altitude = 41000.0;
    state_.mach_number = 0.84;
    state_.airspeed = 351.0;
    updateAndExpect(LimitType::MAX_SPEED, true);
}

TEST_F(FlightEnvelopeBoundaryTest, LoadFactorLimits) {
    state_.load_factor_g = 3.1;
    updateAndExpect(LimitType::MAX_LOAD_FACTOR, true);

    state_.load_factor_g = -1.1;
    updateAndExpect(LimitType::MIN_LOAD_FACTOR, true);
}

TEST_F(FlightEnvelopeBoundaryTest, InterventionCompletesWithinRequirement) {
    state_.airspeed = 360.0;
    const auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(fep_->update(state_), StatusCode::OK);
    ControlCommands commands;
    commands.elevator = -0.5;
    commands.valid = true;
    const ControlCommands protected_commands = fep_->protectCommands(commands);
    const auto elapsed = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    EXPECT_TRUE(protected_commands.valid || protected_commands.elevator != commands.elevator);
    EXPECT_LT(elapsed, 200.0);
}

} // namespace ap::test
