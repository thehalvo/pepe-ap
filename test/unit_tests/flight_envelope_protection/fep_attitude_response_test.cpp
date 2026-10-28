#include <gtest/gtest.h>

#include "aircraft_dynamics_model.h"
#include "fep_load_factor_coordinator.h"
#include "flight_envelope_protection.h"

#include <algorithm>
#include <cmath>

namespace ap {
namespace test {
namespace {

class FEPAttitudeResponseTest : public ::testing::Test {
protected:
    void SetUp() override {
        fep_config_.mass_kg = 70000.0;
        fep_config_.wing_area_m2 = 122.0;
        fep_config_.wing_span_m = 35.0;
        fep_config_.mean_aerodynamic_chord_m = 4.0;
        fep_config_.envelope_limits.max_operating_speed = 350.0;
        fep_config_.envelope_limits.max_speed_knots = {340.0, 350.0};
        fep_config_.envelope_limits.min_speed_knots = {90.0, 80.0};
        fep_config_.envelope_limits.max_aoa_deg = {15.0, 18.0};
        fep_config_.envelope_limits.min_aoa_deg = {-10.0, -15.0};
        fep_config_.envelope_limits.max_bank_angle_deg = {24.0, 30.0};
        fep_config_.envelope_limits.max_pitch_up_deg = {10.0, 15.0};
        fep_config_.envelope_limits.max_pitch_down_deg = {-10.0, -15.0};
        fep_config_.envelope_limits.max_load_factor_g = {2.5, 3.0};
        fep_config_.envelope_limits.min_load_factor_g = {-1.0, -1.5};

        dynamics_config_.mass_kg = fep_config_.mass_kg;
        dynamics_config_.wing_area_m2 = fep_config_.wing_area_m2;
        dynamics_config_.wing_span_m = fep_config_.wing_span_m;
        dynamics_config_.mean_aerodynamic_chord_m = fep_config_.mean_aerodynamic_chord_m;

        fep_ = std::make_unique<StandardFEP>(fep_config_);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        fep_->setDynamicMarginsEnabled(false);
        fep_->setLimit(LimitType::MIN_SPEED, 60.0, 50.0);
        fep_->setLimit(LimitType::MAX_SPEED, 400.0, 420.0);
        fep_->setLimit(LimitType::MAX_AOA, 50.0, 60.0);
        fep_->setLimit(LimitType::MIN_AOA, -50.0, -60.0);
        fep_->setLimit(LimitType::MAX_BANK_ANGLE, 24.0, 30.0);
        fep_->setLimit(LimitType::MAX_PITCH_UP, 10.0, 15.0);
        fep_->setLimit(LimitType::MAX_PITCH_DOWN, -10.0, -15.0);
        fep_->setLimit(LimitType::MAX_LOAD_FACTOR, 10.0, 20.0);
        fep_->setLimit(LimitType::MIN_LOAD_FACTOR, -10.0, -20.0);

        aircraft_ = std::make_unique<AircraftDynamicsModel>(dynamics_config_);
        ASSERT_TRUE(aircraft_->initialize());
    }

    AircraftState currentState() const {
        AircraftState state = aircraft_->getAircraftState();
        state.vmo = fep_config_.envelope_limits.max_operating_speed;
        return state;
    }

    ControlCommands runProtection(
        const ControlCommands& pilot_commands,
        double duration_seconds,
        double& maximum_bank,
        double& maximum_pitch,
        double& minimum_pitch) {
        constexpr double dt_seconds = 0.02;
        ControlCommands first_protected_commands;
        maximum_bank = 0.0;
        maximum_pitch = -90.0;
        minimum_pitch = 90.0;

        const size_t cycles = static_cast<size_t>(duration_seconds / dt_seconds);
        for (size_t cycle = 0; cycle < cycles; ++cycle) {
            AircraftState state = currentState();
            if (fep_->update(state) != StatusCode::OK) {
                ADD_FAILURE() << "FEP state update failed during aircraft response run";
                break;
            }
            ControlCommands protected_commands = fep_->protectCommands(pilot_commands);
            if (cycle == 0) {
                first_protected_commands = protected_commands;
            }

            aircraft_->setControls(protected_commands);
            aircraft_->update(dt_seconds);

            const AircraftState response = currentState();
            maximum_bank = std::max(maximum_bank, std::abs(response.attitude.roll));
            maximum_pitch = std::max(maximum_pitch, response.attitude.pitch);
            if (response.attitude.pitch < minimum_pitch) {
                minimum_pitch = response.attitude.pitch;
                minimum_pitch_rate_deg_s_ = response.pitch_rate;
                minimum_pitch_command_ = protected_commands.elevator;
            }
        }

        return first_protected_commands;
    }

    ap::AircraftConfiguration fep_config_;
    AircraftConfiguration dynamics_config_;
    std::unique_ptr<StandardFEP> fep_;
    std::unique_ptr<AircraftDynamicsModel> aircraft_;
    double minimum_pitch_rate_deg_s_ = 0.0;
    double minimum_pitch_command_ = 0.0;
};

TEST_F(FEPAttitudeResponseTest, AircraftModelReportsPitchAndRollRatesOnTheirOwnAxes) {
    AircraftModelState initial;
    initial.altitude = 10000.0;
    initial.airspeed = 250.0;
    initial.pitch = 8.0;
    initial.roll = 12.0;
    initial.pitch_rate_deg_s = 3.0;
    initial.roll_rate_deg_s = 7.0;
    aircraft_->setState(initial);

    const AircraftState state = currentState();
    EXPECT_NEAR(state.attitude.pitch, 8.0, 1.0e-6);
    EXPECT_NEAR(state.attitude.roll, 12.0, 1.0e-6);
    EXPECT_NEAR(state.pitch_rate, 3.0, 1.0e-6);
    EXPECT_NEAR(state.roll_rate, 7.0, 1.0e-6);

    const InertialData inertial = aircraft_->getInertialData();
    EXPECT_NEAR(inertial.pitch_rate, 3.0, 1.0e-6);
    EXPECT_NEAR(inertial.roll_rate, 7.0, 1.0e-6);
}

TEST_F(FEPAttitudeResponseTest, AircraftModelSideForceOpposesSideslip) {
    for (const double direction : {1.0, -1.0}) {
        AircraftModelState initial;
        initial.altitude = 10000.0;
        initial.airspeed = 250.0;
        initial.angle_of_attack_deg = 5.0;
        aircraft_->setState(initial);
        const Eigen::Vector3d force(0.0, direction * 3000000.0, 0.0);
        aircraft_->applyExternalForce(force, Eigen::Vector3d::Zero());
        aircraft_->update(0.02);
        aircraft_->applyExternalForce(-force, Eigen::Vector3d::Zero());
        const AircraftState state = aircraft_->getAircraftState();
        const InertialData inertial = aircraft_->getInertialData();
        ASSERT_GT(std::abs(state.sideslip_angle), 0.1);
        EXPECT_LT(state.sideslip_angle * inertial.y_acceleration, 0.0);
    }
}

TEST_F(FEPAttitudeResponseTest, BankLimitAccountsForOutwardRollMomentum) {
    AircraftModelState initial;
    initial.altitude = 10000.0;
    initial.airspeed = 250.0;
    initial.angle_of_attack_deg = 5.0;
    initial.roll = 23.0;
    initial.roll_rate_deg_s = 20.0;
    aircraft_->setState(initial);

    ControlCommands pilot_commands;
    pilot_commands.aileron = 1.0;
    pilot_commands.valid = true;

    double maximum_bank = 0.0;
    double maximum_pitch = 0.0;
    double minimum_pitch = 0.0;
    const ControlCommands first_protected = runProtection(
        pilot_commands, 5.0, maximum_bank, maximum_pitch, minimum_pitch);

    EXPECT_LT(first_protected.aileron, pilot_commands.aileron);
    EXPECT_LE(maximum_bank, fep_config_.envelope_limits.max_bank_angle_deg.hard_limit + 2.0);
}

TEST_F(FEPAttitudeResponseTest, BankLimitAccountsForNegativeRollMomentum) {
    AircraftModelState initial;
    initial.altitude = 10000.0;
    initial.airspeed = 250.0;
    initial.angle_of_attack_deg = 5.0;
    initial.roll = -23.0;
    initial.roll_rate_deg_s = -20.0;
    aircraft_->setState(initial);

    ControlCommands pilot_commands;
    pilot_commands.aileron = -1.0;
    pilot_commands.valid = true;

    double maximum_bank = 0.0;
    double maximum_pitch = 0.0;
    double minimum_pitch = 0.0;
    const ControlCommands first_protected = runProtection(
        pilot_commands, 5.0, maximum_bank, maximum_pitch, minimum_pitch);

    EXPECT_GT(first_protected.aileron, pilot_commands.aileron);
    EXPECT_LE(maximum_bank, fep_config_.envelope_limits.max_bank_angle_deg.hard_limit + 2.0);
}

TEST_F(FEPAttitudeResponseTest, PitchUpLimitAccountsForOutwardPitchMomentum) {
    AircraftModelState initial;
    initial.altitude = 10000.0;
    initial.airspeed = 250.0;
    initial.angle_of_attack_deg = 5.0;
    initial.pitch = 9.0;
    initial.pitch_rate_deg_s = 12.0;
    aircraft_->setState(initial);

    ControlCommands pilot_commands;
    pilot_commands.elevator = -1.0;
    pilot_commands.valid = true;

    double maximum_bank = 0.0;
    double maximum_pitch = 0.0;
    double minimum_pitch = 0.0;
    const ControlCommands first_protected = runProtection(
        pilot_commands, 5.0, maximum_bank, maximum_pitch, minimum_pitch);

    EXPECT_GT(first_protected.elevator, pilot_commands.elevator);
    EXPECT_LE(maximum_pitch, fep_config_.envelope_limits.max_pitch_up_deg.hard_limit + 2.0);
}

TEST_F(FEPAttitudeResponseTest, PitchDownLimitAccountsForOutwardPitchMomentum) {
    AircraftModelState initial;
    initial.altitude = 10000.0;
    initial.airspeed = 250.0;
    initial.angle_of_attack_deg = 5.0;
    initial.pitch = -9.0;
    initial.pitch_rate_deg_s = -12.0;
    aircraft_->setState(initial);

    ControlCommands pilot_commands;
    pilot_commands.elevator = 1.0;
    pilot_commands.valid = true;

    double maximum_bank = 0.0;
    double maximum_pitch = 0.0;
    double minimum_pitch = 0.0;
    const ControlCommands first_protected = runProtection(
        pilot_commands, 5.0, maximum_bank, maximum_pitch, minimum_pitch);

    EXPECT_LT(first_protected.elevator, pilot_commands.elevator);
    EXPECT_GE(minimum_pitch, fep_config_.envelope_limits.max_pitch_down_deg.hard_limit - 2.0)
        << "Minimum pitch rate " << minimum_pitch_rate_deg_s_
        << " deg/s, elevator command " << minimum_pitch_command_;
}

TEST_F(FEPAttitudeResponseTest, NegativeElevatorProducesNoseUpResponse) {
    AircraftModelState initial;
    initial.altitude = 10000.0;
    initial.airspeed = 250.0;
    initial.angle_of_attack_deg = 5.0;
    aircraft_->setState(initial);

    ControlCommands nose_up;
    nose_up.elevator = -1.0;
    aircraft_->setControls(nose_up);

    const double initial_pitch = aircraft_->getAircraftState().attitude.pitch;
    for (int cycle = 0; cycle < 20; ++cycle) {
        aircraft_->update(0.02);
    }

    EXPECT_GT(aircraft_->getAircraftState().attitude.pitch, initial_pitch);
}

TEST_F(FEPAttitudeResponseTest, OverbankRecoveryUsesMeasuredAircraftResponse) {
    constexpr double dt = 0.02;
    for (const double initial_bank : {33.0, -33.0}) {
        fep_ = std::make_unique<StandardFEP>(fep_config_);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        fep_->setDynamicMarginsEnabled(false);
        fep_->setLimit(LimitType::MIN_SPEED, 60.0, 50.0);
        fep_->setLimit(LimitType::MAX_SPEED, 400.0, 420.0);
        fep_->setLimit(LimitType::MAX_AOA, 50.0, 60.0);
        fep_->setLimit(LimitType::MIN_AOA, -50.0, -60.0);
        fep_->setLimit(LimitType::MAX_BANK_ANGLE, 24.0, 30.0);
        fep_->setLimit(LimitType::MAX_PITCH_UP, 80.0, 90.0);
        fep_->setLimit(LimitType::MAX_PITCH_DOWN, -80.0, -90.0);
        fep_->setLimit(LimitType::MAX_LOAD_FACTOR, 10.0, 20.0);
        fep_->setLimit(LimitType::MIN_LOAD_FACTOR, -10.0, -20.0);

        AircraftModelState initial;
        initial.altitude = 10000.0;
        initial.airspeed = 250.0;
        initial.angle_of_attack_deg = 5.0;
        initial.roll = initial_bank;
        aircraft_->setState(initial);

        ControlCommands pilot_commands;
        pilot_commands.throttle = 0.5;
        pilot_commands.valid = true;
        double recovery_time = 0.0;
        double maximum_bank = std::abs(initial_bank);
        AircraftState response;
        for (int cycle = 0; cycle < 250; ++cycle) {
            const AircraftState state = currentState();
            ASSERT_EQ(fep_->update(state), StatusCode::OK);
            const ControlCommands output = fep_->protectCommands(pilot_commands);
            ASSERT_LE(std::abs(output.aileron), 1.0);
            ASSERT_LE(std::abs(output.elevator), 1.0);
            aircraft_->setControls(output);
            aircraft_->update(dt);
            response = currentState();
            const double bank = std::abs(response.attitude.roll);
            maximum_bank = std::max(maximum_bank, bank);
            if (bank <= 24.0 && std::abs(response.roll_rate) < 5.0 &&
                std::abs(response.pitch_rate) < 2.0) {
                recovery_time = (cycle + 1) * dt;
                break;
            }
        }

        EXPECT_GT(recovery_time, 0.0)
            << "Initial bank " << initial_bank << ", final bank " << response.attitude.roll
            << ", roll rate " << response.roll_rate << ", pitch rate " << response.pitch_rate;
        EXPECT_LE(recovery_time, 5.0) << "Initial bank " << initial_bank;
        EXPECT_LE(maximum_bank, std::abs(initial_bank) + 2.0);
    }
}

TEST_F(FEPAttitudeResponseTest, RollActuatorFailureContinuesProtectionAfterDeadline) {
    TimePoint now = TimePoint{} + std::chrono::seconds(100);
    fep_ = std::make_unique<StandardFEP>(fep_config_, nullptr, [&now] { return now; });
    ASSERT_EQ(fep_->initialize(), StatusCode::OK);
    fep_->setDynamicMarginsEnabled(false);
    fep_->setLimit(LimitType::MIN_SPEED, 60.0, 50.0);
    fep_->setLimit(LimitType::MAX_SPEED, 400.0, 420.0);
    fep_->setLimit(LimitType::MAX_AOA, 50.0, 60.0);
    fep_->setLimit(LimitType::MIN_AOA, -50.0, -60.0);
    fep_->setLimit(LimitType::MAX_BANK_ANGLE, 24.0, 30.0);
    fep_->setLimit(LimitType::MAX_PITCH_UP, 80.0, 90.0);
    fep_->setLimit(LimitType::MAX_PITCH_DOWN, -80.0, -90.0);
    fep_->setLimit(LimitType::MAX_LOAD_FACTOR, 10.0, 20.0);
    fep_->setLimit(LimitType::MIN_LOAD_FACTOR, -10.0, -20.0);

    dynamics_config_.aileron_effectiveness = 0.0;
    aircraft_ = std::make_unique<AircraftDynamicsModel>(dynamics_config_);
    ASSERT_TRUE(aircraft_->initialize());

    AircraftModelState initial;
    initial.altitude = 10000.0;
    initial.airspeed = 250.0;
    initial.angle_of_attack_deg = 5.0;
    initial.roll = 80.0;
    aircraft_->setState(initial);
    aircraft_->applyExternalMoment(Eigen::Vector3d(2000000.0, 0.0, 0.0));

    ControlCommands pilot_commands;
    pilot_commands.throttle = 0.5;
    pilot_commands.valid = true;
    for (int cycle = 0; cycle <= 250; ++cycle) {
        AircraftState state = currentState();
        state.timestamp = now;
        ASSERT_EQ(fep_->update(state), StatusCode::OK);
        const ControlCommands output = fep_->protectCommands(pilot_commands);
        if (cycle == 250) {
            EXPECT_GT(std::abs(state.attitude.roll), 24.0);
            EXPECT_TRUE(fep_->wasRecoveryTimeoutTriggered());
            EXPECT_TRUE(fep_->isRecoveryTrajectoryActive());
            EXPECT_LT(state.attitude.roll * output.aileron, 0.0);
        }
        aircraft_->setControls(output);
        aircraft_->update(0.02);
        now += std::chrono::milliseconds(20);
    }
}

TEST_F(FEPAttitudeResponseTest, StructuralLoadProtectionUsesAircraftDynamicsLoadFactor) {
    fep_->setLimit(LimitType::MAX_LOAD_FACTOR, 2.5, 3.0);
    fep_->setLimit(LimitType::MIN_LOAD_FACTOR, -1.0, -1.5);

    AircraftModelState nominal;
    nominal.altitude = 10000.0;
    nominal.airspeed = 250.0;
    nominal.angle_of_attack_deg = 5.5;
    aircraft_->setState(nominal);

    const AircraftState nominal_state = currentState();
    const InertialData nominal_inertial = aircraft_->getInertialData();
    EXPECT_NEAR(nominal_state.nz, nominal_state.load_factor_g, 1.0e-9);
    EXPECT_NEAR(nominal_state.nz, nominal_inertial.az_g, 1.0e-9);
    EXPECT_NEAR(nominal_state.nz, 1.0, 0.12);

    AircraftModelState high_load;
    high_load.altitude = 10000.0;
    high_load.airspeed = 300.0;
    high_load.angle_of_attack_deg = 11.0;
    aircraft_->setState(high_load);

    const AircraftState dynamics_state = currentState();
    ASSERT_GT(dynamics_state.nz, fep_config_.envelope_limits.max_load_factor_g.soft_limit);
    ASSERT_LT(dynamics_state.nz, fep_config_.envelope_limits.max_load_factor_g.hard_limit);
    ASSERT_EQ(fep_->update(dynamics_state), StatusCode::OK);
    ASSERT_NE(fep_->getLoadFactorCoordinator(), nullptr);
    EXPECT_TRUE(fep_->getLoadFactorCoordinator()->isProtectionActive());

    ControlCommands pilot_commands;
    pilot_commands.elevator = -1.0;
    pilot_commands.valid = true;
    const ControlCommands protected_commands = fep_->protectCommands(pilot_commands);

    EXPECT_GT(protected_commands.elevator, pilot_commands.elevator);
    EXPECT_LE(protected_commands.elevator, 1.0);
}

} // namespace
} // namespace test
} // namespace ap
