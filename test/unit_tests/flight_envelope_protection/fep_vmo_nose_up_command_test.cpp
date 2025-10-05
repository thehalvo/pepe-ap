#include <gtest/gtest.h>
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include <memory>
#include <cmath>

using namespace ap;

/**
 * @brief Test fixture for FEP VMO-5 nose-up command generation
 *
 * Tests implementation of explicit nose-up pitch command generation
 * 5 knots before VMO per DO-178C Section 4.2
 */
class FEPVMONoseUpCommandTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create standard aircraft configuration
        aircraft_config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);

        // Set specific VMO parameters for testing
        aircraft_config_.envelope_limits.max_operating_speed = 350.0;  // VMO
        aircraft_config_.envelope_limits.vmo_overspeed_margin_knots = 5.0;  // VMO-5 threshold

        // Create FEP instance
        fep_ = createFEP(aircraft_config_);
        ASSERT_NE(fep_, nullptr);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
};

/**
 * Test no intervention below pre-threshold zone (VMO-7)
 */
TEST_F(FEPVMONoseUpCommandTest, NoInterventionBelowPreThreshold) {
    AircraftState state{};
    state.airspeed = 342.0;  // VMO-8 (well below threshold)
    state.altitude = 25000.0;
    state.angle_of_attack = 5.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create nose-down command
    ControlCommands commands{};
    commands.elevator = 0.3;  // Nose-down

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // No intervention should occur
    EXPECT_EQ(protected_commands.elevator, commands.elevator)
        << "No intervention should occur below VMO-7";
}

/**
 * Test system arming in pre-threshold zone (VMO-7 to VMO-5)
 */
TEST_F(FEPVMONoseUpCommandTest, SystemArmingInPreThresholdZone) {
    AircraftState state{};
    state.airspeed = 344.0;  // VMO-6 (pre-threshold zone)
    state.altitude = 25000.0;
    state.angle_of_attack = 5.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create neutral command
    ControlCommands commands{};
    commands.elevator = 0.0;

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // System should be armed but not intervening
    EXPECT_EQ(protected_commands.elevator, commands.elevator)
        << "System should be armed but not intervening in pre-threshold zone";

    // Verify system readiness by checking limits
    auto limits = fep_->getLimits();
    auto speed_limit = std::find_if(limits.begin(), limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_SPEED; });

    ASSERT_NE(speed_limit, limits.end());
    EXPECT_TRUE(speed_limit->approaching)
        << "Speed limit should show as approaching in pre-threshold zone";
}

/**
 * Test initial nose-up command at VMO-5 threshold
 */
TEST_F(FEPVMONoseUpCommandTest, InitialNoseUpCommandAtThreshold) {
    AircraftState state{};
    state.airspeed = 345.0;  // Exactly VMO-5
    state.altitude = 25000.0;
    state.angle_of_attack = 5.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create neutral command
    ControlCommands commands{};
    commands.elevator = 0.0;

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Should generate initial nose-up command
    EXPECT_LT(protected_commands.elevator, -0.05)
        << "Should generate nose-up command at VMO-5 threshold";
    EXPECT_GE(protected_commands.elevator, -0.15)
        << "Initial command should be moderate";
}

/**
 * Test graduated nose-up command in threshold zone (VMO-5 to VMO-3)
 */
TEST_F(FEPVMONoseUpCommandTest, GraduatedCommandInThresholdZone) {
    AircraftState state{};
    state.airspeed = 346.0;  // VMO-4 (threshold zone)
    state.altitude = 25000.0;
    state.angle_of_attack = 5.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create small nose-down command
    ControlCommands commands{};
    commands.elevator = 0.1;  // Small nose-down

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Should override with graduated nose-up command
    EXPECT_LT(protected_commands.elevator, 0.0)
        << "Should override with nose-up command in threshold zone";
    EXPECT_NEAR(protected_commands.elevator, -0.15, 0.05)
        << "Command should be graduated based on speed excess";
}

/**
 * Test stronger command in warning zone (VMO-3 to VMO)
 */
TEST_F(FEPVMONoseUpCommandTest, StrongerCommandInWarningZone) {
    AircraftState state{};
    state.airspeed = 348.0;  // VMO-2 (warning zone)
    state.altitude = 25000.0;
    state.angle_of_attack = 5.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create nose-down command
    ControlCommands commands{};
    commands.elevator = 0.2;  // Nose-down

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Should override with stronger nose-up command
    EXPECT_LT(protected_commands.elevator, -0.2)
        << "Should apply strong nose-up command in warning zone";
    EXPECT_GE(protected_commands.elevator, -0.4)
        << "Command should not exceed reasonable limits";
}

/**
 * Test maximum command at/above VMO
 */
TEST_F(FEPVMONoseUpCommandTest, MaximumCommandAtVMO) {
    AircraftState state{};
    state.airspeed = 351.0;  // VMO+1 (critical zone)
    state.altitude = 25000.0;
    state.angle_of_attack = 5.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create strong nose-down command
    ControlCommands commands{};
    commands.elevator = 0.5;  // Strong nose-down

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Should override with maximum nose-up command
    EXPECT_LT(protected_commands.elevator, -0.4)
        << "Should apply maximum nose-up command at/above VMO";
    EXPECT_GE(protected_commands.elevator, -0.5)
        << "Maximum command should be within design limits";
}

/**
 * Test pilot nose-up augmentation
 */
TEST_F(FEPVMONoseUpCommandTest, PilotNoseUpAugmentation) {
    AircraftState state{};
    state.airspeed = 346.0;  // VMO-4
    state.altitude = 25000.0;
    state.angle_of_attack = 5.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Pilot already commanding nose-up
    ControlCommands commands{};
    commands.elevator = -0.3;  // Pilot nose-up

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Should maintain or augment pilot command if insufficient
    EXPECT_LE(protected_commands.elevator, commands.elevator)
        << "Should not reduce pilot nose-up command";
}

/**
 * Test graduated response across speed range
 */
TEST_F(FEPVMONoseUpCommandTest, GraduatedResponseAcrossSpeedRange) {
    std::vector<double> test_speeds = {
        343.0,  // VMO-7 (pre-threshold)
        345.0,  // VMO-5 (threshold)
        346.0,  // VMO-4
        347.0,  // VMO-3
        348.0,  // VMO-2
        349.0,  // VMO-1
        350.0,  // VMO
        351.0,  // VMO+1
    };

    double previous_command = 0.0;
    bool intervention_started = false;

    for (double speed : test_speeds) {
        AircraftState state{};
        state.airspeed = speed;
        state.altitude = 25000.0;
        state.angle_of_attack = 5.0;

        ASSERT_EQ(fep_->update(state), StatusCode::OK);

        ControlCommands commands{};
        commands.elevator = 0.0;  // Neutral input

        ControlCommands protected_commands = fep_->protectCommands(commands);

        if (speed >= 345.0) {  // At or above VMO-5
            // Should have nose-up command
            EXPECT_LT(protected_commands.elevator, 0.0)
                << "Should command nose-up at speed=" << speed;
            intervention_started = true;

            // Command magnitude should increase with speed
            if (intervention_started && previous_command < 0.0) {
                EXPECT_LE(protected_commands.elevator, previous_command)
                    << "Nose-up command should increase with speed. Speed=" << speed;
            }
        }

        previous_command = protected_commands.elevator;
    }
}

/**
 * Test configurable VMO margin
 */
TEST_F(FEPVMONoseUpCommandTest, ConfigurableVMOMargin) {
    // Change VMO margin to 10 knots
    if (auto standard_fep = dynamic_cast<StandardFEP*>(fep_.get())) {
        standard_fep->setVMOOverspeedMargin(10.0);

        AircraftState state{};
        state.airspeed = 341.0;  // VMO-9 (above new VMO-10 threshold)
        state.altitude = 25000.0;
        state.angle_of_attack = 5.0;

        // Update FEP with state
        ASSERT_EQ(fep_->update(state), StatusCode::OK);

        ControlCommands commands{};
        commands.elevator = 0.0;

        // Apply FEP protection
        ControlCommands protected_commands = fep_->protectCommands(commands);

        // Should now intervene at VMO-10
        EXPECT_LT(protected_commands.elevator, 0.0)
            << "Should generate nose-up command with VMO-10 margin";
    }
}

/**
 * Test response time requirement
 */
TEST_F(FEPVMONoseUpCommandTest, ResponseTimeRequirement) {
    AircraftState state{};
    state.airspeed = 347.0;  // VMO-3
    state.altitude = 25000.0;
    state.angle_of_attack = 5.0;

    // Update FEP with state
    auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    ControlCommands commands{};
    commands.elevator = 0.2;  // Nose-down

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);
    auto end = std::chrono::steady_clock::now();

    // Measure response time
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);

    // Verify response time meets requirement
    EXPECT_LT(duration.count(), 200000)  // 200ms in microseconds
        << "VMO protection must respond within 200ms per DO-178C";

    // Verify intervention occurred
    EXPECT_LT(protected_commands.elevator, 0.0)
        << "Should have generated nose-up command";
}

/**
 * Test coordination with other protections (e.g., stall protection)
 */
TEST_F(FEPVMONoseUpCommandTest, CoordinationWithStallProtection) {
    AircraftState state{};
    state.airspeed = 346.0;  // VMO-4 (overspeed protection active)
    state.altitude = 35000.0;
    state.angle_of_attack = 13.0;  // Also approaching stall

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    ControlCommands commands{};
    commands.elevator = 0.0;

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Should not command strong nose-up that could worsen stall
    // Command should be limited or neutral when both protections conflict
    EXPECT_GE(protected_commands.elevator, -0.1)
        << "Should limit nose-up command when approaching stall";

    // Verify both protections are considered
    auto limits = fep_->getLimits();
    auto speed_limit = std::find_if(limits.begin(), limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_SPEED; });
    auto aoa_limit = std::find_if(limits.begin(), limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });

    ASSERT_NE(speed_limit, limits.end());
    ASSERT_NE(aoa_limit, limits.end());
    EXPECT_TRUE(speed_limit->approaching) << "Speed protection should be active";
    EXPECT_TRUE(aoa_limit->approaching) << "AoA protection should be active";
}