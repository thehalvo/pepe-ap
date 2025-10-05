#include <gtest/gtest.h>
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include <memory>
#include <cmath>

using namespace ap;

/**
 * @brief Test fixture for FEP pitch-up command limitation
 *
 * Tests implementation of formal pitch-up command limitation logic
 * to maintain AoA threshold per DO-178C Section 4.2
 */
class FEPPitchUpLimitationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create standard aircraft configuration
        aircraft_config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);

        // Set specific AoA limits for testing
        aircraft_config_.envelope_limits.max_aoa_deg.soft_limit = 12.0;  // Stick shaker
        aircraft_config_.envelope_limits.max_aoa_deg.hard_limit = 15.0;  // Maximum AoA
        aircraft_config_.envelope_limits.aoa_control_accuracy_deg = 0.5; // ±0.5° requirement

        // Create FEP instance
        fep_ = createFEP(aircraft_config_);
        ASSERT_NE(fep_, nullptr);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
};

/**
 * Test pitch-up limitation in caution zone (5° from hard limit)
 */
TEST_F(FEPPitchUpLimitationTest, CautionZoneLimitation) {
    AircraftState state{};
    state.angle_of_attack = 10.5;  // 4.5° from hard limit (caution zone)
    state.airspeed = 250.0;
    state.altitude = 10000.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create strong pitch-up command
    ControlCommands commands{};
    commands.elevator = -0.8;  // Strong nose-up

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // In caution zone (3-5° margin), should have 50-100% authority
    // At 4.5° margin, expected authority ≈ 75%
    double expected_authority = 0.5 + (4.5 - 3.0) / (5.0 - 3.0) * 0.5;
    double expected_command = commands.elevator * expected_authority;

    EXPECT_NEAR(protected_commands.elevator, expected_command, 0.1)
        << "Caution zone should apply graduated limitation";
    EXPECT_LT(protected_commands.elevator, commands.elevator)
        << "Command should be limited in caution zone";
    EXPECT_GT(protected_commands.elevator, commands.elevator * 0.5)
        << "Should maintain at least 50% authority in caution zone";
}

/**
 * Test pitch-up limitation in warning zone (3° from hard limit)
 */
TEST_F(FEPPitchUpLimitationTest, WarningZoneLimitation) {
    AircraftState state{};
    state.angle_of_attack = 13.0;  // 2° from hard limit (warning zone)
    state.airspeed = 250.0;
    state.altitude = 10000.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create moderate pitch-up command
    ControlCommands commands{};
    commands.elevator = -0.5;  // Moderate nose-up

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // In warning zone (1-3° margin), should have 10-50% authority
    // At 2° margin, expected authority ≈ 30%
    double expected_authority = 0.1 + (2.0 - 1.0) / (3.0 - 1.0) * 0.4;
    double expected_command = commands.elevator * expected_authority;

    EXPECT_NEAR(protected_commands.elevator, expected_command, 0.1)
        << "Warning zone should apply moderate limitation";
    EXPECT_LE(protected_commands.elevator, commands.elevator * 0.5)
        << "Should have reduced authority in warning zone";
    EXPECT_GE(protected_commands.elevator, commands.elevator * 0.1)
        << "Should maintain at least 10% authority";
}

/**
 * Test pitch-up limitation in critical zone (1° from hard limit)
 */
TEST_F(FEPPitchUpLimitationTest, CriticalZoneLimitation) {
    AircraftState state{};
    state.angle_of_attack = 14.5;  // 0.5° from hard limit (critical zone)
    state.airspeed = 250.0;
    state.altitude = 10000.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create pitch-up command
    ControlCommands commands{};
    commands.elevator = -0.3;  // Light nose-up

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // In critical zone (≤1° margin), should have max 10% authority
    // At 0.5° margin, expected authority = 0.5 / 1.0 * 0.1 = 5%
    double expected_authority = 0.5 / 1.0 * 0.1;
    double expected_command = commands.elevator * expected_authority;

    EXPECT_NEAR(protected_commands.elevator, expected_command, 0.05)
        << "Critical zone should severely limit pitch-up";
    EXPECT_LE(std::abs(protected_commands.elevator), std::abs(commands.elevator) * 0.1)
        << "Should have maximum 10% authority in critical zone";
}

/**
 * Test complete override when exceeding hard limit
 */
TEST_F(FEPPitchUpLimitationTest, ExceedingHardLimitOverride) {
    AircraftState state{};
    state.angle_of_attack = 15.5;  // Exceeding hard limit
    state.airspeed = 250.0;
    state.altitude = 10000.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create pitch-up command
    ControlCommands commands{};
    commands.elevator = -0.5;  // Pilot trying to pitch up further

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // When exceeding hard limit, should override with nose-down command
    EXPECT_GT(protected_commands.elevator, 0.0)
        << "Should command nose-down when exceeding hard limit";

    // Corrective command should be proportional to excess
    double aoa_excess = state.angle_of_attack - 15.0;
    double min_corrective = aoa_excess * 0.2;
    EXPECT_GE(protected_commands.elevator, min_corrective)
        << "Corrective command should be proportional to AoA excess";
}

/**
 * Test AoA accuracy requirement (±0.5°)
 */
TEST_F(FEPPitchUpLimitationTest, AoAAccuracyRequirement) {
    AircraftState state{};
    state.angle_of_attack = 14.2;  // 0.8° from hard limit
    state.airspeed = 250.0;
    state.altitude = 10000.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create pitch-up command that would violate accuracy
    ControlCommands commands{};
    commands.elevator = -0.4;  // Would increase AoA by ~0.2° per cycle

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Calculate expected AoA change (simplified model)
    double expected_aoa_change = -protected_commands.elevator * 0.5;
    double predicted_aoa = state.angle_of_attack + expected_aoa_change;

    // Verify predicted AoA maintains ±0.5° accuracy
    EXPECT_LE(predicted_aoa, 15.0 - 0.5)
        << "Must maintain AoA below hard limit minus accuracy margin";

    // Command should be limited to maintain accuracy
    double max_safe_change = (14.5 - state.angle_of_attack);
    double max_safe_command = -max_safe_change / 0.5;
    EXPECT_GE(protected_commands.elevator, max_safe_command)
        << "Command should be limited to maintain accuracy requirement";
}

/**
 * Test no limitation when AoA is safe
 */
TEST_F(FEPPitchUpLimitationTest, NoLimitationInSafeZone) {
    AircraftState state{};
    state.angle_of_attack = 8.0;  // 7° from hard limit (safe)
    state.airspeed = 250.0;
    state.altitude = 10000.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create pitch-up command
    ControlCommands commands{};
    commands.elevator = -0.6;  // Normal nose-up

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Outside caution zone (>5° margin), should have no limitation
    EXPECT_EQ(protected_commands.elevator, commands.elevator)
        << "No limitation should be applied in safe zone";
}

/**
 * Test pitch-down commands are not limited
 */
TEST_F(FEPPitchUpLimitationTest, PitchDownNotLimited) {
    AircraftState state{};
    state.angle_of_attack = 14.0;  // Close to hard limit
    state.airspeed = 250.0;
    state.altitude = 10000.0;

    // Update FEP with state
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create pitch-down command
    ControlCommands commands{};
    commands.elevator = 0.5;  // Nose-down

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);

    // Pitch-down commands should not be limited by AoA protection
    EXPECT_EQ(protected_commands.elevator, commands.elevator)
        << "Pitch-down commands should not be limited by AoA protection";
}

/**
 * Test graduated limitation across zones
 */
TEST_F(FEPPitchUpLimitationTest, GraduatedLimitationAcrossZones) {
    // Test multiple AoA values to verify smooth graduation
    std::vector<double> test_aoas = {
        9.0,   // Safe zone (6° margin)
        10.5,  // Caution zone (4.5° margin)
        12.0,  // Caution/Warning boundary (3° margin)
        13.5,  // Warning zone (1.5° margin)
        14.0,  // Warning/Critical boundary (1° margin)
        14.5,  // Critical zone (0.5° margin)
    };

    double previous_authority = 1.0;
    ControlCommands commands{};
    commands.elevator = -0.5;  // Consistent pitch-up command

    for (double aoa : test_aoas) {
        AircraftState state{};
        state.angle_of_attack = aoa;
        state.airspeed = 250.0;
        state.altitude = 10000.0;

        ASSERT_EQ(fep_->update(state), StatusCode::OK);
        ControlCommands protected_commands = fep_->protectCommands(commands);

        // Calculate authority (ratio of protected to original)
        double authority = protected_commands.elevator / commands.elevator;

        // Authority should decrease as AoA increases
        EXPECT_LE(authority, previous_authority)
            << "Authority should decrease as AoA approaches limit. AoA=" << aoa;

        // Verify smooth transition (no sudden jumps)
        if (aoa > 10.0 && aoa < 15.0) {  // Within protection zones
            double authority_change = previous_authority - authority;
            EXPECT_LE(authority_change, 0.3)
                << "Authority change should be gradual. AoA=" << aoa;
        }

        previous_authority = authority;
    }
}

/**
 * Test protection response time requirement (200ms)
 * Note: This is a simplified test - full timing validation requires HIL testing
 */
TEST_F(FEPPitchUpLimitationTest, ProtectionResponseTime) {
    AircraftState state{};
    state.angle_of_attack = 14.5;  // Critical zone
    state.airspeed = 250.0;
    state.altitude = 10000.0;

    // Update FEP with state
    auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    // Create pitch-up command
    ControlCommands commands{};
    commands.elevator = -0.5;

    // Apply FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);
    auto end = std::chrono::steady_clock::now();

    // Measure response time
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);

    // Verify response time is well under 200ms requirement
    // Note: Unit test environment is much faster than real system
    EXPECT_LT(duration.count(), 200000)  // 200ms in microseconds
        << "Protection must respond within 200ms per DO-178C";
}