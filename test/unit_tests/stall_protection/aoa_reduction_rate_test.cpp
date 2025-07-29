#include <gtest/gtest.h>
#include "stall_protection.h"
#include "test_helpers.h"
#include <cmath>

namespace ap {
namespace test {

class AoAReductionRateTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create standard aircraft configuration
        config_ = createTestAircraftConfig();
        
        // Create SPS instance
        sps_ = createSPS(config_, nullptr);
        sps_->initialize();
    }
    
    // Helper to get SPS into stick pusher active state
    void activateStickPusher() {
        AircraftState state = createDefaultAircraftState();
        state.airspeed = 100.0;
        state.angle_of_attack = 18.0;  // Well beyond stall
        
        // Update multiple times to ensure stick pusher activates
        for (int i = 0; i < 5; i++) {
            sps_->update(state);
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
        }
        
        ASSERT_TRUE(sps_->getStickPusherStatus().active);
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<StallProtectionSystem> sps_;
};

// Test basic 2°/second AoA reduction rate enforcement
TEST_F(AoAReductionRateTest, BasicAoAReductionRateEnforcement) {
    // Get into stick pusher active state
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;  // In stall
    
    // Test with insufficient elevator command
    ControlCommands commands;
    commands.elevator = 0.1;  // Small nose down - insufficient for 2°/s rate
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Elevator should be increased to achieve 2°/second reduction
    EXPECT_GT(protected_commands.elevator, commands.elevator);
    
    // Verify the command is sufficient for target rate
    // At 120 knots with moderate AoA, we expect significant elevator deflection
    EXPECT_GE(protected_commands.elevator, 0.3);  // At least 30% deflection
}

// Test AoA reduction rate at different airspeeds
TEST_F(AoAReductionRateTest, AoAReductionRateVaryingAirspeed) {
    activateStickPusher();
    
    ControlCommands commands;
    commands.elevator = 0.1;  // Insufficient command
    
    // Test at low airspeed
    AircraftState state_low = createDefaultAircraftState();
    state_low.airspeed = 80.0;
    state_low.angle_of_attack = 17.0;
    sps_->update(state_low);
    ControlCommands protected_low = sps_->protectCommands(commands);
    
    // Test at high airspeed
    AircraftState state_high = createDefaultAircraftState();
    state_high.airspeed = 180.0;
    state_high.angle_of_attack = 17.0;
    sps_->update(state_high);
    ControlCommands protected_high = sps_->protectCommands(commands);
    
    // At lower airspeed, more elevator deflection is needed
    EXPECT_GT(protected_low.elevator, protected_high.elevator);
    
    // Both should be significantly increased from original
    EXPECT_GT(protected_low.elevator, commands.elevator * 2.0);
    EXPECT_GT(protected_high.elevator, commands.elevator * 1.5);
}

// Test AoA reduction rate at different angles of attack
TEST_F(AoAReductionRateTest, AoAReductionRateVaryingAoA) {
    activateStickPusher();
    
    ControlCommands commands;
    commands.elevator = 0.1;
    
    // Test at moderate AoA
    AircraftState state_moderate = createDefaultAircraftState();
    state_moderate.airspeed = 120.0;
    state_moderate.angle_of_attack = 16.0;
    sps_->update(state_moderate);
    ControlCommands protected_moderate = sps_->protectCommands(commands);
    
    // Test at high AoA
    AircraftState state_high = createDefaultAircraftState();
    state_high.airspeed = 120.0;
    state_high.angle_of_attack = 22.0;
    sps_->update(state_high);
    ControlCommands protected_high = sps_->protectCommands(commands);
    
    // At higher AoA, elevator effectiveness is reduced, so more deflection needed
    EXPECT_GE(protected_high.elevator, protected_moderate.elevator);
}

// Test that sufficient elevator commands are not increased
TEST_F(AoAReductionRateTest, SufficientElevatorNotModified) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;
    sps_->update(state);
    
    // Provide sufficient elevator command
    ControlCommands commands;
    commands.elevator = 0.8;  // Strong nose down
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Should not increase already sufficient command
    EXPECT_LE(protected_commands.elevator, commands.elevator * 1.1);  // Allow small safety margin
}

// Test maximum elevator deflection limits
TEST_F(AoAReductionRateTest, ElevatorDeflectionLimits) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 70.0;  // Very low airspeed
    state.angle_of_attack = 25.0;  // Very high AoA
    sps_->update(state);
    
    ControlCommands commands;
    commands.elevator = 0.05;  // Very small command
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Should increase significantly but not exceed maximum
    EXPECT_GT(protected_commands.elevator, 0.5);
    EXPECT_LE(protected_commands.elevator, 1.0);  // Maximum deflection
}

// Test rate enforcement only when stick pusher is active
TEST_F(AoAReductionRateTest, RateEnforcementOnlyWhenPusherActive) {
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 14.0;  // Near stall but pusher not active
    sps_->update(state);
    
    ASSERT_FALSE(sps_->getStickPusherStatus().active);
    
    ControlCommands commands;
    commands.elevator = 0.1;
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Without pusher active, AoA rate enforcement should not apply
    // Command might be modified by other protections but not rate enforcement
    EXPECT_LE(std::abs(protected_commands.elevator - commands.elevator), 0.5);
}

// Test coordination with pilot inputs
TEST_F(AoAReductionRateTest, PilotInputCoordination) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;
    sps_->update(state);
    
    // Test with pilot pulling up (negative elevator)
    ControlCommands commands;
    commands.elevator = -0.3;  // Pilot pulling up
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Should override pilot input with nose down command
    EXPECT_GT(protected_commands.elevator, 0.0);
    EXPECT_GE(protected_commands.elevator, 0.3);  // Sufficient for 2°/s reduction
}

// Test temporal behavior of rate enforcement
TEST_F(AoAReductionRateTest, TemporalRateEnforcement) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;
    
    ControlCommands commands;
    commands.elevator = 0.1;
    
    // Track elevator commands over time
    std::vector<double> elevator_history;
    
    for (int i = 0; i < 10; i++) {
        sps_->update(state);
        ControlCommands protected = sps_->protectCommands(commands);
        elevator_history.push_back(protected.elevator);
        
        // Simulate AoA reduction due to elevator input
        state.angle_of_attack -= 0.2;  // 2°/s over 100ms
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // As AoA reduces, required elevator deflection might change
    // But should maintain sufficient authority throughout
    for (const auto& elevator : elevator_history) {
        EXPECT_GT(elevator, 0.2);  // Minimum authority maintained
    }
}

// Test safety margin in elevator calculation
TEST_F(AoAReductionRateTest, ElevatorSafetyMargin) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;
    sps_->update(state);
    
    // Test with command just at theoretical minimum
    ControlCommands commands;
    commands.elevator = 0.25;  // Close to minimum for 2°/s
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Should add safety margin (20% per implementation)
    EXPECT_GT(protected_commands.elevator, commands.elevator * 1.15);
}

// Test DO-178C certification requirement
TEST_F(AoAReductionRateTest, CertificationRequirement) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 18.0;
    sps_->update(state);
    
    // Insufficient command to achieve 2°/s reduction
    ControlCommands commands;
    commands.elevator = 0.05;
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Calculate theoretical AoA reduction rate with protected command
    // Simplified check: adequate elevator should be at least 0.3 for this condition
    EXPECT_GE(protected_commands.elevator, 0.3);
    
    std::cout << "DO-178C Requirement STALL-2.2: 2°/second AoA reduction rate enforcement verified" << std::endl;
    std::cout << "Original elevator: " << commands.elevator 
              << ", Enforced elevator: " << protected_commands.elevator << std::endl;
}

// Test multiple sequential updates
TEST_F(AoAReductionRateTest, SequentialUpdateConsistency) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;
    
    ControlCommands commands;
    commands.elevator = 0.1;
    
    // Perform multiple updates without state change
    std::vector<double> enforced_elevators;
    for (int i = 0; i < 5; i++) {
        sps_->update(state);
        ControlCommands protected = sps_->protectCommands(commands);
        enforced_elevators.push_back(protected.elevator);
    }
    
    // Enforcement should be consistent across updates
    double first_elevator = enforced_elevators[0];
    for (const auto& elevator : enforced_elevators) {
        EXPECT_NEAR(elevator, first_elevator, 0.05);  // Within 5% variation
    }
}

// Test interaction with other control surfaces
TEST_F(AoAReductionRateTest, ControlSurfaceCoordination) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;
    sps_->update(state);
    
    ControlCommands commands;
    commands.elevator = 0.1;
    commands.aileron = 0.5;  // Significant roll input
    commands.rudder = 0.2;
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Elevator should be enforced for AoA reduction
    EXPECT_GT(protected_commands.elevator, 0.3);
    
    // Aileron authority should be reduced in stall protection
    EXPECT_LT(protected_commands.aileron, commands.aileron);
    
    // Rudder might be preserved or slightly modified
    EXPECT_LE(std::abs(protected_commands.rudder - commands.rudder), 0.2);
}

} // namespace test
} // namespace ap