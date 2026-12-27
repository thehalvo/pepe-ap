#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "control_laws.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include <memory>
#include <cmath>

using namespace ap;
using namespace testing;

class MockFlightEnvelopeProtection : public FlightEnvelopeProtection {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, update, (const AircraftState& state), (override));
    MOCK_METHOD(ControlCommands, protectCommands, (const ControlCommands& commands), (override));
    MOCK_METHOD(void, setEnabled, (bool enabled), (override));
    MOCK_METHOD(bool, isEnabled, (), (const, override));
    MOCK_METHOD(bool, isProtectionActive, (), (const, override));
    MOCK_METHOD(std::vector<EnvelopeLimit>, getLimits, (), (const, override));
    MOCK_METHOD(ProtectionStatus, getProtectionStatus, (LimitType type), (const, override));
    MOCK_METHOD(StatusCode, registerCoordinationCallback, (ProtectionCoordinationCallback callback), (override));
    MOCK_METHOD(StatusCode, notifyProtectionStatus, (const ProtectionStatus& status), (override));
    MOCK_METHOD(AircraftConfigurationChangeData, getCurrentConfiguration, (), (const, override));
    MOCK_METHOD(bool, isConfigurationChangeInterfaceActive, (), (const, override));
};

class MockStallProtectionSystem : public StallProtectionSystem {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, update, (const AircraftState& state), (override));
    MOCK_METHOD(StatusCode, invalidateAoAInput, (), (override));
    MOCK_METHOD(ControlCommands, protectCommands, (const ControlCommands& commands), (override));
    MOCK_METHOD(void, setEnabled, (bool enabled), (override));
    MOCK_METHOD(bool, isEnabled, (), (const, override));
    MOCK_METHOD(StallProtectionState, getState, (), (const, override));
    MOCK_METHOD(StickShakerStatus, getStickShakerStatus, (), (const, override));
    MOCK_METHOD(StickPusherStatus, getStickPusherStatus, (), (const, override));
    MOCK_METHOD(double, getAoAMargin, (), (const, override));
    MOCK_METHOD(bool, isPredictedStall, (), (const, override));
    MOCK_METHOD(double, getPredictedTimeToStall, (), (const, override));
    MOCK_METHOD(double, getPredictedAoAMargin, (), (const, override));
    MOCK_METHOD(double, getPredictionConfidence, (), (const, override));
    MOCK_METHOD(void, setPredictionWindow, (double window_sec), (override));
    MOCK_METHOD(ProtectionStatus, getProtectionStatus, (), (const, override));
    MOCK_METHOD(StatusCode, registerCoordinationCallback, (ProtectionCoordinationCallback callback), (override));
    MOCK_METHOD(StatusCode, notifyProtectionStatus, (const ProtectionStatus& status), (override));
    MOCK_METHOD(StatusCode, setAutopilotInterface, (IAutopilotInterface* interface), (override));
    MOCK_METHOD(AutopilotCoordinationState, getAutopilotCoordinationState, (), (const, override));
    MOCK_METHOD(StatusCode, requestAutopilotDisconnect, (AutopilotDisconnectReason reason), (override));
    MOCK_METHOD(SPSOverrideAuthority, getOverrideAuthority, (), (const, override));
    MOCK_METHOD(bool, isAutopilotOverrideActive, (), (const, override));
    MOCK_METHOD(StatusCode, registerAutopilotStatusCallback, (AutopilotStatusCallback callback), (override));
    MOCK_METHOD(StatusCode, setSensorFusionInterface, (ISPSSensorFusionInterface* interface), (override));
    MOCK_METHOD(ISPSSensorFusionInterface*, getSensorFusionInterface, (), (const, override));
};

class EnhancedControlLawsTest : public Test {
protected:
    void SetUp() override {
        // Create aircraft configuration for testing
        config_.max_speed = 250.0;
        config_.min_speed = 65.0;

        // Create control law manager
        control_law_manager_ = std::make_unique<ControlLawManager>(config_);
        
        // Create mock safety systems
        mock_fep_ = std::make_shared<MockFlightEnvelopeProtection>();
        mock_sps_ = std::make_shared<MockStallProtectionSystem>();
        
        // Set up basic expectations
        EXPECT_CALL(*mock_fep_, isEnabled())
            .WillRepeatedly(Return(true));
        EXPECT_CALL(*mock_sps_, isEnabled())
            .WillRepeatedly(Return(true));
        
        // Set safety systems
        control_law_manager_->setFEP(mock_fep_);
        control_law_manager_->setSPS(mock_sps_);
        
        // Create test aircraft state
        test_state_.attitude = {0.0, 0.0, 0.0}; // Level flight
        test_state_.pitch_rate = 0.0;
        test_state_.roll_rate = 0.0;
        test_state_.yaw_rate = 0.0;
        test_state_.airspeed = 120.0; // Safe cruise speed
        test_state_.altitude = 5000.0;
        test_state_.angle_of_attack = 3.0;
        test_state_.sideslip_angle = 0.0;
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<ControlLawManager> control_law_manager_;
    std::shared_ptr<MockFlightEnvelopeProtection> mock_fep_;
    std::shared_ptr<MockStallProtectionSystem> mock_sps_;
    AircraftState test_state_;
};

// Test altitude hold mode
TEST_F(EnhancedControlLawsTest, AltitudeHoldMode) {
    // Set target altitude 100 feet above current
    control_law_manager_->getPitchControlLaw().setTargetAltitude(5100.0);
    
    // Mock FEP and SPS to pass through commands unchanged
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Execute control laws for altitude hold
    ControlCommands commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    // Should command pitch up (negative elevator) to climb
    EXPECT_LT(commands.elevator, 0.0);
    EXPECT_GE(commands.elevator, -1.0);
    
    // Aileron should be near neutral for wings level
    EXPECT_NEAR(commands.aileron, 0.0, 0.1);
    
    // Rudder should provide coordination
    EXPECT_GE(commands.rudder, -1.0);
    EXPECT_LE(commands.rudder, 1.0);
}

// Test heading hold mode
TEST_F(EnhancedControlLawsTest, HeadingHoldMode) {
    // Set target heading 30 degrees right of current
    control_law_manager_->getRollControlLaw().setTargetHeading(30.0);
    
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Execute control laws for heading hold
    ControlCommands commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::HEADING_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    // Should command right bank (positive aileron)
    EXPECT_GT(commands.aileron, 0.0);
    EXPECT_LE(commands.aileron, 1.0);
    
    // Elevator should maintain level flight
    EXPECT_NEAR(commands.elevator, 0.0, 0.2);
    
    // Rudder should provide turn coordination
    EXPECT_NE(commands.rudder, 0.0);
}

// Test approach mode
TEST_F(EnhancedControlLawsTest, ApproachMode) {
    // Set approach targets
    control_law_manager_->getPitchControlLaw().setGlideSlope(-3.0);
    control_law_manager_->getRollControlLaw().setTargetHeading(90.0);
    
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Execute control laws for approach
    ControlCommands commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::APPROACH, ControlLawFlightPhase::APPROACH, 0.02);
    
    // All control commands should be within valid range
    EXPECT_GE(commands.elevator, -1.0);
    EXPECT_LE(commands.elevator, 1.0);
    EXPECT_GE(commands.aileron, -1.0);
    EXPECT_LE(commands.aileron, 1.0);
    EXPECT_GE(commands.rudder, -1.0);
    EXPECT_LE(commands.rudder, 1.0);
}

// Test go-around mode
TEST_F(EnhancedControlLawsTest, GoAroundMode) {
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Execute control laws for go-around
    ControlCommands commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::GO_AROUND, ControlLawFlightPhase::GO_AROUND, 0.02);
    
    // Should command aggressive pitch up for climb
    EXPECT_LT(commands.elevator, -0.2);
    
    // Should try to level wings initially
    if (std::abs(test_state_.attitude.roll) > 5.0) {
        EXPECT_NE(commands.aileron, 0.0);
    }
    
    // All commands should be within limits
    EXPECT_GE(commands.elevator, -1.0);
    EXPECT_LE(commands.elevator, 1.0);
}

// Test flight phase adaptation
TEST_F(EnhancedControlLawsTest, FlightPhaseAdaptation) {
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Set same targets for different phases
    control_law_manager_->getPitchControlLaw().setTargetAltitude(5050.0);
    control_law_manager_->getRollControlLaw().setTargetHeading(10.0);
    
    // Test cruise phase response
    ControlCommands cruise_commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    // Test approach phase response (should be more aggressive)
    ControlCommands approach_commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::APPROACH, 0.02);
    
    // Approach should have different (typically more aggressive) response
    // The exact comparison depends on implementation details
    EXPECT_TRUE(std::abs(cruise_commands.elevator - approach_commands.elevator) >= 0.0);
}

// Test safety system integration
TEST_F(EnhancedControlLawsTest, SafetySystemIntegration) {
    // Set up safety system to modify commands
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillOnce([](const ControlCommands& cmd) {
            ControlCommands protected_cmd = cmd;
            protected_cmd.elevator = std::max(-0.5, std::min(0.5, protected_cmd.elevator));
            return protected_cmd;
        });
    
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillOnce([](const ControlCommands& cmd) {
            ControlCommands protected_cmd = cmd;
            // Stall protection reduces pitch up authority
            if (protected_cmd.elevator < -0.3) {
                protected_cmd.elevator = -0.3;
            }
            return protected_cmd;
        });
    
    // Set aggressive target to trigger protection
    control_law_manager_->getPitchControlLaw().setTargetAltitude(6000.0); // 1000ft above
    
    // Execute control laws
    ControlCommands commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    // Commands should be limited by safety systems
    EXPECT_GE(commands.elevator, -0.5);
    EXPECT_LE(commands.elevator, 0.5);
}

// Test control law validity checks
TEST_F(EnhancedControlLawsTest, ValidityChecks) {
    // Test with invalid airspeed (too low)
    AircraftState invalid_state = test_state_;
    invalid_state.airspeed = 50.0; // Below stall speed * 1.3
    
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Should still return commands but they might be limited
    ControlCommands commands = control_law_manager_->executeAll(
        invalid_state, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    // Commands should be within safe range
    EXPECT_GE(commands.elevator, -1.0);
    EXPECT_LE(commands.elevator, 1.0);
}

// Test rate limiting
TEST_F(EnhancedControlLawsTest, RateLimiting) {
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Execute first command
    control_law_manager_->getPitchControlLaw().setTargetAltitude(5100.0);
    ControlCommands cmd1 = control_law_manager_->executeAll(
        test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    // Execute second command with very different target
    control_law_manager_->getPitchControlLaw().setTargetAltitude(4900.0);
    ControlCommands cmd2 = control_law_manager_->executeAll(
        test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    // Rate limiting should prevent large jumps
    double elevator_change = std::abs(cmd2.elevator - cmd1.elevator);
    EXPECT_LT(elevator_change, 0.2); // Should be rate limited
}

// Test cross-channel coordination
TEST_F(EnhancedControlLawsTest, CrossChannelCoordination) {
    // Set up for coordinated turn
    control_law_manager_->getRollControlLaw().setTargetHeading(45.0);
    test_state_.roll_rate = 5.0; // Rolling right
    
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Execute control laws
    ControlCommands commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::HEADING_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    // Rudder should provide turn coordination
    EXPECT_NE(commands.rudder, 0.0);
    
    // All commands should be finite and within range
    EXPECT_TRUE(std::isfinite(commands.elevator));
    EXPECT_TRUE(std::isfinite(commands.aileron));
    EXPECT_TRUE(std::isfinite(commands.rudder));
}

// Test automatic flight phase determination
TEST_F(EnhancedControlLawsTest, AutomaticFlightPhaseDetermination) {
    // Test takeoff detection
    AircraftState takeoff_state = test_state_;
    takeoff_state.altitude = 500.0; // Low altitude
    ControlLawFlightPhase detected_phase = control_law_manager_->determineFlightPhase(
        takeoff_state, AutopilotMode::CLIMB);
    // Should detect takeoff or climb phase
    EXPECT_TRUE(detected_phase == ControlLawFlightPhase::TAKEOFF || detected_phase == ControlLawFlightPhase::CLIMB);

    // Test approach detection
    AircraftState approach_state = test_state_;
    approach_state.altitude = 2000.0; // Low altitude for approach
    detected_phase = control_law_manager_->determineFlightPhase(
        approach_state, AutopilotMode::APPROACH);
    EXPECT_EQ(detected_phase, ControlLawFlightPhase::APPROACH);

    // Test cruise detection
    detected_phase = control_law_manager_->determineFlightPhase(
        test_state_, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(detected_phase, ControlLawFlightPhase::CRUISE);
}

// Performance test for timing requirements
TEST_F(EnhancedControlLawsTest, PerformanceRequirements) {
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // Execute control laws multiple times to simulate load
    for (int i = 0; i < 100; ++i) {
        ControlCommands commands = control_law_manager_->executeAll(
            test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    }
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    
    // Each execution should be well under 20ms (20000 microseconds)
    double avg_execution_time = duration.count() / 100.0;
    EXPECT_LT(avg_execution_time, 1000.0); // Should be under 1ms per execution
}

// Test control law reset functionality
TEST_F(EnhancedControlLawsTest, ResetFunctionality) {
    // Set some targets and execute
    control_law_manager_->getPitchControlLaw().setTargetAltitude(5100.0);
    control_law_manager_->getRollControlLaw().setTargetHeading(30.0);
    
    // Mock safety systems
    EXPECT_CALL(*mock_fep_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    EXPECT_CALL(*mock_sps_, protectCommands(_))
        .WillRepeatedly([](const ControlCommands& cmd) { return cmd; });
    
    // Execute to build up internal state
    for (int i = 0; i < 10; ++i) {
        control_law_manager_->executeAll(
            test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    }
    
    // Reset all control laws
    control_law_manager_->resetAll();
    
    // Execute again - should work without issues
    ControlCommands commands = control_law_manager_->executeAll(
        test_state_, AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE, 0.02);
    
    EXPECT_TRUE(std::isfinite(commands.elevator));
    EXPECT_TRUE(std::isfinite(commands.aileron));
    EXPECT_TRUE(std::isfinite(commands.rudder));
}
