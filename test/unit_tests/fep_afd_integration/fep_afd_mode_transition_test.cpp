#include "fep_afd_coordination.h"
#include "flight_envelope_protection.h"
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include "logger.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Unit tests for FEP-AFD mode transition coordination
 * 
 * These tests verify that the Flight Envelope Protection system
 * correctly coordinates with the Autopilot Flight Director
 * during mode transitions to ensure safety requirements are met.
 * 
 * Tests cover:
 * - Mode transition detection and notification
 * - Gradual envelope limit adaptation during transitions
 * - Enhanced protection during critical transitions
 * - Certification timing requirements compliance
 */
class FEPAFDModeTransitionTest : public ::testing::Test {
protected:
    void SetUp() override {
        Logger::getInstance().initialize(LogLevel::DEBUG, LogLevel::DEBUG);
        
        // Create test aircraft configuration
        aircraft_config_ = std::make_shared<AircraftConfiguration>();
        
        // Create FEP and AFD instances
        fep_ = createFEP(*aircraft_config_);
        afd_ = std::make_shared<AutopilotFlightDirector>(*aircraft_config_);
        
        // Initialize components
        fep_->initialize();
        afd_->initialize();
        
        // Create coordinator
        coordinator_ = createFEPAFDCoordinator(fep_, afd_);
        coordinator_->initialize();
    }
    
    void TearDown() override {
        // Clean up resources
        coordinator_.reset();
        afd_.reset();
        fep_.reset();
        aircraft_config_.reset();
    }
    
    // Helper to create a test aircraft state
    AircraftState createTestState() {
        AircraftState state;
        state.altitude = 10000.0;  // 10,000 ft
        state.airspeed = 200.0;    // 200 knots
        state.angle_of_attack = 3.0; // 3 degrees
        state.vertical_speed = 0.0;  // Level flight
        state.heading = 90.0;        // East
        state.attitude.pitch = 0.0;  // Level
        state.attitude.roll = 0.0;   // Wings level
        state.attitude.yaw = 0.0;    // No yaw
        return state;
    }
    
    // Helper to create a test command set
    ControlCommands createTestCommands() {
        ControlCommands commands;
        commands.elevator = 0.0;   // Neutral
        commands.aileron = 0.0;    // Neutral
        commands.rudder = 0.0;     // Neutral
        commands.throttle = 0.5;   // 50% throttle
        return commands;
    }
    
    std::shared_ptr<AircraftConfiguration> aircraft_config_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<FEPAFDCoordinator> coordinator_;
};

/**
 * @brief Test mode transition detection and notification
 */
TEST_F(FEPAFDModeTransitionTest, TestModeTransitionDetection) {
    // Set up initial mode
    ASSERT_EQ(StatusCode::OK, afd_->updateScheduledInputSnapshot(createTestState(), {}));
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::ALTITUDE_HOLD));
    ASSERT_EQ(AutopilotMode::ALTITUDE_HOLD, afd_->getActiveMode());
    
    // Notify coordinator of mode transition
    ASSERT_EQ(StatusCode::OK, coordinator_->notifyModeTransition(
        AutopilotMode::ALTITUDE_HOLD, 
        AutopilotMode::CLIMB, 
        "Test mode transition"));
    
    // Verify transition is in progress
    EXPECT_TRUE(coordinator_->isModeTransitionInProgress());
    
    // Get current transition
    ModeTransitionState transition = coordinator_->getCurrentModeTransition();
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, transition.from_mode);
    EXPECT_EQ(AutopilotMode::CLIMB, transition.to_mode);
    EXPECT_FALSE(transition.transition_complete);
    EXPECT_EQ("Test mode transition", transition.transition_reason);
    
    // Complete transition
    ASSERT_EQ(StatusCode::OK, coordinator_->completeModeTransition());
    
    // Verify transition is complete
    EXPECT_FALSE(coordinator_->isModeTransitionInProgress());
}

/**
 * @brief Test gradual envelope limit adaptation during transitions
 */
TEST_F(FEPAFDModeTransitionTest, TestGradualEnvelopeLimitAdaptation) {
    // Update state and get original limits
    AircraftState state = createTestState();
    coordinator_->update(state);
    
    // Notify coordinator of transition from CLIMB to APPROACH
    // This transition should use more restrictive limits due to approach safety requirements
    ASSERT_EQ(StatusCode::OK, coordinator_->notifyModeTransition(
        AutopilotMode::CLIMB, 
        AutopilotMode::APPROACH,
        "Test critical mode transition"));
    
    // Verify transition is in progress
    EXPECT_TRUE(coordinator_->isModeTransitionInProgress());
    
    // Update with transition in progress - this should apply transitional limits
    coordinator_->update(state);
    
    // Apply protection during transition
    ControlCommands commands = createTestCommands();
    commands.elevator = 0.8; // Set high elevator command that should be limited
    
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        commands, AutopilotMode::CLIMB, createTestCommands());
    
    // Elevator command should be limited during transition
    EXPECT_LT(std::abs(protected_commands.elevator), std::abs(commands.elevator));
    
    // Complete transition
    ASSERT_EQ(StatusCode::OK, coordinator_->completeModeTransition());
    
    // Verify transition is complete
    EXPECT_FALSE(coordinator_->isModeTransitionInProgress());
}

/**
 * @brief Test enhanced protection during critical transitions
 */
TEST_F(FEPAFDModeTransitionTest, TestEnhancedProtectionDuringCriticalTransitions) {
    // Update state
    AircraftState state = createTestState();
    coordinator_->update(state);
    
    // Notify coordinator of critical transition (APPROACH to GO_AROUND)
    ASSERT_EQ(StatusCode::OK, coordinator_->notifyModeTransition(
        AutopilotMode::APPROACH, 
        AutopilotMode::GO_AROUND,
        "Test emergency transition"));
    
    // Verify transition is in progress and requires enhanced protection
    EXPECT_TRUE(coordinator_->isModeTransitionInProgress());
    ModeTransitionState transition = coordinator_->getCurrentModeTransition();
    EXPECT_TRUE(transition.requires_enhanced_protection);
    
    // Create aggressive commands
    ControlCommands commands = createTestCommands();
    commands.elevator = 0.9;  // Very high elevator input
    commands.aileron = 0.7;   // High aileron input
    
    // Apply protection during critical transition
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        commands, AutopilotMode::APPROACH, createTestCommands());
    
    // Commands should be significantly limited during critical transition
    EXPECT_LT(std::abs(protected_commands.elevator), 0.6); // Stricter than normal limits
    EXPECT_LT(std::abs(protected_commands.aileron), 0.5);  // Stricter than normal limits
    
    // Complete transition
    ASSERT_EQ(StatusCode::OK, coordinator_->completeModeTransition());
    
    // Verify transition is complete
    EXPECT_FALSE(coordinator_->isModeTransitionInProgress());
}

/**
 * @brief Test certification timing requirements compliance
 */
TEST_F(FEPAFDModeTransitionTest, TestCertificationTimingRequirements) {
    // Update state
    AircraftState state = createTestState();
    coordinator_->update(state);
    
    // Notify coordinator of transition
    auto start_time = std::chrono::steady_clock::now();
    
    ASSERT_EQ(StatusCode::OK, coordinator_->notifyModeTransition(
        AutopilotMode::ALTITUDE_HOLD, 
        AutopilotMode::HEADING_HOLD,
        "Test timing requirements"));
    
    // Verify transition is in progress
    EXPECT_TRUE(coordinator_->isModeTransitionInProgress());
    
    ControlCommands commands = createTestCommands();
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        commands, AutopilotMode::ALTITUDE_HOLD, createTestCommands());
    (void)protected_commands;
    
    // Complete transition
    ASSERT_EQ(StatusCode::OK, coordinator_->completeModeTransition());
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    // Verify transition meets timing requirements (< 1000ms)
    EXPECT_LE(duration, 1000);
    
    // Get metrics and check timing values
    auto metrics = coordinator_->getCoordinationMetrics();
    EXPECT_GT(metrics.at("mode_transitions"), 0.0);
    EXPECT_GT(metrics.at("avg_transition_time_ms"), 0.0);
    EXPECT_GT(metrics.at("max_transition_time_ms"), 0.0);
    EXPECT_LE(metrics.at("avg_transition_time_ms"), 1000.0);
    
    // Check coordination report for certification compliance
    std::string report = coordinator_->generateCoordinationReport();
    EXPECT_TRUE(report.find("COMPLIANT") != std::string::npos);
}

/**
 * @brief Test FEP intervention during mode transition
 */
TEST_F(FEPAFDModeTransitionTest, TestFEPInterventionDuringModeTransition) {
    // Create a state approaching envelope limits
    AircraftState state = createTestState();
    state.angle_of_attack = 15.0; // High AoA that should trigger intervention
    
    // Update FEP with current state
    coordinator_->update(state);
    
    // Notify coordinator of transition
    ASSERT_EQ(StatusCode::OK, coordinator_->notifyModeTransition(
        AutopilotMode::CLIMB, 
        AutopilotMode::ALTITUDE_HOLD,
        "Test intervention during transition"));
    
    // Verify transition is in progress
    EXPECT_TRUE(coordinator_->isModeTransitionInProgress());
    
    // Create commands that would exceed limits
    ControlCommands commands = createTestCommands();
    commands.elevator = 0.9;  // Very high elevator input
    
    // Apply protection during transition - should trigger intervention
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        commands, AutopilotMode::CLIMB, createTestCommands());
    
    // Verify commands were significantly limited
    EXPECT_LT(std::abs(protected_commands.elevator), std::abs(commands.elevator));
    
    // Check intervention metrics
    auto metrics = coordinator_->getCoordinationMetrics();
    EXPECT_GE(metrics.at("total_interventions"), 1.0);
    
    // Complete transition
    ASSERT_EQ(StatusCode::OK, coordinator_->completeModeTransition());
}

} // namespace test
} // namespace ap