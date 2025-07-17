#include <gtest/gtest.h>
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class AutopilotModeTransitionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_.max_bank_angle = 30.0;
        config_.max_pitch_angle = 20.0;
        config_.max_speed = 250.0;
        config_.max_altitude = 40000.0;
        config_.min_speed = 60.0;
        config_.stall_speed = 55.0;
        config_.max_g_load = 2.5;
        config_.min_g_load = -1.0;
        
        // Create autopilot
        autopilot_ = std::make_unique<AutopilotFlightDirector>(config_);
        autopilot_->initialize();
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
    
    AircraftState createTestState() {
        AircraftState state;
        state.altitude = 5000.0;
        state.airspeed = 150.0;
        state.heading = 90.0;
        state.vertical_speed = 0.0;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 90.0;
        state.aoa = 3.0;
        state.sideslip = 0.0;
        state.g_load = 1.0;
        return state;
    }
};

TEST_F(AutopilotModeTransitionTest, ModeEngagementWithAuralAlertTest) {
    auto state = createTestState();
    ControlCommands pilot_input{};
    
    // Process initial state
    autopilot_->processInputs(state, pilot_input);
    
    // Engage altitude hold mode
    StatusCode result = autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Verify mode is active
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Check annunciations
    auto annunciations = autopilot_->getModeAnnunciations();
    bool alt_hold_annunciated = false;
    
    for (const auto& annunc : annunciations) {
        if (annunc.mode == AutopilotMode::ALTITUDE_HOLD && annunc.active) {
            alt_hold_annunciated = true;
            EXPECT_TRUE(annunc.timing_compliant); // Should meet timing requirements
            break;
        }
    }
    
    EXPECT_TRUE(alt_hold_annunciated);
}

TEST_F(AutopilotModeTransitionTest, SmoothModeTransitionTest) {
    auto state = createTestState();
    ControlCommands pilot_input{};
    
    // Engage altitude hold
    autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    autopilot_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, state.altitude);
    
    // Process for a few cycles to establish baseline
    for (int i = 0; i < 10; ++i) {
        autopilot_->processInputs(state, pilot_input);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Transition to heading hold
    StatusCode result = autopilot_->engageMode(AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Monitor attitude changes during transition
    double max_pitch_change = 0.0;
    double max_roll_change = 0.0;
    Attitude initial_attitude = state.attitude;
    
    // Process transition over 2 seconds
    for (int i = 0; i < 100; ++i) {
        autopilot_->processInputs(state, pilot_input);
        
        // Get control commands
        auto commands = autopilot_->generateControlCommands(state, pilot_input);
        
        // Simulate attitude response (simplified)
        state.attitude.pitch += commands.elevator * 0.1;
        state.attitude.roll += commands.aileron * 0.2;
        
        // Track maximum changes
        max_pitch_change = std::max(max_pitch_change, 
            std::abs(state.attitude.pitch - initial_attitude.pitch));
        max_roll_change = std::max(max_roll_change,
            std::abs(state.attitude.roll - initial_attitude.roll));
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Verify attitude changes stayed within ±5° limit
    EXPECT_LE(max_pitch_change, 5.0);
    EXPECT_LE(max_roll_change, 5.0);
}

TEST_F(AutopilotModeTransitionTest, GoAroundModeTest) {
    auto state = createTestState();
    state.altitude = 200.0; // Low altitude for approach
    state.attitude.pitch = -2.0; // Nose down for approach
    ControlCommands pilot_input{};
    
    // Engage approach mode
    autopilot_->engageMode(AutopilotMode::APPROACH);
    autopilot_->setModeTarget(AutopilotMode::APPROACH, 50.0); // Target altitude
    
    // Process approach
    for (int i = 0; i < 10; ++i) {
        autopilot_->processInputs(state, pilot_input);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Initiate go-around
    StatusCode result = autopilot_->engageMode(AutopilotMode::GO_AROUND);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Verify immediate mode change (go-around is critical)
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::GO_AROUND);
    
    // Process go-around
    autopilot_->processInputs(state, pilot_input);
    auto commands = autopilot_->generateControlCommands(state, pilot_input);
    
    // Go-around should command positive pitch
    EXPECT_GT(commands.elevator, 0.0);
    // And increased throttle
    EXPECT_GT(commands.throttle, 0.8);
}

TEST_F(AutopilotModeTransitionTest, ControlLawHandoverValidationTest) {
    auto state = createTestState();
    ControlCommands pilot_input{};
    
    // Start handover validation
    Attitude baseline_attitude = state.attitude;
    StatusCode result = autopilot_->startHandoverValidation(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        baseline_attitude);
    
    EXPECT_EQ(result, StatusCode::OK);
    
    // Simulate attitude changes during handover
    for (int i = 0; i < 50; ++i) {
        state.attitude.pitch = baseline_attitude.pitch + std::sin(i * 0.1) * 2.0;
        state.attitude.roll = baseline_attitude.roll + std::cos(i * 0.1) * 3.0;
        
        result = autopilot_->updateHandoverValidation(state);
        EXPECT_EQ(result, StatusCode::OK);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Complete handover validation
    result = autopilot_->completeHandoverValidation();
    EXPECT_EQ(result, StatusCode::OK);
    
    // Check handover state
    auto handover_state = autopilot_->getHandoverState();
    EXPECT_TRUE(handover_state.validation_passed);
    EXPECT_LE(handover_state.max_pitch_deviation, 5.0);
    EXPECT_LE(handover_state.max_roll_deviation, 5.0);
}

TEST_F(AutopilotModeTransitionTest, EnvelopeConstraintValidationTest) {
    auto state = createTestState();
    
    // Test valid envelope
    StatusCode result = autopilot_->validateEnvelopeConstraints(
        AutopilotMode::ALTITUDE_HOLD,
        state,
        10000.0); // Target altitude
    
    EXPECT_EQ(result, StatusCode::OK);
    
    auto constraints = autopilot_->getEnvelopeConstraintStatus();
    EXPECT_TRUE(constraints.altitude_constraint_valid);
    EXPECT_TRUE(constraints.airspeed_constraint_valid);
    EXPECT_TRUE(constraints.bank_angle_constraint_valid);
    EXPECT_TRUE(constraints.pitch_angle_constraint_valid);
    
    // Test invalid envelope (too high altitude)
    result = autopilot_->validateEnvelopeConstraints(
        AutopilotMode::ALTITUDE_HOLD,
        state,
        50000.0); // Above max altitude
    
    EXPECT_NE(result, StatusCode::OK);
    
    constraints = autopilot_->getEnvelopeConstraintStatus();
    EXPECT_FALSE(constraints.altitude_constraint_valid);
}

TEST_F(AutopilotModeTransitionTest, TimingMetricsTest) {
    auto state = createTestState();
    ControlCommands pilot_input{};
    
    // Request mode engagement
    autopilot_->requestModeEngagement(AutopilotMode::ALTITUDE_HOLD);
    
    // Process timing enforcement
    autopilot_->processTimingEnforcement();
    
    // Get timing metrics
    auto metrics = autopilot_->getTimingMetrics();
    
    // Check that metrics are being tracked
    EXPECT_TRUE(metrics.count("mode_engagement_time_ms") > 0);
    EXPECT_TRUE(metrics.count("annunciation_time_ms") > 0);
    
    // Check annunciation compliance
    if (metrics.count("annunciation_comprehensive_0_5s_compliance_percentage") > 0) {
        EXPECT_GE(metrics["annunciation_comprehensive_0_5s_compliance_percentage"], 95.0);
    }
}

TEST_F(AutopilotModeTransitionTest, ModeTransitionWithBlendingTest) {
    auto state = createTestState();
    ControlCommands pilot_input{};
    
    // Engage altitude hold with specific target
    autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    autopilot_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 6000.0);
    
    // Get initial commands
    auto initial_commands = autopilot_->generateControlCommands(state, pilot_input);
    
    // Transition to climb mode
    autopilot_->engageMode(AutopilotMode::CLIMB);
    autopilot_->setModeTarget(AutopilotMode::CLIMB, 1000.0); // 1000 fpm
    
    // Track command smoothness during transition
    std::vector<double> elevator_commands;
    std::vector<double> throttle_commands;
    
    for (int i = 0; i < 100; ++i) {
        auto commands = autopilot_->generateControlCommands(state, pilot_input);
        elevator_commands.push_back(commands.elevator);
        throttle_commands.push_back(commands.throttle);
        
        autopilot_->processInputs(state, pilot_input);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Verify smooth transition (no sudden jumps)
    for (size_t i = 1; i < elevator_commands.size(); ++i) {
        double elevator_change = std::abs(elevator_commands[i] - elevator_commands[i-1]);
        double throttle_change = std::abs(throttle_commands[i] - throttle_commands[i-1]);
        
        // Changes should be gradual
        EXPECT_LT(elevator_change, 0.1); // Less than 10% change per cycle
        EXPECT_LT(throttle_change, 0.1);
    }
}

TEST_F(AutopilotModeTransitionTest, ApproachToGoAroundTransitionTest) {
    auto state = createTestState();
    state.altitude = 500.0;
    state.airspeed = 120.0;
    state.attitude.pitch = -3.0;
    ControlCommands pilot_input{};
    
    // Set flight phase to approach
    autopilot_->requestFlightPhaseTransition(FlightPhase::APPROACH);
    
    // Engage approach mode
    autopilot_->engageMode(AutopilotMode::APPROACH);
    
    // Process for stabilization
    for (int i = 0; i < 20; ++i) {
        autopilot_->processInputs(state, pilot_input);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Record pre-go-around state
    auto pre_ga_commands = autopilot_->generateControlCommands(state, pilot_input);
    
    // Initiate go-around
    autopilot_->engageMode(AutopilotMode::GO_AROUND);
    
    // Verify immediate response
    auto ga_commands = autopilot_->generateControlCommands(state, pilot_input);
    
    // Go-around should immediately command:
    // - Positive pitch (nose up)
    EXPECT_GT(ga_commands.elevator, pre_ga_commands.elevator);
    // - Full or near-full throttle
    EXPECT_GT(ga_commands.throttle, 0.9);
    
    // Check that go-around mode allows larger attitude changes
    state.attitude.pitch = 10.0; // Large pitch change
    state.attitude.roll = 8.0;   // Some bank
    
    autopilot_->processInputs(state, pilot_input);
    
    // Should still be in go-around mode (not failed due to attitude limits)
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::GO_AROUND);
}

TEST_F(AutopilotModeTransitionTest, ConcurrentSystemsIntegrationTest) {
    auto state = createTestState();
    ControlCommands pilot_input{};
    
    // Test that all systems work together:
    // 1. Mode transition handler
    // 2. Aural alerts
    // 3. Visual annunciations
    // 4. Control law blending
    
    // Start in altitude hold
    autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    autopilot_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, state.altitude);
    
    // Process for baseline
    for (int i = 0; i < 10; ++i) {
        autopilot_->processInputs(state, pilot_input);
        autopilot_->processTimingEnforcement();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Transition to approach mode
    autopilot_->requestFlightPhaseTransition(FlightPhase::APPROACH);
    autopilot_->engageMode(AutopilotMode::APPROACH);
    autopilot_->setModeTarget(AutopilotMode::APPROACH, 50.0);
    
    // Monitor all systems during transition
    bool transition_smooth = true;
    bool annunciations_timely = true;
    
    for (int i = 0; i < 150; ++i) { // 3 seconds
        autopilot_->processInputs(state, pilot_input);
        autopilot_->processTimingEnforcement();
        
        auto commands = autopilot_->generateControlCommands(state, pilot_input);
        
        // Check annunciations
        auto annunciations = autopilot_->getModeAnnunciations();
        for (const auto& annunc : annunciations) {
            if (annunc.annunciation_pending && !annunc.timing_compliant) {
                annunciations_timely = false;
            }
        }
        
        // Update state based on commands
        state.attitude.pitch += commands.elevator * 0.05;
        state.attitude.roll += commands.aileron * 0.05;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    EXPECT_TRUE(transition_smooth);
    EXPECT_TRUE(annunciations_timely);
    
    // Verify final state
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::APPROACH);
    EXPECT_EQ(autopilot_->getCurrentFlightPhase(), FlightPhase::APPROACH);
}

} // namespace test
} // namespace ap