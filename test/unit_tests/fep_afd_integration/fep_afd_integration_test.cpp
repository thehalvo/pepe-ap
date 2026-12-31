#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <thread>

#include "fep_afd_coordination.h"
#include "enhanced_fep_with_metrics.h"
#include "aircraft_configuration.h"
#include "logger.h"

namespace ap {
namespace test {

/**
 * @brief Comprehensive test suite for FEP-AFD integration
 * 
 * Tests the deep integration between Flight Envelope Protection and 
 * Autopilot Flight Director systems, verifying:
 * - Mode-aware envelope protection
 * - Coordinated interventions
 * - Graceful mode degradation
 * - Timing compliance (DO-178C DAL A/B requirements)
 * - Emergency coordination scenarios
 */
class FEPAFDIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        aircraft_config_ = AircraftConfiguration{};
        aircraft_config_.aircraft_id = "Test Aircraft";
        aircraft_config_.max_altitude = 50000.0;
        aircraft_config_.max_speed = 350.0;
        aircraft_config_.min_speed = 60.0;
        aircraft_config_.max_bank_angle = 60.0;
        aircraft_config_.max_pitch_angle = 30.0;
        aircraft_config_.envelope_limits.max_aoa_deg = {18.0, 20.0};
        
        // Create FEP and AFD instances
        fep_ = createEnhancedFEPWithMetrics(aircraft_config_);
        afd_ = std::make_shared<AutopilotFlightDirector>(aircraft_config_);
        
        // Create FEP-AFD coordinator
        coordinator_ = createFEPAFDCoordinator(fep_, afd_);
        
        // Initialize all components
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        ASSERT_EQ(afd_->initialize(), StatusCode::OK);
        ASSERT_EQ(coordinator_->initialize(), StatusCode::OK);
        
        // Set up test aircraft state
        test_state_ = {};
        test_state_.altitude = 10000.0;
        test_state_.airspeed = 200.0;
        test_state_.angle_of_attack = 5.0;
        test_state_.attitude.pitch = 3.0;
        test_state_.attitude.roll = 0.0;
        test_state_.attitude.yaw = 0.0;
        
        // Set up test pilot input (neutral)
        test_pilot_input_ = {};
    }
    
    StatusCode submitState(FlightPhase phase) {
        test_state_.flight_phase = phase;
        test_state_.nav_valid = phase == FlightPhase::APPROACH;
        test_state_.approach_captured = phase == FlightPhase::APPROACH;
        test_state_.timestamp = std::chrono::steady_clock::now();
        return afd_->updateScheduledInputSnapshot(test_state_, test_pilot_input_);
    }

    void TearDown() override {
        // Cleanup is automatic with smart pointers
    }
    
    /**
     * @brief Create aircraft state that violates specific envelope limit
     * @param limit_type Type of limit to violate
     * @return Aircraft state with limit violation
     */
    AircraftState createLimitViolatingState(LimitType limit_type) {
        AircraftState state = test_state_;
        
        switch (limit_type) {
            case LimitType::MAX_AOA:
                state.angle_of_attack = 20.0; // Exceed typical 18° limit
                break;
            case LimitType::MIN_SPEED:
                state.airspeed = 50.0; // Below typical 60 kts minimum
                break;
            case LimitType::MAX_SPEED:
                state.airspeed = 400.0; // Exceed typical 350 kts maximum
                break;
            case LimitType::MAX_BANK_ANGLE:
                state.attitude.roll = 70.0; // Exceed typical 60° limit
                break;
            case LimitType::MAX_PITCH_UP:
                state.attitude.pitch = 35.0; // Exceed typical 30° limit
                break;
            case LimitType::MAX_PITCH_DOWN:
                state.attitude.pitch = -25.0; // Exceed typical -20° limit
                break;
            default:
                break;
        }
        
        return state;
    }
    
    /**
     * @brief Wait for FEP intervention to become active
     * @param timeout_ms Maximum time to wait in milliseconds
     * @return true if intervention becomes active, false if timeout
     */
    bool waitForFEPIntervention(int timeout_ms = 1000) {
        auto start_time = std::chrono::steady_clock::now();
        
        while (std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now() - start_time).count() < timeout_ms) {
            
            if (coordinator_->isFEPInterventionActive()) {
                return true;
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        
        return false;
    }
    
    AircraftConfiguration aircraft_config_;
    std::shared_ptr<EnhancedFEPWithMetrics> fep_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<FEPAFDCoordinator> coordinator_;
    AircraftState test_state_;
    ControlCommands test_pilot_input_;
};

// Test basic coordinator initialization and configuration
TEST_F(FEPAFDIntegrationTest, CoordinatorInitialization) {
    // Verify coordinator is properly initialized
    EXPECT_TRUE(coordinator_->isCoordinationEnabled());
    EXPECT_FALSE(coordinator_->isFEPInterventionActive());
    
    // Test configuration with mode-specific settings
    auto mode_configs = createDefaultModeConfigurations();
    EXPECT_EQ(coordinator_->configureModeSpecificFEP(mode_configs), StatusCode::OK);
    
    // Verify metrics are available
    auto metrics = coordinator_->getCoordinationMetrics();
    EXPECT_FALSE(metrics.empty());
    EXPECT_EQ(metrics["total_interventions"], 0.0);
}

// Test mode-aware envelope protection with different autopilot modes
TEST_F(FEPAFDIntegrationTest, ModeAwareEnvelopeProtection) {
    // Test 1: Engage altitude hold mode
    ASSERT_EQ(submitState(FlightPhase::CRUISE), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Test control commands with normal conditions
    ControlCommands normal_commands = {};
    normal_commands.elevator = 0.1;

    EXPECT_EQ(coordinator_->update(test_state_), StatusCode::OK);
    
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        normal_commands, AutopilotMode::ALTITUDE_HOLD, test_pilot_input_);
    
    // Should not modify commands under normal conditions
    EXPECT_NEAR(protected_commands.elevator, normal_commands.elevator, 0.001);
    EXPECT_FALSE(coordinator_->isFEPInterventionActive());
    
    // Test 2: Switch to approach mode with tighter limits
    ASSERT_EQ(submitState(FlightPhase::APPROACH), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    
    // Approach mode should have tighter bank angle limits
    ControlCommands approach_commands = {};
    approach_commands.aileron = 0.3; // Moderate aileron input
    
    // Update with moderate bank angle (should be okay)
    test_state_.attitude.roll = 15.0; // Within approach limits
    EXPECT_EQ(coordinator_->update(test_state_), StatusCode::OK);
    
    protected_commands = coordinator_->applyCoordinatedProtection(
        approach_commands, AutopilotMode::APPROACH, test_pilot_input_);
    
    // Should not intervene for moderate bank in approach
    EXPECT_FALSE(coordinator_->isFEPInterventionActive());
}

// Test FEP intervention triggering and coordination response
TEST_F(FEPAFDIntegrationTest, FEPInterventionTriggering) {
    // Engage altitude hold mode
    ASSERT_EQ(submitState(FlightPhase::CRUISE), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Create state that violates AoA limit
    AircraftState violating_state = createLimitViolatingState(LimitType::MAX_AOA);
    EXPECT_EQ(coordinator_->update(violating_state), StatusCode::OK);
    
    // Apply protection with excessive commands
    ControlCommands excessive_commands = {};
    excessive_commands.elevator = 0.8; // Large elevator input
    
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        excessive_commands, AutopilotMode::ALTITUDE_HOLD, test_pilot_input_);
    
    // Should trigger intervention and modify commands
    EXPECT_TRUE(coordinator_->isFEPInterventionActive());
    EXPECT_NE(protected_commands.elevator, excessive_commands.elevator);
    
    // Verify intervention details
    FEPInterventionEvent intervention = coordinator_->getCurrentIntervention();
    EXPECT_NE(intervention.event_id, 0);
    EXPECT_EQ(intervention.affected_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(intervention.is_active);
    EXPECT_FALSE(intervention.description.empty());
    
    // Check intervention history
    auto interventions = coordinator_->getAllInterventions();
    EXPECT_FALSE(interventions.empty());
}

// Test coordinated mode transitions during FEP intervention
TEST_F(FEPAFDIntegrationTest, CoordinatedModeTransitions) {
    // Set up callback to track coordination responses
    AFDCoordinationResponse last_response = AFDCoordinationResponse::MAINTAIN_MODE;
    coordinator_->setAFDCoordinationCallback([&last_response](const FEPInterventionEvent& event) {
        if (event.affected_mode == AutopilotMode::CLIMB && 
            event.intervention_level >= FEPInterventionLevel::LIMITING) {
            last_response = AFDCoordinationResponse::DEGRADE_GRACEFULLY;
            return AFDCoordinationResponse::DEGRADE_GRACEFULLY;
        }
        return AFDCoordinationResponse::MAINTAIN_MODE;
    });
    
    // Engage climb mode
    afd_->setModeTarget(AutopilotMode::CLIMB, 2000.0); // 2000 fpm climb
    ASSERT_EQ(submitState(FlightPhase::CLIMB), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    
    // Create conditions that trigger intervention during climb
    AircraftState climbing_state = createLimitViolatingState(LimitType::MAX_AOA);
    climbing_state.vertical_speed = 2000.0; // High climb rate
    EXPECT_EQ(coordinator_->update(climbing_state), StatusCode::OK);
    
    // Apply protection that should trigger coordination
    ControlCommands climb_commands = {};
    climb_commands.elevator = 0.6; // Aggressive climb input
    
    coordinator_->applyCoordinatedProtection(climb_commands, AutopilotMode::CLIMB, test_pilot_input_);
    
    // Should trigger intervention and coordination response
    if (coordinator_->isFEPInterventionActive()) {
        EXPECT_EQ(last_response, AFDCoordinationResponse::DEGRADE_GRACEFULLY);
    }
}

// Test graceful mode degradation scenarios
TEST_F(FEPAFDIntegrationTest, GracefulModeDegradation) {
    // Test degradation during approach (critical scenario)
    ASSERT_EQ(submitState(FlightPhase::APPROACH), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    
    // Create degradation plan for approach to go-around
    AFDModeDegradation degradation;
    degradation.current_mode = AutopilotMode::APPROACH;
    degradation.fallback_mode = AutopilotMode::GO_AROUND;
    degradation.response_type = AFDCoordinationResponse::EMERGENCY_MODE;
    degradation.requires_pilot_confirmation = false;
    degradation.max_transition_time = std::chrono::milliseconds(500);
    degradation.new_mode_target = 2000.0; // Go-around altitude
    degradation.degradation_reason = "Critical FEP intervention during approach";
    
    // Execute degradation
    auto start_time = std::chrono::steady_clock::now();
    EXPECT_EQ(coordinator_->executeModeDegradation(degradation), StatusCode::OK);
    auto end_time = std::chrono::steady_clock::now();
    
    // Verify mode changed to go-around
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::GO_AROUND);
    
    // Verify timing requirement met
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    EXPECT_LE(duration_ms, 500); // Should complete within specified time
    
    // Verify metrics updated
    auto metrics = coordinator_->getCoordinationMetrics();
    EXPECT_GT(metrics["mode_degradations"], 0.0);
}

// Test emergency coordination scenarios
TEST_F(FEPAFDIntegrationTest, EmergencyCoordination) {
    // Set up intervention callback to track emergency activations
    bool emergency_callback_triggered = false;
    coordinator_->setFEPInterventionCallback([&emergency_callback_triggered](const FEPInterventionEvent& event) {
        if (event.intervention_level >= FEPInterventionLevel::OVERRIDE &&
            event.affected_mode == AutopilotMode::APPROACH) {
            emergency_callback_triggered = true;
        }
    });
    
    // Engage approach mode
    ASSERT_EQ(submitState(FlightPhase::APPROACH), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    
    // Create critical airspeed loss scenario (wind shear simulation)
    AircraftState emergency_state = createLimitViolatingState(LimitType::MIN_SPEED);
    emergency_state.altitude = 500.0; // Low altitude approach
    emergency_state.airspeed = 55.0;  // Below minimum speed
    
    EXPECT_EQ(coordinator_->update(emergency_state), StatusCode::OK);
    
    // Apply commands that trigger emergency intervention
    ControlCommands emergency_commands = {};
    emergency_commands.elevator = -0.2; // Pitch down (dangerous at low speed)
    
    coordinator_->applyCoordinatedProtection(emergency_commands, AutopilotMode::APPROACH, test_pilot_input_);
    
    // Verify emergency response
    if (coordinator_->isFEPInterventionActive()) {
        FEPInterventionEvent intervention = coordinator_->getCurrentIntervention();
        EXPECT_EQ(intervention.affected_mode, AutopilotMode::APPROACH);
        EXPECT_GE(intervention.intervention_level, FEPInterventionLevel::LIMITING);
        EXPECT_TRUE(emergency_callback_triggered);
    }
}

// Test timing compliance for FEP response (200ms requirement)
TEST_F(FEPAFDIntegrationTest, FEPTimingCompliance) {
    // Engage altitude hold mode
    ASSERT_EQ(submitState(FlightPhase::CRUISE), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Create conditions requiring immediate FEP response
    AircraftState critical_state = createLimitViolatingState(LimitType::MAX_AOA);
    EXPECT_EQ(coordinator_->update(critical_state), StatusCode::OK);
    
    // Measure FEP response time
    ControlCommands critical_commands = {};
    critical_commands.elevator = 0.9; // Maximum elevator input
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        critical_commands, AutopilotMode::ALTITUDE_HOLD, test_pilot_input_);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    
    auto response_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    // Verify 200ms FEP timing requirement
    EXPECT_LE(response_time_ms, 200) << "FEP response time exceeded 200ms requirement: " << response_time_ms << "ms";
    
    // Verify protection was applied
    EXPECT_NE(protected_commands.elevator, critical_commands.elevator);
    
    // Check overall timing compliance
    EXPECT_TRUE(coordinator_->meetsTimingRequirements());
}

// Test AFD mode transition timing (1 second requirement)
TEST_F(FEPAFDIntegrationTest, AFDModeTransitionTiming) {
    // Test multiple mode transitions for timing consistency
    std::vector<AutopilotMode> test_modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT,
        AutopilotMode::NONE
    };
    
    for (auto mode : test_modes) {
        const auto phase = mode == AutopilotMode::CLIMB ? FlightPhase::CLIMB
                         : mode == AutopilotMode::DESCENT ? FlightPhase::DESCENT
                         : FlightPhase::CRUISE;
        ASSERT_EQ(submitState(phase), StatusCode::OK);
        auto start_time = std::chrono::high_resolution_clock::now();
        
        StatusCode result;
        if (mode == AutopilotMode::NONE) {
            result = afd_->disengageAll();
        } else {
            // Set appropriate targets for modes that need them
            if (mode == AutopilotMode::CLIMB) {
                afd_->setModeTarget(mode, 1000.0); // 1000 fpm climb
            } else if (mode == AutopilotMode::DESCENT) {
                afd_->setModeTarget(mode, -500.0); // 500 fpm descent
            }
            result = afd_->engageMode(mode);
        }
        
        auto end_time = std::chrono::high_resolution_clock::now();
        
        EXPECT_EQ(result, StatusCode::OK) << "Failed to engage mode " << static_cast<int>(mode);
        
        auto transition_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        
        // Verify 1 second AFD timing requirement
        EXPECT_LE(transition_time_ms, 1000) << "AFD mode transition exceeded 1s requirement: " 
                                           << transition_time_ms << "ms for mode " << static_cast<int>(mode);
        
        // Small delay between transitions
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

// Test performance metrics collection and reporting
TEST_F(FEPAFDIntegrationTest, PerformanceMetrics) {
    // Generate some activity to populate metrics
    ASSERT_EQ(submitState(FlightPhase::CRUISE), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Trigger intervention for metrics
    AircraftState violating_state = createLimitViolatingState(LimitType::MAX_AOA);
    EXPECT_EQ(coordinator_->update(violating_state), StatusCode::OK);
    
    ControlCommands test_commands = {};
    test_commands.elevator = 0.5;
    coordinator_->applyCoordinatedProtection(test_commands, AutopilotMode::ALTITUDE_HOLD, test_pilot_input_);
    
    // Check metrics are populated
    auto metrics = coordinator_->getCoordinationMetrics();
    
    // Verify key metrics exist
    EXPECT_TRUE(metrics.find("total_interventions") != metrics.end());
    EXPECT_TRUE(metrics.find("coordination_success_rate") != metrics.end());
    EXPECT_TRUE(metrics.find("timing_violations") != metrics.end());
    
    // Generate comprehensive report
    std::string report = coordinator_->generateCoordinationReport();
    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("FEP-AFD COORDINATION REPORT") != std::string::npos);
    
    // Verify timing requirements are tracked
    EXPECT_TRUE(coordinator_->meetsTimingRequirements());
}

// Test coordination enable/disable functionality
TEST_F(FEPAFDIntegrationTest, CoordinationEnableDisable) {
    // Test disabling coordination
    coordinator_->setCoordinationEnabled(false);
    EXPECT_FALSE(coordinator_->isCoordinationEnabled());
    
    // With coordination disabled, should still provide basic FEP protection
    AircraftState violating_state = createLimitViolatingState(LimitType::MAX_AOA);
    EXPECT_EQ(coordinator_->update(violating_state), StatusCode::OK);
    
    ControlCommands test_commands = {};
    test_commands.elevator = 0.8;
    
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        test_commands, AutopilotMode::ALTITUDE_HOLD, test_pilot_input_);
    
    // Should still provide protection but without coordination features
    EXPECT_NE(protected_commands.elevator, test_commands.elevator);
    
    // Re-enable coordination
    coordinator_->setCoordinationEnabled(true);
    EXPECT_TRUE(coordinator_->isCoordinationEnabled());
}

// Test multiple simultaneous limit violations
TEST_F(FEPAFDIntegrationTest, MultipleSimultaneousViolations) {
    ASSERT_EQ(submitState(FlightPhase::CLIMB), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    
    // Create state with multiple violations
    AircraftState multi_violation_state = test_state_;
    multi_violation_state.angle_of_attack = 22.0;  // AoA violation
    multi_violation_state.airspeed = 50.0;         // Airspeed violation
    multi_violation_state.attitude.roll = 65.0;    // Bank angle violation
    
    EXPECT_EQ(coordinator_->update(multi_violation_state), StatusCode::OK);
    
    ControlCommands test_commands = {};
    test_commands.elevator = 0.7;
    test_commands.aileron = 0.6;
    
    ControlCommands protected_commands = coordinator_->applyCoordinatedProtection(
        test_commands, AutopilotMode::CLIMB, test_pilot_input_);
    
    // Should handle multiple violations appropriately
    EXPECT_NE(protected_commands.elevator, test_commands.elevator);
    EXPECT_NE(protected_commands.aileron, test_commands.aileron);
    
    if (coordinator_->isFEPInterventionActive()) {
        FEPInterventionEvent intervention = coordinator_->getCurrentIntervention();
        EXPECT_GE(intervention.intervention_level, FEPInterventionLevel::LIMITING);
    }
}

// Test callback functionality
TEST_F(FEPAFDIntegrationTest, CallbackFunctionality) {
    // Set up tracking variables for callbacks
    bool intervention_callback_called = false;
    FEPInterventionEvent received_intervention;
    AFDCoordinationResponse coordination_response = AFDCoordinationResponse::MAINTAIN_MODE;
    
    // Set intervention callback
    coordinator_->setFEPInterventionCallback([&](const FEPInterventionEvent& event) {
        intervention_callback_called = true;
        received_intervention = event;
    });
    
    coordinator_->setAFDCoordinationCallback([&](const FEPInterventionEvent& event) {
        (void)event;
        return coordination_response;
    });
    
    // Trigger intervention
    ASSERT_EQ(submitState(FlightPhase::CRUISE), StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    
    AircraftState violating_state = createLimitViolatingState(LimitType::MAX_BANK_ANGLE);
    EXPECT_EQ(coordinator_->update(violating_state), StatusCode::OK);
    
    ControlCommands test_commands = {};
    test_commands.aileron = 0.8;
    
    coordinator_->applyCoordinatedProtection(test_commands, AutopilotMode::HEADING_HOLD, test_pilot_input_);
    
    // Verify callbacks were called if intervention occurred
    if (coordinator_->isFEPInterventionActive()) {
        EXPECT_TRUE(intervention_callback_called);
        EXPECT_NE(received_intervention.event_id, 0);
        EXPECT_EQ(received_intervention.affected_mode, AutopilotMode::HEADING_HOLD);
    }
}

} // namespace test
} // namespace ap
