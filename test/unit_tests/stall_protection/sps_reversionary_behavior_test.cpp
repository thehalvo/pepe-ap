#include <gtest/gtest.h>
#include "sps_reversionary_coordinator.h"
#include "sps_mode_override_manager.cpp" // For SPSModeOverrideManager
#include "sps_timing_validator.cpp" // For SPSTimingValidator
#include "stall_protection.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "mock_hardware_test_fixture.h"
#include <chrono>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for SPS Reversionary Behavior
 *
 * Tests coordination between Stall Protection System and Autopilot
 * per DO-178C DAL A requirements.
 */
class SPSReversionaryBehaviorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test configuration
        config_ = createTestAircraftConfiguration();

        // Create mock components
        sps_ = std::make_shared<StandardSPS>(config_);
        afd_ = createAutopilotFlightDirector(config_);
        fcc_ = createFlightControlComputer(config_);

        // Initialize components
        ASSERT_EQ(sps_->initialize(), StatusCode::OK);
        ASSERT_EQ(afd_->initialize(), StatusCode::OK);
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);

        // Create reversionary coordinator
        coordinator_ = createSPSReversionaryCoordinator(sps_, afd_, fcc_);
        ASSERT_EQ(coordinator_->initialize(), StatusCode::OK);

        // Create mode override manager
        override_manager_ = createSPSModeOverrideManager(afd_, sps_);

        // Register callbacks
        setupCallbacks();
    }

    void TearDown() override {
        coordinator_.reset();
        override_manager_.reset();
        sps_.reset();
        afd_.reset();
        fcc_.reset();
    }

    /**
     * @brief Create test aircraft state
     */
    AircraftState createTestState(double airspeed_mps, double aoa_deg, double altitude_m) {
        AircraftState state = {};
        state.timestamp = std::chrono::steady_clock::now();
        state.true_airspeed_mps = airspeed_mps;
        state.angle_of_attack_deg = aoa_deg;
        state.altitude_msl_m = altitude_m;
        state.altitude_agl_m = altitude_m;
        state.pitch_angle_deg = 5.0;
        state.bank_angle_deg = 0.0;
        state.pitch_rate_dps = 0.0;
        state.reference_speeds.vs1 = 50.0; // m/s stall speed
        state.weight_kg = 70000.0;
        state.cg_position_mac = 0.25;
        return state;
    }

    /**
     * @brief Create control commands
     */
    ControlCommands createControlCommands(double elevator, double aileron, double throttle) {
        ControlCommands commands = {};
        commands.elevator = elevator;
        commands.aileron = aileron;
        commands.throttle = throttle;
        commands.rudder = 0.0;
        return commands;
    }

    /**
     * @brief Setup test callbacks
     */
    void setupCallbacks() {
        // Register AFD notification callback
        coordinator_->registerAFDNotificationCallback(
            [this](const SPSReversionaryEvent& event) {
                last_reversionary_event_ = event;
                notification_received_ = true;
            });

        // Register pilot alert callback
        coordinator_->registerPilotAlertCallback(
            [this](const std::string& alert) {
                last_pilot_alert_ = alert;
                pilot_alert_received_ = true;
            });
    }

    /**
     * @brief Simulate approach to stall
     */
    void simulateApproachToStall() {
        // Start with normal flight
        AircraftState state = createTestState(70.0, 5.0, 3000.0); // 70 m/s, 5° AoA
        sps_->update(state);

        // Gradually increase AoA
        for (int i = 0; i < 10; ++i) {
            state.angle_of_attack_deg += 1.0;
            state.true_airspeed_mps -= 2.0;
            sps_->update(state);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    // Test components
    AircraftConfiguration config_;
    std::shared_ptr<StandardSPS> sps_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::unique_ptr<SPSReversionaryCoordinator> coordinator_;
    std::unique_ptr<SPSModeOverrideManager> override_manager_;

    // Callback tracking
    bool notification_received_ = false;
    SPSReversionaryEvent last_reversionary_event_;
    bool pilot_alert_received_ = false;
    std::string last_pilot_alert_;
};

/**
 * @brief Test basic reversionary behavior activation
 */
TEST_F(SPSReversionaryBehaviorTest, BasicReversionaryActivation) {
    // Start with autopilot engaged
    ASSERT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    // Normal flight conditions
    AircraftState state = createTestState(80.0, 5.0, 3000.0);
    ControlCommands pilot_input = createControlCommands(0.0, 0.0, 0.5);

    // Coordinate - should be inactive
    ASSERT_EQ(coordinator_->coordinate(state, pilot_input), StatusCode::OK);
    EXPECT_FALSE(coordinator_->isReversionaryModeActive());

    // Approach stall
    state.angle_of_attack_deg = 14.0; // Near stall
    state.true_airspeed_mps = 55.0;
    sps_->update(state);

    // Coordinate - should activate
    ASSERT_EQ(coordinator_->coordinate(state, pilot_input), StatusCode::OK);
    EXPECT_TRUE(coordinator_->isReversionaryModeActive());

    // Check state
    auto rev_state = coordinator_->getCurrentState();
    EXPECT_GT(rev_state.sps_blend_factor, 0.0);
    EXPECT_EQ(rev_state.sps_state, sps_->getState());
}

/**
 * @brief Test notification system
 */
TEST_F(SPSReversionaryBehaviorTest, NotificationSystem) {
    // Reset notification flag
    notification_received_ = false;

    // Start with autopilot in approach mode
    ASSERT_EQ(afd_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    // Normal conditions
    AircraftState state = createTestState(70.0, 8.0, 1000.0);
    sps_->update(state);
    coordinator_->coordinate(state, createControlCommands(0.0, 0.0, 0.5));

    // Trigger stall warning
    state.angle_of_attack_deg = 16.0;
    state.true_airspeed_mps = 52.0;
    sps_->update(state);

    // Should get notification
    coordinator_->coordinate(state, createControlCommands(0.0, 0.0, 0.5));

    // Wait for async notification
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    EXPECT_TRUE(notification_received_);
    EXPECT_EQ(last_reversionary_event_.new_state, StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(last_reversionary_event_.requires_autopilot_action);
}

/**
 * @brief Test mode override logic
 */
TEST_F(SPSReversionaryBehaviorTest, ModeOverrideLogic) {
    // Engage complex mode
    ASSERT_EQ(afd_->engageMode(AutopilotMode::VNAV), StatusCode::OK);

    // Create stall warning event
    SPSReversionaryEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.new_state = StallProtectionState::STALL_WARNING;
    event.old_state = StallProtectionState::APPROACHING_STALL;
    event.requires_autopilot_action = true;

    AircraftState state = createTestState(55.0, 15.0, 3000.0);

    // Process event
    auto decision = override_manager_->processReversionaryEvent(event, state);

    EXPECT_TRUE(decision.override_required);
    EXPECT_NE(decision.target_mode, AutopilotMode::VNAV); // Should change from VNAV
    EXPECT_FALSE(decision.immediate_action); // Not immediate for warning

    // Test stick pusher override
    event.new_state = StallProtectionState::STALL_PROTECTION;
    decision = override_manager_->processReversionaryEvent(event, state);

    EXPECT_TRUE(decision.override_required);
    EXPECT_EQ(decision.target_mode, AutopilotMode::NONE); // Should disengage
    EXPECT_TRUE(decision.immediate_action);
}

/**
 * @brief Test command blending
 */
TEST_F(SPSReversionaryBehaviorTest, CommandBlending) {
    // Set up test conditions
    AircraftState state = createTestState(60.0, 14.0, 3000.0);
    sps_->update(state);

    // Autopilot commands (nose down)
    ControlCommands autopilot_cmd = createControlCommands(-0.3, 0.0, 0.7);

    // SPS commands (nose down more aggressive)
    ControlCommands sps_cmd = createControlCommands(-0.6, 0.0, 0.9);

    // Pilot input (minimal)
    ControlCommands pilot_input = createControlCommands(-0.1, 0.0, 0.5);

    // Coordinate to set blend factor
    coordinator_->coordinate(state, pilot_input);

    // Apply blending
    auto blended = coordinator_->applyReversionaryBehavior(autopilot_cmd, sps_cmd, pilot_input);

    // Check blending occurred
    EXPECT_NE(blended.elevator, autopilot_cmd.elevator);
    EXPECT_NE(blended.elevator, sps_cmd.elevator);

    // Should be between autopilot and SPS commands
    EXPECT_LE(blended.elevator, autopilot_cmd.elevator); // More nose down
    EXPECT_GE(blended.elevator, sps_cmd.elevator);
}

/**
 * @brief Test timing requirements
 */
TEST_F(SPSReversionaryBehaviorTest, TimingRequirements) {
    SPSTimingValidator timing_validator;

    // Normal conditions
    AircraftState state = createTestState(70.0, 10.0, 3000.0);
    ControlCommands pilot_input = createControlCommands(0.0, 0.0, 0.5);

    // Measure coordination timing
    auto duration = timing_validator.measureOperation("coordination_cycle", [&]() {
        sps_->update(state);
        coordinator_->coordinate(state, pilot_input);
    });

    // Should meet 200ms requirement
    EXPECT_LE(duration.count(), 200000); // 200ms in microseconds

    // Test with reversionary active
    state.angle_of_attack_deg = 16.0;
    sps_->update(state);

    duration = timing_validator.measureOperation("reversionary_coordination", [&]() {
        coordinator_->coordinate(state, pilot_input);
        auto blended = coordinator_->applyReversionaryBehavior(
            createControlCommands(-0.2, 0.0, 0.7),
            createControlCommands(-0.5, 0.0, 0.8),
            pilot_input);
    });

    EXPECT_LE(duration.count(), 200000);

    // Check timing compliance
    EXPECT_TRUE(coordinator_->isTimingCompliant());
}

/**
 * @brief Test stick shaker coordination
 */
TEST_F(SPSReversionaryBehaviorTest, StickShakerCoordination) {
    // Engage altitude hold
    ASSERT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    // Approach stall to trigger shaker
    AircraftState state = createTestState(53.0, 17.0, 3000.0);
    sps_->setStallAoA(18.0);
    sps_->setWarningMargin(3.0); // Shaker at 15°
    sps_->update(state);

    EXPECT_EQ(sps_->getState(), StallProtectionState::STALL_WARNING);

    // Coordinate
    coordinator_->coordinate(state, createControlCommands(0.0, 0.0, 0.5));

    // Check coordination state
    auto rev_state = coordinator_->getCurrentState();
    EXPECT_TRUE(rev_state.reversionary_mode_active);
    EXPECT_FALSE(rev_state.stick_pusher_override); // Not pusher yet
    EXPECT_GT(rev_state.sps_blend_factor, 0.2); // Some blending
    EXPECT_LT(rev_state.sps_blend_factor, 0.5); // Not full authority
}

/**
 * @brief Test stick pusher override
 */
TEST_F(SPSReversionaryBehaviorTest, StickPusherOverride) {
    pilot_alert_received_ = false;

    // Engage approach mode
    ASSERT_EQ(afd_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    // Critical AoA for pusher
    AircraftState state = createTestState(50.0, 19.0, 500.0);
    sps_->setStallAoA(18.0);
    sps_->setProtectionMargin(1.0); // Pusher at 17°
    sps_->update(state);

    EXPECT_EQ(sps_->getState(), StallProtectionState::STALL_PROTECTION);

    // Coordinate
    coordinator_->coordinate(state, createControlCommands(0.0, 0.0, 0.5));

    // Check full override
    auto rev_state = coordinator_->getCurrentState();
    EXPECT_TRUE(rev_state.stick_pusher_override);
    EXPECT_GT(rev_state.sps_blend_factor, 0.8); // Nearly full SPS authority

    // Should get pilot alert
    EXPECT_TRUE(pilot_alert_received_);
    EXPECT_TRUE(last_pilot_alert_.find("STALL") != std::string::npos);

    // Mode should be overridden
    SPSReversionaryEvent event;
    event.new_state = StallProtectionState::STALL_PROTECTION;
    auto decision = override_manager_->processReversionaryEvent(event, state);
    EXPECT_EQ(decision.target_mode, AutopilotMode::NONE);
}

/**
 * @brief Test pilot intervention detection
 */
TEST_F(SPSReversionaryBehaviorTest, PilotInterventionDetection) {
    AircraftState state = createTestState(60.0, 15.0, 3000.0);

    // Initial coordination with no pilot input
    ControlCommands no_input = createControlCommands(0.0, 0.0, 0.5);
    coordinator_->coordinate(state, no_input);

    auto initial_state = coordinator_->getCurrentState();
    EXPECT_FALSE(initial_state.pilot_intervention_detected);

    // Pilot pulls back on stick
    ControlCommands pilot_pull = createControlCommands(0.5, 0.0, 0.5);
    pilot_pull.elevator_force_N = 15.0; // Significant force
    coordinator_->coordinate(state, pilot_pull);

    auto new_state = coordinator_->getCurrentState();
    EXPECT_TRUE(new_state.pilot_intervention_detected);
}

/**
 * @brief Test mode recovery after stall
 */
TEST_F(SPSReversionaryBehaviorTest, ModeRecoveryAfterStall) {
    // Start with VNAV
    ASSERT_EQ(afd_->engageMode(AutopilotMode::VNAV), StatusCode::OK);

    // Trigger override
    SPSReversionaryEvent event;
    event.new_state = StallProtectionState::STALL_WARNING;
    AircraftState stall_state = createTestState(55.0, 16.0, 3000.0);

    auto decision = override_manager_->processReversionaryEvent(event, stall_state);
    ASSERT_TRUE(decision.override_required);
    ASSERT_EQ(override_manager_->executeOverride(decision), StatusCode::OK);

    // Verify override active
    EXPECT_TRUE(override_manager_->isOverrideActive());
    EXPECT_EQ(override_manager_->getOriginalMode(), AutopilotMode::VNAV);

    // Recover from stall
    AircraftState recovered_state = createTestState(80.0, 5.0, 3000.0);
    sps_->update(recovered_state);

    // Initially cannot restore
    EXPECT_FALSE(override_manager_->canRestoreOriginalMode(recovered_state));

    // Wait and check again
    std::this_thread::sleep_for(std::chrono::seconds(11));
    EXPECT_TRUE(override_manager_->canRestoreOriginalMode(recovered_state));
}

/**
 * @brief Test certification compliance
 */
TEST_F(SPSReversionaryBehaviorTest, CertificationCompliance) {
    SPSTimingValidator validator;

    // Run multiple coordination cycles
    for (int i = 0; i < 100; ++i) {
        AircraftState state = createTestState(60.0 + i * 0.2, 10.0 + i * 0.1, 3000.0);
        ControlCommands pilot_input = createControlCommands(0.0, 0.0, 0.5);

        validator.measureOperation("test_cycle_" + std::to_string(i), [&]() {
            sps_->update(state);
            coordinator_->coordinate(state, pilot_input);
        });
    }

    // Get statistics
    auto stats = validator.getStatistics();

    // Check compliance
    EXPECT_GE(stats.compliance_percentage, 99.9); // DO-178C requirement
    EXPECT_LE(stats.max_duration_us, 200000.0);
    EXPECT_EQ(stats.violations, 0);

    // Generate report
    auto report = coordinator_->generateCertificationReport();
    EXPECT_TRUE(report.find("DO-178C Compliance") != std::string::npos);
    EXPECT_TRUE(report.find("Timing Requirement: 200ms") != std::string::npos);
}

/**
 * @brief Test edge case - rapid state transitions
 */
TEST_F(SPSReversionaryBehaviorTest, RapidStateTransitions) {
    // Simulate turbulence with rapid AoA changes
    for (int i = 0; i < 20; ++i) {
        double aoa = 10.0 + 8.0 * std::sin(i * 0.5);
        AircraftState state = createTestState(65.0, aoa, 3000.0);
        sps_->update(state);
        coordinator_->coordinate(state, createControlCommands(0.0, 0.0, 0.5));

        // Should handle rapid changes smoothly
        EXPECT_TRUE(coordinator_->isTimingCompliant());

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // System should remain stable
    auto metrics = coordinator_->getMetrics();
    EXPECT_GT(metrics["timing_compliance_percentage"], 99.0);
}

} // namespace test
} // namespace ap