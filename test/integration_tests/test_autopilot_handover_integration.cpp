#include <gtest/gtest.h>
#include "autopilot_flight_director.h"
#include "smooth_control_law_handover_validator.h"
#include <thread>
#include <chrono>

using namespace ap;
using namespace std::chrono_literals;

/**
 * @brief Integration test for Autopilot Flight Director with smooth control law handover validation
 *
 * Tests the complete integration of handover validation within the autopilot system
 * to ensure DO-178C Section 2.1 compliance for mode transitions.
 */
class AutopilotHandoverIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        aircraft_config_.max_bank_angle = 30.0;
        aircraft_config_.max_pitch_angle = 20.0;
        aircraft_config_.max_speed = 250.0;
        aircraft_config_.max_altitude = 45000.0;
        aircraft_config_.min_speed = 60.0;

        // Create autopilot flight director
        autopilot = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        autopilot->initialize();

        // Set up initial aircraft state
        aircraft_state_.altitude = 10000.0;
        aircraft_state_.airspeed = 200.0;
        aircraft_state_.heading = 90.0;
        aircraft_state_.attitude.pitch = 0.0;
        aircraft_state_.attitude.roll = 0.0;
        aircraft_state_.attitude.yaw = 90.0;
        aircraft_state_.vertical_speed = 0.0;

        // Set up neutral pilot input
        pilot_input_.pitch_command = 0.0;
        pilot_input_.roll_command = 0.0;
        pilot_input_.yaw_command = 0.0;
        pilot_input_.throttle_command = 0.5;
    }

    void simulateSmoothModeTransition(AutopilotMode from_mode, AutopilotMode to_mode,
                                     double duration_ms = 1000.0) {
        // Engage initial mode
        autopilot->engageMode(from_mode);
        autopilot->processInputs(aircraft_state_, pilot_input_);
        std::this_thread::sleep_for(100ms);

        // Request mode transition
        StatusCode result = autopilot->requestModeEngagement(to_mode);
        EXPECT_EQ(result, StatusCode::OK);

        // Simulate gradual attitude changes during transition
        const int steps = static_cast<int>(duration_ms / 50);
        const double pitch_change_per_step = 3.0 / steps;  // Total 3° change
        const double roll_change_per_step = -2.0 / steps;  // Total -2° change

        for (int i = 0; i < steps; i++) {
            // Simulate control law blending
            aircraft_state_.attitude.pitch += pitch_change_per_step;
            aircraft_state_.attitude.roll += roll_change_per_step;

            // Process autopilot with updated state
            autopilot->processInputs(aircraft_state_, pilot_input_);

            std::this_thread::sleep_for(50ms);
        }
    }

    void simulateAbruptModeTransition(AutopilotMode from_mode, AutopilotMode to_mode,
                                    double pitch_jump = 7.0) {
        // Engage initial mode
        autopilot->engageMode(from_mode);
        autopilot->processInputs(aircraft_state_, pilot_input_);
        std::this_thread::sleep_for(100ms);

        // Request mode transition
        autopilot->requestModeEngagement(to_mode);

        // Simulate abrupt attitude change
        aircraft_state_.attitude.pitch += pitch_jump;

        // Process with sudden change
        autopilot->processInputs(aircraft_state_, pilot_input_);
    }

    // Test fixture members
    std::unique_ptr<AutopilotFlightDirector> autopilot;
    AircraftConfiguration aircraft_config_;
    AircraftState aircraft_state_;
    ControlCommands pilot_input_;
};

// Integration Test Cases

TEST_F(AutopilotHandoverIntegrationTest, SmoothAltitudeToHeadingHoldTest) {
    // Test smooth transition from ALTITUDE_HOLD to HEADING_HOLD

    // Set altitude target
    autopilot->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0);

    // Simulate smooth transition
    simulateSmoothModeTransition(AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD);

    // Verify mode changed successfully
    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::HEADING_HOLD);

    // Get handover state
    auto handover_state = autopilot->getHandoverState();
    EXPECT_TRUE(handover_state.validation_passed);
    EXPECT_LE(handover_state.max_pitch_deviation, 5.0);
    EXPECT_LE(handover_state.max_roll_deviation, 5.0);
    EXPECT_LE(handover_state.max_yaw_deviation, 5.0);

    // Check timing metrics
    auto timing_metrics = autopilot->getTimingMetrics();
    EXPECT_GT(timing_metrics["last_mode_engagement_time_ms"], 0.0);
    EXPECT_LE(timing_metrics["last_mode_engagement_time_ms"], 1000.0);  // Within 1 second
}

TEST_F(AutopilotHandoverIntegrationTest, ViolationDuringApproachTest) {
    // Test constraint violation during approach mode transition

    // Set aircraft in approach phase
    aircraft_state_.altitude = 2000.0;
    aircraft_state_.airspeed = 140.0;
    autopilot->requestFlightPhaseTransition(FlightPhase::APPROACH);

    // Attempt abrupt transition to APPROACH mode
    simulateAbruptModeTransition(AutopilotMode::ALTITUDE_HOLD, AutopilotMode::APPROACH, 6.5);

    // Process a few more cycles to complete validation
    for (int i = 0; i < 5; i++) {
        autopilot->processInputs(aircraft_state_, pilot_input_);
        std::this_thread::sleep_for(50ms);
    }

    // Check handover state
    auto handover_state = autopilot->getHandoverState();
    EXPECT_FALSE(handover_state.validation_passed);
    EXPECT_GT(handover_state.max_pitch_deviation, 5.0);

    // Verify metrics tracked the violation
    auto validation_metrics = autopilot->getHandoverValidationMetrics();
    EXPECT_GE(validation_metrics.constraint_violations, 1);
}

TEST_F(AutopilotHandoverIntegrationTest, EmergencyGoAroundTest) {
    // Test relaxed constraints for emergency go-around

    // Configure for approach
    aircraft_state_.altitude = 500.0;
    aircraft_state_.airspeed = 130.0;
    autopilot->requestFlightPhaseTransition(FlightPhase::APPROACH);
    autopilot->engageMode(AutopilotMode::APPROACH);

    // Simulate go-around with larger attitude changes
    aircraft_state_.attitude.pitch = -2.0;  // Slight descent attitude

    autopilot->requestModeEngagement(AutopilotMode::GO_AROUND);

    // Simulate aggressive pitch-up for go-around
    const int steps = 10;
    for (int i = 0; i < steps; i++) {
        aircraft_state_.attitude.pitch += 0.7;  // Total 7° change
        aircraft_state_.altitude += 20.0;
        aircraft_state_.airspeed += 2.0;

        autopilot->processInputs(aircraft_state_, pilot_input_);
        std::this_thread::sleep_for(50ms);
    }

    // Emergency maneuvers may have relaxed constraints
    EXPECT_EQ(autopilot->getActiveMode(), AutopilotMode::GO_AROUND);

    // Flight phase should have changed to EMERGENCY
    EXPECT_EQ(autopilot->getCurrentFlightPhase(), FlightPhase::EMERGENCY);
}

TEST_F(AutopilotHandoverIntegrationTest, PilotOverrideDuringHandoverTest) {
    // Test pilot override detection during mode transition

    // Start mode transition
    autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD);
    autopilot->requestModeEngagement(AutopilotMode::HEADING_HOLD);

    // Simulate pilot control input during handover
    std::this_thread::sleep_for(200ms);
    pilot_input_.pitch_command = 0.8;  // Significant pilot input
    pilot_input_.roll_command = -0.5;

    autopilot->processAdvancedPilotOverride(pilot_input_, aircraft_state_);

    // Verify autopilot recognized override within 100ms requirement
    EXPECT_TRUE(autopilot->isPilotOverrideActive());

    auto timing_metrics = autopilot->getTimingMetrics();
    EXPECT_LE(timing_metrics["pilot_override_time_ms"], 100.0);

    // Handover should be aborted
    auto handover_state = autopilot->getHandoverState();
    EXPECT_FALSE(handover_state.handover_in_progress);
}

TEST_F(AutopilotHandoverIntegrationTest, MultipleConsecutiveTransitionsTest) {
    // Test multiple mode transitions in sequence

    std::vector<std::pair<AutopilotMode, double>> mode_sequence = {
        {AutopilotMode::ALTITUDE_HOLD, 500.0},
        {AutopilotMode::CLIMB, 500.0},
        {AutopilotMode::ALTITUDE_HOLD, 500.0},
        {AutopilotMode::HEADING_HOLD, 500.0},
        {AutopilotMode::DESCENT, 500.0},
        {AutopilotMode::ALTITUDE_HOLD, 500.0}
    };

    AutopilotMode previous_mode = AutopilotMode::NONE;

    for (const auto& [mode, duration_ms] : mode_sequence) {
        if (previous_mode != AutopilotMode::NONE) {
            simulateSmoothModeTransition(previous_mode, mode, duration_ms);
        } else {
            autopilot->engageMode(mode);
        }

        EXPECT_EQ(autopilot->getActiveMode(), mode);
        previous_mode = mode;

        // Brief pause between transitions
        std::this_thread::sleep_for(200ms);
    }

    // Verify overall metrics
    auto validation_metrics = autopilot->getHandoverValidationMetrics();
    EXPECT_EQ(validation_metrics.total_handovers, mode_sequence.size() - 1);

    // Most transitions should succeed with smooth changes
    double success_rate = 100.0 * validation_metrics.successful_handovers / validation_metrics.total_handovers;
    EXPECT_GE(success_rate, 80.0);  // At least 80% success rate
}

TEST_F(AutopilotHandoverIntegrationTest, AnnunciationTimingDuringHandoverTest) {
    // Test that mode annunciations update within 0.5s during handover

    autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD);
    std::this_thread::sleep_for(100ms);

    // Get initial annunciations
    auto initial_annunciations = autopilot->getModeAnnunciations();

    // Start handover
    auto start_time = std::chrono::steady_clock::now();
    autopilot->requestModeEngagement(AutopilotMode::HEADING_HOLD);

    // Monitor annunciation updates
    bool annunciation_updated = false;
    auto timeout = 600ms;  // 0.5s requirement + margin

    while (std::chrono::steady_clock::now() - start_time < timeout) {
        autopilot->processInputs(aircraft_state_, pilot_input_);

        auto current_annunciations = autopilot->getModeAnnunciations();

        // Check if HEADING_HOLD is now active in annunciations
        for (const auto& annunciation : current_annunciations) {
            if (annunciation.mode == AutopilotMode::HEADING_HOLD && annunciation.active) {
                annunciation_updated = true;
                auto update_time = std::chrono::steady_clock::now() - start_time;
                auto update_ms = std::chrono::duration<double, std::milli>(update_time).count();

                // Verify timing requirement
                EXPECT_LE(update_ms, 500.0);  // Must be within 0.5 seconds
                break;
            }
        }

        if (annunciation_updated) break;
        std::this_thread::sleep_for(10ms);
    }

    EXPECT_TRUE(annunciation_updated);
}

TEST_F(AutopilotHandoverIntegrationTest, HandoverTelemetryTest) {
    // Test telemetry collection during handover

    autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD);
    std::this_thread::sleep_for(100ms);

    // Configure detailed telemetry
    HandoverValidationConfig config;
    config.log_detailed_telemetry = true;
    config.sampling_interval = 5ms;
    autopilot->configureHandoverValidation(config);

    // Perform mode transition with varying attitude changes
    autopilot->requestModeEngagement(AutopilotMode::APPROACH);

    for (int i = 0; i < 20; i++) {
        // Sinusoidal attitude changes
        aircraft_state_.attitude.pitch = 2.0 * std::sin(i * 0.3);
        aircraft_state_.attitude.roll = -1.5 * std::cos(i * 0.3);

        autopilot->processInputs(aircraft_state_, pilot_input_);
        std::this_thread::sleep_for(25ms);
    }

    // Get telemetry data
    auto telemetry = autopilot->getHandoverTelemetry();

    EXPECT_GT(telemetry.size(), 10);  // Should have multiple samples

    // Verify telemetry captures attitude deviations
    double max_pitch_from_telemetry = 0.0;
    double max_roll_from_telemetry = 0.0;

    for (const auto& sample : telemetry) {
        max_pitch_from_telemetry = std::max(max_pitch_from_telemetry, std::abs(sample.pitch_deviation));
        max_roll_from_telemetry = std::max(max_roll_from_telemetry, std::abs(sample.roll_deviation));
    }

    EXPECT_GT(max_pitch_from_telemetry, 1.0);  // Should capture the sinusoidal changes
    EXPECT_GT(max_roll_from_telemetry, 0.5);
}

TEST_F(AutopilotHandoverIntegrationTest, CertificationReportGenerationTest) {
    // Test certification report generation after multiple handovers

    // Perform several mode transitions with varying success
    simulateSmoothModeTransition(AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD);
    std::this_thread::sleep_for(200ms);

    simulateAbruptModeTransition(AutopilotMode::HEADING_HOLD, AutopilotMode::APPROACH, 6.0);
    std::this_thread::sleep_for(200ms);

    simulateSmoothModeTransition(AutopilotMode::APPROACH, AutopilotMode::GO_AROUND);
    std::this_thread::sleep_for(200ms);

    // Generate certification report
    std::string report = autopilot->generateHandoverCertificationReport();

    // Verify report contains required elements
    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("DO-178C") != std::string::npos);
    EXPECT_TRUE(report.find("Total handovers:") != std::string::npos);
    EXPECT_TRUE(report.find("Compliance Status:") != std::string::npos);
    EXPECT_TRUE(report.find("±5° constraint compliance:") != std::string::npos);

    // Print report for manual verification
    std::cout << "\n=== Certification Report ===\n" << report << std::endl;
}

TEST_F(AutopilotHandoverIntegrationTest, FlightPhaseAdaptiveConstraintsTest) {
    // Test that constraints adapt based on flight phase

    HandoverValidationConfig config;
    config.enable_adaptive_constraints = true;
    autopilot->configureHandoverValidation(config);

    // Test in CRUISE phase (standard 5° limit)
    autopilot->requestFlightPhaseTransition(FlightPhase::CRUISE);
    aircraft_state_.altitude = 35000.0;

    autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD);
    autopilot->requestModeEngagement(AutopilotMode::HEADING_HOLD);

    aircraft_state_.attitude.pitch += 4.5;  // Within cruise limit
    autopilot->processInputs(aircraft_state_, pilot_input_);

    auto handover_state = autopilot->getHandoverState();
    EXPECT_TRUE(handover_state.validation_passed);

    // Complete first handover
    for (int i = 0; i < 10; i++) {
        autopilot->processInputs(aircraft_state_, pilot_input_);
        std::this_thread::sleep_for(50ms);
    }

    // Test in LANDING phase (tighter 3° limit)
    autopilot->requestFlightPhaseTransition(FlightPhase::LANDING);
    aircraft_state_.altitude = 200.0;

    autopilot->engageMode(AutopilotMode::APPROACH);
    autopilot->requestModeEngagement(AutopilotMode::GO_AROUND);

    aircraft_state_.attitude.pitch += 3.5;  // Exceeds landing limit
    autopilot->processInputs(aircraft_state_, pilot_input_);

    handover_state = autopilot->getHandoverState();
    EXPECT_FALSE(handover_state.validation_passed);  // Should fail with tighter constraint
}

TEST_F(AutopilotHandoverIntegrationTest, ModeReversionOnSevereDeviationTest) {
    // Test automatic mode reversion on severe attitude deviation

    autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD);
    auto initial_mode = autopilot->getActiveMode();

    // Attempt transition with severe deviation
    autopilot->requestModeEngagement(AutopilotMode::APPROACH);

    // Simulate severe attitude deviation (>7°)
    aircraft_state_.attitude.pitch += 8.5;
    aircraft_state_.attitude.roll -= 6.0;

    autopilot->processInputs(aircraft_state_, pilot_input_);

    // Continue processing to trigger potential reversion
    for (int i = 0; i < 10; i++) {
        autopilot->processInputs(aircraft_state_, pilot_input_);
        std::this_thread::sleep_for(50ms);
    }

    // Check if mode reverted or transition was blocked
    auto final_mode = autopilot->getActiveMode();

    // Severe deviation should prevent successful transition
    EXPECT_TRUE(final_mode == initial_mode || final_mode == AutopilotMode::NONE);

    // Verify failure was tracked
    auto metrics = autopilot->getHandoverValidationMetrics();
    EXPECT_GE(metrics.failed_handovers, 1);
    EXPECT_GE(metrics.worst_case_pitch_deviation, 8.0);
}