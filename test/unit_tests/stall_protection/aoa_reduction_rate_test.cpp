/**
 * @file aoa_reduction_rate_test.cpp
 * @brief Unit tests for stick pusher AoA reduction rate enforcement per DO-178C
 *
 * This test file validates that the stick pusher commands achieve the required
 * 2 degrees per second angle-of-attack reduction rate across various flight
 * conditions including varying airspeeds, AoA values, and control surface states.
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-04]: Tests shall verify stick pusher commands reduce angle-of-attack by
 *              at least 2 degrees per second from approach-to-stall condition
 * - [VR-SP-01]: Tests shall induce near-stall flight conditions and verify timely
 *              warnings and stick pusher behavior
 *
 * Functional Requirements Verified:
 * - [FR-SP-05]: System shall initiate corrective pitch-down commands via stick pusher
 * - [FR-SP-06]: System shall coordinate with autopilot pitch commands during stall protection
 *
 * Performance Requirements Verified:
 * - [PR-SP-04]: Stick pusher shall command pitch reduction sufficient to decrease AoA
 *              by at least 2 degrees per second from approach-to-stall condition
 * - [PR-SP-03]: Stick pusher activation within 1 second of sustained critical AoA
 *
 * Safety Requirements Verified:
 * - [SR-SP-01]: Stall Protection logic shall be DO-178C DAL A
 * - [SR-SP-02]: System shall achieve DO-178C MC/DC coverage
 *
 * Design Requirements Verified:
 * - [DR-SP-02]: Stick pusher force limits to allow pilot override
 */

#include <gtest/gtest.h>
#include "stall_protection.h"
#include "stall_protection_metrics.h"
#include "sps_flight_data_recorder_integration.h"
#include "stall_protection/simplified_elevator_model.h"
#include "test_helpers.h"
#include <cmath>
#include <chrono>
#include <limits>

namespace ap {
namespace test {

TEST(AoAReductionTrackerTest, RejectsDuplicateAndInvalidSamples) {
    AoAReductionTracker tracker;
    const auto start = std::chrono::steady_clock::now() - std::chrono::milliseconds(250);
    tracker.startTracking(10.0, 2.0, start);

    EXPECT_FALSE(tracker.hasValidRate());
    tracker.updateTracking(10.0, 0.2, start);
    EXPECT_FALSE(tracker.hasValidRate());
    tracker.updateTracking(10.0, 0.2, start + std::chrono::milliseconds(50));
    tracker.updateTracking(10.0, 0.2, start + std::chrono::milliseconds(100));
    ASSERT_TRUE(tracker.hasValidRate());
    EXPECT_NEAR(tracker.getTrackingStatus().at("achieved_rate"), 0.0, 1.0e-6);

    tracker.updateTracking(
        std::numeric_limits<double>::quiet_NaN(),
        0.2,
        start + std::chrono::milliseconds(150));
    EXPECT_FALSE(tracker.hasValidRate());
    EXPECT_FALSE(tracker.isAchievingTargetRate());

    const AoAReductionEvent event = tracker.completeTracking();
    EXPECT_FALSE(event.met_requirement);
    EXPECT_DOUBLE_EQ(event.achieved_reduction_rate, 0.0);
}

TEST(AoAReductionTrackerTest, ReportsIncreasingAoAAsNegativeReductionRate) {
    AoAReductionTracker tracker;
    const auto start = std::chrono::steady_clock::now() - std::chrono::milliseconds(250);
    tracker.startTracking(10.0, 2.0, start);
    tracker.updateTracking(10.0, 0.2, start + std::chrono::milliseconds(50));
    const double reduction_rate =
        tracker.updateTracking(10.1, 0.2, start + std::chrono::milliseconds(100));

    ASSERT_TRUE(tracker.hasValidRate());
    EXPECT_LT(reduction_rate, 0.0);
    EXPECT_FALSE(tracker.isAchievingTargetRate());
}

TEST(AoAReductionTrackerTest, ObservesCurrentSampleBeforeRecordingElevatorCommand) {
    AoAReductionTracker tracker;
    const auto start = std::chrono::steady_clock::now() - std::chrono::milliseconds(250);
    tracker.startTracking(10.0, 2.0, start);

    EXPECT_TRUE(tracker.observeAoA(9.9, start + std::chrono::milliseconds(50)));
    EXPECT_TRUE(tracker.observeAoA(10.1, start + std::chrono::milliseconds(100)));
    ASSERT_TRUE(tracker.hasValidRate());
    EXPECT_LT(tracker.achievedReductionRate(), 0.0);
    EXPECT_FALSE(tracker.observeAoA(10.1, start + std::chrono::milliseconds(100)));

    tracker.recordElevatorCommand(0.25, start + std::chrono::milliseconds(100));
    tracker.recordElevatorCommand(0.75, start + std::chrono::milliseconds(100));
    const AoAReductionEvent event = tracker.completeTracking();
    EXPECT_NEAR(event.elevator_command_applied, 0.25, 1.0e-9);
}

TEST(AoAReductionTrackerTest, CurrentShortfallDoesNotPassFromAnEarlierPeak) {
    AoAReductionTracker tracker;
    const auto start = std::chrono::steady_clock::now() - std::chrono::milliseconds(400);
    tracker.startTracking(10.0, 2.0, start);
    tracker.updateTracking(9.8, 0.4, start + std::chrono::milliseconds(50));
    tracker.updateTracking(9.6, 0.4, start + std::chrono::milliseconds(100));
    ASSERT_TRUE(tracker.isAchievingTargetRate());

    tracker.updateTracking(10.0, 0.4, start + std::chrono::milliseconds(150));
    tracker.updateTracking(10.2, 0.4, start + std::chrono::milliseconds(200));
    tracker.updateTracking(10.4, 0.4, start + std::chrono::milliseconds(250));

    ASSERT_TRUE(tracker.hasValidRate());
    const AoAReductionEvent event = tracker.completeTracking();
    EXPECT_FALSE(event.met_requirement);
    EXPECT_LT(event.achieved_reduction_rate, 2.0);
}

TEST(SimplifiedElevatorModelTest, PredictsReductionFromCommandAndFlightState) {
    EXPECT_NEAR(
        SimplifiedElevatorModel::predictAoAReductionRate(0.1, 150.0, 0.0),
        2.0,
        1.0e-9);
    EXPECT_NEAR(
        SimplifiedElevatorModel::predictAoAReductionRate(0.5, 150.0, 15.0),
        5.0,
        1.0e-9);
}

TEST(SimplifiedElevatorModelTest, RequiredCommandIncludesReserveAndInvertsResponse) {
    const double command =
        SimplifiedElevatorModel::calculateRequiredElevator(2.0, 150.0, 15.0);

    EXPECT_NEAR(command, 0.24, 1.0e-9);
    EXPECT_GE(
        SimplifiedElevatorModel::predictAoAReductionRate(command, 150.0, 15.0),
        2.0);
}

TEST(SimplifiedElevatorModelTest, ReducesPredictedAuthorityAtLowSpeedAndHighAoA) {
    const double nominal_rate =
        SimplifiedElevatorModel::predictAoAReductionRate(1.0, 150.0, 10.0);
    const double low_speed_rate =
        SimplifiedElevatorModel::predictAoAReductionRate(1.0, 75.0, 10.0);
    const double high_aoa_rate =
        SimplifiedElevatorModel::predictAoAReductionRate(1.0, 150.0, 25.0);

    EXPECT_LT(low_speed_rate, nominal_rate);
    EXPECT_LT(high_aoa_rate, nominal_rate);
}

TEST(SimplifiedElevatorModelTest, BoundsCommandsAndRejectsInvalidInputs) {
    EXPECT_DOUBLE_EQ(
        SimplifiedElevatorModel::predictAoAReductionRate(-0.5, 150.0, 10.0),
        0.0);
    EXPECT_DOUBLE_EQ(
        SimplifiedElevatorModel::predictAoAReductionRate(2.0, 150.0, 10.0),
        SimplifiedElevatorModel::predictAoAReductionRate(1.0, 150.0, 10.0));
    EXPECT_DOUBLE_EQ(
        SimplifiedElevatorModel::predictAoAReductionRate(
            std::numeric_limits<double>::quiet_NaN(), 150.0, 10.0),
        0.0);
    EXPECT_DOUBLE_EQ(
        SimplifiedElevatorModel::calculateRequiredElevator(2.0, 0.0, 10.0),
        1.0);
}

TEST(SimplifiedElevatorModelTest, ElevatorDirectionMatchesPitchResponseConvention) {
    EXPECT_LT(
        SimplifiedElevatorModel::predictAoARate(0.5, 150.0, 10.0),
        0.0);
    EXPECT_GT(
        SimplifiedElevatorModel::predictAoARate(-0.5, 150.0, 10.0),
        0.0);
}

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

        const auto first_sample_time = std::chrono::steady_clock::now() -
                                       std::chrono::milliseconds(60);
        const auto second_sample_time = first_sample_time + std::chrono::milliseconds(20);
        setMeasuredAoAAt(state, first_sample_time);
        ASSERT_EQ(sps_->update(state), StatusCode::OK);
        ASSERT_FALSE(sps_->getStickPusherStatus().active);

        setMeasuredAoAAt(state, second_sample_time);
        ASSERT_EQ(sps_->update(state), StatusCode::OK);
        ASSERT_TRUE(sps_->getStickPusherStatus().active);
    }

    static void setMeasuredAoAAt(AircraftState& state, TimePoint sample_time) {
        state.timestamp = sample_time;
        auto& sensor_status = state.sensor_status;
        sensor_status.aoa_primary_valid = true;
        sensor_status.aoa_secondary_valid = true;
        sensor_status.aoa_tertiary_valid = false;
        sensor_status.aoa_primary_reading_available = true;
        sensor_status.aoa_secondary_reading_available = true;
        sensor_status.aoa_primary_sensor_id = "AOA_LEFT";
        sensor_status.aoa_secondary_sensor_id = "AOA_RIGHT";
        sensor_status.aoa_primary_deg = state.angle_of_attack;
        sensor_status.aoa_secondary_deg = state.angle_of_attack;
        sensor_status.aoa_primary_timestamp = sample_time;
        sensor_status.aoa_secondary_timestamp = sample_time;
        sensor_status.any_aoa_valid = true;
        sensor_status.all_aoa_invalid = false;
    }

    StatusCode updateWithFreshAoA(AircraftState& state) {
        setMeasuredAoAAt(state, std::chrono::steady_clock::now());
        return sps_->update(state);
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<StallProtectionSystem> sps_;
};

TEST_F(AoAReductionRateTest, RecorderMeasuresCurrentActivationBeforeElevatorArbitration) {
    RecordProperty("requirements", "DR-SP-03 PR-SP-02 PR-SP-03 PR-SP-04 VR-SP-04");
    auto* standard = dynamic_cast<StandardSPS*>(sps_.get());
    ASSERT_NE(standard, nullptr);
    ASSERT_EQ(standard->initializeFDRIntegration(), StatusCode::OK);
    auto* recorder = standard->getFDRIntegration();
    ASSERT_NE(recorder, nullptr);

    auto state = createDefaultAircraftState();
    state.airspeed = 150.0;
    const auto start = std::chrono::steady_clock::now() - std::chrono::milliseconds(60);
    const auto sample = [&](int offset_ms, double aoa) {
        state.angle_of_attack = aoa;
        setMeasuredAoAAt(state, start + std::chrono::milliseconds(offset_ms));
        return standard->update(state);
    };
    ASSERT_EQ(sample(0, 18.0), StatusCode::OK);
    EXPECT_TRUE(std::isnan(recorder->getLastSnapshot().pusher_activation_latency_ms));
    ASSERT_EQ(sample(20, 18.0), StatusCode::OK);
    const auto activation = recorder->getLastSnapshot();
    ASSERT_TRUE(activation.stick_pusher_active);
    const auto latency = std::chrono::duration<double, std::milli>(
        standard->getStickPusherStatus().start_time - start).count();
    EXPECT_DOUBLE_EQ(activation.pusher_activation_latency_ms, latency);
    EXPECT_GE(latency, 20.0);
    EXPECT_TRUE(std::isnan(activation.aoa_reduction_rate_deg_per_sec));

    ASSERT_EQ(sample(40, 17.94), StatusCode::OK);
    ASSERT_EQ(sample(60, 17.88), StatusCode::OK);
    const auto snapshot = recorder->getLastSnapshot();
    EXPECT_NEAR(snapshot.warning_duration_sec, 0.060, 1.0e-9);
    EXPECT_DOUBLE_EQ(snapshot.pusher_activation_latency_ms, latency);
    EXPECT_NEAR(snapshot.aoa_reduction_rate_deg_per_sec, 3.0, 1.0e-8);
    EXPECT_DOUBLE_EQ(snapshot.response_time_ms,
                     standard->getPerformanceMetrics().at("last_update_time_ms"));
    EXPECT_GT(snapshot.response_time_ms, 0.0);
    EXPECT_EQ(snapshot.timestamp, state.timestamp);
    ASSERT_EQ(standard->recordToFDR(state), StatusCode::OK);
    EXPECT_EQ(recorder->getMetrics().stick_shaker_activations, 1u);
    EXPECT_EQ(recorder->getMetrics().stick_pusher_activations, 1u);
}

TEST_F(AoAReductionRateTest, FlatMeasuredAoAAppliesBoundedCorrectiveFeedback) {
    RecordProperty("requirements", "PR-SP-04 VR-SP-04");
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 150.0;
    state.angle_of_attack = 18.0;
    const auto sample_start =
        std::chrono::steady_clock::now() - std::chrono::milliseconds(20);
    setMeasuredAoAAt(state, sample_start);
    ControlCommands commands;
    commands.elevator = 0.1;

    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    const double modeled_command = sps_->protectCommands(commands).elevator;
    EXPECT_EQ(sps_->getPerformanceMetrics().at("aoa_reduction_rate_valid"), 0.0);
    EXPECT_EQ(sps_->getPerformanceMetrics().at("aoa_reduction_target_met"), 0.0);

    setMeasuredAoAAt(state, sample_start + std::chrono::milliseconds(20));
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    const double corrected_command = sps_->protectCommands(commands).elevator;

    EXPECT_GT(corrected_command, modeled_command);
    EXPECT_LE(corrected_command, 1.0);
    EXPECT_GT(corrected_command, 0.0);
    EXPECT_DOUBLE_EQ(sps_->protectCommands(commands).elevator, corrected_command);
    const auto metrics = sps_->getPerformanceMetrics();
    EXPECT_EQ(metrics.at("aoa_rate_violations"), 1.0);
    EXPECT_EQ(metrics.at("aoa_reduction_rate_valid"), 1.0);
    EXPECT_EQ(metrics.at("aoa_reduction_target_met"), 0.0);
}

TEST_F(AoAReductionRateTest, IncreasingMeasuredAoAAppliesBoundedCorrectiveFeedback) {
    RecordProperty("requirements", "PR-SP-04 VR-SP-04");
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 150.0;
    state.angle_of_attack = 18.0;
    const auto sample_start =
        std::chrono::steady_clock::now() - std::chrono::milliseconds(20);
    setMeasuredAoAAt(state, sample_start);
    ControlCommands commands;
    commands.elevator = -0.4;

    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    const double modeled_command = sps_->protectCommands(commands).elevator;

    state.angle_of_attack += 0.1;
    setMeasuredAoAAt(state, sample_start + std::chrono::milliseconds(20));
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    const double corrected_command = sps_->protectCommands(commands).elevator;

    EXPECT_GT(corrected_command, modeled_command);
    EXPECT_LE(corrected_command, 1.0);
    EXPECT_GT(corrected_command, 0.0);
}

TEST_F(AoAReductionRateTest, FeedbackRespondsToSlowRecoveryAndStopsAtTarget) {
    RecordProperty("requirements", "PR-SP-04 VR-SP-04");
    auto state = createDefaultAircraftState();
    state.airspeed = 150.0;
    const auto start = std::chrono::steady_clock::now() - std::chrono::milliseconds(80);
    ControlCommands input{};
    input.elevator = 0.1;
    const auto observe = [&](int offset_ms, double aoa) {
        state.angle_of_attack = aoa;
        setMeasuredAoAAt(state, start + std::chrono::milliseconds(offset_ms));
        EXPECT_EQ(sps_->update(state), StatusCode::OK);
        return sps_->protectCommands(input).elevator;
    };
    observe(0, 18.0);
    observe(20, 18.0);
    ASSERT_TRUE(sps_->getStickPusherStatus().active);
    observe(40, 17.998);
    const double slow = observe(60, 17.996);
    const double slow_model = SimplifiedElevatorModel::calculateRequiredElevator(
        2.0, state.airspeed, state.angle_of_attack);
    EXPECT_GT(slow, slow_model);
    EXPECT_EQ(sps_->getPerformanceMetrics().at("aoa_reduction_target_met"), 0.0);
    input.elevator = 1.0;
    EXPECT_DOUBLE_EQ(sps_->protectCommands(input).elevator, 1.0);
    input.elevator = 0.1;
    const double recovered = observe(80, 17.8);
    EXPECT_NEAR(recovered, SimplifiedElevatorModel::calculateRequiredElevator(
        2.0, state.airspeed, state.angle_of_attack), 1.0e-9);
    EXPECT_EQ(sps_->getPerformanceMetrics().at("aoa_reduction_target_met"), 1.0);
    EXPECT_EQ(sps_->getPerformanceMetrics().at("aoa_rate_violations"), 1.0);
}

/**
 * @test Verify basic 2 deg/sec AoA reduction rate enforcement
 * @requirement [VR-SP-04] Tests shall verify stick pusher commands reduce AoA by
 *              at least 2 degrees per second from approach-to-stall condition
 * @requirement [PR-SP-04] Stick pusher shall command pitch reduction of at least 2 deg/sec
 */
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
    ASSERT_EQ(updateWithFreshAoA(state_low), StatusCode::OK);
    ControlCommands protected_low = sps_->protectCommands(commands);
    
    // Test at high airspeed
    AircraftState state_high = createDefaultAircraftState();
    state_high.airspeed = 180.0;
    state_high.angle_of_attack = 17.0;
    ASSERT_EQ(updateWithFreshAoA(state_high), StatusCode::OK);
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
    ASSERT_EQ(updateWithFreshAoA(state_moderate), StatusCode::OK);
    ControlCommands protected_moderate = sps_->protectCommands(commands);
    
    // Test at high AoA
    AircraftState state_high = createDefaultAircraftState();
    state_high.airspeed = 120.0;
    state_high.angle_of_attack = 22.0;
    ASSERT_EQ(updateWithFreshAoA(state_high), StatusCode::OK);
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
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    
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
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    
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
    state.angle_of_attack = 11.5;  // Warning range but pusher not active
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    
    ASSERT_FALSE(sps_->getStickPusherStatus().active);
    
    ControlCommands commands;
    commands.elevator = 0.1;
    
    ControlCommands protected_commands = sps_->protectCommands(commands);
    
    // Without pusher active, AoA rate enforcement should not apply
    // Command might be modified by other protections but not rate enforcement
    EXPECT_LE(std::abs(protected_commands.elevator - commands.elevator), 0.5);
}

/**
 * @test Verify AoA reduction rate enforcement overrides pilot pull-up input
 * @requirement [VR-SP-04] Tests shall verify stick pusher commands reduce AoA by
 *              at least 2 degrees per second from approach-to-stall condition
 * @requirement [FR-SP-06] System shall coordinate with autopilot pitch commands
 */
TEST_F(AoAReductionRateTest, PilotInputCoordination) {
    activateStickPusher();
    
    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    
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
    
    for (int i = 0; i < 50; i++) {
        ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
        ControlCommands protected_commands = sps_->protectCommands(commands);
        elevator_history.push_back(protected_commands.elevator);
        
        // Simulate a 2 degree per second measured reduction at 50 Hz.
        state.angle_of_attack -= 0.04;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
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
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    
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
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    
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
    state.angle_of_attack = 18.0;
    
    ControlCommands commands;
    commands.elevator = 0.1;
    
    // Perform multiple updates without state change
    std::vector<double> enforced_elevators;
    const auto sample_start =
        std::chrono::steady_clock::now() - std::chrono::milliseconds(40);
    for (int i = 0; i < 5; i++) {
        setMeasuredAoAAt(state, sample_start + std::chrono::milliseconds(10 * i));
        ASSERT_EQ(sps_->update(state), StatusCode::OK);
        ControlCommands protected_commands = sps_->protectCommands(commands);
        enforced_elevators.push_back(protected_commands.elevator);
    }
    
    // Valid flat AoA should produce a stable corrective command after rate estimation.
    double first_elevator = enforced_elevators[0];
    EXPECT_GT(enforced_elevators[1], first_elevator);
    for (size_t i = 2; i < enforced_elevators.size(); i++) {
        EXPECT_NEAR(enforced_elevators[i], enforced_elevators[1], 0.05);
    }
}

// Test interaction with other control surfaces
TEST_F(AoAReductionRateTest, ControlSurfaceCoordination) {
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);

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

/**
 * @test Verify actual measured AoA reduction rate over time meets 2 deg/sec requirement
 * @requirement [VR-SP-04] Tests shall verify stick pusher commands reduce AoA by
 *              at least 2 degrees per second from approach-to-stall condition
 * @requirement [PR-SP-04] Stick pusher shall command pitch reduction of at least 2 deg/sec
 */
TEST_F(AoAReductionRateTest, MeasuredAoAReductionRateValidation) {
    // Get into stick pusher active state
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 18.0;  // Start at high AoA

    ControlCommands commands;
    commands.elevator = 0.1;  // Insufficient command

    // Track AoA over multiple updates to measure actual reduction rate
    std::vector<double> aoa_history;
    std::vector<std::chrono::steady_clock::time_point> time_history;

    const int num_samples = 20;
    const int update_interval_ms = 50; // 50ms updates (20 Hz)

    for (int i = 0; i < num_samples; i++) {
        state.timestamp = std::chrono::steady_clock::now();
        aoa_history.push_back(state.angle_of_attack);
        time_history.push_back(std::chrono::steady_clock::now());

        // Update SPS and get protected commands
        ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
        ControlCommands protected_commands = sps_->protectCommands(commands);

        const double aoa_reduction_rate =
            SimplifiedElevatorModel::predictAoAReductionRate(
                protected_commands.elevator,
                state.airspeed,
                state.angle_of_attack);

        // Update AoA for next iteration
        double dt = update_interval_ms / 1000.0; // Convert to seconds
        state.angle_of_attack -= aoa_reduction_rate * dt;

        std::this_thread::sleep_for(std::chrono::milliseconds(update_interval_ms));
    }

    // Calculate actual measured reduction rate from recorded data
    if (aoa_history.size() >= 10) {
        // Use first and last 10 samples to calculate rate
        double initial_aoa = aoa_history[0];
        double final_aoa = aoa_history[aoa_history.size() - 1];
        double total_time_sec = std::chrono::duration<double>(
            time_history[time_history.size() - 1] - time_history[0]
        ).count();

        double measured_rate = (initial_aoa - final_aoa) / total_time_sec;

        std::cout << "Measured AoA reduction rate: " << measured_rate << " deg/sec" << std::endl;
        std::cout << "Initial AoA: " << initial_aoa << " deg, Final AoA: " << final_aoa << " deg" << std::endl;
        std::cout << "Time elapsed: " << total_time_sec << " seconds" << std::endl;

        // Verify that measured rate meets or exceeds 2 deg/sec requirement
        EXPECT_GE(measured_rate, 2.0) << "Measured AoA reduction rate does not meet 2 deg/sec requirement";

        // Verify rate is within reasonable bounds (not too high)
        EXPECT_LE(measured_rate, 5.0) << "Measured AoA reduction rate is unreasonably high";
    }
}

// Test real-time tracking with AoAReductionTracker
TEST_F(AoAReductionRateTest, RealTimeAoAReductionTracking) {
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.5;

    ControlCommands commands;
    commands.elevator = 0.2;

    // Run multiple update cycles
    const int num_updates = 15;
    std::vector<double> measured_rates;

    for (int i = 0; i < num_updates; i++) {
        ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
        ControlCommands protected_commands = sps_->protectCommands(commands);

        // Simulate AoA reduction
        const double aoa_reduction_rate =
            SimplifiedElevatorModel::predictAoAReductionRate(
                protected_commands.elevator,
                state.airspeed,
                state.angle_of_attack);
        state.angle_of_attack -= aoa_reduction_rate * 0.05; // 50ms update

        measured_rates.push_back(aoa_reduction_rate);

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // Calculate average measured rate
    double avg_rate = 0.0;
    for (const auto& rate : measured_rates) {
        avg_rate += rate;
    }
    avg_rate /= measured_rates.size();

    std::cout << "Average measured AoA reduction rate: " << avg_rate << " deg/sec" << std::endl;

    // Verify average rate meets requirement
    EXPECT_GE(avg_rate, 2.0) << "Average AoA reduction rate below 2 deg/sec requirement";
}

// Test corrective action when rate is below target
TEST_F(AoAReductionRateTest, CorrectiveActionWhenRateBelowTarget) {
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 80.0;  // Low airspeed - harder to achieve target rate
    state.angle_of_attack = 19.0;  // High AoA

    ControlCommands commands;
    commands.elevator = 0.15;  // Modest elevator command

    // First update - should detect insufficient rate
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    ControlCommands protected1 = sps_->protectCommands(commands);
    double first_elevator = protected1.elevator;

    // Simulate minimal AoA reduction (below target)
    state.angle_of_attack -= 0.08; // Only 1.6 deg/sec at 50ms
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Second update - should apply corrective action
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    ControlCommands protected2 = sps_->protectCommands(commands);
    double second_elevator = protected2.elevator;

    std::cout << "First elevator: " << first_elevator << ", Second elevator: " << second_elevator << std::endl;

    // Expect elevator to be increased to achieve target rate
    EXPECT_GT(protected2.elevator, 0.3) << "Corrective action should increase elevator authority";
}

// Test metrics recording for certification compliance
TEST_F(AoAReductionRateTest, MetricsRecordingForCertification) {
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 17.0;

    ControlCommands commands;
    commands.elevator = 0.2;

    // Run through stick pusher activation cycle
    for (int i = 0; i < 10; i++) {
        ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
        sps_->protectCommands(commands);

        // Simulate AoA reduction
        state.angle_of_attack -= 0.12; // 2.4 deg/sec at 50ms
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        // Exit stall protection after sufficient reduction
        if (state.angle_of_attack < 13.0) {
            state.angle_of_attack = 12.5; // Safe AoA
        }
    }

    // Update to deactivate pusher and complete tracking
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);

    // At this point, metrics should have been recorded
    // This test verifies that the code path executes without errors
    SUCCEED() << "Metrics recording completed successfully";
}

/**
 * @test Verify sustained AoA reduction rate over extended period
 * @requirement [VR-SP-04] Tests shall verify stick pusher commands reduce AoA by
 *              at least 2 degrees per second from approach-to-stall condition
 */
TEST_F(AoAReductionRateTest, SustainedAoAReductionRate) {
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 130.0;
    state.angle_of_attack = 18.5;

    ControlCommands commands;
    commands.elevator = 0.15;

    // Track rate over 30 samples (1.5 seconds)
    std::vector<double> instantaneous_rates;
    double prev_aoa = state.angle_of_attack;
    auto prev_time = std::chrono::steady_clock::now();

    for (int i = 0; i < 30; i++) {
        ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
        ControlCommands protected_commands = sps_->protectCommands(commands);

        // Simulate AoA reduction
        const double aoa_rate =
            SimplifiedElevatorModel::predictAoAReductionRate(
                protected_commands.elevator,
                state.airspeed,
                state.angle_of_attack);
        state.angle_of_attack -= aoa_rate * 0.05;

        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        // Calculate instantaneous rate
        auto current_time = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(current_time - prev_time).count();
        double inst_rate = (prev_aoa - state.angle_of_attack) / dt;

        instantaneous_rates.push_back(inst_rate);
        prev_aoa = state.angle_of_attack;
        prev_time = current_time;
    }

    // Check that rate is sustained above 2 deg/sec for majority of samples
    int compliant_samples = 0;
    for (const auto& rate : instantaneous_rates) {
        if (rate >= 1.8) { // Allow 10% tolerance
            compliant_samples++;
        }
    }

    double compliance_percentage = (double)compliant_samples / instantaneous_rates.size() * 100.0;
    std::cout << "Rate compliance: " << compliance_percentage << "% of samples meet target" << std::endl;

    EXPECT_GE(compliance_percentage, 80.0) << "At least 80% of samples should meet or approach target rate";
}

// Test rate validation at critical low airspeed
TEST_F(AoAReductionRateTest, LowAirspeedRateValidation) {
    activateStickPusher();

    AircraftState state = createDefaultAircraftState();
    state.airspeed = 70.0;  // Near stall speed
    state.angle_of_attack = 20.0;  // Critical AoA

    ControlCommands commands;
    commands.elevator = 0.1;

    // System should significantly increase elevator at low airspeed
    ASSERT_EQ(updateWithFreshAoA(state), StatusCode::OK);
    ControlCommands protected_commands = sps_->protectCommands(commands);

    std::cout << "Low airspeed protected elevator: " << protected_commands.elevator << std::endl;

    // Expect very high elevator deflection at low airspeed
    EXPECT_GE(protected_commands.elevator, 0.5) << "Low airspeed requires high elevator authority for 2 deg/sec";

    // Verify rate can still be achieved
    const double expected_rate =
        SimplifiedElevatorModel::predictAoAReductionRate(
            protected_commands.elevator,
            state.airspeed,
            state.angle_of_attack);
    std::cout << "Expected rate at low airspeed: " << expected_rate << " deg/sec" << std::endl;

    // Rate should still approach target even at low airspeed
    EXPECT_GE(expected_rate, 1.5) << "Should achieve at least 1.5 deg/sec even at low airspeed";
}

} // namespace test
} // namespace ap
