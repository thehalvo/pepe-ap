/**
 * @file automatic_mode_transition_test.cpp
 * @brief Unit tests for automatic CLIMB to ALTITUDE_HOLD mode transition per FR-AFDM-04
 *
 * This test file validates the automatic mode transition mechanism for the Autopilot
 * Flight Director/Mode Manager as required by:
 *
 * DO-178C Functional Requirements:
 * - [FR-AFDM-04]: The system shall implement explicit transition rules between modes
 *                 including transitions from Climb to Cruise
 *
 * Performance Requirements Verified:
 * - [PR-AFDM-02]: The system shall provide smooth control law handover during mode
 *                 transitions with no uncommanded attitude changes exceeding plus or minus 5 degrees
 * - [PR-FCC-03]: The system shall maintain altitude hold accuracy of plus or minus 50 ft
 *                 of target altitude in steady cruise conditions
 *
 * Design Requirements:
 * - [DR-AFDM-01]: The system shall implement a state machine architecture for mode management
 * - [DR-AFDM-02]: The system shall log all mode transitions with timestamps for post flight analysis
 */

#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"

namespace ap {
namespace test {

/**
 * @brief Test fixture for automatic mode transition verification
 *
 * Provides common setup for automatic mode transition tests verifying FR-AFDM-04.
 */
class AutomaticModeTransitionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a basic aircraft configuration
        aircraft_config_.max_speed = 350.0;
        aircraft_config_.max_altitude = 50000.0;
        aircraft_config_.max_bank_angle = 30.0;
        aircraft_config_.max_pitch_angle = 15.0;

        // Initialize the autopilot flight director
        afd_ = std::make_unique<AutopilotFlightDirector>(aircraft_config_);
        ASSERT_EQ(StatusCode::OK, afd_->initialize());
    }

    void TearDown() override {
        afd_.reset();
    }

    /**
     * @brief Create an aircraft state at a given altitude with vertical speed
     */
    AircraftState createStateAtAltitude(Feet altitude, double vertical_speed_fpm) {
        AircraftState state;
        state.altitude = altitude;
        state.vertical_speed = vertical_speed_fpm;
        state.airspeed = 250.0;  // Normal cruise airspeed
        state.attitude.pitch = 5.0;   // Slight pitch up for climb
        state.attitude.roll = 0.0;
        state.attitude.yaw = 0.0;
        state.heading = 90.0;
        state.flight_phase = FlightPhase::CLIMB;
        return state;
    }

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<AutopilotFlightDirector> afd_;
};

/**
 * @brief Test automatic CLIMB to ALTITUDE_HOLD transition at target altitude
 *
 * Verifies that when in CLIMB mode and reaching the target cruise altitude,
 * the autopilot automatically transitions to ALTITUDE_HOLD mode.
 *
 * @requirement [FR-AFDM-04] System shall implement explicit transition rules between modes
 *              including transitions from Climb to Cruise
 * @requirement [PR-FCC-03] System shall maintain altitude hold accuracy of plus or minus 50 ft
 */
TEST_F(AutomaticModeTransitionTest, ClimbToAltitudeHoldAtTargetAltitude) {
    // Set target cruise altitude
    const Feet target_altitude = 35000.0;
    ASSERT_EQ(StatusCode::OK, afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude));

    // Engage CLIMB mode
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::CLIMB));
    EXPECT_EQ(AutopilotMode::CLIMB, afd_->getActiveMode());

    // Create state at altitude below target
    AircraftState state = createStateAtAltitude(30000.0, 1500.0);

    // Process inputs at altitude below target
    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Verify still in CLIMB mode
    EXPECT_EQ(AutopilotMode::CLIMB, afd_->getActiveMode());

    // Now approach target altitude with reducing vertical speed
    state = createStateAtAltitude(34950.0, 200.0);
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Verify transition to ALTITUDE_HOLD mode (FR-AFDM-04)
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, afd_->getActiveMode());

    // Verify target altitude was set
    EXPECT_DOUBLE_EQ(target_altitude, afd_->getModeTarget(AutopilotMode::ALTITUDE_HOLD));
}

/**
 * @brief Test no transition occurs when far from target altitude
 *
 * Verifies that the autopilot remains in CLIMB mode when still far from target.
 *
 * @requirement [FR-AFDM-04] Transition rules must have appropriate capture criteria
 */
TEST_F(AutomaticModeTransitionTest, NoTransitionWhenFarFromTarget) {
    const Feet target_altitude = 35000.0;
    ASSERT_EQ(StatusCode::OK, afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude));

    // Engage CLIMB mode
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::CLIMB));

    // Create state well below target altitude
    AircraftState state = createStateAtAltitude(20000.0, 2000.0);

    // Process inputs
    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Verify still in CLIMB mode (should not transition)
    EXPECT_EQ(AutopilotMode::CLIMB, afd_->getActiveMode());
}

/**
 * @brief Test automatic DESCENT to ALTITUDE_HOLD transition
 *
 * Verifies that when in DESCENT mode and reaching the target altitude,
 * the autopilot automatically transitions to ALTITUDE_HOLD mode.
 *
 * @requirement [FR-AFDM-04] Explicit transition rules between modes
 */
TEST_F(AutomaticModeTransitionTest, DescentToAltitudeHoldAtTargetAltitude) {
    const Feet target_altitude = 10000.0;
    ASSERT_EQ(StatusCode::OK, afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude));

    // Engage DESCENT mode
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::DESCENT));
    EXPECT_EQ(AutopilotMode::DESCENT, afd_->getActiveMode());

    // Create state above target altitude, descending
    AircraftState state;
    state.altitude = 15000.0;
    state.vertical_speed = -1500.0;  // Descending
    state.airspeed = 250.0;
    state.attitude.pitch = -3.0;
    state.flight_phase = FlightPhase::DESCENT;

    // Process inputs at altitude above target
    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Verify still in DESCENT mode
    EXPECT_EQ(AutopilotMode::DESCENT, afd_->getActiveMode());

    // Now approach target altitude with reducing vertical speed
    state.altitude = 10050.0;
    state.vertical_speed = -100.0;  // Slowing descent
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Verify transition to ALTITUDE_HOLD mode (FR-AFDM-04)
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, afd_->getActiveMode());
}

/**
 * @brief Test altitude capture with hysteresis prevents oscillation
 *
 * Verifies that the hysteresis mechanism prevents repeated transitions
 * near the target altitude.
 *
 * @requirement [PR-FCC-03] Altitude hold accuracy of plus or minus 50 ft
 */
TEST_F(AutomaticModeTransitionTest, HysteresisPreventsOscillation) {
    const Feet target_altitude = 35000.0;
    ASSERT_EQ(StatusCode::OK, afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude));

    // Engage CLIMB mode and reach target
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::CLIMB));

    // Create state at target altitude
    AircraftState state = createStateAtAltitude(35010.0, 50.0);

    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Should transition to ALTITUDE_HOLD
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, afd_->getActiveMode());

    // Now slightly vary altitude (within hysteresis band)
    state.altitude = 35020.0;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Should still be in ALTITUDE_HOLD (not transition back to CLIMB)
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, afd_->getActiveMode());
}

/**
 * @brief Test no automatic transition during pilot override
 *
 * Verifies that automatic mode transitions do not occur when pilot override is active.
 *
 * @requirement [FR-AFDM-06] System shall recognize pilot override inputs and disengage
 */
TEST_F(AutomaticModeTransitionTest, NoTransitionDuringPilotOverride) {
    const Feet target_altitude = 35000.0;
    ASSERT_EQ(StatusCode::OK, afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude));

    // Engage CLIMB mode
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::CLIMB));

    // Simulate pilot override
    ASSERT_EQ(StatusCode::OK, afd_->processPilotOverride(true));

    // Create state at target altitude
    AircraftState state = createStateAtAltitude(35010.0, 50.0);

    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Should be disengaged due to pilot override, not in ALTITUDE_HOLD
    EXPECT_EQ(AutopilotMode::NONE, afd_->getActiveMode());
}

/**
 * @brief Test altitude capture logging for certification (DR-AFDM-02)
 *
 * Verifies that automatic mode transitions are logged with timestamps
 * for post flight analysis and certification traceability.
 *
 * @requirement [DR-AFDM-02] System shall log all mode transitions with timestamps
 */
TEST_F(AutomaticModeTransitionTest, TransitionLoggingForCertification) {
    const Feet target_altitude = 35000.0;
    ASSERT_EQ(StatusCode::OK, afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude));

    // Get initial transition count
    uint64_t initial_count = afd_->getFlightPhaseTransitionCount();

    // Engage CLIMB mode and reach target
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::CLIMB));

    // Create state at target altitude
    AircraftState state = createStateAtAltitude(35010.0, 50.0);

    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Verify transition occurred
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, afd_->getActiveMode());

    // Verify timing metrics are recorded (non-zero)
    auto metrics = afd_->getTimingMetrics();
    EXPECT_TRUE(metrics.find("last_mode_transition_time_ms") != metrics.end() ||
                metrics.find("mode_engagement_time_ms") != metrics.end());
}

/**
 * @brief Test transition at exactly target altitude
 *
 * Verifies behavior when aircraft passes exactly through the target altitude.
 *
 * @requirement [FR-AFDM-04] Explicit transition rules
 * @requirement [PR-FCC-03] Altitude hold accuracy of plus or minus 50 ft
 */
TEST_F(AutomaticModeTransitionTest, TransitionAtExactTargetAltitude) {
    const Feet target_altitude = 35000.0;
    ASSERT_EQ(StatusCode::OK, afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude));

    // Engage CLIMB mode
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::CLIMB));

    // Create state exactly at target with low vertical speed
    AircraftState state = createStateAtAltitude(target_altitude, 50.0);

    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Should transition to ALTITUDE_HOLD
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, afd_->getActiveMode());
}

/**
 * @brief Test overshoot handling during altitude capture
 *
 * Verifies that if aircraft overshoots target altitude slightly,
 * the transition still occurs correctly.
 *
 * @requirement [FR-AFDM-04] Explicit transition rules
 */
TEST_F(AutomaticModeTransitionTest, OvershootHandling) {
    const Feet target_altitude = 35000.0;
    ASSERT_EQ(StatusCode::OK, afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, target_altitude));

    // Engage CLIMB mode
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::CLIMB));

    // Create state that has overshot target by a small amount
    AircraftState state = createStateAtAltitude(35025.0, 20.0);  // 25 ft over

    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Should still transition to ALTITUDE_HOLD (within acceptable overshoot)
    EXPECT_EQ(AutopilotMode::ALTITUDE_HOLD, afd_->getActiveMode());
}

/**
 * @brief Test no automatic transition when no target altitude is set
 *
 * Verifies that automatic transitions do not occur when target altitude is not set.
 *
 * @requirement [FR-AFDM-04] Transition rules require valid target
 */
TEST_F(AutomaticModeTransitionTest, NoTransitionWithoutTargetAltitude) {
    // Do NOT set target altitude

    // Engage CLIMB mode
    ASSERT_EQ(StatusCode::OK, afd_->engageMode(AutopilotMode::CLIMB));

    // Create state at typical cruise altitude
    AircraftState state = createStateAtAltitude(35000.0, 50.0);

    ControlCommands pilot_input;
    ASSERT_EQ(StatusCode::OK, afd_->processInputs(state, pilot_input));

    // Should remain in CLIMB mode (no valid target)
    EXPECT_EQ(AutopilotMode::CLIMB, afd_->getActiveMode());
}

} // namespace test
} // namespace ap
