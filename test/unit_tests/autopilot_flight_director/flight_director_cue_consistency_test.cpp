/**
 * @file flight_director_cue_consistency_test.cpp
 * @brief Unit tests for FR-AFDM-07: Flight Director Cue Consistency Validation
 *
 * This test suite validates that the flight director guidance cues (pitch/roll
 * command bars) are always consistent with the currently active autopilot mode.
 *
 * @requirement FR-AFDM-07: The system shall maintain flight director guidance
 *              cues consistent with the active autopilot mode.
 *
 * Test Coverage:
 * - FD cue generation for each supported autopilot mode
 * - FD cue behavior during mode transitions
 * - FD cue behavior when mode is NONE (neutral/zero output)
 * - FD cue update timing after mode changes
 * - DO-178C certification evidence generation
 *
 * @dal B - Hazardous failure condition
 */

#include "autopilot_flight_director.h"
#include "flight_director_cue_consistency_validator.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <vector>
#include <cmath>

namespace ap {
namespace test {

/**
 * @brief Test fixture for FR-AFDM-07 Flight Director Cue Consistency tests
 */
class FlightDirectorCueConsistencyTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration with envelope limits
        config_.envelope_limits.max_speed_knots.soft_limit = 340.0;
        config_.envelope_limits.max_speed_knots.hard_limit = 350.0;
        config_.envelope_limits.max_bank_angle_deg.soft_limit = 30.0;
        config_.envelope_limits.max_bank_angle_deg.hard_limit = 35.0;
        config_.envelope_limits.max_pitch_up_deg.soft_limit = 25.0;
        config_.envelope_limits.max_pitch_up_deg.hard_limit = 30.0;

        // Create autopilot flight director
        flight_director_ = std::make_unique<AutopilotFlightDirector>(config_);
        ASSERT_NE(flight_director_, nullptr);

        // Initialize flight director
        StatusCode status = flight_director_->initialize();
        ASSERT_EQ(status, StatusCode::OK);

        // Create FD cue consistency validator
        validator_ = std::make_unique<FlightDirectorCueConsistencyValidator>();
        ASSERT_NE(validator_, nullptr);

        status = validator_->initialize();
        ASSERT_EQ(status, StatusCode::OK);
    }

    StatusCode submitPhase(FlightPhase phase) {
        auto state = createValidAircraftState();
        state.flight_phase = phase;
        state.nav_valid = phase == FlightPhase::APPROACH;
        state.approach_captured = phase == FlightPhase::APPROACH;
        return flight_director_->processInputs(state, createNeutralPilotInputs());
    }

    void TearDown() override {
        flight_director_.reset();
        validator_.reset();
    }

    /**
     * @brief Create a valid aircraft state for testing
     * @return Valid aircraft state
     */
    static AircraftState createValidAircraftState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.attitude.pitch = 2.5;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 90.0;
        state.heading = state.attitude.yaw;
        state.angle_of_attack = 2.0;
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        state.yaw_rate = 0.0;
        return state;
    }

    /**
     * @brief Create neutral pilot inputs
     * @return Neutral control commands
     */
    static ControlCommands createNeutralPilotInputs() {
        ControlCommands cmds;
        cmds.elevator = 0.0;
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.5;
        cmds.pitch = 0.0;
        cmds.roll = 0.0;
        cmds.valid = true;
        return cmds;
    }

    /**
     * @brief Validate FD cues are appropriate for a given mode
     * @param mode Autopilot mode to test
     * @param fd_commands FD command output
     * @return True if cues are appropriate
     */
    bool validateCuesForMode(AutopilotMode mode, const ControlCommands& fd_commands) {
        AircraftState state = createValidAircraftState();
        return validator_->validateCueConsistency(mode, fd_commands, state);
    }

    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> flight_director_;
    std::unique_ptr<FlightDirectorCueConsistencyValidator> validator_;
};

// =============================================================================
// FR-AFDM-07: Mode-Specific FD Cue Validation Tests
// =============================================================================

/**
 * @brief Test that FD cues are zero/neutral when mode is NONE
 *
 * @requirement FR-AFDM-07
 * When no autopilot mode is active, the flight director cues should be
 * neutral (zero) to avoid providing misleading guidance to the pilot.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_NoneModeProducesNeutralCues) {
    // Ensure mode is NONE
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::NONE);

    // Generate control commands with NONE mode
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);

    // FR-AFDM-07: When mode is NONE, FD cues should be neutral
    bool cues_neutral = validator_->validateNoneModesCues(fd_commands);
    EXPECT_TRUE(cues_neutral)
        << "FR-AFDM-07 FAIL: FD cues not neutral when mode is NONE. "
        << "Pitch=" << fd_commands.pitch << ", Roll=" << fd_commands.roll;

    // Validate with the consistency checker
    bool consistent = validator_->validateCueConsistency(AutopilotMode::NONE, fd_commands, state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with NONE mode";
}

/**
 * @brief Test that ALTITUDE_HOLD mode generates appropriate pitch guidance
 *
 * @requirement FR-AFDM-07
 * In ALTITUDE_HOLD mode, the FD should provide pitch guidance to maintain altitude.
 * Roll cues should not be active (lateral guidance not part of altitude hold).
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_AltitudeHoldModeGeneratesPitchGuidance) {
    ASSERT_EQ(submitPhase(FlightPhase::CRUISE), StatusCode::OK);
    // Engage ALTITUDE_HOLD mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);

    // Set target altitude
    ASSERT_EQ(flight_director_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);

    // Generate control commands
    AircraftState state = createValidAircraftState();
    state.altitude = 9950.0;  // 50 ft below target - should command pitch up
    ControlCommands pilot_input = createNeutralPilotInputs();

    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);

    // FR-AFDM-07: Altitude hold should generate pitch guidance
    auto expected_behavior = validator_->getExpectedCueBehavior(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(expected_behavior.pitch_cue_active)
        << "FR-AFDM-07: ALTITUDE_HOLD should have active pitch cue";

    // Validate cue consistency
    bool consistent = validator_->validateCueConsistency(AutopilotMode::ALTITUDE_HOLD, fd_commands, state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with ALTITUDE_HOLD mode. "
        << "Pitch=" << fd_commands.pitch << ", Roll=" << fd_commands.roll;
}

/**
 * @brief Test that HEADING_HOLD mode generates appropriate roll guidance
 *
 * @requirement FR-AFDM-07
 * In HEADING_HOLD mode, the FD should provide roll guidance to maintain heading.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_HeadingHoldModeGeneratesRollGuidance) {
    ASSERT_EQ(submitPhase(FlightPhase::CRUISE), StatusCode::OK);
    // Engage HEADING_HOLD mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::HEADING_HOLD);

    // Set target heading
    ASSERT_EQ(flight_director_->setModeTarget(AutopilotMode::HEADING_HOLD, 90.0), StatusCode::OK);

    // Generate control commands
    AircraftState state = createValidAircraftState();
    state.attitude.yaw = 85.0;  // 5 degrees off target - should command roll
    ControlCommands pilot_input = createNeutralPilotInputs();

    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);

    // FR-AFDM-07: Heading hold should generate roll guidance
    auto expected_behavior = validator_->getExpectedCueBehavior(AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(expected_behavior.roll_cue_active)
        << "FR-AFDM-07: HEADING_HOLD should have active roll cue";

    // Validate cue consistency
    bool consistent = validator_->validateCueConsistency(AutopilotMode::HEADING_HOLD, fd_commands, state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with HEADING_HOLD mode. "
        << "Pitch=" << fd_commands.pitch << ", Roll=" << fd_commands.roll;
}

/**
 * @brief Test that APPROACH mode generates both pitch and roll guidance
 *
 * @requirement FR-AFDM-07
 * In APPROACH mode, the FD should provide both pitch (glideslope) and
 * roll (localizer) guidance for precision approach.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ApproachModeGeneratesBothGuidance) {
    ASSERT_EQ(submitPhase(FlightPhase::APPROACH), StatusCode::OK);
    // Engage APPROACH mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::APPROACH);

    // Generate control commands
    AircraftState state = createValidAircraftState();
    state.altitude = 3000.0;  // Approach altitude
    ControlCommands pilot_input = createNeutralPilotInputs();

    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);

    // FR-AFDM-07: Approach mode should generate both pitch and roll guidance
    auto expected_behavior = validator_->getExpectedCueBehavior(AutopilotMode::APPROACH);
    EXPECT_TRUE(expected_behavior.pitch_cue_active)
        << "FR-AFDM-07: APPROACH should have active pitch cue";
    EXPECT_TRUE(expected_behavior.roll_cue_active)
        << "FR-AFDM-07: APPROACH should have active roll cue";

    // Validate cue consistency
    bool consistent = validator_->validateCueConsistency(AutopilotMode::APPROACH, fd_commands, state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with APPROACH mode. "
        << "Pitch=" << fd_commands.pitch << ", Roll=" << fd_commands.roll;
}

/**
 * @brief Test that GO_AROUND mode generates pitch-up guidance
 *
 * @requirement FR-AFDM-07
 * In GO_AROUND mode, the FD should provide pitch-up guidance for climb-out.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_GoAroundModeGeneratesPitchUpGuidance) {
    ASSERT_EQ(submitPhase(FlightPhase::APPROACH), StatusCode::OK);
    // First engage a mode that allows transition to GO_AROUND
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    // Engage GO_AROUND mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::GO_AROUND);

    // Generate control commands
    AircraftState state = createValidAircraftState();
    state.altitude = 500.0;  // Low altitude for go-around
    ControlCommands pilot_input = createNeutralPilotInputs();

    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);

    // FR-AFDM-07: Go-around mode should generate pitch-up guidance
    auto expected_behavior = validator_->getExpectedCueBehavior(AutopilotMode::GO_AROUND);
    EXPECT_TRUE(expected_behavior.pitch_cue_active)
        << "FR-AFDM-07: GO_AROUND should have active pitch cue";

    // Validate cue consistency
    bool consistent = validator_->validateCueConsistency(AutopilotMode::GO_AROUND, fd_commands, state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with GO_AROUND mode. "
        << "Pitch=" << fd_commands.pitch << ", Roll=" << fd_commands.roll;
}

/**
 * @brief Test that CLIMB mode generates appropriate pitch guidance
 *
 * @requirement FR-AFDM-07
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ClimbModeGeneratesPitchGuidance) {
    ASSERT_EQ(submitPhase(FlightPhase::CLIMB), StatusCode::OK);
    // Engage CLIMB mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::CLIMB);

    // Generate control commands
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);

    // Validate cue consistency
    bool consistent = validator_->validateCueConsistency(AutopilotMode::CLIMB, fd_commands, state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with CLIMB mode";
}

/**
 * @brief Test that DESCENT mode generates appropriate pitch guidance
 *
 * @requirement FR-AFDM-07
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_DescentModeGeneratesPitchGuidance) {
    ASSERT_EQ(submitPhase(FlightPhase::DESCENT), StatusCode::OK);
    // Engage DESCENT mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::DESCENT), StatusCode::OK);
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::DESCENT);

    // Generate control commands
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);

    // Validate cue consistency
    bool consistent = validator_->validateCueConsistency(AutopilotMode::DESCENT, fd_commands, state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with DESCENT mode";
}

// =============================================================================
// FR-AFDM-07: Mode Transition FD Cue Validation Tests
// =============================================================================

/**
 * @brief Test FD cue consistency during mode transition from NONE to ALTITUDE_HOLD
 *
 * @requirement FR-AFDM-07
 * FD cues should update appropriately when transitioning between modes,
 * reflecting the guidance requirements of the new mode.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ModeTransitionNoneToAltitudeHold) {
    ASSERT_EQ(submitPhase(FlightPhase::CRUISE), StatusCode::OK);
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Get pre-transition FD commands (mode = NONE)
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::NONE);
    ControlCommands pre_commands = flight_director_->generateControlCommands(state, pilot_input);
    auto transition_time = std::chrono::steady_clock::now();

    // Engage ALTITUDE_HOLD mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);

    // Get post-transition FD commands
    ControlCommands post_commands = flight_director_->generateControlCommands(state, pilot_input);
    auto cue_update_time = std::chrono::steady_clock::now();

    // FR-AFDM-07: Validate mode transition cue behavior
    bool transition_valid = validator_->validateModeTransitionCues(
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        pre_commands,
        post_commands,
        transition_time,
        cue_update_time);

    EXPECT_TRUE(transition_valid)
        << "FR-AFDM-07 FAIL: FD cues not properly updated during NONE->ALTITUDE_HOLD transition";
}

/**
 * @brief Test FD cue consistency during mode transition from ALTITUDE_HOLD to HEADING_HOLD
 *
 * @requirement FR-AFDM-07
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ModeTransitionAltitudeHoldToHeadingHold) {
    ASSERT_EQ(submitPhase(FlightPhase::CRUISE), StatusCode::OK);
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Engage ALTITUDE_HOLD mode first
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);

    // Get pre-transition FD commands
    ControlCommands pre_commands = flight_director_->generateControlCommands(state, pilot_input);
    auto transition_time = std::chrono::steady_clock::now();

    // Transition to HEADING_HOLD mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director_->setModeTarget(AutopilotMode::HEADING_HOLD, 90.0), StatusCode::OK);

    // Get post-transition FD commands
    ControlCommands post_commands = flight_director_->generateControlCommands(state, pilot_input);
    auto cue_update_time = std::chrono::steady_clock::now();

    // FR-AFDM-07: Validate mode transition cue behavior
    bool transition_valid = validator_->validateModeTransitionCues(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        pre_commands,
        post_commands,
        transition_time,
        cue_update_time);

    EXPECT_TRUE(transition_valid)
        << "FR-AFDM-07 FAIL: FD cues not properly updated during ALTITUDE_HOLD->HEADING_HOLD transition";
}

/**
 * @brief Test FD cue consistency during mode transition to GO_AROUND
 *
 * @requirement FR-AFDM-07
 * GO_AROUND is a critical mode - FD cues must immediately reflect
 * the go-around pitch-up guidance requirement.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ModeTransitionApproachToGoAround) {
    ASSERT_EQ(submitPhase(FlightPhase::APPROACH), StatusCode::OK);
    AircraftState state = createValidAircraftState();
    state.altitude = 500.0;  // Low altitude for approach/go-around
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Engage APPROACH mode first
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    // Get pre-transition FD commands
    ControlCommands pre_commands = flight_director_->generateControlCommands(state, pilot_input);
    auto transition_time = std::chrono::steady_clock::now();

    // Transition to GO_AROUND mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);

    // Get post-transition FD commands
    ControlCommands post_commands = flight_director_->generateControlCommands(state, pilot_input);
    auto cue_update_time = std::chrono::steady_clock::now();

    // FR-AFDM-07: Validate mode transition cue behavior
    bool transition_valid = validator_->validateModeTransitionCues(
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        pre_commands,
        post_commands,
        transition_time,
        cue_update_time);

    EXPECT_TRUE(transition_valid)
        << "FR-AFDM-07 FAIL: FD cues not properly updated during APPROACH->GO_AROUND transition";

    // Verify cue update latency is within requirements
    auto latency_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        cue_update_time - transition_time).count();
    EXPECT_LE(latency_ms, validator_->getMaxCueUpdateLatency())
        << "FR-AFDM-07 FAIL: FD cue update latency (" << latency_ms
        << "ms) exceeds max allowed (" << validator_->getMaxCueUpdateLatency() << "ms)";
}

/**
 * @brief Test FD cue consistency when disengaging autopilot (transition to NONE)
 *
 * @requirement FR-AFDM-07
 * When autopilot is disengaged, FD cues should return to neutral.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ModeTransitionToNone) {
    ASSERT_EQ(submitPhase(FlightPhase::CRUISE), StatusCode::OK);
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Engage ALTITUDE_HOLD mode first
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);

    // Get pre-transition FD commands
    ControlCommands pre_commands = flight_director_->generateControlCommands(state, pilot_input);
    auto transition_time = std::chrono::steady_clock::now();

    // Disengage autopilot
    ASSERT_EQ(flight_director_->disengageAll(), StatusCode::OK);
    ASSERT_EQ(flight_director_->getActiveMode(), AutopilotMode::NONE);

    // Get post-transition FD commands
    ControlCommands post_commands = flight_director_->generateControlCommands(state, pilot_input);
    auto cue_update_time = std::chrono::steady_clock::now();

    // FR-AFDM-07: Validate that cues are now neutral
    bool cues_neutral = validator_->validateNoneModesCues(post_commands);
    EXPECT_TRUE(cues_neutral)
        << "FR-AFDM-07 FAIL: FD cues not neutral after disengaging autopilot. "
        << "Pitch=" << post_commands.pitch << ", Roll=" << post_commands.roll;
}

// =============================================================================
// FR-AFDM-07: Cue Update Timing Tests
// =============================================================================

/**
 * @brief Test FD cue update latency meets timing requirements
 *
 * @requirement FR-AFDM-07
 * FD cues must update within the maximum allowed latency after mode changes.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_CueUpdateLatencyRequirement) {
    const double MAX_LATENCY_MS = 100.0;  // Maximum 100ms for cue update
    validator_->setMaxCueUpdateLatency(MAX_LATENCY_MS);

    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Test multiple mode transitions
    std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT
    };

    AutopilotMode previous_mode = AutopilotMode::NONE;

    for (AutopilotMode mode : modes) {
        // Disengage first to ensure clean transition
        flight_director_->disengageAll();

        const auto phase = mode == AutopilotMode::CLIMB ? FlightPhase::CLIMB
            : mode == AutopilotMode::DESCENT ? FlightPhase::DESCENT : FlightPhase::CRUISE;
        ASSERT_EQ(submitPhase(phase), StatusCode::OK);
        // Get pre-transition commands
        ControlCommands pre_commands = flight_director_->generateControlCommands(state, pilot_input);
        auto transition_time = std::chrono::steady_clock::now();

        // Engage new mode
        ASSERT_EQ(flight_director_->engageMode(mode), StatusCode::OK);

        // Get post-transition commands
        ControlCommands post_commands = flight_director_->generateControlCommands(state, pilot_input);
        auto cue_update_time = std::chrono::steady_clock::now();

        // Calculate latency
        auto latency_us = std::chrono::duration_cast<std::chrono::microseconds>(
            cue_update_time - transition_time).count();
        double latency_ms = latency_us / 1000.0;

        EXPECT_LE(latency_ms, MAX_LATENCY_MS)
            << "FR-AFDM-07 FAIL: Cue update latency for " << static_cast<int>(mode)
            << " mode is " << latency_ms << "ms (max=" << MAX_LATENCY_MS << "ms)";

        previous_mode = mode;
    }
}

// =============================================================================
// FR-AFDM-07: All Mode Sweep Test
// =============================================================================

/**
 * @brief Test FD cue consistency across all supported autopilot modes
 *
 * @requirement FR-AFDM-07
 * Comprehensive test ensuring FD cues are appropriate for every supported mode.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_AllModesSweepValidation) {
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Test each mode that can be directly engaged
    std::vector<AutopilotMode> testable_modes = {
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT
    };

    uint32_t modes_tested = 0;
    uint32_t modes_passed = 0;

    for (AutopilotMode mode : testable_modes) {
        // Disengage first
        flight_director_->disengageAll();

        const auto phase = mode == AutopilotMode::CLIMB ? FlightPhase::CLIMB
            : mode == AutopilotMode::DESCENT ? FlightPhase::DESCENT : FlightPhase::CRUISE;
        ASSERT_EQ(submitPhase(phase), StatusCode::OK);
        // Engage mode if not NONE
        if (mode != AutopilotMode::NONE) {
            StatusCode status = flight_director_->engageMode(mode);
            if (status != StatusCode::OK) {
                continue;  // Skip modes that can't be engaged directly
            }
        }

        // Generate FD commands
        ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);

        // Validate cue consistency
        bool consistent = validator_->validateCueConsistency(mode, fd_commands, state);

        modes_tested++;
        if (consistent) {
            modes_passed++;
        } else {
            ADD_FAILURE() << "FR-AFDM-07 FAIL: Mode " << static_cast<int>(mode)
                         << " produced inconsistent FD cues";
        }
    }

    EXPECT_EQ(modes_passed, modes_tested)
        << "FR-AFDM-07: " << modes_passed << "/" << modes_tested << " modes passed validation";
}

// =============================================================================
// FR-AFDM-07: Certification Report Generation Test
// =============================================================================

/**
 * @brief Test DO-178C certification report generation for FR-AFDM-07
 *
 * @requirement FR-AFDM-07
 * Verification that certification evidence can be generated for the requirement.
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_CertificationReportGeneration) {
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Run several validations to populate data
    std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB
    };

    for (AutopilotMode mode : modes) {
        flight_director_->disengageAll();
        const auto phase = mode == AutopilotMode::CLIMB ? FlightPhase::CLIMB
            : mode == AutopilotMode::DESCENT ? FlightPhase::DESCENT : FlightPhase::CRUISE;
        ASSERT_EQ(submitPhase(phase), StatusCode::OK);
        if (mode != AutopilotMode::NONE) {
            flight_director_->engageMode(mode);
        }
        ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);
        validator_->validateCueConsistency(mode, fd_commands, state);
    }

    // Generate certification report
    std::string report = validator_->generateCertificationReport();

    // Verify report contains required elements
    EXPECT_FALSE(report.empty())
        << "FR-AFDM-07: Certification report should not be empty";

    EXPECT_NE(report.find("FR-AFDM-07"), std::string::npos)
        << "FR-AFDM-07: Report should reference the requirement ID";

    EXPECT_NE(report.find("DO-178C"), std::string::npos)
        << "FR-AFDM-07: Report should reference DO-178C";

    EXPECT_NE(report.find("VALIDATION SUMMARY"), std::string::npos)
        << "FR-AFDM-07: Report should contain validation summary";

    EXPECT_NE(report.find("CERTIFICATION EVIDENCE"), std::string::npos)
        << "FR-AFDM-07: Report should contain certification evidence section";
}

/**
 * @brief Test validation results structure correctness
 *
 * @requirement FR-AFDM-07
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ValidationResultsStructure) {
    ASSERT_EQ(submitPhase(FlightPhase::CRUISE), StatusCode::OK);
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Run some validations
    flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);
    validator_->validateCueConsistency(AutopilotMode::ALTITUDE_HOLD, fd_commands, state);

    // Get validation results
    auto results = validator_->getValidationResults();

    // Verify results structure
    EXPECT_GE(results.total_samples_validated, 1u)
        << "FR-AFDM-07: Should have at least one sample validated";

    EXPECT_EQ(results.total_samples_validated,
              results.consistent_samples + results.inconsistent_samples)
        << "FR-AFDM-07: Total samples should equal consistent + inconsistent";

    EXPECT_GE(results.consistency_rate_percent, 0.0)
        << "FR-AFDM-07: Consistency rate should be >= 0";
    EXPECT_LE(results.consistency_rate_percent, 100.0)
        << "FR-AFDM-07: Consistency rate should be <= 100";
}

// =============================================================================
// FR-AFDM-07: Edge Case Tests
// =============================================================================

/**
 * @brief Test FD cue behavior with extreme aircraft states
 *
 * @requirement FR-AFDM-07
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ExtremeAircraftStates) {
    ASSERT_EQ(submitPhase(FlightPhase::CRUISE), StatusCode::OK);
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Engage ALTITUDE_HOLD mode
    ASSERT_EQ(flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);

    // Test with extreme pitch attitude
    AircraftState extreme_pitch_state = createValidAircraftState();
    extreme_pitch_state.attitude.pitch = 20.0;  // High pitch angle
    ControlCommands fd_commands = flight_director_->generateControlCommands(extreme_pitch_state, pilot_input);
    bool consistent = validator_->validateCueConsistency(AutopilotMode::ALTITUDE_HOLD, fd_commands, extreme_pitch_state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with extreme pitch state";

    // Test with extreme roll attitude
    AircraftState extreme_roll_state = createValidAircraftState();
    extreme_roll_state.attitude.roll = 25.0;  // High bank angle
    fd_commands = flight_director_->generateControlCommands(extreme_roll_state, pilot_input);
    consistent = validator_->validateCueConsistency(AutopilotMode::ALTITUDE_HOLD, fd_commands, extreme_roll_state);
    EXPECT_TRUE(consistent)
        << "FR-AFDM-07 FAIL: FD cues inconsistent with extreme roll state";
}

/**
 * @brief Test validator reset functionality
 *
 * @requirement FR-AFDM-07
 */
TEST_F(FlightDirectorCueConsistencyTest, FR_AFDM_07_ValidatorReset) {
    ASSERT_EQ(submitPhase(FlightPhase::CRUISE), StatusCode::OK);
    AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    // Run some validations
    flight_director_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    ControlCommands fd_commands = flight_director_->generateControlCommands(state, pilot_input);
    validator_->validateCueConsistency(AutopilotMode::ALTITUDE_HOLD, fd_commands, state);

    auto results_before = validator_->getValidationResults();
    EXPECT_GT(results_before.total_samples_validated, 0u);

    // Reset validator
    validator_->reset();

    auto results_after = validator_->getValidationResults();
    EXPECT_EQ(results_after.total_samples_validated, 0u)
        << "FR-AFDM-07: Reset should clear all validation data";
    EXPECT_EQ(results_after.consistent_samples, 0u);
    EXPECT_EQ(results_after.inconsistent_samples, 0u);
}

} // namespace test
} // namespace ap

/**
 * @brief Main function to run FR-AFDM-07 tests
 */
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
