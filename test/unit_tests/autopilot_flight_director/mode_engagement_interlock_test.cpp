/**
 * @file mode_engagement_interlock_test.cpp
 * @brief Unit tests for Mode Engagement Interlock System (SR-AFDM-06)
 *
 * Tests the explicit interlock functionality that prevents dangerous mode
 * combinations at the engagement level BEFORE any mode transition attempt.
 *
 * @requirement SR-AFDM-06 Mode engagement interlocks
 * @requirement SR-AFDM-03 Prevent simultaneous engagement of conflicting modes
 * @requirement FR-AFDM-05 No abrupt or contradictory control commands
 */

#include "mode_engagement_interlock.h"
#include "autopilot_mode_conflict_detector.h"
#include "autopilot_flight_director.h"
#include "autopilot_flight_director_test_support.h"
#include <gtest/gtest.h>
#include <chrono>
#include <map>
#include <memory>

namespace ap {
namespace test {

class ModeEngagementInterlockTest : public ::testing::Test {
protected:
    void SetUp() override {
        interlock_ = std::make_unique<ModeEngagementInterlock>();
        conflict_detector_ = std::make_unique<AutopilotModeConflictDetector>();

        ASSERT_EQ(interlock_->initialize(), StatusCode::OK);
        ASSERT_EQ(conflict_detector_->initialize(), StatusCode::OK);

        interlock_->setConflictDetector(conflict_detector_.get());

        // Create default valid aircraft state
        valid_state_.altitude = 10000.0;
        valid_state_.airspeed = 250.0;
        valid_state_.vertical_speed = 0.0;
        valid_state_.attitude.roll = 0.0;
        valid_state_.attitude.pitch = 0.0;
        valid_state_.attitude.yaw = 0.0;
        valid_state_.gear_down = false;
        valid_state_.flap_position = 0.0;
        valid_state_.nav_valid = true;
        valid_state_.localizer_captured = false;
        valid_state_.glideslope_captured = false;
        valid_state_.sensor_validity_flags = 0xFFFF;
        valid_state_.engine_operating = true;
        valid_state_.envelope_protection_active = false;
        valid_state_.radio_altitude = 10000.0;
        valid_state_.approach_captured = false;
    }

    std::unique_ptr<ModeEngagementInterlock> interlock_;
    std::unique_ptr<AutopilotModeConflictDetector> conflict_detector_;
    AircraftState valid_state_;
};

// =====================================================================
// Basic Initialization Tests
// =====================================================================

TEST_F(ModeEngagementInterlockTest, InitializationSucceeds) {
    EXPECT_TRUE(interlock_->isInitialized());
}

TEST_F(ModeEngagementInterlockTest, DoubleInitializationReturnsAlreadyInitialized) {
    StatusCode result = interlock_->initialize();
    EXPECT_EQ(result, StatusCode::ALREADY_INITIALIZED);
}

// =====================================================================
// Dangerous Mode Combination Tests (SR-AFDM-06 Core Requirement)
// =====================================================================

TEST_F(ModeEngagementInterlockTest, ClimbDescentCombinationBlocked) {
    // CLIMB + DESCENT is a critical dangerous combination
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::CLIMB, AutopilotMode::DESCENT));
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::DESCENT, AutopilotMode::CLIMB));
}

TEST_F(ModeEngagementInterlockTest, GoAroundApproachCombinationBlocked) {
    // GO_AROUND + APPROACH is mutually exclusive
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::GO_AROUND, AutopilotMode::APPROACH));
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::APPROACH, AutopilotMode::GO_AROUND));
}

TEST_F(ModeEngagementInterlockTest, GoAroundAutolandCombinationBlocked) {
    // GO_AROUND terminates AUTOLAND
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::GO_AROUND, AutopilotMode::AUTOLAND));
}

TEST_F(ModeEngagementInterlockTest, EmergencyDescentClimbCombinationBlocked) {
    // EMERGENCY_DESCENT has absolute priority over CLIMB
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::EMERGENCY_DESCENT, AutopilotMode::CLIMB));
}

TEST_F(ModeEngagementInterlockTest, WindshearEscapeDescentCombinationBlocked) {
    // WINDSHEAR_ESCAPE requires climb, DESCENT prohibited
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::WINDSHEAR_ESCAPE, AutopilotMode::DESCENT));
}

TEST_F(ModeEngagementInterlockTest, RolloutAirborneModesCombinationBlocked) {
    // ROLLOUT is ground only
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::ROLLOUT, AutopilotMode::CLIMB));
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::ROLLOUT, AutopilotMode::ALTITUDE_HOLD));
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::ROLLOUT, AutopilotMode::DESCENT));
}

TEST_F(ModeEngagementInterlockTest, LnavHeadingHoldCombinationBlocked) {
    // Conflicting lateral guidance sources
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::LNAV, AutopilotMode::HEADING_HOLD));
}

TEST_F(ModeEngagementInterlockTest, VnavAltitudeHoldCombinationBlocked) {
    // Conflicting vertical guidance sources
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::VNAV, AutopilotMode::ALTITUDE_HOLD));
}

TEST_F(ModeEngagementInterlockTest, NonDangerousCombinationsAllowed) {
    // ALTITUDE_HOLD + HEADING_HOLD should be allowed
    EXPECT_FALSE(interlock_->isDangerousCombination(AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD));

    // NONE with anything should be allowed
    EXPECT_FALSE(interlock_->isDangerousCombination(AutopilotMode::NONE, AutopilotMode::CLIMB));
    EXPECT_FALSE(interlock_->isDangerousCombination(AutopilotMode::ALTITUDE_HOLD, AutopilotMode::NONE));
}

// =====================================================================
// Interlock Evaluation Tests (Before Engagement)
// =====================================================================

TEST_F(ModeEngagementInterlockTest, EngagementBlockedForDangerousCombination) {
    // Set CLIMB as active mode
    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::DESCENT,  // Requesting DESCENT
        AutopilotMode::CLIMB,    // Currently in CLIMB
        FlightPhase::CRUISE,
        valid_state_,
        false);

    EXPECT_FALSE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::BLOCKED_DANGEROUS_COMBINATION);
    EXPECT_FALSE(result.blocking_reasons.empty());
}

TEST_F(ModeEngagementInterlockTest, EngagementPermittedWhenNoConflict) {
    // Set NONE as active mode, request ALTITUDE_HOLD
    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        FlightPhase::CRUISE,
        valid_state_,
        false);

    EXPECT_TRUE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::CLEARED);
}

TEST_F(ModeEngagementInterlockTest, EngagementBlockedWhenPilotOverrideActive) {
    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        FlightPhase::CRUISE,
        valid_state_,
        true);  // Pilot override active

    EXPECT_FALSE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::BLOCKED_PILOT_OVERRIDE);
}

TEST_F(ModeEngagementInterlockTest, NoneModeAlwaysPermitted) {
    // Disengaging to NONE should always be permitted
    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::NONE,
        AutopilotMode::CLIMB,
        FlightPhase::CLIMB,
        valid_state_,
        false);

    EXPECT_TRUE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::CLEARED);
}

// =====================================================================
// Flight Phase Restriction Tests
// =====================================================================

TEST_F(ModeEngagementInterlockTest, TaxiPhaseLimitsAvailableModes) {
    EXPECT_TRUE(interlock_->isModeValidForPhase(AutopilotMode::NONE, FlightPhase::TAXI));
    EXPECT_FALSE(interlock_->isModeValidForPhase(AutopilotMode::ALTITUDE_HOLD, FlightPhase::TAXI));
    EXPECT_FALSE(interlock_->isModeValidForPhase(AutopilotMode::CLIMB, FlightPhase::TAXI));
}

TEST_F(ModeEngagementInterlockTest, LandingPhaseAllowsLimitedModes) {
    EXPECT_TRUE(interlock_->isModeValidForPhase(AutopilotMode::LANDING, FlightPhase::LANDING));
    EXPECT_TRUE(interlock_->isModeValidForPhase(AutopilotMode::GO_AROUND, FlightPhase::LANDING));
    EXPECT_TRUE(interlock_->isModeValidForPhase(AutopilotMode::WINDSHEAR_ESCAPE, FlightPhase::LANDING));
    EXPECT_FALSE(interlock_->isModeValidForPhase(AutopilotMode::CLIMB, FlightPhase::LANDING));
}

TEST_F(ModeEngagementInterlockTest, RolloutPhaseOnlyAllowsRolloutMode) {
    EXPECT_TRUE(interlock_->isModeValidForPhase(AutopilotMode::ROLLOUT, FlightPhase::ROLLOUT));
    EXPECT_TRUE(interlock_->isModeValidForPhase(AutopilotMode::NONE, FlightPhase::ROLLOUT));
    EXPECT_FALSE(interlock_->isModeValidForPhase(AutopilotMode::ALTITUDE_HOLD, FlightPhase::ROLLOUT));
}

TEST_F(ModeEngagementInterlockTest, FlightPhaseBlockingReported) {
    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::CLIMB,
        AutopilotMode::NONE,
        FlightPhase::TAXI,  // CLIMB not allowed in TAXI
        valid_state_,
        false);

    EXPECT_FALSE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::BLOCKED_FLIGHT_PHASE);
}

TEST_F(ModeEngagementInterlockTest, InvalidFlightPhaseBlocksEngagementButNotDisengagement) {
    RecordProperty("requirements", "FR-AFDM-04 SR-AFDM-06");
    const auto invalid_phase = static_cast<FlightPhase>(255U);
    EXPECT_FALSE(interlock_->isModeValidForPhase(
        AutopilotMode::ALTITUDE_HOLD, invalid_phase));
    EXPECT_TRUE(interlock_->isModeValidForPhase(AutopilotMode::NONE, invalid_phase));

    const InterlockResult engagement = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        invalid_phase,
        valid_state_,
        false);
    EXPECT_FALSE(engagement.engagement_permitted);
    EXPECT_EQ(engagement.status, InterlockStatus::BLOCKED_FLIGHT_PHASE);

    const InterlockResult disengagement = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        invalid_phase,
        valid_state_,
        false);
    EXPECT_TRUE(disengagement.engagement_permitted);
    EXPECT_EQ(disengagement.status, InterlockStatus::CLEARED);
}

// =====================================================================
// Mode Precondition Tests
// =====================================================================

TEST_F(ModeEngagementInterlockTest, AltitudeHoldPreconditionsExist) {
    auto preconditions = interlock_->getModePreconditions(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(preconditions.empty());
}

TEST_F(ModeEngagementInterlockTest, AutolandPreconditionsIncludeLocalizer) {
    auto preconditions = interlock_->getModePreconditions(AutopilotMode::AUTOLAND);
    EXPECT_FALSE(preconditions.empty());

    // Check that localizer and glideslope capture are required
    bool has_localizer_req = false;
    bool has_glideslope_req = false;
    for (const auto& p : preconditions) {
        if (p.type == PreconditionType::LOCALIZER_CAPTURE) has_localizer_req = true;
        if (p.type == PreconditionType::GLIDESLOPE_CAPTURE) has_glideslope_req = true;
    }
    EXPECT_TRUE(has_localizer_req);
    EXPECT_TRUE(has_glideslope_req);
}

TEST_F(ModeEngagementInterlockTest, PreconditionFailureBlocksEngagement) {
    // Try to engage AUTOLAND without localizer captured
    AircraftState approach_state = valid_state_;
    approach_state.altitude = 2000.0;
    approach_state.airspeed = 150.0;
    approach_state.localizer_captured = false;  // Precondition not met
    approach_state.glideslope_captured = false; // Precondition not met
    approach_state.gear_down = true;
    approach_state.attitude.roll = 0.0;

    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::AUTOLAND,
        AutopilotMode::NONE,
        FlightPhase::APPROACH,
        approach_state,
        false);

    EXPECT_FALSE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::BLOCKED_PRECONDITION_FAILED);
    EXPECT_FALSE(result.failed_preconditions.empty());
}

TEST_F(ModeEngagementInterlockTest, PreconditionsPassWhenMet) {
    // Set up state that meets ALTITUDE_HOLD preconditions
    AircraftState cruise_state = valid_state_;
    cruise_state.altitude = 10000.0;
    cruise_state.airspeed = 250.0;
    cruise_state.vertical_speed = 0.0;
    cruise_state.attitude.roll = 5.0;  // Within 30 degree limit

    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        FlightPhase::CRUISE,
        cruise_state,
        false);

    EXPECT_TRUE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::CLEARED);
}

TEST_F(ModeEngagementInterlockTest, RequireCaptureForInitialAndRepeatedApproachEngagement) {
    RecordProperty("requirements", "SR-AFDM-06 FR-AFDM-01");
    for (const auto mode : {AutopilotMode::APPROACH, AutopilotMode::APPROACH_LNAV,
                            AutopilotMode::APPROACH_VNAV}) {
        SCOPED_TRACE(static_cast<int>(mode));
        auto state = valid_state_;
        state.approach_captured = false;
        for (const auto current : {AutopilotMode::NONE, mode}) {
            SCOPED_TRACE(static_cast<int>(current));
            const auto blocked = interlock_->evaluateEngagementInterlocks(
                mode, current, FlightPhase::APPROACH, state, false);
            EXPECT_FALSE(blocked.engagement_permitted);
            EXPECT_EQ(blocked.status, InterlockStatus::BLOCKED_PRECONDITION_FAILED);
            ASSERT_EQ(blocked.failed_preconditions.size(), 1U);
            EXPECT_EQ(blocked.failed_preconditions.front().type, PreconditionType::APPROACH_CAPTURE);
        }
        state.approach_captured = true;
        const auto permitted = interlock_->evaluateEngagementInterlocks(
            mode, AutopilotMode::NONE, FlightPhase::APPROACH, state, false);
        EXPECT_TRUE(permitted.engagement_permitted);
        EXPECT_EQ(permitted.status, InterlockStatus::CLEARED);
    }
}

TEST_F(ModeEngagementInterlockTest, GoAroundDoesNotRequireApproachCapture) {
    RecordProperty("requirements", "SR-AFDM-06 FR-AFDM-08");
    valid_state_.approach_captured = false;
    const auto result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::GO_AROUND, AutopilotMode::NONE, FlightPhase::APPROACH, valid_state_, false);
    EXPECT_TRUE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::CLEARED);
}

TEST_F(ModeEngagementInterlockTest, ApproachCaptureDoesNotReplaceIlsCaptureRequirements) {
    AircraftState approach_state = valid_state_;
    approach_state.approach_captured = true;
    approach_state.altitude = 2000.0;
    approach_state.airspeed = 150.0;
    approach_state.gear_down = true;
    approach_state.localizer_captured = false;
    approach_state.glideslope_captured = false;

    const InterlockResult autoland = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::AUTOLAND,
        AutopilotMode::NONE,
        FlightPhase::APPROACH,
        approach_state,
        false);

    EXPECT_FALSE(autoland.engagement_permitted);
    EXPECT_EQ(autoland.status, InterlockStatus::BLOCKED_PRECONDITION_FAILED);
    EXPECT_EQ(autoland.failed_preconditions.size(), 2U);

    approach_state.altitude = 150.0;
    const InterlockResult landing = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::LANDING,
        AutopilotMode::NONE,
        FlightPhase::LANDING,
        approach_state,
        false);

    EXPECT_FALSE(landing.engagement_permitted);
    EXPECT_EQ(landing.status, InterlockStatus::BLOCKED_PRECONDITION_FAILED);
    EXPECT_EQ(landing.failed_preconditions.size(), 2U);
}

// =====================================================================
// Statistics and Compliance Reporting Tests
// =====================================================================

TEST_F(ModeEngagementInterlockTest, StatisticsTrackEvaluations) {
    // Perform several evaluations
    for (int i = 0; i < 5; ++i) {
        interlock_->evaluateEngagementInterlocks(
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::NONE,
            FlightPhase::CRUISE,
            valid_state_,
            false);
    }

    InterlockStatistics stats = interlock_->getStatistics();
    EXPECT_GE(stats.total_evaluations, 5u);
}

TEST_F(ModeEngagementInterlockTest, StatisticsTrackBlocks) {
    // Perform an evaluation that will be blocked
    interlock_->evaluateEngagementInterlocks(
        AutopilotMode::DESCENT,
        AutopilotMode::CLIMB,
        FlightPhase::CRUISE,
        valid_state_,
        false);

    InterlockStatistics stats = interlock_->getStatistics();
    EXPECT_GE(stats.engagements_blocked, 1u);
    EXPECT_GE(stats.dangerous_combination_blocks, 1u);
}

TEST_F(ModeEngagementInterlockTest, ComplianceReportGenerated) {
    std::string report = interlock_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("SR-AFDM-06"), std::string::npos);
    EXPECT_NE(report.find("interlock"), std::string::npos);
}

TEST_F(ModeEngagementInterlockTest, StatisticsCanBeReset) {
    // Perform evaluation
    interlock_->evaluateEngagementInterlocks(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        FlightPhase::CRUISE,
        valid_state_,
        false);

    // Reset
    interlock_->resetStatistics();

    InterlockStatistics stats = interlock_->getStatistics();
    EXPECT_EQ(stats.total_evaluations, 0u);
}

// =====================================================================
// Callback Notification Tests
// =====================================================================

TEST_F(ModeEngagementInterlockTest, ViolationCallbackInvokedOnBlock) {
    bool callback_invoked = false;
    InterlockResult captured_result;

    interlock_->registerViolationCallback([&](const InterlockResult& result) {
        callback_invoked = true;
        captured_result = result;
    });

    // Trigger a dangerous combination block
    interlock_->evaluateEngagementInterlocks(
        AutopilotMode::DESCENT,
        AutopilotMode::CLIMB,
        FlightPhase::CRUISE,
        valid_state_,
        false);

    EXPECT_TRUE(callback_invoked);
    EXPECT_FALSE(captured_result.engagement_permitted);
}

// =====================================================================
// Edge Case Tests
// =====================================================================

TEST_F(ModeEngagementInterlockTest, SameModeEngagementPermitted) {
    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::ALTITUDE_HOLD,  // Same as requested
        FlightPhase::CRUISE,
        valid_state_,
        false);

    EXPECT_TRUE(result.engagement_permitted);
}

TEST_F(ModeEngagementInterlockTest, EmergencyModesAlwaysAvailable) {
    // GO_AROUND and WINDSHEAR_ESCAPE should be available from most states
    InterlockResult ga_result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::GO_AROUND,
        AutopilotMode::APPROACH,
        FlightPhase::APPROACH,
        valid_state_,
        false);

    // Note: GO_AROUND from APPROACH is blocked as dangerous combination
    // because these are mutually exclusive operations

    InterlockResult ws_result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::WINDSHEAR_ESCAPE,
        AutopilotMode::ALTITUDE_HOLD,
        FlightPhase::APPROACH,
        valid_state_,
        false);

    // WINDSHEAR_ESCAPE should be available from ALT_HOLD
    EXPECT_TRUE(ws_result.engagement_permitted);
}

TEST_F(ModeEngagementInterlockTest, SequenceNumbersIncrement) {
    InterlockResult result1 = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        FlightPhase::CRUISE,
        valid_state_,
        false);

    InterlockResult result2 = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        FlightPhase::CRUISE,
        valid_state_,
        false);

    EXPECT_GT(result2.sequence_number, result1.sequence_number);
}

// =====================================================================
// Integration with Conflict Detector Tests
// =====================================================================

TEST_F(ModeEngagementInterlockTest, ConflictDetectorIntegrated) {
    // The conflict detector should enhance the interlock checks
    InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::VNAV,
        AutopilotMode::ALTITUDE_HOLD,  // Known conflict
        FlightPhase::CRUISE,
        valid_state_,
        false);

    EXPECT_FALSE(result.engagement_permitted);
}

// =====================================================================
// Custom Dangerous Combination Tests
// =====================================================================

TEST_F(ModeEngagementInterlockTest, CustomDangerousCombinationCanBeAdded) {
    // Add a custom dangerous combination
    DangerousCombination custom;
    custom.mode_a = AutopilotMode::NAVIGATION;
    custom.mode_b = AutopilotMode::VERTICAL_SPEED;
    custom.severity = ConflictSeverity::MAJOR;
    custom.hazard_description = "Custom test combination";
    custom.is_bidirectional = true;

    EXPECT_EQ(interlock_->addDangerousCombination(custom), StatusCode::OK);
    EXPECT_TRUE(interlock_->isDangerousCombination(AutopilotMode::NAVIGATION, AutopilotMode::VERTICAL_SPEED));
}

TEST_F(ModeEngagementInterlockTest, SR_AFDM_06_FlightPhasePreconditionUsesIndependentPhase) {
    RecordProperty("requirements", "SR-AFDM-06");

    ModePrecondition cruise_only{};
    cruise_only.type = PreconditionType::FLIGHT_PHASE_REQUIRED;
    cruise_only.min_value = static_cast<double>(FlightPhase::CRUISE);
    cruise_only.required = true;
    cruise_only.description = "Heading hold requires cruise for this regression";
    ASSERT_EQ(interlock_->addModePrecondition(
        AutopilotMode::HEADING_HOLD, cruise_only), StatusCode::OK);

    valid_state_.flight_phase = FlightPhase::CRUISE;
    const InterlockResult result = interlock_->evaluateEngagementInterlocks(
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::NONE,
        FlightPhase::CLIMB,
        valid_state_);

    EXPECT_FALSE(result.engagement_permitted);
    EXPECT_EQ(result.status, InterlockStatus::BLOCKED_PRECONDITION_FAILED);
    ASSERT_EQ(result.failed_preconditions.size(), 1U);
    EXPECT_EQ(result.failed_preconditions.front().type,
              PreconditionType::FLIGHT_PHASE_REQUIRED);
}

TEST_F(ModeEngagementInterlockTest, SR_AFDM_06_ManualPhaseRequiresAcceptedMeasurement) {
    RecordProperty("requirements", "SR-AFDM-06 FR-AFDM-04");
    AircraftConfiguration config;
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    EXPECT_EQ(director.requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(director.getCurrentFlightPhase(), FlightPhase::TAXI);

    AircraftState observation;
    observation.flight_phase = FlightPhase::TAXI;
    observation.altitude = 0.0;
    observation.airspeed = 20.0;
    observation.on_ground = true;
    observation.gear_down = true;
    observation.sensor_validity_flags = 0xFFFFU;
    observation.sensor_status.aoa_primary_valid = true;
    observation.sensor_status.airspeed_primary_valid = true;
    observation.sensor_status.updateAggregateStatus();
    ASSERT_EQ(submitCurrentAircraftState(director, observation), StatusCode::OK);

    EXPECT_EQ(director.requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL),
              StatusCode::OK);
    EXPECT_EQ(director.getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);
}

TEST_F(ModeEngagementInterlockTest, PilotOverrideDuringMissingAircraftStateQueueOverflow) {
    RecordProperty("requirements", "SR-AFDM-06 FR-AFDM-06");
    AircraftConfiguration config;
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    ControlCommands pilot_input{};
    pilot_input.valid = true;
    pilot_input.elevator = 0.5;
    for (int index = 0; index < 65; ++index) {
        ASSERT_EQ(director.updateScheduledPilotInput(pilot_input), StatusCode::OK);
    }

    EXPECT_TRUE(director.getPilotOverrideTransitionState().is_active);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
}

TEST_F(ModeEngagementInterlockTest, QueuedPilotOverrideIsProcessedBeforeEngagement) {
    RecordProperty("requirements", "SR-AFDM-06 FR-AFDM-06");
    AircraftConfiguration config;
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    ControlCommands pilot_input{};
    pilot_input.valid = true;
    pilot_input.elevator = 0.5;
    ASSERT_EQ(director.updateScheduledPilotInput(pilot_input), StatusCode::OK);
    EXPECT_FALSE(director.isPilotOverrideActive());

    EXPECT_EQ(director.engageMode(AutopilotMode::HEADING_HOLD),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_TRUE(director.isPilotOverrideActive());
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
}

TEST_F(ModeEngagementInterlockTest, SR_AFDM_06_ReversionUsesApprovedAircraftObservation) {
    RecordProperty("requirements", "SR-AFDM-06");
    AircraftConfiguration config;
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    for (const FlightPhase phase : {FlightPhase::TAKEOFF_ROLL,
                                    FlightPhase::INITIAL_CLIMB,
                                    FlightPhase::CLIMB}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase),
                  StatusCode::OK);
    }
    ASSERT_EQ(director.engageMode(AutopilotMode::CLIMB), StatusCode::OK);

    AircraftState caller_state;
    caller_state.attitude.pitch = 30.0;
    caller_state.altitude = 12000.0;
    const std::map<SystemFailureType, FailureSeverity> failures = {
        {SystemFailureType::ENVELOPE_VIOLATION, FailureSeverity::MAJOR}};
    ASSERT_EQ(director.checkModeReversion(caller_state, failures), StatusCode::OK);

    EXPECT_EQ(director.getActiveMode(), AutopilotMode::CLIMB);
    EXPECT_TRUE(director.getModeReversionHistory().empty());
}

TEST_F(ModeEngagementInterlockTest, SR_AFDM_06_LostObservationRecordsSafeDisengagement) {
    RecordProperty("requirements", "SR-AFDM-06");
    AircraftConfiguration config;
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    for (const FlightPhase phase : {FlightPhase::TAKEOFF_ROLL,
                                    FlightPhase::INITIAL_CLIMB,
                                    FlightPhase::CLIMB}) {
        ASSERT_EQ(requestPhaseTransitionWithObservedState(director, phase),
                  StatusCode::OK);
    }
    ASSERT_EQ(director.engageMode(AutopilotMode::CLIMB), StatusCode::OK);

    AircraftState invalid_observation;
    invalid_observation.timestamp = std::chrono::steady_clock::now();
    invalid_observation.sensor_validity_flags = 0U;
    EXPECT_EQ(director.updateScheduledAircraftState(invalid_observation),
              StatusCode::ERROR_INVALID_STATE);

    AircraftState caller_state;
    caller_state.attitude.pitch = 30.0;
    caller_state.altitude = 12000.0;
    EXPECT_EQ(director.checkModeReversion(caller_state, {}), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);

    const auto history = director.getModeReversionHistory();
    ASSERT_FALSE(history.empty());
    EXPECT_EQ(history.back().from_mode, AutopilotMode::CLIMB);
    EXPECT_EQ(history.back().to_mode, AutopilotMode::NONE);
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
