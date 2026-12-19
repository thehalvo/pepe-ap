/**
 * @file mode_conflict_detection_test.cpp
 * @brief Unit tests for autopilot mode conflict detection (SR-AFDM-03)
 *
 * Tests verify that the system prevents simultaneous engagement of conflicting
 * autopilot modes as required by SR-AFDM-03.
 *
 * @requirement SR-AFDM-03 Prevent simultaneous engagement of conflicting autopilot modes
 */

#include <gtest/gtest.h>
#include "autopilot_mode_conflict_detector.h"
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include "autopilot_flight_director_test_support.h"

namespace ap {
namespace test {

class ModeConflictDetectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        conflict_detector_ = std::make_unique<AutopilotModeConflictDetector>();
        ASSERT_EQ(conflict_detector_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        conflict_detector_.reset();
    }

    std::unique_ptr<AutopilotModeConflictDetector> conflict_detector_;
};

// Test: CLIMB and DESCENT are conflicting modes
TEST_F(ModeConflictDetectionTest, ClimbDescentConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::CLIMB, AutopilotMode::DESCENT);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::LOGICAL_CONFLICT);
    EXPECT_EQ(result.severity, ConflictSeverity::CRITICAL);
    EXPECT_FALSE(result.conflict_reason.empty());
}

// Test: DESCENT and CLIMB are conflicting (bidirectional)
TEST_F(ModeConflictDetectionTest, DescentClimbConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::DESCENT, AutopilotMode::CLIMB);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::LOGICAL_CONFLICT);
    EXPECT_EQ(result.severity, ConflictSeverity::CRITICAL);
}

// Test: ALT_HOLD and DESCENT are conflicting modes
TEST_F(ModeConflictDetectionTest, AltHoldDescentConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::DESCENT);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::VERTICAL_AXIS_CONFLICT);
}

// Test: ALT_HOLD and CLIMB are conflicting modes
TEST_F(ModeConflictDetectionTest, AltHoldClimbConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::CLIMB);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::VERTICAL_AXIS_CONFLICT);
}

// Test: GO_AROUND and APPROACH are conflicting modes
TEST_F(ModeConflictDetectionTest, GoAroundApproachConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::GO_AROUND, AutopilotMode::APPROACH);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.severity, ConflictSeverity::CRITICAL);
}

// Test: GO_AROUND and DESCENT are conflicting modes
TEST_F(ModeConflictDetectionTest, GoAroundDescentConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::GO_AROUND, AutopilotMode::DESCENT);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.severity, ConflictSeverity::CRITICAL);
}

// Test: EMERGENCY_DESCENT and CLIMB are conflicting modes
TEST_F(ModeConflictDetectionTest, EmergencyDescentClimbConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::EMERGENCY_DESCENT, AutopilotMode::CLIMB);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.severity, ConflictSeverity::CRITICAL);
}

// Test: WINDSHEAR_ESCAPE and DESCENT are conflicting modes
TEST_F(ModeConflictDetectionTest, WindshearDescentConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::WINDSHEAR_ESCAPE, AutopilotMode::DESCENT);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.severity, ConflictSeverity::CRITICAL);
}

// Test: AUTOLAND and CLIMB are conflicting modes
TEST_F(ModeConflictDetectionTest, AutolandClimbConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::AUTOLAND, AutopilotMode::CLIMB);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.severity, ConflictSeverity::CRITICAL);
}

// Test: LNAV and HEADING_HOLD are conflicting (guidance source)
TEST_F(ModeConflictDetectionTest, LnavHeadingConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::LNAV, AutopilotMode::HEADING_HOLD);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::GUIDANCE_SOURCE_CONFLICT);
}

// Test: VNAV and ALTITUDE_HOLD are conflicting (guidance source)
TEST_F(ModeConflictDetectionTest, VnavAltHoldConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::VNAV, AutopilotMode::ALTITUDE_HOLD);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::GUIDANCE_SOURCE_CONFLICT);
}

// Test: No conflict when engaging NONE mode
TEST_F(ModeConflictDetectionTest, NoneModNoConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::NONE, AutopilotMode::ALTITUDE_HOLD);

    EXPECT_FALSE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::NONE);
    EXPECT_EQ(result.severity, ConflictSeverity::NONE);
}

// Test: No conflict when current mode is NONE
TEST_F(ModeConflictDetectionTest, FromNoneModeNoConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::NONE);

    EXPECT_FALSE(result.conflict_detected);
}

// Test: No conflict when engaging same mode
TEST_F(ModeConflictDetectionTest, SameModeNoConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::ALTITUDE_HOLD);

    EXPECT_FALSE(result.conflict_detected);
}

// Test: HEADING_HOLD can be engaged with ALT_HOLD (orthogonal axes)
TEST_F(ModeConflictDetectionTest, HeadingAltHoldNoConflict) {
    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::HEADING_HOLD, AutopilotMode::ALTITUDE_HOLD);

    // Heading and altitude modes control different axes, so no conflict
    EXPECT_FALSE(result.conflict_detected);
}

// Test: Vertical mode conflict detection
TEST_F(ModeConflictDetectionTest, VerticalModeConflict) {
    auto result = conflict_detector_->checkVerticalModeConflict(
        VerticalMode::ALT_HOLD, VerticalMode::VS);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::VERTICAL_AXIS_CONFLICT);
}

// Test: Lateral mode conflict detection
TEST_F(ModeConflictDetectionTest, LateralModeConflict) {
    auto result = conflict_detector_->checkLateralModeConflict(
        LateralMode::LOC, LateralMode::HDG_SEL);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::GUIDANCE_SOURCE_CONFLICT);
}

// Test: Cross axis conflict (GS_TRACK requires LOC guidance)
TEST_F(ModeConflictDetectionTest, CrossAxisConflict) {
    auto result = conflict_detector_->checkCrossAxisConflict(
        VerticalMode::GS_TRACK, LateralMode::HDG_SEL);

    EXPECT_TRUE(result.conflict_detected);
}

// Test: Flight phase conflict (ROLLOUT not allowed during CRUISE)
TEST_F(ModeConflictDetectionTest, FlightPhaseConflict) {
    auto result = conflict_detector_->checkFlightPhaseConflict(
        AutopilotMode::ROLLOUT, FlightPhase::CRUISE);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.conflict_type, ConflictType::FLIGHT_PHASE_CONFLICT);
}

// Test: No flight phase conflict for valid mode
TEST_F(ModeConflictDetectionTest, FlightPhaseNoConflict) {
    auto result = conflict_detector_->checkFlightPhaseConflict(
        AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE);

    EXPECT_FALSE(result.conflict_detected);
}

TEST_F(ModeConflictDetectionTest, InvalidFlightPhaseConflictsExceptForNone) {
    RecordProperty("requirements", "FR-AFDM-04 SR-AFDM-06");
    const auto invalid_phase = static_cast<FlightPhase>(255U);
    const auto engagement = conflict_detector_->checkFlightPhaseConflict(
        AutopilotMode::ALTITUDE_HOLD, invalid_phase);
    EXPECT_TRUE(engagement.conflict_detected);
    EXPECT_EQ(engagement.conflict_type, ConflictType::FLIGHT_PHASE_CONFLICT);

    const auto disengagement = conflict_detector_->checkFlightPhaseConflict(
        AutopilotMode::NONE, invalid_phase);
    EXPECT_FALSE(disengagement.conflict_detected);
}

// Test: Conflict resolution recommendation
TEST_F(ModeConflictDetectionTest, ConflictResolution) {
    auto conflict = conflict_detector_->checkModeConflict(
        AutopilotMode::CLIMB, AutopilotMode::DESCENT);

    ASSERT_TRUE(conflict.conflict_detected);

    auto resolution = conflict_detector_->getConflictResolution(conflict);

    EXPECT_FALSE(resolution.rationale.empty());
    EXPECT_NE(resolution.mode_to_disengage, AutopilotMode::NONE);
}

// Test: Multi mode conflict detection
TEST_F(ModeConflictDetectionTest, MultiModeConflict) {
    std::unordered_set<AutopilotMode> active_modes = {
        AutopilotMode::DESCENT,
        AutopilotMode::HEADING_HOLD
    };

    auto result = conflict_detector_->checkModeConflictMulti(
        AutopilotMode::CLIMB, active_modes);

    EXPECT_TRUE(result.any_conflict_detected);
    EXPECT_GE(result.total_conflicts_found, 1u);
    EXPECT_EQ(result.worst_severity, ConflictSeverity::CRITICAL);
}

// Test: Statistics tracking
TEST_F(ModeConflictDetectionTest, StatisticsTracking) {
    // Perform some checks
    conflict_detector_->checkModeConflict(AutopilotMode::CLIMB, AutopilotMode::DESCENT);
    conflict_detector_->checkModeConflict(AutopilotMode::ALTITUDE_HOLD, AutopilotMode::NONE);

    auto stats = conflict_detector_->getStatistics();

    EXPECT_GE(stats["total_checks_performed"], 2.0);
    EXPECT_GE(stats["total_conflicts_detected"], 1.0);
}

// Test: Compliance report generation
TEST_F(ModeConflictDetectionTest, ComplianceReport) {
    // Perform some checks to generate statistics
    conflict_detector_->checkModeConflict(AutopilotMode::CLIMB, AutopilotMode::DESCENT);

    std::string report = conflict_detector_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("SR-AFDM-03"), std::string::npos);
    EXPECT_NE(report.find("Conflict"), std::string::npos);
}

// Test: Get conflicts for specific mode
TEST_F(ModeConflictDetectionTest, GetConflictsForMode) {
    auto conflicts = conflict_detector_->getConflictsForMode(AutopilotMode::CLIMB);

    // CLIMB should conflict with DESCENT, ALT_HOLD, and others
    EXPECT_GE(conflicts.size(), 2u);

    bool found_descent_conflict = false;
    for (const auto& conflict : conflicts) {
        if ((conflict.mode_a == AutopilotMode::CLIMB && conflict.mode_b == AutopilotMode::DESCENT) ||
            (conflict.mode_a == AutopilotMode::DESCENT && conflict.mode_b == AutopilotMode::CLIMB)) {
            found_descent_conflict = true;
            break;
        }
    }
    EXPECT_TRUE(found_descent_conflict);
}

// Test: Conflict definition count
TEST_F(ModeConflictDetectionTest, ConflictDefinitionCount) {
    size_t count = conflict_detector_->getConflictDefinitionCount();

    // Should have a significant number of conflict definitions
    EXPECT_GT(count, 10u);
}

// Test: Initialization state
TEST_F(ModeConflictDetectionTest, InitializationState) {
    EXPECT_TRUE(conflict_detector_->isInitialized());

    auto new_detector = std::make_unique<AutopilotModeConflictDetector>();
    EXPECT_FALSE(new_detector->isInitialized());
}

// Test: Adding custom conflict definition
TEST_F(ModeConflictDetectionTest, AddCustomConflict) {
    ModeConflictDefinition custom_conflict = {
        AutopilotMode::NAVIGATION,
        AutopilotMode::APPROACH,
        ConflictType::GUIDANCE_SOURCE_CONFLICT,
        ConflictSeverity::MINOR,
        "Custom test conflict",
        true
    };

    auto status = conflict_detector_->addConflictDefinition(custom_conflict);
    EXPECT_EQ(status, StatusCode::OK);

    auto result = conflict_detector_->checkModeConflict(
        AutopilotMode::NAVIGATION, AutopilotMode::APPROACH);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.severity, ConflictSeverity::MINOR);
}

// Integration test with AutopilotFlightDirector
class ModeConflictIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        AircraftConfiguration config;
        config.max_altitude = 45000.0;
        config.max_speed = 450.0;
        config.max_bank_angle = 30.0;
        config.max_pitch_angle = 20.0;
        afd_ = std::make_unique<AutopilotFlightDirector>(config);
        ASSERT_EQ(afd_->initialize(), StatusCode::OK);
        AircraftState state;
        state.flight_phase = FlightPhase::DESCENT;
        state.altitude = 10000.0;
        state.airspeed = 200.0;
        state.angle_of_attack = 2.0;
        state.vertical_speed = -500.0;
        ASSERT_EQ(
            submitCurrentAircraftState(*afd_, state, ControlCommands{}),
            StatusCode::OK);
    }

    void TearDown() override {
        afd_.reset();
    }

    std::unique_ptr<AutopilotFlightDirector> afd_;
};

// Test: AFD blocks conflicting mode engagement
TEST_F(ModeConflictIntegrationTest, AFDBlocksConflictingModes) {
    // First engage DESCENT mode
    StatusCode result = afd_->engageMode(AutopilotMode::DESCENT);
    ASSERT_EQ(result, StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::DESCENT);

    // Try to engage CLIMB while in DESCENT (should be blocked)
    result = afd_->engageMode(AutopilotMode::CLIMB);
    EXPECT_NE(result, StatusCode::OK);

    // Active mode should still be DESCENT
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::DESCENT);
}

// Test: AFD allows non conflicting mode engagement
TEST_F(ModeConflictIntegrationTest, AFDAllowsNonConflictingModes) {
    // First engage ALTITUDE_HOLD mode
    StatusCode result = afd_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    ASSERT_EQ(result, StatusCode::OK);

    // Disengage current mode
    result = afd_->disengageAll();
    ASSERT_EQ(result, StatusCode::OK);

    // Now engage HEADING_HOLD (not conflicting with previous)
    result = afd_->engageMode(AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(result, StatusCode::OK);
}

// Test: AFD conflict detector accessor
TEST_F(ModeConflictIntegrationTest, AFDConflictDetectorAccessor) {
    auto* detector = afd_->getModeConflictDetector();
    EXPECT_NE(detector, nullptr);
    EXPECT_TRUE(detector->isInitialized());
}

// Test: AFD conflict detection public method
TEST_F(ModeConflictIntegrationTest, AFDCheckModeConflict) {
    // Engage DESCENT mode
    afd_->engageMode(AutopilotMode::DESCENT);

    // Check if CLIMB conflicts with current mode (DESCENT)
    auto result = afd_->checkModeConflict(AutopilotMode::CLIMB);

    EXPECT_TRUE(result.conflict_detected);
    EXPECT_EQ(result.severity, ConflictSeverity::CRITICAL);
}

// Test: AFD generates conflict report
TEST_F(ModeConflictIntegrationTest, AFDGenerateConflictReport) {
    std::string report = afd_->generateConflictDetectionReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("SR-AFDM-03"), std::string::npos);
}

} // namespace test
} // namespace ap
