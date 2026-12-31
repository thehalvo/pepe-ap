/**
 * @file mode_reversion_priority_matrix_test.cpp
 * @brief Unit tests for Mode Reversion Priority Matrix functionality
 *
 * Tests the priority based reversion target selection when multiple failures
 * occur simultaneously, each requiring different reversion targets.
 *
 * @requirement FR-AFDM-08 Support automatic mode reversions with conflict resolution
 * @requirement DR-AFDM-01 State machine architecture for mode management
 */

#include "mode_reversion_manager.h"
#include <gtest/gtest.h>
#include <chrono>
#include <map>

namespace ap {
namespace test {

class ModeReversionPriorityMatrixTest : public ::testing::Test {
protected:
    void SetUp() override {
        manager_ = std::make_unique<ModeReversionManager>();
        manager_->initialize();

        // Set up a nominal aircraft state for testing
        test_state_.airspeed = 250.0;
        test_state_.altitude = 800.0;  // Low altitude to trigger approach reversion rules
        test_state_.vmo = 350.0;
        test_state_.attitude.pitch = 5.0;
        test_state_.attitude.roll = 3.0;
    }

    void TearDown() override {
        manager_.reset();
    }

    std::unique_ptr<ModeReversionManager> manager_;
    AircraftState test_state_;
};

// Test that priority matrix is initialized correctly
TEST_F(ModeReversionPriorityMatrixTest, PriorityMatrixInitialization) {
    auto priority_matrix = manager_->getReversionPriorityMatrix();

    // Verify emergency priority modes
    EXPECT_EQ(priority_matrix[AutopilotMode::NONE], ReversionPriority::EMERGENCY);
    EXPECT_EQ(priority_matrix[AutopilotMode::GO_AROUND], ReversionPriority::EMERGENCY);
    EXPECT_EQ(priority_matrix[AutopilotMode::EMERGENCY_DESCENT], ReversionPriority::EMERGENCY);

    // Verify critical priority modes
    EXPECT_EQ(priority_matrix[AutopilotMode::HEADING_HOLD], ReversionPriority::CRITICAL);

    // Verify high priority modes
    EXPECT_EQ(priority_matrix[AutopilotMode::ALTITUDE_HOLD], ReversionPriority::HIGH);
}

// Test single failure returns correct reversion without conflict
TEST_F(ModeReversionPriorityMatrixTest, SingleFailureNoConflict) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MAJOR;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::LNAV, test_state_, failures);

    EXPECT_EQ(result, AutopilotMode::HEADING_HOLD);
}

// Test that when multiple failures occur with different target modes,
// the highest priority (lowest enum value) is selected
TEST_F(ModeReversionPriorityMatrixTest, MultipleFailuresSelectsHighestPriority) {
    std::map<SystemFailureType, FailureSeverity> failures;

    // FMS failure wants ALTITUDE_HOLD (HIGH priority)
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MAJOR;

    // Electrical failure wants HEADING_HOLD (CRITICAL priority)
    failures[SystemFailureType::ELECTRICAL_FAILURE] = FailureSeverity::MAJOR;

    // LNAV_VNAV mode has rules for both failure types
    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::LNAV_VNAV, test_state_, failures);

    // CRITICAL (HEADING_HOLD) should win over HIGH (ALTITUDE_HOLD)
    EXPECT_EQ(result, AutopilotMode::HEADING_HOLD);
}

// Test that EMERGENCY priority always wins
TEST_F(ModeReversionPriorityMatrixTest, EmergencyPriorityAlwaysWins) {
    std::map<SystemFailureType, FailureSeverity> failures;

    // Sensor failure during approach at low altitude wants GO_AROUND (EMERGENCY)
    failures[SystemFailureType::SENSOR_FAILURE] = FailureSeverity::HAZARDOUS;

    // Set up low altitude approach scenario
    test_state_.altitude = 500.0;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::APPROACH, test_state_, failures);

    // GO_AROUND has EMERGENCY priority
    EXPECT_EQ(result, AutopilotMode::GO_AROUND);
}

// Test control surface failure leads to autopilot disconnect
TEST_F(ModeReversionPriorityMatrixTest, ControlSurfaceFailureDisconnects) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::CONTROL_SURFACE_FAILURE] = FailureSeverity::HAZARDOUS;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::ALTITUDE_HOLD, test_state_, failures);

    // NONE (autopilot disconnect) has EMERGENCY priority
    EXPECT_EQ(result, AutopilotMode::NONE);
}

// Test analyze method provides conflict analysis details
TEST_F(ModeReversionPriorityMatrixTest, AnalyzeReversionCandidatesReturnsDetails) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MAJOR;
    failures[SystemFailureType::ELECTRICAL_FAILURE] = FailureSeverity::MAJOR;

    ReversionConflictAnalysis analysis = manager_->analyzeReversionCandidates(
        AutopilotMode::LNAV_VNAV, test_state_, failures);

    // Should detect conflict with multiple candidates
    EXPECT_TRUE(analysis.conflict_detected);
    EXPECT_EQ(analysis.candidate_count, 2);
    EXPECT_EQ(analysis.all_candidates.size(), 2);

    // Selected candidate should be highest priority
    EXPECT_EQ(analysis.selected_candidate.target_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(analysis.selected_candidate.priority, ReversionPriority::CRITICAL);

    // Rationale should be populated
    EXPECT_FALSE(analysis.resolution_rationale.empty());
}

// Test no reversion needed when no failures
TEST_F(ModeReversionPriorityMatrixTest, NoReversionWhenNoFailures) {
    std::map<SystemFailureType, FailureSeverity> failures;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::LNAV_VNAV, test_state_, failures);

    EXPECT_EQ(result, AutopilotMode::LNAV_VNAV);
}

// Test no reversion when failure type has no matching rules
TEST_F(ModeReversionPriorityMatrixTest, NoReversionForUnmappedFailure) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::COMMUNICATION_FAILURE] = FailureSeverity::MAJOR;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::HEADING_HOLD, test_state_, failures);

    // No rule for COMMUNICATION_FAILURE from HEADING_HOLD
    EXPECT_EQ(result, AutopilotMode::HEADING_HOLD);
}

// Test severity threshold is respected
TEST_F(ModeReversionPriorityMatrixTest, SeverityThresholdRespected) {
    std::map<SystemFailureType, FailureSeverity> failures;

    // Minor severity should not trigger FMS_FAILURE reversion (requires MAJOR)
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MINOR;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::LNAV, test_state_, failures);

    // Should not revert because severity is below threshold
    EXPECT_EQ(result, AutopilotMode::LNAV);
}

// Test condition check is evaluated correctly
TEST_F(ModeReversionPriorityMatrixTest, ConditionCheckEvaluated) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::SENSOR_FAILURE] = FailureSeverity::HAZARDOUS;

    // High altitude should NOT trigger approach reversion (condition requires < 1000 ft)
    test_state_.altitude = 5000.0;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::APPROACH, test_state_, failures);

    // Condition not met, should stay in current mode
    EXPECT_EQ(result, AutopilotMode::APPROACH);
}

// Test envelope violation reversion with near overspeed
TEST_F(ModeReversionPriorityMatrixTest, EnvelopeViolationOverspeedReversion) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::ENVELOPE_VIOLATION] = FailureSeverity::MAJOR;

    // Set up near overspeed condition (VMO minus less than 10)
    test_state_.vmo = 350.0;
    test_state_.airspeed = 342.0;  // 8 knots below VMO

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::DESCENT, test_state_, failures);

    EXPECT_EQ(result, AutopilotMode::ALTITUDE_HOLD);
}

// Test envelope violation reversion with excessive pitch
TEST_F(ModeReversionPriorityMatrixTest, EnvelopeViolationPitchReversion) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::ENVELOPE_VIOLATION] = FailureSeverity::MAJOR;

    // Set up excessive pitch condition (> 25 degrees)
    test_state_.attitude.pitch = 28.0;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::CLIMB, test_state_, failures);

    EXPECT_EQ(result, AutopilotMode::ALTITUDE_HOLD);
}

// Test certification metrics include conflict resolution data
TEST_F(ModeReversionPriorityMatrixTest, CertificationMetricsIncludeConflictData) {
    // Trigger a conflict resolution
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MAJOR;
    failures[SystemFailureType::ELECTRICAL_FAILURE] = FailureSeverity::MAJOR;

    manager_->checkForReversion(AutopilotMode::LNAV_VNAV, test_state_, failures);

    auto metrics = manager_->getCertificationMetrics();

    EXPECT_GT(metrics["priority_conflicts_resolved"], 0.0);
    EXPECT_GT(metrics["total_conflict_analyses"], 0.0);
}

// Test tie breaker uses failure severity when priorities are equal
TEST_F(ModeReversionPriorityMatrixTest, TieBreakerUsesFailureSeverity) {
    // Register two test rules with same priority but applicable to different severities
    ModeReversionRule rule1{
        .from_mode = AutopilotMode::NAVIGATION,
        .to_mode = AutopilotMode::HEADING_HOLD,
        .failure_type = SystemFailureType::SENSOR_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Rule 1 with MAJOR severity",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(300),
        .priority = ReversionPriority::HIGH
    };

    ModeReversionRule rule2{
        .from_mode = AutopilotMode::NAVIGATION,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::HYDRAULIC_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Rule 2 with HAZARDOUS severity",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(300),
        .priority = ReversionPriority::HIGH
    };

    manager_->registerReversionRule(rule1);
    manager_->registerReversionRule(rule2);

    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::SENSOR_FAILURE] = FailureSeverity::MAJOR;
    failures[SystemFailureType::HYDRAULIC_FAILURE] = FailureSeverity::HAZARDOUS;

    ReversionConflictAnalysis analysis = manager_->analyzeReversionCandidates(
        AutopilotMode::NAVIGATION, test_state_, failures);

    // With equal priorities, HAZARDOUS (lower enum value) should win
    EXPECT_TRUE(analysis.conflict_detected);
    EXPECT_EQ(analysis.selected_candidate.failure_severity, FailureSeverity::HAZARDOUS);
}

// Test single candidate does not report conflict
TEST_F(ModeReversionPriorityMatrixTest, SingleCandidateNoConflictReported) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MAJOR;

    ReversionConflictAnalysis analysis = manager_->analyzeReversionCandidates(
        AutopilotMode::LNAV, test_state_, failures);

    EXPECT_FALSE(analysis.conflict_detected);
    EXPECT_EQ(analysis.candidate_count, 1);
}

// Test approach LNAV sensor failure triggers go around
TEST_F(ModeReversionPriorityMatrixTest, ApproachLnavSensorFailureGoAround) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::SENSOR_FAILURE] = FailureSeverity::HAZARDOUS;

    test_state_.altitude = 800.0;  // Below 1000 ft threshold

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::APPROACH_LNAV, test_state_, failures);

    EXPECT_EQ(result, AutopilotMode::GO_AROUND);
}

// Test approach VNAV sensor failure triggers go around
TEST_F(ModeReversionPriorityMatrixTest, ApproachVnavSensorFailureGoAround) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::SENSOR_FAILURE] = FailureSeverity::HAZARDOUS;

    test_state_.altitude = 600.0;  // Below 1000 ft threshold

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::APPROACH_VNAV, test_state_, failures);

    EXPECT_EQ(result, AutopilotMode::GO_AROUND);
}

TEST_F(ModeReversionPriorityMatrixTest, ApproachCaptureLossGoesAroundAtAnyAltitude) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::APPROACH_CAPTURE_LOST] = FailureSeverity::HAZARDOUS;
    test_state_.altitude = 5000.0;

    for (const auto mode : {
             AutopilotMode::APPROACH,
             AutopilotMode::APPROACH_LNAV,
             AutopilotMode::APPROACH_VNAV}) {
        const AutopilotMode result = manager_->checkForReversion(
            mode, test_state_, failures);
        EXPECT_EQ(result, AutopilotMode::GO_AROUND)
            << "Approach capture loss did not revert mode "
            << static_cast<unsigned int>(mode);
    }
}

TEST_F(ModeReversionPriorityMatrixTest, ApproachCaptureLossRemainsDistinctFromSensorFailure) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::APPROACH_CAPTURE_LOST] = FailureSeverity::HAZARDOUS;
    failures[SystemFailureType::SENSOR_FAILURE] = FailureSeverity::HAZARDOUS;

    const ReversionConflictAnalysis analysis = manager_->analyzeReversionCandidates(
        AutopilotMode::APPROACH, test_state_, failures);

    ASSERT_EQ(analysis.candidate_count, 2);
    EXPECT_EQ(analysis.selected_candidate.target_mode, AutopilotMode::GO_AROUND);
    EXPECT_EQ(analysis.selected_candidate.triggering_failure,
              SystemFailureType::SENSOR_FAILURE);
}

TEST_F(ModeReversionPriorityMatrixTest, ApproachCaptureLossNotifiesPilot) {
    bool callback_invoked = false;
    std::string notification_message;
    manager_->setPilotNotificationCallback([&](const std::string& message) {
        callback_invoked = true;
        notification_message = message;
    });

    const std::map<SystemFailureType, FailureSeverity> failures{
        {SystemFailureType::APPROACH_CAPTURE_LOST, FailureSeverity::HAZARDOUS}};
    manager_->checkForReversion(
        AutopilotMode::APPROACH_VNAV, test_state_, failures);

    EXPECT_TRUE(callback_invoked);
    EXPECT_NE(notification_message.find("Approach capture lost"), std::string::npos);
}

// Test combined FMS and sensor failure during approach
TEST_F(ModeReversionPriorityMatrixTest, CombinedFmsAndSensorFailureDuringApproach) {
    std::map<SystemFailureType, FailureSeverity> failures;

    // FMS failure would suggest ALTITUDE_HOLD for LNAV_VNAV (HIGH priority)
    // But we are in APPROACH mode, which has SENSOR_FAILURE rules
    failures[SystemFailureType::SENSOR_FAILURE] = FailureSeverity::HAZARDOUS;

    test_state_.altitude = 700.0;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::APPROACH, test_state_, failures);

    // GO_AROUND (EMERGENCY) should be selected
    EXPECT_EQ(result, AutopilotMode::GO_AROUND);
}

// Test reversion history is maintained
TEST_F(ModeReversionPriorityMatrixTest, ReversionHistoryMaintained) {
    manager_->clearReversionHistory();

    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MAJOR;

    manager_->checkForReversion(AutopilotMode::LNAV, test_state_, failures);

    auto history = manager_->getReversionHistory();
    EXPECT_EQ(history.size(), 1);
    EXPECT_EQ(history[0].to_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(history[0].failure_type, SystemFailureType::FMS_FAILURE);
}

// Test pilot notification callback is invoked
TEST_F(ModeReversionPriorityMatrixTest, PilotNotificationCallbackInvoked) {
    bool callback_invoked = false;
    std::string notification_message;

    manager_->setPilotNotificationCallback([&](const std::string& msg) {
        callback_invoked = true;
        notification_message = msg;
    });

    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MAJOR;

    manager_->checkForReversion(AutopilotMode::LNAV, test_state_, failures);

    EXPECT_TRUE(callback_invoked);
    EXPECT_FALSE(notification_message.empty());
    EXPECT_TRUE(notification_message.find("AUTOPILOT MODE REVERSION") != std::string::npos);
}

// Test computational failure reversion
TEST_F(ModeReversionPriorityMatrixTest, ComputationalFailureReversion) {
    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::COMPUTATIONAL_FAILURE] = FailureSeverity::MAJOR;

    AutopilotMode result = manager_->checkForReversion(
        AutopilotMode::LNAV_VNAV, test_state_, failures);

    EXPECT_EQ(result, AutopilotMode::ALTITUDE_HOLD);
}

// Test three way conflict resolution
TEST_F(ModeReversionPriorityMatrixTest, ThreeWayConflictResolution) {
    // Register additional rule to create three way conflict
    ModeReversionRule rule{
        .from_mode = AutopilotMode::LNAV_VNAV,
        .to_mode = AutopilotMode::NONE,  // EMERGENCY priority
        .failure_type = SystemFailureType::HYDRAULIC_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Hydraulic failure - autopilot disconnect",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(100),
        .priority = ReversionPriority::EMERGENCY
    };

    manager_->registerReversionRule(rule);

    std::map<SystemFailureType, FailureSeverity> failures;
    failures[SystemFailureType::FMS_FAILURE] = FailureSeverity::MAJOR;           // -> ALTITUDE_HOLD (HIGH)
    failures[SystemFailureType::ELECTRICAL_FAILURE] = FailureSeverity::MAJOR;    // -> HEADING_HOLD (CRITICAL)
    failures[SystemFailureType::HYDRAULIC_FAILURE] = FailureSeverity::HAZARDOUS; // -> NONE (EMERGENCY)

    ReversionConflictAnalysis analysis = manager_->analyzeReversionCandidates(
        AutopilotMode::LNAV_VNAV, test_state_, failures);

    EXPECT_TRUE(analysis.conflict_detected);
    EXPECT_EQ(analysis.candidate_count, 3);

    // EMERGENCY priority (NONE) should win
    EXPECT_EQ(analysis.selected_candidate.target_mode, AutopilotMode::NONE);
    EXPECT_EQ(analysis.selected_candidate.priority, ReversionPriority::EMERGENCY);
}

}  // namespace test
}  // namespace ap
