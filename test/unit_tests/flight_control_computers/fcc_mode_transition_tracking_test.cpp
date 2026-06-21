/**
 * @file fcc_mode_transition_tracking_test.cpp
 * @brief Unit tests for FCC mode transition tracking feature
 *
 * Tests the mode transition tracking implementation for engagement status
 * reporting and flight data recorder logging per DR-AFDM-02 requirements.
 *
 * Requirements traced:
 *   DR-AFDM-02: Log all mode transitions with timestamps for post flight analysis
 *   PR-AFDM-01: Mode engagement within 1 second
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "flight_control_computer.h"
#include "flight_data_recorder_interface.h"
#include "mode_transition_fdr_logger.h"
#include <chrono>
#include <thread>

using namespace ap;
using namespace testing;
using namespace std::chrono_literals;

/**
 * @brief Mock Flight Data Recorder interface for testing
 */
class MockFlightDataRecorderInterface : public FlightDataRecorderInterface {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, shutdown, (), (override));
    MOCK_METHOD(bool, isHealthy, (), (const, override));
    MOCK_METHOD(StatusCode, recordEvent, (const std::string& event_type,
        const std::map<std::string, std::string>& metadata), (override));
    MOCK_METHOD(StatusCode, recordParameter, (uint16_t param_id, double value), (override));
    MOCK_METHOD(StatusCode, recordParameterWithTimestamp, (uint16_t param_id, double value,
        std::chrono::steady_clock::time_point timestamp), (override));
    MOCK_METHOD(StatusCode, registerParameter, (uint16_t param_id, const std::string& name,
        const std::string& unit, double min_value, double max_value), (override));
    MOCK_METHOD(uint64_t, getRecordedEventCount, (), (const, override));
    MOCK_METHOD(uint64_t, getRecordedParameterCount, (), (const, override));
};

/**
 * @brief Test fixture for FCC mode transition tracking tests
 */
class FCCModeTransitionTrackingTest : public ::testing::Test {
protected:
    void SetUp() override {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);  // 50 Hz update rate
        ASSERT_NE(fcc_, nullptr);
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }

    std::unique_ptr<FlightControlComputer> fcc_;
};

/**
 * @brief Test that mode transition tracking starts when mode changes
 *
 * Verifies that changing from one valid mode to another triggers
 * transition tracking to become active.
 */
TEST_F(FCCModeTransitionTrackingTest, TransitionStartsOnModeChange) {
    // Initially no transition should be active
    EXPECT_FALSE(fcc_->isModeTransitionActive());

    // Set initial mode
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    // Transition to another mode
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    // Transition should be active
    EXPECT_TRUE(fcc_->isModeTransitionActive());

    // Get transition state
    auto state = fcc_->getModeTransitionState();
    EXPECT_EQ(state.from_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(state.to_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(state.transition_active);
}

/**
 * @brief Test that transitions from NONE are not tracked
 *
 * Transitions from NONE to a valid mode represent initial engagement
 * and are instantaneous, not requiring tracking.
 */
TEST_F(FCCModeTransitionTrackingTest, NoTransitionFromNone) {
    // Initially in NONE mode
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::NONE);
    EXPECT_FALSE(fcc_->isModeTransitionActive());

    // Engage autopilot (transition from NONE)
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    // No transition should be tracked for engagement from NONE
    EXPECT_FALSE(fcc_->isModeTransitionActive());
}

/**
 * @brief Test that transitions to NONE are not tracked
 *
 * Transitions to NONE represent disengagement and are instantaneous.
 */
TEST_F(FCCModeTransitionTrackingTest, NoTransitionToNone) {
    // Set initial mode
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_FALSE(fcc_->isModeTransitionActive());

    // Disengage autopilot (transition to NONE)
    EXPECT_EQ(fcc_->setMode(AutopilotMode::NONE), StatusCode::OK);

    // No transition should be tracked for disengagement
    EXPECT_FALSE(fcc_->isModeTransitionActive());
}

/**
 * @brief Test transition sequence number increments
 *
 * Each new transition should have a unique sequence number for
 * tracking and FDR correlation.
 */
TEST_F(FCCModeTransitionTrackingTest, TransitionSequenceNumberIncrements) {
    // First transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    auto state1 = fcc_->getModeTransitionState();
    uint64_t seq1 = state1.sequence_number;

    // Complete the transition
    fcc_->completeModeTransition();

    // Second transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::APPROACH), StatusCode::OK);

    auto state2 = fcc_->getModeTransitionState();
    uint64_t seq2 = state2.sequence_number;

    // Sequence numbers should be different and incrementing
    EXPECT_GT(seq2, seq1);
}

/**
 * @brief Test transition elapsed time calculation
 *
 * Verifies that elapsed time is correctly calculated for active transitions.
 */
TEST_F(FCCModeTransitionTrackingTest, TransitionElapsedTimeCalculation) {
    // Start a transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    EXPECT_TRUE(fcc_->isModeTransitionActive());

    // Wait a bit
    std::this_thread::sleep_for(50ms);

    // Check elapsed time is positive
    double elapsed = fcc_->getModeTransitionElapsedTime();
    EXPECT_GT(elapsed, 40.0);  // Should be at least 40ms
    EXPECT_LT(elapsed, 200.0); // Should be less than 200ms

    // When not in transition, elapsed time should be 0
    fcc_->completeModeTransition();
    EXPECT_FALSE(fcc_->isModeTransitionActive());
    EXPECT_DOUBLE_EQ(fcc_->getModeTransitionElapsedTime(), 0.0);
}

/**
 * @brief Test mode transition metrics accumulation
 *
 * Verifies that transition metrics are correctly accumulated across
 * multiple transitions.
 */
TEST_F(FCCModeTransitionTrackingTest, TransitionMetricsAccumulation) {
    // Initial metrics should be zero
    auto metrics = fcc_->getModeTransitionMetrics();
    EXPECT_EQ(metrics.total_transitions, 0);
    EXPECT_EQ(metrics.successful_transitions, 0);
    EXPECT_EQ(metrics.timing_violations, 0);

    // Complete a few transitions
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    fcc_->completeModeTransition();

    EXPECT_EQ(fcc_->setMode(AutopilotMode::APPROACH), StatusCode::OK);
    fcc_->completeModeTransition();

    // Check metrics
    metrics = fcc_->getModeTransitionMetrics();
    EXPECT_EQ(metrics.total_transitions, 2);
    EXPECT_EQ(metrics.successful_transitions, 2);  // Should be timing compliant
    EXPECT_EQ(metrics.timing_violations, 0);
    EXPECT_GT(metrics.avg_transition_duration_ms, 0.0);
}

/**
 * @brief Test mode transition disengagement during transition
 *
 * Verifies that disengaging autopilot during a transition aborts
 * the transition tracking.
 */
TEST_F(FCCModeTransitionTrackingTest, DisengagementDuringTransition) {
    // Start a transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    EXPECT_TRUE(fcc_->isModeTransitionActive());

    // Disengage during transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::NONE), StatusCode::OK);

    // Transition should be aborted
    EXPECT_FALSE(fcc_->isModeTransitionActive());
}

/**
 * @brief Test mode transition bit in engagement status
 *
 * Verifies that the mode_transition bit in the engagement status
 * correctly reflects the transition state.
 */
TEST_F(FCCModeTransitionTrackingTest, ModeTransitionBitInEngagementStatus) {
    // Get initial status
    auto status = fcc_->getCurrentDisplayStatus();
    EXPECT_EQ(status.engagement_status.status.bits.mode_transition, 0);

    // Start a transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    // Mode transition bit should be set
    status = fcc_->getCurrentDisplayStatus();
    EXPECT_EQ(status.engagement_status.status.bits.mode_transition, 1);

    // Complete the transition
    fcc_->completeModeTransition();

    // Mode transition bit should be cleared
    status = fcc_->getCurrentDisplayStatus();
    EXPECT_EQ(status.engagement_status.status.bits.mode_transition, 0);
}

/**
 * @brief Test same mode does not trigger transition
 *
 * Setting the same mode should not trigger a transition.
 */
TEST_F(FCCModeTransitionTrackingTest, SameModeNoTransition) {
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_FALSE(fcc_->isModeTransitionActive());

    // Set same mode again
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    // No transition should be triggered
    EXPECT_FALSE(fcc_->isModeTransitionActive());
}

/**
 * @brief Test FDR interface configuration
 *
 * Verifies that the FDR interface can be configured and retrieved.
 */
TEST_F(FCCModeTransitionTrackingTest, FDRInterfaceConfiguration) {
    // Initially no FDR interface
    EXPECT_EQ(fcc_->getFlightDataRecorder(), nullptr);
    EXPECT_EQ(fcc_->getModeTransitionFDRLogger(), nullptr);

    // Create mock FDR interface
    auto mock_fdr = std::make_shared<MockFlightDataRecorderInterface>();

    // Set up mock expectations
    EXPECT_CALL(*mock_fdr, isHealthy()).WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_fdr, registerParameter(_, _, _, _, _))
        .WillRepeatedly(Return(StatusCode::OK));

    // Configure FDR interface
    fcc_->setFlightDataRecorder(mock_fdr);

    // FDR interface should be configured
    EXPECT_NE(fcc_->getFlightDataRecorder(), nullptr);
    EXPECT_NE(fcc_->getModeTransitionFDRLogger(), nullptr);
}

/**
 * @brief Test compliance report generation
 *
 * Verifies that the mode transition compliance report is generated
 * correctly with all required sections.
 */
TEST_F(FCCModeTransitionTrackingTest, ComplianceReportGeneration) {
    // Complete some transitions
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    fcc_->completeModeTransition();

    // Generate report
    std::string report = fcc_->generateModeTransitionComplianceReport();

    // Check report contains required sections
    EXPECT_NE(report.find("MODE TRANSITION COMPLIANCE REPORT"), std::string::npos);
    EXPECT_NE(report.find("DR-AFDM-02"), std::string::npos);
    EXPECT_NE(report.find("PR-AFDM-01"), std::string::npos);
    EXPECT_NE(report.find("TRANSITION STATISTICS"), std::string::npos);
    EXPECT_NE(report.find("TIMING METRICS"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE STATUS"), std::string::npos);
}

/**
 * @brief Test transition timing compliance
 *
 * Verifies that transitions completing within 1 second are marked
 * as timing compliant per PR-AFDM-01.
 */
TEST_F(FCCModeTransitionTrackingTest, TransitionTimingCompliance) {
    // Start a transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    // Complete quickly (should be compliant)
    fcc_->completeModeTransition();

    // Get the state after completion
    auto metrics = fcc_->getModeTransitionMetrics();

    // Should be successful (timing compliant)
    EXPECT_EQ(metrics.successful_transitions, 1);
    EXPECT_EQ(metrics.timing_violations, 0);
    EXPECT_LT(metrics.max_transition_duration_ms, 1000.0);
}

/**
 * @brief Test multiple rapid mode transitions
 *
 * Verifies correct behavior when multiple mode changes happen
 * in rapid succession.
 */
TEST_F(FCCModeTransitionTrackingTest, RapidModeTransitions) {
    // Engage first mode
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    // Rapid transitions
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_TRUE(fcc_->isModeTransitionActive());

    auto state1 = fcc_->getModeTransitionState();
    EXPECT_EQ(state1.to_mode, AutopilotMode::HEADING_HOLD);

    // Another transition before completing
    EXPECT_EQ(fcc_->setMode(AutopilotMode::APPROACH), StatusCode::OK);

    // Should track the new transition
    auto state2 = fcc_->getModeTransitionState();
    EXPECT_EQ(state2.from_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(state2.to_mode, AutopilotMode::APPROACH);
}

/**
 * @brief Test transition state reset after completion
 *
 * Verifies that transition state is properly reset after completion.
 */
TEST_F(FCCModeTransitionTrackingTest, TransitionStateResetAfterCompletion) {
    // Start and complete a transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    EXPECT_TRUE(fcc_->isModeTransitionActive());
    fcc_->completeModeTransition();

    // State should be reset
    EXPECT_FALSE(fcc_->isModeTransitionActive());
    auto state = fcc_->getModeTransitionState();
    EXPECT_FALSE(state.transition_active);
}

/**
 * @brief Test flight phase is recorded in transition state
 *
 * Verifies that the current flight phase is recorded with the
 * mode transition for context.
 */
TEST_F(FCCModeTransitionTrackingTest, FlightPhaseRecordedInTransition) {
    // Set a specific flight phase
    fcc_->setFlightPhase(FlightPhase::APPROACH);

    // Start a transition
    EXPECT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc_->setMode(AutopilotMode::APPROACH), StatusCode::OK);

    // Get transition state
    auto state = fcc_->getModeTransitionState();
    EXPECT_EQ(state.flight_phase, FlightPhase::APPROACH);
}

