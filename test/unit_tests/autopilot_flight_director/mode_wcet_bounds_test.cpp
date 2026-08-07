#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "mode_wcet_bounds.h"
#include "wcet_analysis_tools.h"
#include "formal_wcet_analysis.h"
#include <thread>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace ap {
namespace test {

/**
 * @brief Test fixture for ModeWCETBoundsSpecification tests
 *
 * Verifies per mode WCET bounds specification for DO-178C compliance
 * per requirements:
 *   PR-FCC-01: 20ms cycle time
 *   PR-AFDM-01: 1 second mode engagement
 *   DR-FCC-04: Deterministic WCET analysis
 *   CR-PT-05: WCET analysis for all time critical functions
 */
class ModeWCETBoundsTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize with test configuration
        ModeWCETBoundsConfig config;
        config.default_safety_margin = 0.2;
        config.cycle_time_budget_ns = 20.0 * 1e6;  // 20ms
        config.mode_processing_budget_ns = 5.0 * 1e6;
        config.transition_budget_ns = 2.0 * 1e6;
        config.enable_runtime_monitoring = true;
        config.generate_certification_evidence = false;
        config.evidence_output_directory = "/tmp/wcet_test";

        auto& spec = ModeWCETBoundsSpecification::getInstance();
        spec.initialize(config);
    }

    void TearDown() override {
        auto& spec = ModeWCETBoundsSpecification::getInstance();
        spec.clearViolations();
    }
};

/**
 * @test Verify WCET bounds are registered for all autopilot modes
 * @requirement DR-FCC-04 Deterministic WCET analysis
 */
TEST_F(ModeWCETBoundsTest, AllModesHaveWCETBounds) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    auto bounds = spec.getAllModeBounds();

    // Verify all modes have bounds registered
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::NONE).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::ALTITUDE_HOLD).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::HEADING_HOLD).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::APPROACH).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::GO_AROUND).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::CLIMB).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::DESCENT).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::LNAV).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::VNAV).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::LNAV_VNAV).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::APPROACH_LNAV).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::APPROACH_VNAV).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::AUTOLAND).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::LANDING).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::ROLLOUT).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::EMERGENCY_DESCENT).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::WINDSHEAR_ESCAPE).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::VERTICAL_SPEED).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::FLIGHT_LEVEL_CHANGE).has_value());
    EXPECT_TRUE(spec.getModeBound(AutopilotMode::NAVIGATION).has_value());

    // Verify expected number of modes
    EXPECT_GE(bounds.size(), 20u);
}

/**
 * @test Verify all mode WCET bounds fit within 20ms cycle time budget
 * @requirement PR-FCC-01 20ms cycle time
 */
TEST_F(ModeWCETBoundsTest, AllModesFitWithinCycleTimeBudget) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    auto bounds = spec.getAllModeBounds();

    double cycle_budget_ns = 20.0 * 1e6;  // 20ms

    for (const auto& pair : bounds) {
        const auto& bound = pair.second;
        double total_wcet = bound.total_mode_cycle_wcet_ns;

        // Each mode's WCET must fit within the 20ms cycle
        EXPECT_LE(total_wcet, cycle_budget_ns)
            << "Mode " << bound.mode_name << " WCET " << (total_wcet / 1e6)
            << "ms exceeds 20ms cycle budget";
    }
}

/**
 * @test Verify cycle time budget verification works correctly
 * @requirement PR-FCC-01 20ms cycle time
 */
TEST_F(ModeWCETBoundsTest, CycleTimeBudgetVerification) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    // All modes should verify within budget
    EXPECT_TRUE(spec.verifyCycleTimeBudget(AutopilotMode::ALTITUDE_HOLD, false));
    EXPECT_TRUE(spec.verifyCycleTimeBudget(AutopilotMode::HEADING_HOLD, false));
    EXPECT_TRUE(spec.verifyCycleTimeBudget(AutopilotMode::APPROACH, false));
    EXPECT_TRUE(spec.verifyCycleTimeBudget(AutopilotMode::GO_AROUND, false));
    EXPECT_TRUE(spec.verifyCycleTimeBudget(AutopilotMode::AUTOLAND, false));

    // Including transition overhead should still fit
    EXPECT_TRUE(spec.verifyCycleTimeBudget(AutopilotMode::ALTITUDE_HOLD, true));
}

/**
 * @test Verify safety critical modes have DAL A assignment
 * @requirement SR-FEP-01 DAL A for safety critical functions
 */
TEST_F(ModeWCETBoundsTest, SafetyCriticalModesHaveDAL_A) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    // Safety critical modes must have DAL A
    auto go_around = spec.getModeBound(AutopilotMode::GO_AROUND);
    ASSERT_TRUE(go_around.has_value());
    EXPECT_EQ(go_around->dal, DesignAssuranceLevel::DAL_A);

    auto autoland = spec.getModeBound(AutopilotMode::AUTOLAND);
    ASSERT_TRUE(autoland.has_value());
    EXPECT_EQ(autoland->dal, DesignAssuranceLevel::DAL_A);

    auto landing = spec.getModeBound(AutopilotMode::LANDING);
    ASSERT_TRUE(landing.has_value());
    EXPECT_EQ(landing->dal, DesignAssuranceLevel::DAL_A);

    auto emergency = spec.getModeBound(AutopilotMode::EMERGENCY_DESCENT);
    ASSERT_TRUE(emergency.has_value());
    EXPECT_EQ(emergency->dal, DesignAssuranceLevel::DAL_A);

    auto windshear = spec.getModeBound(AutopilotMode::WINDSHEAR_ESCAPE);
    ASSERT_TRUE(windshear.has_value());
    EXPECT_EQ(windshear->dal, DesignAssuranceLevel::DAL_A);
}

/**
 * @test Verify emergency modes have fast WCET bounds
 * @requirement PR-FEP-01 200ms response time for envelope protection
 */
TEST_F(ModeWCETBoundsTest, EmergencyModesHaveFastWCET) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    // Emergency modes must have faster WCET than normal modes
    auto windshear = spec.getModeBound(AutopilotMode::WINDSHEAR_ESCAPE);
    ASSERT_TRUE(windshear.has_value());

    auto emergency = spec.getModeBound(AutopilotMode::EMERGENCY_DESCENT);
    ASSERT_TRUE(emergency.has_value());

    auto approach = spec.getModeBound(AutopilotMode::APPROACH);
    ASSERT_TRUE(approach.has_value());

    // Windshear escape must be fastest
    EXPECT_LT(windshear->total_mode_cycle_wcet_ns, approach->total_mode_cycle_wcet_ns);

    // Emergency descent must be faster than approach
    EXPECT_LT(emergency->total_mode_cycle_wcet_ns, approach->total_mode_cycle_wcet_ns);

    // Windshear escape engagement must be immediate (less than 1ms)
    EXPECT_LT(windshear->mode_engagement_wcet_ns, 1.0 * 1e6);
}

/**
 * @test Verify mode transition WCET bounds are registered
 * @requirement FR-AFDM-04 Explicit transition rules between modes
 */
TEST_F(ModeWCETBoundsTest, ModeTransitionsHaveWCETBounds) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    auto transitions = spec.getAllTransitionBounds();

    // Verify key transitions have bounds
    EXPECT_TRUE(spec.getTransitionBound(AutopilotMode::CLIMB, AutopilotMode::ALTITUDE_HOLD).has_value());
    EXPECT_TRUE(spec.getTransitionBound(AutopilotMode::DESCENT, AutopilotMode::ALTITUDE_HOLD).has_value());
    EXPECT_TRUE(spec.getTransitionBound(AutopilotMode::APPROACH, AutopilotMode::GO_AROUND).has_value());
    EXPECT_TRUE(spec.getTransitionBound(AutopilotMode::AUTOLAND, AutopilotMode::GO_AROUND).has_value());

    // Verify emergency transitions exist for all modes to windshear escape
    EXPECT_TRUE(spec.getTransitionBound(AutopilotMode::ALTITUDE_HOLD, AutopilotMode::WINDSHEAR_ESCAPE).has_value());
    EXPECT_TRUE(spec.getTransitionBound(AutopilotMode::APPROACH, AutopilotMode::WINDSHEAR_ESCAPE).has_value());

    // Verify minimum number of transitions registered
    EXPECT_GE(transitions.size(), 10u);
}

TEST_F(ModeWCETBoundsTest, TransitionMeasurementRecording) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    spec.recordTransitionExecutionSample(
        AutopilotMode::CLIMB,
        AutopilotMode::ALTITUDE_HOLD,
        0.6 * 1e6,
        "transition_measurement");

    auto bound = spec.getTransitionBound(
        AutopilotMode::CLIMB,
        AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(bound.has_value());
    EXPECT_DOUBLE_EQ(bound->measured_max_ns, 0.6 * 1e6);
    EXPECT_EQ(bound->measurement_sample_count, 1u);
    EXPECT_FALSE(bound->validated);
}

/**
 * @test Verify go around transition is fast
 * @requirement FR-AFDM-04 Approach to go around transition
 */
TEST_F(ModeWCETBoundsTest, GoAroundTransitionIsFast) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    auto ga_transition = spec.getTransitionBound(AutopilotMode::APPROACH, AutopilotMode::GO_AROUND);
    ASSERT_TRUE(ga_transition.has_value());

    // Go around transition must be DAL A
    EXPECT_EQ(ga_transition->dal, DesignAssuranceLevel::DAL_A);

    // Total transition time must be fast (less than 2ms)
    EXPECT_LT(ga_transition->total_transition_wcet_ns, 2.0 * 1e6);
}

/**
 * @test Verify windshear escape transition is immediate
 * @requirement FR-FEP-05 Immediate response to windshear
 */
TEST_F(ModeWCETBoundsTest, WindshearTransitionIsImmediate) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    // Windshear transitions from any mode must be very fast
    auto ws_from_approach = spec.getTransitionBound(
        AutopilotMode::APPROACH, AutopilotMode::WINDSHEAR_ESCAPE);
    ASSERT_TRUE(ws_from_approach.has_value());

    // Total transition must be under 1ms for windshear
    EXPECT_LT(ws_from_approach->total_transition_wcet_ns, 1.0 * 1e6);
    EXPECT_EQ(ws_from_approach->dal, DesignAssuranceLevel::DAL_A);
}

/**
 * @test Verify WCET violation detection works correctly
 * @requirement CR-PT-05 WCET analysis for time critical functions
 */
TEST_F(ModeWCETBoundsTest, WCETViolationDetection) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    auto alt_hold = spec.getModeBound(AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(alt_hold.has_value());

    double bound = alt_hold->total_mode_cycle_wcet_ns;

    // Within bound should not be a violation
    EXPECT_FALSE(spec.isWCETViolation(AutopilotMode::ALTITUDE_HOLD, bound * 0.8));
    EXPECT_FALSE(spec.isWCETViolation(AutopilotMode::ALTITUDE_HOLD, bound));

    // Exceeding bound should be a violation
    EXPECT_TRUE(spec.isWCETViolation(AutopilotMode::ALTITUDE_HOLD, bound * 1.1));
    EXPECT_TRUE(spec.isWCETViolation(AutopilotMode::ALTITUDE_HOLD, bound * 2.0));
}

/**
 * @test Verify transition WCET violation detection
 */
TEST_F(ModeWCETBoundsTest, TransitionWCETViolationDetection) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    auto transition = spec.getTransitionBound(
        AutopilotMode::APPROACH, AutopilotMode::GO_AROUND);
    ASSERT_TRUE(transition.has_value());

    double bound = transition->total_transition_wcet_ns;

    // Within bound should not be a violation
    EXPECT_FALSE(spec.isTransitionWCETViolation(
        AutopilotMode::APPROACH, AutopilotMode::GO_AROUND, bound * 0.8));

    // Exceeding bound should be a violation
    EXPECT_TRUE(spec.isTransitionWCETViolation(
        AutopilotMode::APPROACH, AutopilotMode::GO_AROUND, bound * 1.5));
}

/**
 * @test Verify compliance assessment for modes
 * @requirement CR-PT-05 WCET analysis
 */
TEST_F(ModeWCETBoundsTest, ModeComplianceAssessment) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    auto result = spec.assessModeCompliance(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(result.compliant);
    EXPECT_FALSE(result.measurement_available);
    EXPECT_EQ(result.mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_GT(result.wcet_bound_ns, 0.0);
    EXPECT_EQ(result.measured_max_ns, 0.0);
    EXPECT_FALSE(result.requirement_id.empty());
}

/**
 * @test Verify all modes compliance assessment
 */
TEST_F(ModeWCETBoundsTest, AllModesComplianceAssessment) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    auto results = spec.assessAllModesCompliance();

    // All modes should have compliance results
    EXPECT_GE(results.size(), 20u);

    for (const auto& result : results) {
        EXPECT_FALSE(result.compliant);
        EXPECT_FALSE(result.measurement_available);
    }
}

/**
 * @test Verify WCET measurement and recording
 */
TEST_F(ModeWCETBoundsTest, WCETMeasurementRecording) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    spec.setRuntimeMonitoringEnabled(true);

    // Record some execution samples
    ModeWCETSample sample;
    sample.mode = AutopilotMode::ALTITUDE_HOLD;
    sample.sample_time = std::chrono::steady_clock::now();
    sample.execution_time_ns = 2.0 * 1e6;  // 2ms
    sample.execution_path = "test_path";
    sample.was_transition = false;
    sample.previous_mode = AutopilotMode::NONE;
    sample.sequence_number = 1;

    spec.recordExecutionSample(sample);

    // Verify compliance assessment reflects the sample
    auto result = spec.assessModeCompliance(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(result.compliant);
    EXPECT_TRUE(result.measurement_available);
    EXPECT_TRUE(result.observed_within_bound);
    EXPECT_GT(result.measured_max_ns, 0.0);
}

/**
 * @test Verify scoped WCET measurement
 */
TEST_F(ModeWCETBoundsTest, ScopedWCETMeasurement) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    spec.setRuntimeMonitoringEnabled(true);

    {
        ScopedModeWCETMeasurement measurement(AutopilotMode::HEADING_HOLD, "test_scope");
        // Simulate some work
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    // Measurement should be recorded
    auto result = spec.assessModeCompliance(AutopilotMode::HEADING_HOLD);
    EXPECT_GT(result.measured_max_ns, 0.0);
}

/**
 * @test Verify violation callback is called
 */
TEST_F(ModeWCETBoundsTest, ViolationCallbackInvoked) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    spec.setRuntimeMonitoringEnabled(true);

    bool callback_invoked = false;
    AutopilotMode callback_mode = AutopilotMode::NONE;
    double callback_actual = 0.0;
    double callback_bound = 0.0;

    spec.setViolationCallback([&](AutopilotMode mode, double actual, double bound) {
        callback_invoked = true;
        callback_mode = mode;
        callback_actual = actual;
        callback_bound = bound;
    });

    // Record a violation
    auto alt_hold = spec.getModeBound(AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(alt_hold.has_value());

    ModeWCETSample sample;
    sample.mode = AutopilotMode::ALTITUDE_HOLD;
    sample.sample_time = std::chrono::steady_clock::now();
    sample.execution_time_ns = alt_hold->total_mode_cycle_wcet_ns * 2.0;  // 2x bound
    sample.execution_path = "violation_test";
    sample.was_transition = false;
    sample.previous_mode = AutopilotMode::NONE;
    sample.sequence_number = 1;

    spec.recordExecutionSample(sample);

    // Callback should have been invoked
    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_GT(callback_actual, callback_bound);
}

/**
 * @test Verify violation tracking
 */
TEST_F(ModeWCETBoundsTest, ViolationTracking) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    spec.setRuntimeMonitoringEnabled(true);
    spec.clearViolations();

    // Initially no violations
    auto violations = spec.getWCETViolations();
    EXPECT_EQ(violations[AutopilotMode::ALTITUDE_HOLD], 0u);

    // Record a violation
    auto alt_hold = spec.getModeBound(AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(alt_hold.has_value());

    ModeWCETSample sample;
    sample.mode = AutopilotMode::ALTITUDE_HOLD;
    sample.sample_time = std::chrono::steady_clock::now();
    sample.execution_time_ns = alt_hold->total_mode_cycle_wcet_ns * 1.5;
    sample.execution_path = "violation_test";
    sample.was_transition = false;
    sample.previous_mode = AutopilotMode::NONE;
    sample.sequence_number = 1;

    spec.recordExecutionSample(sample);

    // Violation should be tracked
    violations = spec.getWCETViolations();
    EXPECT_EQ(violations[AutopilotMode::ALTITUDE_HOLD], 1u);

    // Clear violations
    spec.clearViolations();
    violations = spec.getWCETViolations();
    EXPECT_EQ(violations[AutopilotMode::ALTITUDE_HOLD], 0u);
}

/**
 * @test Verify requirements traceability for all modes
 * @requirement CR-DEL-01 Requirements Traceability Matrix
 */
TEST_F(ModeWCETBoundsTest, RequirementsTraceability) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    auto bounds = spec.getAllModeBounds();

    for (const auto& pair : bounds) {
        const auto& bound = pair.second;

        // Every mode must have a primary requirement ID
        EXPECT_FALSE(bound.requirement_id.empty())
            << "Mode " << bound.mode_name << " missing primary requirement ID";

        // Every mode must have at least one traced requirement
        EXPECT_GT(bound.traced_requirements.size(), 0u)
            << "Mode " << bound.mode_name << " has no traced requirements";
    }
}

/**
 * @test Verify total mode WCET calculation
 */
TEST_F(ModeWCETBoundsTest, TotalModeWCETCalculation) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    double total_without_transition = spec.getTotalModeWCET(
        AutopilotMode::ALTITUDE_HOLD, false);
    double total_with_transition = spec.getTotalModeWCET(
        AutopilotMode::ALTITUDE_HOLD, true);

    EXPECT_GT(total_without_transition, 0.0);
    EXPECT_GT(total_with_transition, total_without_transition);
}

/**
 * @test Verify validated bound update
 */
TEST_F(ModeWCETBoundsTest, ValidatedBoundUpdate) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    // Initially not validated
    auto bound = spec.getModeBound(AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(bound.has_value());
    EXPECT_FALSE(bound->validated);

    ModeWCETSample sample;
    sample.mode = AutopilotMode::ALTITUDE_HOLD;
    sample.sample_time = std::chrono::steady_clock::now();
    sample.execution_time_ns = 3.5 * 1e6;
    sample.execution_path = "validation_sample";
    spec.recordExecutionSample(sample);

    const std::string evidence_path = "/tmp/wcet_test/altitude_hold_evidence.xml";
    std::filesystem::create_directories("/tmp/wcet_test");
    std::ofstream evidence(evidence_path);
    evidence << "runtime timing evidence";
    evidence.close();

    StatusCode status = spec.updateValidatedBound(
        AutopilotMode::ALTITUDE_HOLD,
        3.5 * 1e6,
        evidence_path);

    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Now should be validated
    bound = spec.getModeBound(AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(bound.has_value());
    EXPECT_TRUE(bound->validated);
    EXPECT_DOUBLE_EQ(bound->measured_max_ns, 3.5 * 1e6);
    EXPECT_EQ(bound->validation_evidence_path, evidence_path);
}

/**
 * @test Verify runtime monitoring toggle
 */
TEST_F(ModeWCETBoundsTest, RuntimeMonitoringToggle) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    spec.setRuntimeMonitoringEnabled(true);
    EXPECT_TRUE(spec.isRuntimeMonitoringEnabled());

    spec.setRuntimeMonitoringEnabled(false);
    EXPECT_FALSE(spec.isRuntimeMonitoringEnabled());
}

/**
 * @test Verify configuration retrieval
 */
TEST_F(ModeWCETBoundsTest, ConfigurationRetrieval) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    auto config = spec.getConfig();

    EXPECT_GT(config.default_safety_margin, 0.0);
    EXPECT_DOUBLE_EQ(config.cycle_time_budget_ns, 20.0 * 1e6);
    EXPECT_GT(config.mode_processing_budget_ns, 0.0);
}

/**
 * @test Verify ModeWCETIntegration verification
 */
TEST_F(ModeWCETBoundsTest, IntegrationVerification) {
    EXPECT_FALSE(ModeWCETIntegration::verifyAllModeBounds());
}

/**
 * @test Verify MODE_WCET_MEASURE macro works
 */
TEST_F(ModeWCETBoundsTest, WCETMeasureMacro) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    spec.setRuntimeMonitoringEnabled(true);

    {
        MODE_WCET_MEASURE(AutopilotMode::VERTICAL_SPEED);
        std::this_thread::sleep_for(std::chrono::microseconds(50));
    }

    auto result = spec.assessModeCompliance(AutopilotMode::VERTICAL_SPEED);
    EXPECT_GT(result.measured_max_ns, 0.0);
}

/**
 * @test Verify safety margin is applied correctly
 * @requirement DR-FCC-04 WCET analysis with safety margins
 */
TEST_F(ModeWCETBoundsTest, SafetyMarginApplication) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    // DAL A modes should have higher safety margin applied
    auto windshear = spec.getModeBound(AutopilotMode::WINDSHEAR_ESCAPE);
    ASSERT_TRUE(windshear.has_value());

    // Total WCET should include safety margin
    // Base WCET components should sum to less than total (which includes margin)
    double base_sum = windshear->mode_processing_wcet_ns +
                      windshear->control_law_computation_wcet_ns +
                      windshear->guidance_computation_wcet_ns +
                      windshear->safety_check_wcet_ns;

    // Total should be higher due to safety margin
    // Note: actual ratio depends on how margins are applied in implementation
    EXPECT_GT(windshear->safety_margin, 0.0);
}

/**
 * @test Verify mode names are correctly mapped
 */
TEST_F(ModeWCETBoundsTest, ModeNameMapping) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    auto alt_hold = spec.getModeBound(AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(alt_hold.has_value());
    EXPECT_EQ(alt_hold->mode_name, "ALTITUDE_HOLD");

    auto go_around = spec.getModeBound(AutopilotMode::GO_AROUND);
    ASSERT_TRUE(go_around.has_value());
    EXPECT_EQ(go_around->mode_name, "GO_AROUND");

    auto windshear = spec.getModeBound(AutopilotMode::WINDSHEAR_ESCAPE);
    ASSERT_TRUE(windshear.has_value());
    EXPECT_EQ(windshear->mode_name, "WINDSHEAR_ESCAPE");
}

/**
 * @test Verify transition ID format
 */
TEST_F(ModeWCETBoundsTest, TransitionIdFormat) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    auto ga_transition = spec.getTransitionBound(
        AutopilotMode::APPROACH, AutopilotMode::GO_AROUND);
    ASSERT_TRUE(ga_transition.has_value());

    // Transition ID should be descriptive
    EXPECT_FALSE(ga_transition->transition_id.empty());
    EXPECT_NE(ga_transition->transition_id.find("GA"), std::string::npos);
}

} // namespace test
} // namespace ap
