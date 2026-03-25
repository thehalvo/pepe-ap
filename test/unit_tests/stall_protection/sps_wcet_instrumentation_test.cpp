#include <gtest/gtest.h>
#include "sps_wcet_instrumentation.h"
#include "stall_protection.h"
#include <chrono>
#include <thread>
#include <atomic>

namespace ap {
namespace test {

/**
 * @brief Test fixture for SPS WCET Instrumentation
 *
 * Tests worst case execution time measurement for Stall Protection System
 * per CR-PT-05 and DO-178C DAL A requirements.
 *
 * @requirement [CR-PT-05] Worst case execution time analysis for time critical functions
 * @requirement [DR-FCC-04] Deterministic real time scheduling with WCET analysis
 * @requirement [PR-FEP-01] 200ms envelope detection and intervention
 * @requirement [PR-SP-03] Stick pusher within 1 second of critical AoA
 */
class SPSWCETInstrumentationTest : public ::testing::Test {
protected:
    void SetUp() override {
        wcet_ = std::make_shared<SPSWCETInstrumentation>();
        ASSERT_EQ(wcet_->initialize(), StatusCode::OK);

        // Reset to ensure clean state
        wcet_->reset();

        // Clear any callbacks
        wcet_->setViolationCallback(nullptr);
    }

    void TearDown() override {
        wcet_.reset();
    }

    /**
     * @brief Simulate a timed operation with specified duration
     * @param duration_ms Duration to simulate in milliseconds
     */
    void simulateOperation(double duration_ms) {
        auto start = std::chrono::steady_clock::now();
        while (true) {
            auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - start).count() / 1000.0;
            if (elapsed >= duration_ms) break;
        }
    }

    std::shared_ptr<SPSWCETInstrumentation> wcet_;
};

/**
 * @test Verify initialization succeeds
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, InitializationSucceeds) {
    auto wcet = std::make_shared<SPSWCETInstrumentation>();
    EXPECT_EQ(wcet->initialize(), StatusCode::OK);
    EXPECT_TRUE(wcet->isEnabled());
    EXPECT_TRUE(wcet->allRequirementsMet());
}

/**
 * @test Verify default timing requirements are set correctly
 * @requirement [CR-PT-05] [PR-FEP-01] [PR-SP-03]
 */
TEST_F(SPSWCETInstrumentationTest, DefaultRequirementsSetCorrectly) {
    auto requirements = wcet_->getRequirements();

    // Check key timing requirements
    EXPECT_EQ(requirements.max_update_cycle_ms, 20.0);
    EXPECT_EQ(requirements.max_stall_detection_ms, 10.0);
    EXPECT_EQ(requirements.max_total_intervention_ms, 200.0);  // PR-FEP-01
    EXPECT_EQ(requirements.max_pusher_response_ms, 1000.0);    // PR-SP-03
    EXPECT_EQ(requirements.max_cpu_utilization_percent, 15.0);
    EXPECT_EQ(requirements.max_jitter_percent, 5.0);
}

/**
 * @test Verify timing scope measures duration correctly
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, TimingScopeMeasuresDuration) {
    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);  // 5ms operation
    }

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_GE(metrics.update_cycle_ms, 4.0);  // Allow some tolerance
    EXPECT_LE(metrics.update_cycle_ms, 10.0); // But not too much
}

/**
 * @test Verify worst case tracking updates correctly
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, WorstCaseTrackingUpdates) {
    // First measurement: 5ms
    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);
    }

    auto metrics1 = wcet_->getWorstCaseMetrics();
    double first_worst = metrics1.update_cycle_ms;

    // Second measurement: 8ms (should update worst case)
    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::STALL_WARNING);
        simulateOperation(8.0);
    }

    auto metrics2 = wcet_->getWorstCaseMetrics();
    EXPECT_GT(metrics2.update_cycle_ms, first_worst);
    EXPECT_EQ(metrics2.update_cycle_state, StallProtectionState::STALL_WARNING);

    // Third measurement: 3ms (should not update worst case)
    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(3.0);
    }

    auto metrics3 = wcet_->getWorstCaseMetrics();
    EXPECT_DOUBLE_EQ(metrics3.update_cycle_ms, metrics2.update_cycle_ms);
}

/**
 * @test Verify violation detection for update cycle
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, ViolationDetectionForUpdateCycle) {
    // Set a tight requirement for testing
    SPSTimingRequirements requirements;
    requirements.max_update_cycle_ms = 5.0;
    wcet_->setRequirements(requirements);

    // Track violations
    std::atomic<int> violation_count{0};
    wcet_->setViolationCallback([&violation_count](
        const std::string& operation,
        Milliseconds measured,
        Milliseconds limit,
        StallProtectionState state) {
        violation_count++;
    });

    // Execute operation that violates timing
    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(10.0);  // 10ms exceeds 5ms limit
    }

    EXPECT_FALSE(wcet_->allRequirementsMet());
    EXPECT_EQ(violation_count, 1);

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.update_cycle_violations, 1);
    EXPECT_EQ(stats.total_violations, 1);
}

/**
 * @test Verify intervention timing recording (PR-FEP-01)
 * @requirement [PR-FEP-01] 200ms envelope detection and intervention
 */
TEST_F(SPSWCETInstrumentationTest, InterventionTimingPRFEP01) {
    auto detection_time = std::chrono::steady_clock::now();

    // Simulate 150ms intervention time (within 200ms limit)
    simulateOperation(150.0);

    auto pusher_command_time = std::chrono::steady_clock::now();

    wcet_->recordInterventionTiming(
        detection_time,
        pusher_command_time,
        StallProtectionState::STALL_PROTECTION);

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_GE(metrics.total_intervention_ms, 140.0);
    EXPECT_LE(metrics.total_intervention_ms, 200.0);  // Within PR-FEP-01 limit

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_intervention_violations, 0);
}

/**
 * @test Verify intervention timing violation (PR-FEP-01)
 * @requirement [PR-FEP-01] 200ms envelope detection and intervention
 */
TEST_F(SPSWCETInstrumentationTest, InterventionTimingViolationPRFEP01) {
    auto detection_time = std::chrono::steady_clock::now();

    // Simulate 250ms intervention time (exceeds 200ms limit)
    simulateOperation(250.0);

    auto pusher_command_time = std::chrono::steady_clock::now();

    wcet_->recordInterventionTiming(
        detection_time,
        pusher_command_time,
        StallProtectionState::STALL_PROTECTION);

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_GT(metrics.total_intervention_ms, 200.0);

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_intervention_violations, 1);
    EXPECT_FALSE(wcet_->allRequirementsMet());
}

/**
 * @test Verify pusher response timing (PR-SP-03)
 * @requirement [PR-SP-03] Stick pusher within 1 second of critical AoA
 */
TEST_F(SPSWCETInstrumentationTest, PusherResponseTimingPRSP03) {
    auto critical_aoa_time = std::chrono::steady_clock::now();

    // Simulate 500ms response time (within 1 second limit)
    simulateOperation(500.0);

    auto pusher_activation_time = std::chrono::steady_clock::now();

    wcet_->recordPusherResponseTiming(critical_aoa_time, pusher_activation_time);

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_GE(metrics.pusher_response_ms, 480.0);
    EXPECT_LE(metrics.pusher_response_ms, 1000.0);  // Within PR-SP-03 limit

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.pusher_response_violations, 0);
}

/**
 * @test Verify pusher response violation (PR-SP-03)
 * @requirement [PR-SP-03] Stick pusher within 1 second of critical AoA
 */
TEST_F(SPSWCETInstrumentationTest, PusherResponseViolationPRSP03) {
    auto critical_aoa_time = std::chrono::steady_clock::now();

    // Simulate 1200ms response time (exceeds 1 second limit)
    simulateOperation(1200.0);

    auto pusher_activation_time = std::chrono::steady_clock::now();

    wcet_->recordPusherResponseTiming(critical_aoa_time, pusher_activation_time);

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_GT(metrics.pusher_response_ms, 1000.0);

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.pusher_response_violations, 1);
    EXPECT_FALSE(wcet_->allRequirementsMet());
}

/**
 * @test Verify CPU utilization tracking
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, CPUUtilizationTracking) {
    // Record normal CPU utilization
    wcet_->recordCPUUtilization(10.0);
    EXPECT_TRUE(wcet_->allRequirementsMet());

    // Record high CPU utilization (violation)
    wcet_->recordCPUUtilization(20.0);  // Exceeds 15% limit
    EXPECT_FALSE(wcet_->allRequirementsMet());

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_EQ(metrics.cpu_utilization_percent, 20.0);

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.cpu_violations, 1);
}

/**
 * @test Verify jitter tracking
 * @requirement [CR-PT-05] [DR-FCC-04]
 */
TEST_F(SPSWCETInstrumentationTest, JitterTracking) {
    // Record normal jitter
    wcet_->recordJitter(3.0);
    EXPECT_TRUE(wcet_->allRequirementsMet());

    // Record high jitter (violation)
    wcet_->recordJitter(8.0);  // Exceeds 5% limit
    EXPECT_FALSE(wcet_->allRequirementsMet());

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_EQ(metrics.jitter_percent, 8.0);

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.jitter_violations, 1);
}

/**
 * @test Verify update cycle measurement structure
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, UpdateCycleMeasurementRecording) {
    SPSUpdateCycleMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.total_cycle_ms = 15.0;
    measurement.stall_detection_ms = 5.0;
    measurement.stick_shaker_ms = 2.0;
    measurement.stick_pusher_ms = 2.0;
    measurement.ap_coordination_ms = 3.0;
    measurement.fep_coordination_ms = 2.0;
    measurement.sensor_processing_ms = 1.0;
    measurement.state_at_measurement = StallProtectionState::STALL_WARNING;
    measurement.all_requirements_met = true;

    wcet_->recordUpdateCycle(measurement);

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_EQ(metrics.update_cycle_ms, 15.0);
    EXPECT_EQ(metrics.stall_detection_ms, 5.0);
    EXPECT_EQ(metrics.stick_shaker_activation_ms, 2.0);
    EXPECT_EQ(metrics.stick_pusher_activation_ms, 2.0);
    EXPECT_EQ(metrics.autopilot_coordination_ms, 3.0);
    EXPECT_EQ(metrics.fep_coordination_ms, 2.0);
    EXPECT_EQ(metrics.sensor_processing_ms, 1.0);

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_update_cycles, 1);
}

/**
 * @test Verify statistics calculation
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, StatisticsCalculation) {
    // Record multiple measurements
    for (int i = 0; i < 100; ++i) {
        SPSUpdateCycleMeasurement measurement;
        measurement.timestamp = std::chrono::steady_clock::now();
        measurement.total_cycle_ms = 10.0 + (i % 10);  // 10 to 19ms
        measurement.stall_detection_ms = 3.0 + (i % 5); // 3 to 7ms
        measurement.state_at_measurement = StallProtectionState::NORMAL;
        measurement.all_requirements_met = true;
        wcet_->recordUpdateCycle(measurement);
    }

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_update_cycles, 100);
    EXPECT_GE(stats.avg_update_cycle_ms, 10.0);
    EXPECT_LE(stats.avg_update_cycle_ms, 20.0);
    EXPECT_GE(stats.update_cycle_95th_percentile_ms, stats.avg_update_cycle_ms);
    EXPECT_GE(stats.update_cycle_99th_percentile_ms, stats.update_cycle_95th_percentile_ms);
}

/**
 * @test Verify compliance percentage calculation
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, CompliancePercentageCalculation) {
    // Record 90 compliant measurements
    for (int i = 0; i < 90; ++i) {
        SPSUpdateCycleMeasurement measurement;
        measurement.timestamp = std::chrono::steady_clock::now();
        measurement.total_cycle_ms = 15.0;  // Within 20ms limit
        measurement.state_at_measurement = StallProtectionState::NORMAL;
        measurement.all_requirements_met = true;
        wcet_->recordUpdateCycle(measurement);
    }

    // Record 10 non-compliant measurements
    for (int i = 0; i < 10; ++i) {
        SPSUpdateCycleMeasurement measurement;
        measurement.timestamp = std::chrono::steady_clock::now();
        measurement.total_cycle_ms = 25.0;  // Exceeds 20ms limit
        measurement.state_at_measurement = StallProtectionState::NORMAL;
        measurement.all_requirements_met = false;
        wcet_->recordUpdateCycle(measurement);
    }

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_update_cycles, 100);
    EXPECT_EQ(stats.update_cycle_violations, 10);
    EXPECT_DOUBLE_EQ(stats.update_cycle_compliance_percent, 90.0);
}

/**
 * @test Verify certification report generation
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, CertificationReportGeneration) {
    // Record some measurements
    for (int i = 0; i < 10; ++i) {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);
    }

    std::string report = wcet_->generateCertificationReport();

    // Verify report contains key sections
    EXPECT_NE(report.find("SPS WCET Certification Report"), std::string::npos);
    EXPECT_NE(report.find("DO-178C DAL A"), std::string::npos);
    EXPECT_NE(report.find("CR-PT-05"), std::string::npos);
    EXPECT_NE(report.find("PR-FEP-01"), std::string::npos);
    EXPECT_NE(report.find("PR-SP-03"), std::string::npos);
    EXPECT_NE(report.find("TIMING REQUIREMENTS"), std::string::npos);
    EXPECT_NE(report.find("WORST CASE MEASUREMENTS"), std::string::npos);
    EXPECT_NE(report.find("STATISTICAL ANALYSIS"), std::string::npos);
    EXPECT_NE(report.find("CERTIFICATION STATUS"), std::string::npos);
}

/**
 * @test Verify certification evidence generation
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, CertificationEvidenceGeneration) {
    // Record some measurements
    for (int i = 0; i < 10; ++i) {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);
    }

    std::string evidence = wcet_->generateCertificationEvidence();

    // Verify JSON structure
    EXPECT_NE(evidence.find("certification_evidence"), std::string::npos);
    EXPECT_NE(evidence.find("dal_level"), std::string::npos);
    EXPECT_NE(evidence.find("worst_case_metrics"), std::string::npos);
    EXPECT_NE(evidence.find("statistics"), std::string::npos);
    EXPECT_NE(evidence.find("compliance_status"), std::string::npos);
    EXPECT_NE(evidence.find("pr_fep_01_compliant"), std::string::npos);
    EXPECT_NE(evidence.find("pr_sp_03_compliant"), std::string::npos);
}

/**
 * @test Verify WCET analysis includes recommendations
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, AnalysisIncludesRecommendations) {
    // Create a scenario that triggers recommendations
    SPSTimingRequirements requirements;
    requirements.max_update_cycle_ms = 10.0;
    wcet_->setRequirements(requirements);

    // Record measurement close to limit
    SPSUpdateCycleMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.total_cycle_ms = 9.5;  // 95% of limit
    measurement.state_at_measurement = StallProtectionState::NORMAL;
    measurement.all_requirements_met = true;
    wcet_->recordUpdateCycle(measurement);

    auto analysis = wcet_->performAnalysis();

    // Should have recommendations for being close to limit
    EXPECT_FALSE(analysis.recommendations.empty());
}

/**
 * @test Verify reset clears all measurements
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, ResetClearsAllMeasurements) {
    // Record some measurements
    for (int i = 0; i < 10; ++i) {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);
    }

    // Force a violation
    wcet_->recordCPUUtilization(20.0);

    auto stats_before = wcet_->getStatistics();
    EXPECT_GT(stats_before.total_update_cycles, 0);
    EXPECT_FALSE(wcet_->allRequirementsMet());

    // Reset
    wcet_->reset();

    auto stats_after = wcet_->getStatistics();
    EXPECT_EQ(stats_after.total_update_cycles, 0);
    EXPECT_EQ(stats_after.total_violations, 0);
    EXPECT_TRUE(wcet_->allRequirementsMet());

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_EQ(metrics.update_cycle_ms, 0.0);
    EXPECT_EQ(metrics.cpu_utilization_percent, 0.0);
}

/**
 * @test Verify enable/disable functionality
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, EnableDisableFunctionality) {
    EXPECT_TRUE(wcet_->isEnabled());

    // Disable and record
    wcet_->setEnabled(false);
    EXPECT_FALSE(wcet_->isEnabled());

    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);
    }

    // Should not have recorded anything
    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_update_cycles, 0);

    // Re-enable and record
    wcet_->setEnabled(true);
    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);
    }

    stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_update_cycles, 1);
}

/**
 * @test Verify violation callback invocation
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, ViolationCallbackInvocation) {
    std::string last_operation;
    Milliseconds last_measured = 0.0;
    Milliseconds last_limit = 0.0;
    StallProtectionState last_state = StallProtectionState::NORMAL;

    wcet_->setViolationCallback([&](
        const std::string& operation,
        Milliseconds measured,
        Milliseconds limit,
        StallProtectionState state) {
        last_operation = operation;
        last_measured = measured;
        last_limit = limit;
        last_state = state;
    });

    // Trigger a violation
    SPSTimingRequirements requirements;
    requirements.max_update_cycle_ms = 5.0;
    wcet_->setRequirements(requirements);

    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::STALL_WARNING);
        simulateOperation(10.0);
    }

    EXPECT_EQ(last_operation, "sps_update_cycle");
    EXPECT_GT(last_measured, 5.0);
    EXPECT_EQ(last_limit, 5.0);
    EXPECT_EQ(last_state, StallProtectionState::STALL_WARNING);
}

/**
 * @test Verify recent violations tracking
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, RecentViolationsTracking) {
    SPSTimingRequirements requirements;
    requirements.max_update_cycle_ms = 5.0;
    wcet_->setRequirements(requirements);

    // Generate multiple violations
    for (int i = 0; i < 5; ++i) {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(10.0);
    }

    auto violations = wcet_->getRecentViolations(3);
    EXPECT_EQ(violations.size(), 3);

    for (const auto& v : violations) {
        EXPECT_NE(v.find("violation"), std::string::npos);
    }
}

/**
 * @test Verify custom requirements can be set
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, CustomRequirementsCanBeSet) {
    SPSTimingRequirements custom;
    custom.max_update_cycle_ms = 25.0;
    custom.max_stall_detection_ms = 12.0;
    custom.max_total_intervention_ms = 180.0;
    custom.max_pusher_response_ms = 800.0;
    custom.max_cpu_utilization_percent = 20.0;
    custom.max_jitter_percent = 3.0;

    wcet_->setRequirements(custom);

    auto requirements = wcet_->getRequirements();
    EXPECT_EQ(requirements.max_update_cycle_ms, 25.0);
    EXPECT_EQ(requirements.max_stall_detection_ms, 12.0);
    EXPECT_EQ(requirements.max_total_intervention_ms, 180.0);
    EXPECT_EQ(requirements.max_pusher_response_ms, 800.0);
    EXPECT_EQ(requirements.max_cpu_utilization_percent, 20.0);
    EXPECT_EQ(requirements.max_jitter_percent, 3.0);
}

/**
 * @test Verify global accessor provides consistent instance
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, GlobalAccessorConsistency) {
    auto& instance1 = getSPSWCETInstrumentation();
    auto& instance2 = getSPSWCETInstrumentation();

    EXPECT_EQ(&instance1, &instance2);
}

/**
 * @test Verify factory creates new instances
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, FactoryCreatesNewInstances) {
    auto instance1 = createSPSWCETInstrumentation();
    auto instance2 = createSPSWCETInstrumentation();

    EXPECT_NE(instance1.get(), instance2.get());
    EXPECT_TRUE(instance1->isEnabled());
    EXPECT_TRUE(instance2->isEnabled());
}

/**
 * @test Verify all SPS operation scopes work correctly
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, AllOperationScopesWork) {
    // Test each operation scope
    {
        auto scope = wcet_->startStallDetectionScope(StallProtectionState::NORMAL);
        simulateOperation(3.0);
    }

    {
        auto scope = wcet_->startStickShakerScope(StallProtectionState::STALL_WARNING);
        simulateOperation(2.0);
    }

    {
        auto scope = wcet_->startStickPusherScope(StallProtectionState::STALL_PROTECTION);
        simulateOperation(2.0);
    }

    {
        auto scope = wcet_->startAutopilotCoordinationScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);
    }

    {
        auto scope = wcet_->startFEPCoordinationScope(StallProtectionState::NORMAL);
        simulateOperation(3.0);
    }

    {
        auto scope = wcet_->startSensorProcessingScope(StallProtectionState::NORMAL);
        simulateOperation(2.0);
    }

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_GT(metrics.stall_detection_ms, 0.0);
    EXPECT_GT(metrics.stick_shaker_activation_ms, 0.0);
    EXPECT_GT(metrics.stick_pusher_activation_ms, 0.0);
    EXPECT_GT(metrics.autopilot_coordination_ms, 0.0);
    EXPECT_GT(metrics.fep_coordination_ms, 0.0);
    EXPECT_GT(metrics.sensor_processing_ms, 0.0);
}

/**
 * @test Verify state tracking in measurements
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, StateTrackingInMeasurements) {
    // Record in NORMAL state
    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
        simulateOperation(5.0);
    }

    // Record in STALL_WARNING state with higher time
    {
        auto scope = wcet_->startUpdateCycleScope(StallProtectionState::STALL_WARNING);
        simulateOperation(10.0);
    }

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_EQ(metrics.update_cycle_state, StallProtectionState::STALL_WARNING);
}

/**
 * @test Verify timing scope move semantics
 * @requirement [CR-PT-05]
 */
TEST_F(SPSWCETInstrumentationTest, TimingScopeMoveSemantics) {
    auto scope1 = wcet_->startUpdateCycleScope(StallProtectionState::NORMAL);
    simulateOperation(5.0);

    // Move to new scope
    auto scope2 = std::move(scope1);

    // Original should not record on destruction
    // Moved-to scope should record
    simulateOperation(3.0);

    // scope2 will record when it goes out of scope
}

} // namespace test
} // namespace ap
