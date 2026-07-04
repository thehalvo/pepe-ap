#include <gtest/gtest.h>
#include "control_law_wcet_instrumentation.h"
#include "control_laws.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class ControlLawWCETInstrumentationTest : public ::testing::Test {
protected:
    void SetUp() override {
        wcet_ = std::make_shared<ControlLawWCETInstrumentation>();
        wcet_->initialize();
    }

    void TearDown() override {
        wcet_->reset();
    }

    std::shared_ptr<ControlLawWCETInstrumentation> wcet_;
};

TEST_F(ControlLawWCETInstrumentationTest, InitializationSucceeds) {
    ControlLawWCETInstrumentation wcet;
    EXPECT_EQ(wcet.initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(wcet.isEnabled());
}

TEST_F(ControlLawWCETInstrumentationTest, PitchControlLawTimingScope) {
    auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(100));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, RollControlLawTimingScope) {
    auto scope = wcet_->startRollControlLawScope(AutopilotMode::HEADING_HOLD, ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(100));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, YawControlLawTimingScope) {
    auto scope = wcet_->startYawControlLawScope(AutopilotMode::HEADING_HOLD, ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(100));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, CombinedControlLawTimingScope) {
    auto scope = wcet_->startCombinedControlLawScope(AutopilotMode::ALTITUDE_HOLD, ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(200));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, PIDComputationTimingScope) {
    auto scope = wcet_->startPIDComputationScope("PitchControlLaw",
                                                  AutopilotMode::ALTITUDE_HOLD,
                                                  ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(50));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, RateLimitingTimingScope) {
    auto scope = wcet_->startRateLimitingScope("PitchControlLaw",
                                               AutopilotMode::ALTITUDE_HOLD,
                                               ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(25));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, GainLookupTimingScope) {
    auto scope = wcet_->startGainLookupScope("PitchControlLaw",
                                             AutopilotMode::ALTITUDE_HOLD,
                                             ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(10));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, FEPCoordinationTimingScope) {
    auto scope = wcet_->startFEPCoordinationScope(AutopilotMode::ALTITUDE_HOLD,
                                                   ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(75));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, SPSCoordinationTimingScope) {
    auto scope = wcet_->startSPSCoordinationScope(AutopilotMode::ALTITUDE_HOLD,
                                                   ControlLawFlightPhase::CRUISE);

    std::this_thread::sleep_for(std::chrono::microseconds(75));

    EXPECT_GT(scope.getElapsedMs(), 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, TimingScopeAutoRecords) {
    {
        auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                       ControlLawFlightPhase::CRUISE);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_GT(metrics.pitch_control_law_ms, 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, RecordBranchDecision) {
    wcet_->recordBranchDecision("PitchControlLaw::execute", "mode_altitude_hold", true,
                                "mode == ALTITUDE_HOLD");
    wcet_->recordBranchDecision("PitchControlLaw::execute", "mode_altitude_hold", false,
                                "mode == ALTITUDE_HOLD");

    auto decisions = wcet_->getBranchDecisions();
    EXPECT_EQ(decisions.size(), 2);
    EXPECT_EQ(decisions[0].branch_id, "mode_altitude_hold");
    EXPECT_TRUE(decisions[0].decision);
    EXPECT_FALSE(decisions[1].decision);
}

TEST_F(ControlLawWCETInstrumentationTest, RecordCPUUtilization) {
    wcet_->recordCPUUtilization(45.0);
    wcet_->recordCPUUtilization(55.0);
    wcet_->recordCPUUtilization(65.0);

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_DOUBLE_EQ(metrics.cpu_utilization_percent, 65.0);
}

TEST_F(ControlLawWCETInstrumentationTest, RecordJitter) {
    wcet_->recordJitter(2.0);
    wcet_->recordJitter(3.5);
    wcet_->recordJitter(1.0);

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_DOUBLE_EQ(metrics.jitter_percent, 3.5);
}

TEST_F(ControlLawWCETInstrumentationTest, CPUViolationDetection) {
    wcet_->recordCPUUtilization(75.0);

    EXPECT_FALSE(wcet_->allRequirementsMet());

    auto violations = wcet_->getRecentViolations(10);
    EXPECT_GE(violations.size(), 1);
    EXPECT_TRUE(violations[0].find("CPU violation") != std::string::npos);
}

TEST_F(ControlLawWCETInstrumentationTest, JitterViolationDetection) {
    wcet_->recordJitter(7.0);

    EXPECT_FALSE(wcet_->allRequirementsMet());

    auto violations = wcet_->getRecentViolations(10);
    EXPECT_GE(violations.size(), 1);
    EXPECT_TRUE(violations[0].find("Jitter violation") != std::string::npos);
}

TEST_F(ControlLawWCETInstrumentationTest, WorstCaseMetricsTracking) {
    for (int i = 0; i < 5; i++) {
        auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                       ControlLawFlightPhase::CRUISE);
        std::this_thread::sleep_for(std::chrono::microseconds(100 + i * 50));
    }

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_GT(metrics.pitch_control_law_ms, 0.0);
    EXPECT_EQ(metrics.pitch_worst_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(metrics.pitch_worst_phase, ControlLawFlightPhase::CRUISE);
}

TEST_F(ControlLawWCETInstrumentationTest, StatisticsCalculation) {
    for (int i = 0; i < 100; i++) {
        auto scope = wcet_->startPitchControlLawScope(
            static_cast<AutopilotMode>(i % 4),
            static_cast<ControlLawFlightPhase>(i % 7));
        std::this_thread::sleep_for(std::chrono::microseconds(50 + (i % 10) * 10));
    }

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_executions, 100);
    EXPECT_GT(stats.avg_pitch_ms, 0.0);
    EXPECT_GT(stats.pitch_95th_percentile_ms, 0.0);
    EXPECT_GT(stats.pitch_99th_percentile_ms, 0.0);
    EXPECT_GE(stats.overall_compliance_percent, 0.0);
    EXPECT_LE(stats.overall_compliance_percent, 100.0);
}

TEST_F(ControlLawWCETInstrumentationTest, PerformAnalysis) {
    for (int i = 0; i < 50; i++) {
        {
            auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                           ControlLawFlightPhase::CRUISE);
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        {
            auto scope = wcet_->startRollControlLawScope(AutopilotMode::HEADING_HOLD,
                                                          ControlLawFlightPhase::CRUISE);
            std::this_thread::sleep_for(std::chrono::microseconds(80));
        }
        {
            auto scope = wcet_->startYawControlLawScope(AutopilotMode::HEADING_HOLD,
                                                         ControlLawFlightPhase::CRUISE);
            std::this_thread::sleep_for(std::chrono::microseconds(60));
        }
    }

    auto analysis = wcet_->performAnalysis();
    EXPECT_GT(analysis.worst_case_metrics.pitch_control_law_ms, 0.0);
    EXPECT_GT(analysis.worst_case_metrics.roll_control_law_ms, 0.0);
    EXPECT_GT(analysis.worst_case_metrics.yaw_control_law_ms, 0.0);
    EXPECT_FALSE(analysis.requirement_traceability.empty());
}

TEST_F(ControlLawWCETInstrumentationTest, GenerateCertificationReport) {
    for (int i = 0; i < 20; i++) {
        auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                       ControlLawFlightPhase::CRUISE);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    std::string report = wcet_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("CONTROL LAW WCET CERTIFICATION REPORT") != std::string::npos);
    EXPECT_TRUE(report.find("DR-FCC-04") != std::string::npos);
    EXPECT_TRUE(report.find("CR-PT-05") != std::string::npos);
    EXPECT_TRUE(report.find("PR-FCC-01") != std::string::npos);
    EXPECT_TRUE(report.find("Pitch Control Law") != std::string::npos);
    EXPECT_TRUE(report.find("WORST CASE EXECUTION TIMES") != std::string::npos);
}

TEST_F(ControlLawWCETInstrumentationTest, GenerateCertificationEvidence) {
    for (int i = 0; i < 10; i++) {
        auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                       ControlLawFlightPhase::CRUISE);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    std::string evidence = wcet_->generateCertificationEvidence();

    EXPECT_FALSE(evidence.empty());
    EXPECT_TRUE(evidence.find("DO-178C") != std::string::npos);
    EXPECT_TRUE(evidence.find("DR-FCC-04") != std::string::npos);
    EXPECT_TRUE(evidence.find("dal_level") != std::string::npos);
    EXPECT_TRUE(evidence.find("worst_case_times_ms") != std::string::npos);
}

TEST_F(ControlLawWCETInstrumentationTest, GenerateBranchCoverageReport) {
    wcet_->recordBranchDecision("PitchControlLaw::execute", "mode_altitude_hold", true, "");
    wcet_->recordBranchDecision("PitchControlLaw::execute", "mode_altitude_hold", false, "");
    wcet_->recordBranchDecision("PitchControlLaw::execute", "dt_validation", true, "");
    wcet_->recordBranchDecision("PitchControlLaw::execute", "dt_validation", false, "");

    std::string report = wcet_->generateBranchCoverageReport();

    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("BRANCH COVERAGE REPORT") != std::string::npos);
    EXPECT_TRUE(report.find("CR-SW-01") != std::string::npos);
    EXPECT_TRUE(report.find("PitchControlLaw::execute") != std::string::npos);
    EXPECT_TRUE(report.find("COVERED") != std::string::npos);
}

TEST_F(ControlLawWCETInstrumentationTest, DisableEnableInstrumentation) {
    wcet_->setEnabled(false);
    EXPECT_FALSE(wcet_->isEnabled());

    {
        auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                       ControlLawFlightPhase::CRUISE);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_executions, 0);

    wcet_->setEnabled(true);
    EXPECT_TRUE(wcet_->isEnabled());

    {
        auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                       ControlLawFlightPhase::CRUISE);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_executions, 1);
}

TEST_F(ControlLawWCETInstrumentationTest, ViolationCallback) {
    bool callback_invoked = false;
    ControlLawOperation callback_operation;
    Milliseconds callback_measured;
    Milliseconds callback_limit;

    wcet_->setViolationCallback([&](ControlLawOperation op, Milliseconds measured,
                                    Milliseconds limit,
                                    const ControlLawExecutionContext& ctx) {
        callback_invoked = true;
        callback_operation = op;
        callback_measured = measured;
        callback_limit = limit;
    });

    auto requirements = wcet_->getRequirements();
    requirements.max_pitch_control_law_ms = 0.001;
    wcet_->setRequirements(requirements);

    {
        auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                       ControlLawFlightPhase::CRUISE);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_operation, ControlLawOperation::PITCH_EXECUTE);
    EXPECT_GT(callback_measured, callback_limit);
}

TEST_F(ControlLawWCETInstrumentationTest, ResetClearsAllData) {
    for (int i = 0; i < 10; i++) {
        auto scope = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                       ControlLawFlightPhase::CRUISE);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    wcet_->recordBranchDecision("test", "branch1", true, "");
    wcet_->recordCPUUtilization(50.0);
    wcet_->recordJitter(3.0);

    wcet_->reset();

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_executions, 0);
    EXPECT_EQ(stats.total_violations, 0);

    auto decisions = wcet_->getBranchDecisions();
    EXPECT_TRUE(decisions.empty());

    auto metrics = wcet_->getWorstCaseMetrics();
    EXPECT_DOUBLE_EQ(metrics.pitch_control_law_ms, 0.0);
    EXPECT_DOUBLE_EQ(metrics.cpu_utilization_percent, 0.0);
    EXPECT_DOUBLE_EQ(metrics.jitter_percent, 0.0);
}

TEST_F(ControlLawWCETInstrumentationTest, SingletonInstance) {
    auto& instance1 = ControlLawWCETInstrumentation::getInstance();
    auto& instance2 = ControlLawWCETInstrumentation::getInstance();

    EXPECT_EQ(&instance1, &instance2);
}

TEST_F(ControlLawWCETInstrumentationTest, CustomRequirements) {
    ControlLawTimingRequirements custom_reqs;
    custom_reqs.max_pitch_control_law_ms = 3.0;
    custom_reqs.max_roll_control_law_ms = 3.0;
    custom_reqs.max_yaw_control_law_ms = 2.5;
    custom_reqs.max_combined_control_laws_ms = 10.0;
    custom_reqs.max_cpu_utilization_percent = 60.0;

    wcet_->setRequirements(custom_reqs);

    auto reqs = wcet_->getRequirements();
    EXPECT_DOUBLE_EQ(reqs.max_pitch_control_law_ms, 3.0);
    EXPECT_DOUBLE_EQ(reqs.max_roll_control_law_ms, 3.0);
    EXPECT_DOUBLE_EQ(reqs.max_yaw_control_law_ms, 2.5);
    EXPECT_DOUBLE_EQ(reqs.max_combined_control_laws_ms, 10.0);
    EXPECT_DOUBLE_EQ(reqs.max_cpu_utilization_percent, 60.0);
}

TEST_F(ControlLawWCETInstrumentationTest, RecordCycleMeasurement) {
    ControlLawCycleMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.total_cycle_ms = 15.0;
    measurement.pitch_control_law_ms = 3.5;
    measurement.roll_control_law_ms = 3.0;
    measurement.yaw_control_law_ms = 2.5;
    measurement.fep_coordination_ms = 1.5;
    measurement.sps_coordination_ms = 1.5;
    measurement.command_validation_ms = 0.5;
    measurement.cross_channel_ms = 2.5;
    measurement.mode = AutopilotMode::ALTITUDE_HOLD;
    measurement.phase = ControlLawFlightPhase::CRUISE;
    measurement.all_requirements_met = true;

    wcet_->recordCycleMeasurement(measurement);

    auto stats = wcet_->getStatistics();
    EXPECT_GE(stats.total_executions, 4);
}

TEST_F(ControlLawWCETInstrumentationTest, FactoryFunction) {
    auto wcet = createControlLawWCETInstrumentation();

    EXPECT_NE(wcet, nullptr);
    EXPECT_TRUE(wcet->isEnabled());
}

TEST_F(ControlLawWCETInstrumentationTest, MultipleModesAndPhases) {
    std::vector<AutopilotMode> modes = {
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT
    };

    std::vector<ControlLawFlightPhase> phases = {
        ControlLawFlightPhase::TAKEOFF,
        ControlLawFlightPhase::CLIMB,
        ControlLawFlightPhase::CRUISE,
        ControlLawFlightPhase::DESCENT,
        ControlLawFlightPhase::APPROACH,
        ControlLawFlightPhase::LANDING,
        ControlLawFlightPhase::GO_AROUND
    };

    for (const auto& mode : modes) {
        for (const auto& phase : phases) {
            auto scope = wcet_->startCombinedControlLawScope(mode, phase);
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
    }

    auto stats = wcet_->getStatistics();
    EXPECT_EQ(stats.total_executions, modes.size() * phases.size());

    EXPECT_FALSE(stats.avg_time_by_mode.empty());
    EXPECT_FALSE(stats.avg_time_by_phase.empty());
}

TEST_F(ControlLawWCETInstrumentationTest, DR_FCC_04_ComplianceVerification) {
    for (int cycle = 0; cycle < 100; cycle++) {
        {
            auto combined = wcet_->startCombinedControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                                 ControlLawFlightPhase::CRUISE);

            {
                auto pitch = wcet_->startPitchControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                               ControlLawFlightPhase::CRUISE);
                std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
            {
                auto roll = wcet_->startRollControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                             ControlLawFlightPhase::CRUISE);
                std::this_thread::sleep_for(std::chrono::microseconds(400));
            }
            {
                auto yaw = wcet_->startYawControlLawScope(AutopilotMode::ALTITUDE_HOLD,
                                                           ControlLawFlightPhase::CRUISE);
                std::this_thread::sleep_for(std::chrono::microseconds(300));
            }
        }

        wcet_->recordCPUUtilization(45.0 + (cycle % 20));
        wcet_->recordJitter(1.0 + (cycle % 3) * 0.5);
    }

    auto analysis = wcet_->performAnalysis();

    EXPECT_TRUE(analysis.all_requirements_met);
    EXPECT_GT(analysis.statistics.overall_compliance_percent, 99.0);

    EXPECT_LT(analysis.worst_case_metrics.pitch_control_law_ms,
              wcet_->getRequirements().max_pitch_control_law_ms);
    EXPECT_LT(analysis.worst_case_metrics.roll_control_law_ms,
              wcet_->getRequirements().max_roll_control_law_ms);
    EXPECT_LT(analysis.worst_case_metrics.yaw_control_law_ms,
              wcet_->getRequirements().max_yaw_control_law_ms);
    EXPECT_LT(analysis.worst_case_metrics.cpu_utilization_percent,
              wcet_->getRequirements().max_cpu_utilization_percent);
    EXPECT_LT(analysis.worst_case_metrics.jitter_percent,
              wcet_->getRequirements().max_jitter_percent);

    std::string evidence = wcet_->generateCertificationEvidence();
    EXPECT_TRUE(evidence.find("\"compliant\": true") != std::string::npos);
}

} // namespace test
} // namespace ap
