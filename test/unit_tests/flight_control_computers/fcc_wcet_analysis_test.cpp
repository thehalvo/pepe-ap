/**
 * @file fcc_wcet_analysis_test.cpp
 * @brief Unit tests for FCC WCET analysis integration (DR-FCC-04, CR-PT-05)
 *
 * Tests the integration of WCET (Worst Case Execution Time) analysis tools
 * into the Flight Control Computer per DO-178C DAL A requirements.
 *
 * Requirements Verified:
 *   DR-FCC-04: Deterministic real time scheduling with worst case execution time analysis
 *   CR-PT-05: Worst case execution time analysis shall be performed for all time critical functions
 */

#include <gtest/gtest.h>
#include <chrono>
#include <future>
#include <cmath>
#include <thread>
#include <sstream>
#include <atomic>

#include "flight_control_computer.h"
#include "fcc_certification_manager.h"
#include "fcc_memory_protection_test_support.h"
#include "timing_validation.h"
#include "watchdog_monitor.h"
#include "wcet_analysis_tools.h"
#include "certification.h"

namespace ap {
namespace test {

/**
 * @brief Test fixture for FCC WCET Analysis tests
 */
class FCCWCETAnalysisTest : public ::testing::Test {
protected:
    void SetUp() override {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);  // 50 Hz
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc_));
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        if (fcc_) {
            if (fcc_->isWCETAnalysisEnabled()) {
                fcc_->disableWCETAnalysis();
            }
            fcc_->stop();
        }
    }

    std::unique_ptr<FlightControlComputer> fcc_;
};

/**
 * @test DR-FCC-04: Enable WCET analysis
 * Verify that WCET analysis can be enabled on the FCC
 */
TEST_F(FCCWCETAnalysisTest, EnableWCETAnalysis) {
    // Initially WCET analysis should be disabled
    EXPECT_FALSE(fcc_->isWCETAnalysisEnabled());

    // Enable with default DAL A options
    auto status = fcc_->enableWCETAnalysis();
    EXPECT_EQ(status, StatusCode::OK);

    // Verify it is now enabled
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());
}

TEST_F(FCCWCETAnalysisTest, RuntimeSamplesUseBoundedHistory) {
    const std::string function_name = "runtime_sample_ring_test";
    auto& tools = WCETAnalysisTools::getInstance();
    tools.prepareRuntimeMonitoring({function_name}, 8);

    for (size_t sample = 0; sample < 20; ++sample) {
        tools.recordExecutionTime(function_name, static_cast<double>(sample + 1));
    }

    const auto result = tools.analyzeFunction(
        function_name, WCETAnalysisTools::AnalysisMethod::MEASUREMENT_BASED);
    EXPECT_EQ(result.sample_count, 8u);
    EXPECT_DOUBLE_EQ(result.wcet_measured_ns, 20.0);
}

TEST_F(FCCWCETAnalysisTest, CannotDisableRuntimeAnalysisWhileRunning) {
    ASSERT_EQ(fcc_->enableWCETAnalysis(), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    EXPECT_EQ(fcc_->disableWCETAnalysis(), StatusCode::ERROR_GENERAL);
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());
    EXPECT_EQ(fcc_->stop(), StatusCode::OK);
}

/**
 * @test DR-FCC-04: Disable WCET analysis
 * Verify that WCET analysis can be disabled
 */
TEST_F(FCCWCETAnalysisTest, DisableWCETAnalysis) {
    // Enable first
    ASSERT_EQ(fcc_->enableWCETAnalysis(), StatusCode::OK);
    ASSERT_TRUE(fcc_->isWCETAnalysisEnabled());

    // Disable
    auto status = fcc_->disableWCETAnalysis();
    EXPECT_EQ(status, StatusCode::OK);

    // Verify it is disabled
    EXPECT_FALSE(fcc_->isWCETAnalysisEnabled());
}

/**
 * @test DR-FCC-04: Custom analysis options
 * Verify WCET analysis can be configured with custom options
 */
TEST_F(FCCWCETAnalysisTest, CustomAnalysisOptions) {
    // Create custom options
    auto options = WCETAnalysisTools::getDAL_A_Options();
    options.safety_margin = 0.3;  // 30% safety margin
    options.confidence_level = 0.999;

    // Enable with custom options
    auto status = fcc_->enableWCETAnalysis(options);
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());
}

/**
 * @test CR-PT-05: Register WCET requirement
 * Verify WCET requirements can be registered for functions
 */
TEST_F(FCCWCETAnalysisTest, RegisterWCETRequirement) {
    fcc_->enableWCETAnalysis();

    // Register a custom requirement
    fcc_->registerWCETRequirement("testFunction", 5.0 * 1000000.0, DAL::A);

    // Verify the requirement is registered by checking violations map initialization
    auto violations = fcc_->getWCETViolations();
    // The violations map should exist (may be empty initially)
    // The requirement registration should not throw
}

/**
 * @test DR-FCC-04: Get WCET statistics
 * Verify WCET statistics can be retrieved
 */
TEST_F(FCCWCETAnalysisTest, GetWCETStatistics) {
    fcc_->enableWCETAnalysis();

    auto stats = fcc_->getWCETStatistics();

    // Initial statistics should show zero samples
    EXPECT_EQ(stats["total_samples"], 0.0);
    EXPECT_EQ(stats["total_violations"], 0.0);
    EXPECT_TRUE(stats["wcet_analysis_enabled"] > 0.5);
    EXPECT_GE(stats["compliance_percent"], 0.0);
    EXPECT_LE(stats["compliance_percent"], 100.0);
}

/**
 * @test DR-FCC-04: WCET violations tracking
 * Verify WCET violations are tracked correctly
 */
TEST_F(FCCWCETAnalysisTest, GetWCETViolations) {
    fcc_->enableWCETAnalysis();

    auto violations = fcc_->getWCETViolations();

    // Initially no violations
    EXPECT_TRUE(violations.empty() ||
                std::all_of(violations.begin(), violations.end(),
                           [](const auto& p) { return p.second == 0; }));
}

/**
 * @test DR-FCC-04, CR-PT-05: Perform WCET analysis
 * Verify WCET analysis can be performed
 */
TEST_F(FCCWCETAnalysisTest, PerformWCETAnalysis) {
    fcc_->enableWCETAnalysis();

    // Perform analysis
    auto result = fcc_->performWCETAnalysis();

    // Check result structure
    EXPECT_EQ(result.function_name, "FCC_ControlLoop");
    EXPECT_GT(result.requirement_ns, 0.0);  // Should have requirement set
    EXPECT_EQ(result.requirement_ns, 20.0 * 1000000.0);  // 20ms requirement
}

/**
 * @test CR-PT-05: Analyze specific function
 * Verify specific function WCET analysis works
 */
TEST_F(FCCWCETAnalysisTest, AnalyzeSpecificFunction) {
    fcc_->enableWCETAnalysis();

    auto result = fcc_->analyzeFunction("processSensorData");

    EXPECT_EQ(result.function_name, "processSensorData");
    EXPECT_GT(result.requirement_ns, 0.0);  // Should have requirement set
}

/**
 * @test CR-PT-05: Verify WCET requirements
 * Verify WCET requirement verification function works
 */
TEST_F(FCCWCETAnalysisTest, VerifyWCETRequirements) {
    fcc_->enableWCETAnalysis();

    // With no samples, verification should return true (no violations)
    bool compliant = fcc_->verifyWCETRequirements();

    // The result depends on whether samples have been collected
    // Just verify it doesn't crash
    (void)compliant;
}

/**
 * @test DR-FCC-04, CR-PT-05: Generate WCET report
 * Verify WCET report generation works
 */
TEST_F(FCCWCETAnalysisTest, GenerateWCETReport) {
    fcc_->enableWCETAnalysis();

    auto report = fcc_->generateWCETReport();

    // Check report structure
    EXPECT_FALSE(report.report_id.empty());
    EXPECT_EQ(report.dal, DesignAssuranceLevel::DAL_A);
    EXPECT_EQ(report.control_loop_wcet.function_name, "FCC_ControlLoop");
    EXPECT_GT(report.control_loop_wcet.requirement_ns, 0.0);
}

/**
 * @test DR-FCC-04, CR-PT-05: Generate certification report string
 * Verify formatted certification report generation
 */
TEST_F(FCCWCETAnalysisTest, GenerateWCETCertificationReport) {
    fcc_->enableWCETAnalysis();

    auto report_str = fcc_->generateWCETCertificationReport();

    // Check report contains expected sections
    EXPECT_NE(report_str.find("FCC WCET ANALYSIS CERTIFICATION REPORT"), std::string::npos);
    EXPECT_NE(report_str.find("DR-FCC-04"), std::string::npos);
    EXPECT_NE(report_str.find("CR-PT-05"), std::string::npos);
    EXPECT_NE(report_str.find("CONTROL LOOP WCET ANALYSIS"), std::string::npos);
    EXPECT_NE(report_str.find("CRITICAL FUNCTION WCET ANALYSIS"), std::string::npos);
    EXPECT_NE(report_str.find("DO-178C TRACEABILITY"), std::string::npos);
}

/**
 * @test DR-FCC-04: Get WCET analysis tools instance
 * Verify access to WCET analysis tools
 */
TEST_F(FCCWCETAnalysisTest, GetWCETAnalysisTools) {
    auto* tools = fcc_->getWCETAnalysisTools();
    EXPECT_NE(tools, nullptr);

    // Verify it returns the singleton
    EXPECT_EQ(tools, &WCETAnalysisTools::getInstance());
}

/**
 * @test DR-FCC-04: WCET analysis disabled by default
 * Verify WCET analysis is disabled initially
 */
TEST_F(FCCWCETAnalysisTest, WCETAnalysisDisabledByDefault) {
    // Create new FCC without enabling WCET
    auto fcc = std::make_unique<FlightControlComputer>(50.0);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);

    EXPECT_FALSE(fcc->isWCETAnalysisEnabled());

    // Statistics should reflect disabled state
    auto stats = fcc->getWCETStatistics();
    EXPECT_LT(stats["wcet_analysis_enabled"], 0.5);  // False
}

/**
 * @test CR-PT-05: Default WCET requirements initialized
 * Verify default WCET requirements are set up when enabled
 */
TEST_F(FCCWCETAnalysisTest, DefaultWCETRequirementsInitialized) {
    fcc_->enableWCETAnalysis();

    // Analyze known functions to verify requirements exist
    auto control_loop = fcc_->analyzeFunction("FCC_ControlLoop");
    EXPECT_GT(control_loop.requirement_ns, 0.0);

    auto sensor = fcc_->analyzeFunction("processSensorData");
    EXPECT_GT(sensor.requirement_ns, 0.0);

    auto health = fcc_->analyzeFunction("performHealthCheck");
    EXPECT_GT(health.requirement_ns, 0.0);
}

/**
 * @test DR-FCC-04: WCET statistics after multiple enable/disable cycles
 * Verify WCET state is properly reset on re-enable
 */
TEST_F(FCCWCETAnalysisTest, WCETStateResetOnReEnable) {
    // Enable WCET analysis
    fcc_->enableWCETAnalysis();
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());

    auto stats1 = fcc_->getWCETStatistics();

    // Disable
    fcc_->disableWCETAnalysis();
    EXPECT_FALSE(fcc_->isWCETAnalysisEnabled());

    // Re-enable
    fcc_->enableWCETAnalysis();
    EXPECT_TRUE(fcc_->isWCETAnalysisEnabled());

    auto stats2 = fcc_->getWCETStatistics();

    // Samples should be reset
    EXPECT_EQ(stats2["total_samples"], 0.0);
    EXPECT_EQ(stats2["total_violations"], 0.0);
}

/**
 * @test DR-FCC-04, CR-PT-05: Report contains all critical functions
 * Verify the certification report includes all critical FCC functions
 */
TEST_F(FCCWCETAnalysisTest, ReportContainsAllCriticalFunctions) {
    fcc_->enableWCETAnalysis();

    auto report = fcc_->generateWCETReport();

    // Check that critical functions are included
    std::vector<std::string> critical_functions = {
        "processSensorData",
        "generateControlCommands",
        "performHealthCheck",
        "integrateControlInputs",
        "validateTimingRequirements"
    };

    for (const auto& func : critical_functions) {
        EXPECT_NE(report.function_wcets.find(func), report.function_wcets.end())
            << "Missing critical function: " << func;
    }
}

/**
 * @test DR-FCC-04: WCET timing requirement values
 * Verify WCET requirements have correct timing values
 */
TEST_F(FCCWCETAnalysisTest, WCETTimingRequirementValues) {
    fcc_->enableWCETAnalysis();

    // Control loop: 20ms (as per PR-FCC-01)
    auto control_loop = fcc_->analyzeFunction("FCC_ControlLoop");
    EXPECT_EQ(control_loop.requirement_ns, 20.0 * 1000000.0);

    // Sensor processing: 5ms allocation
    auto sensor = fcc_->analyzeFunction("processSensorData");
    EXPECT_EQ(sensor.requirement_ns, 5.0 * 1000000.0);

    // Health check: 2ms allocation
    auto health = fcc_->analyzeFunction("performHealthCheck");
    EXPECT_EQ(health.requirement_ns, 2.0 * 1000000.0);
}

/**
 * @test CR-PT-05: DAL level assignment
 * Verify WCET requirements have correct DAL assignments
 */
TEST_F(FCCWCETAnalysisTest, WCETDALAssignment) {
    fcc_->enableWCETAnalysis();

    auto report = fcc_->generateWCETReport();

    // FCC is DAL A (catastrophic failure condition)
    EXPECT_EQ(report.dal, DesignAssuranceLevel::DAL_A);
}

/**
 * @test DR-FCC-04: Compliance percentage calculation
 * Verify compliance percentage is calculated correctly
 */
TEST_F(FCCWCETAnalysisTest, CompliancePercentageCalculation) {
    fcc_->enableWCETAnalysis();

    auto stats = fcc_->getWCETStatistics();

    // With no samples, compliance evidence is unavailable
    EXPECT_DOUBLE_EQ(stats["compliance_percent"], 0.0);
    EXPECT_DOUBLE_EQ(stats["measurement_available"], 0.0);
}

TEST_F(FCCWCETAnalysisTest, MeasuresCompletedCyclesAndResetsBetweenRuns) {
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 DR-FCC-04 VR-FCC-03 CR-PT-05");
    ASSERT_EQ(fcc_->enableWCETAnalysis(), StatusCode::OK);
    // A one nanosecond analysis limit exercises reporting without delaying control.
    fcc_->registerWCETRequirement("FCC_ControlLoop", 1.0, DAL::A);
    SensorData input{};
    input.airspeed_valid = input.altitude_valid = input.attitude_valid = true;
    input.aoa_valid = input.rates_valid = true;
    input.state.altitude = input.altitude_ft = 10000.0;
    input.state.airspeed = input.airspeed_knots = 230.0;
    input.state.angle_of_attack = input.aoa_deg = 3.0;
    input.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->updateSensorData(input), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (fcc_->getWCETStatistics().at("total_samples") < 3.0 &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    fcc_->stop();
    auto monitors = fcc_->getCertificationManager();
    ASSERT_TRUE(monitors);
    ASSERT_TRUE(monitors->getPerformanceMonitor());
    ASSERT_TRUE(monitors->getLoopDelayValidator());
    ASSERT_TRUE(monitors->getTrackingAccuracyValidator());
    ASSERT_TRUE(monitors->getCpuUtilizationMonitor());
    ASSERT_EQ(monitors->getPerformanceMonitor()->stopContinuousMonitoring(), StatusCode::OK);
    const auto delays = monitors->getLoopDelayValidator();
    EXPECT_GE(delays->getMeasurementCount(), 2U);
    EXPECT_GT(delays->getStatistics().analysis_period, Duration::zero());
    const auto observation = delays->getWorstCaseDelay();
    EXPECT_EQ(observation.sensor_input_time, input.timestamp);
    EXPECT_GT(observation.actuator_output_time, input.timestamp);
    EXPECT_TRUE(std::isfinite(observation.total_delay));
    const double expected_delay = std::chrono::duration<double, std::milli>(
        observation.actuator_output_time - observation.sensor_input_time).count();
    EXPECT_EQ(observation.total_delay, expected_delay);
    EXPECT_TRUE(std::isnan(fcc_->getInputToOutputLatency()));
    EXPECT_EQ(monitors->getPerformanceMonitor()->getLostObservationCount(), 0U);
    const auto stats = fcc_->getWCETStatistics();
    EXPECT_GE(stats.at("total_samples"), 3.0);
    EXPECT_EQ(stats.at("measurement_available"), 1.0);
    EXPECT_GT(stats.at("max_measured_cycle_time_ns"), 1.0);
    EXPECT_GE(stats.at("max_measured_cycle_time_ms") + 1e-9,
              fcc_->getLastExecutionDuration());
    EXPECT_EQ(stats.at("total_violations"), stats.at("total_samples"));
    EXPECT_EQ(stats.at("compliance_percent"), 0.0);
    EXPECT_EQ(fcc_->getWCETViolations().at("FCC_ControlLoop"), stats.at("total_violations"));
    ASSERT_EQ(fcc_->enableWCETAnalysis(), StatusCode::OK);
    EXPECT_EQ(fcc_->getWCETStatistics().at("measurement_available"), 0.0);
    EXPECT_TRUE(fcc_->getWCETViolations().empty());
}

TEST_F(FCCWCETAnalysisTest, FinalCycleMeasurementIncludesLateWatchdogWork) {
    RecordProperty("requirements", "PR-FCC-01 DR-FCC-04 CR-PT-05");
    ASSERT_EQ(fcc_->enableWCETAnalysis(), StatusCode::OK);

    const auto certification = fcc_->getCertificationManager();
    ASSERT_TRUE(certification);
    const auto performance_monitor = certification->getPerformanceMonitor();
    ASSERT_TRUE(performance_monitor);
    ASSERT_EQ(performance_monitor->stopContinuousMonitoring(), StatusCode::OK);

    const auto cpu_monitor = certification->getCpuUtilizationMonitor();
    ASSERT_TRUE(cpu_monitor);

    // Delay one kick after feeding the watchdog, then hold the next cycle
    // until the test has read the completed sample. Both waits are bounded.
    struct DelayedWatchdog final : SoftwareWatchdogMonitor {
        WatchdogResult kick() override {
            const auto result = SoftwareWatchdogMonitor::kick();
            if (++cycle == 3) {
                delayed.set_value();
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            } else if (cycle == 4) {
                next_cycle.set_value();
                resume.get_future().wait_for(std::chrono::milliseconds(40));
            }
            return result;
        }
        unsigned cycle = 0;
        std::promise<void> delayed;
        std::promise<void> next_cycle;
        std::promise<void> resume;
    };
    auto watchdog = std::make_shared<DelayedWatchdog>();
    fcc_->setWatchdogMonitor(watchdog);

    SensorData input{};
    input.airspeed_valid = input.altitude_valid = input.attitude_valid = true;
    input.aoa_valid = input.rates_valid = true;
    input.state.altitude = input.altitude_ft = 10000.0;
    input.state.airspeed = input.airspeed_knots = 230.0;
    input.state.angle_of_attack = input.aoa_deg = 3.0;
    input.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->updateSensorData(input), StatusCode::OK);
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    using namespace std::chrono_literals;
    ASSERT_EQ(watchdog->delayed.get_future().wait_for(1s), std::future_status::ready);
    ASSERT_EQ(performance_monitor->startContinuousMonitoring(), StatusCode::OK);
    ASSERT_EQ(watchdog->next_cycle.get_future().wait_for(1s), std::future_status::ready);

    const double execution_ms = fcc_->getLastExecutionDuration();
    const auto wcet = fcc_->getWCETStatistics();
    const auto breakdown = FCCTimingValidation::getLatestBreakdown();
    const auto maximum_overrun = fcc_->getMaximumExecutionBudgetOverrun();
    const auto overrun_count = fcc_->getExecutionBudgetOverrunCount();
    EXPECT_EQ(performance_monitor->stopContinuousMonitoring(), StatusCode::OK);
    watchdog->resume.set_value();
    ASSERT_EQ(fcc_->stop(), StatusCode::OK);

    EXPECT_GE(execution_ms, 25.0);
    EXPECT_NEAR(wcet.at("max_measured_cycle_time_ms"), execution_ms, 1.0e-6);
    EXPECT_NEAR(breakdown.totalCycleTime, execution_ms, 1.0e-6);
    EXPECT_FALSE(breakdown.cycleTimeCompliant);
    ASSERT_EQ(cpu_monitor->getSampleCount(), 1U);
    EXPECT_NEAR(cpu_monitor->getWorstCaseUtilization().cycle_time, execution_ms, 1.0e-6);
    EXPECT_NEAR(maximum_overrun, execution_ms - 20.0, 1.0e-6);
    EXPECT_EQ(overrun_count, 1U);

    unsigned cycle_events = 0;
    unsigned budget_events = 0;
    FCCSafetyEvent event{};
    while (fcc_->tryReadSafetyEvent(event)) {
        if (event.cycle_id != 3U) continue;
        if (event.code == FCCSafetyEventCode::CYCLE_TIME_VIOLATION) {
            ++cycle_events;
            EXPECT_NEAR(event.value, execution_ms, 1.0e-6);
        } else if (event.code == FCCSafetyEventCode::CYCLE_BUDGET_EXCEEDED) {
            ++budget_events;
            EXPECT_NEAR(event.value, execution_ms - 20.0, 1.0e-6);
            EXPECT_DOUBLE_EQ(event.auxiliary_value, 20.0);
        }
    }
    EXPECT_EQ(cycle_events, 1U);
    EXPECT_EQ(budget_events, 1U);
}

TEST(FCCCycleMeasurements, EmptyEvidenceDoesNotSatisfyRequirements) {
    RecordProperty("requirements", "CR-SW-03 CR-PT-03 CR-PT-04");
    FCCCertificationManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    const auto status = manager.getOverallComplianceStatus();
    ASSERT_FALSE(status.empty());
    for (const auto& [requirement, met] : status) {
        EXPECT_FALSE(met) << requirement;
    }
    EXPECT_NE(manager.getCertificationReadinessSummary().find("No observations available"),
              std::string::npos);
}

TEST(FCCCycleMeasurements, MissingDeliveryDoesNotProduceLatencyOrTrackingEvidence) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-02 PR-FCC-03 PR-FCC-04 PR-FCC-05");
    FCCCertificationManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    const auto monitor = manager.getPerformanceMonitor();
    FCCCycleObservation cycle{};
    cycle.cycle_id = 1;
    cycle.sensor_input = std::chrono::steady_clock::now() - std::chrono::milliseconds(200);
    cycle.cycle_end = cycle.sensor_input + std::chrono::milliseconds(20);
    cycle.cpu_percent = 29.0;
    cycle.mode = AutopilotMode::HEADING_HOLD;
    cycle.phase = FlightPhase::CRUISE;
    cycle.conditions = EnvironmentalCondition::MODERATE_TURBULENCE;
    cycle.heading_hold = true;
    cycle.heading = 359.0;
    cycle.target_heading = 1.0;
    cycle.target_altitude = 15000.0;
    cycle.altitude = 12000.0;
    ASSERT_TRUE(monitor->recordCycle(cycle));
    ++cycle.cycle_id;
    cycle.cpu_percent = 70.0;
    cycle.actuator_sent = cycle.sensor_input + std::chrono::milliseconds(40);
    cycle.cycle_end = cycle.actuator_sent;
    ASSERT_TRUE(monitor->recordCycle(cycle));
    ++cycle.cycle_id;
    cycle.cpu_percent = 71.0;
    cycle.heading_hold = false;
    cycle.altitude_hold = true;
    cycle.mode = AutopilotMode::ALTITUDE_HOLD;
    cycle.heading = 90.0;
    cycle.altitude = 14950.0;
    cycle.sensor_input += std::chrono::milliseconds(50);
    cycle.actuator_sent = cycle.sensor_input + std::chrono::milliseconds(41);
    cycle.cycle_end = cycle.actuator_sent;
    ASSERT_TRUE(monitor->recordCycle(cycle));
    ASSERT_EQ(monitor->stopContinuousMonitoring(), StatusCode::OK);
    EXPECT_EQ(monitor->getLostObservationCount(), 0U);
    const auto delay = manager.getLoopDelayValidator()->getStatistics();
    EXPECT_EQ(delay.total_measurements, 2U);
    EXPECT_DOUBLE_EQ(delay.min_delay, 40.0);
    EXPECT_DOUBLE_EQ(delay.max_delay, 41.0);
    EXPECT_EQ(delay.violations, 1U);
    const auto accuracy = manager.getTrackingAccuracyValidator()->getMetrics();
    EXPECT_EQ(accuracy.altitude_samples, 1U);
    EXPECT_EQ(accuracy.heading_samples, 1U);
    EXPECT_DOUBLE_EQ(accuracy.altitude_max_error, 50.0);
    EXPECT_DOUBLE_EQ(accuracy.heading_max_error, 2.0);
    EXPECT_DOUBLE_EQ(accuracy.combined_compliance_rate, 1.0);
    const auto cpu = manager.getCpuUtilizationMonitor()->getStatistics();
    EXPECT_EQ(cpu.total_samples, 3U);
    EXPECT_EQ(cpu.violations, 1U);
    EXPECT_DOUBLE_EQ(cpu.max_utilization, 71.0);
    EXPECT_TRUE(manager.getOverallComplianceStatus().at("FCC observation integrity"));
    EXPECT_FALSE(monitor->recordCycle(cycle));
    EXPECT_EQ(monitor->getLostObservationCount(), 1U);
    EXPECT_FALSE(manager.getOverallComplianceStatus().at("FCC observation integrity"));
}

TEST(FCCCycleMeasurements, CoverageCountsOnlyIndependentOutcomes) {
    RecordProperty("requirements", "DR-FCC-02 VR-FCC-02 CR-SW-01");
    FCCMCDCCoverageReporter reporter;
    ASSERT_EQ(reporter.initialize(), StatusCode::OK);
    EXPECT_FALSE(reporter.validateMCDCRequirements(100.0));
    MCDCCoveragePoint point{};
    point.conditions = {"sensor_valid", "channel_valid"};
    point.num_conditions = point.conditions.size();
    ASSERT_EQ(reporter.registerDecision("accept", point), StatusCode::OK);
    ASSERT_NE(reporter.recordTestExecution("accept", {true, true}, true), 0U);
    ASSERT_NE(reporter.recordTestExecution("accept", {true, false}, false), 0U);
    EXPECT_DOUBLE_EQ(reporter.getOverallStatistics().overall_coverage_percentage, 50.0);
    EXPECT_EQ(reporter.getUncoveredDecisions(), std::vector<std::string>{"accept"});
    ASSERT_NE(reporter.recordTestExecution("accept", {false, true}, false), 0U);
    EXPECT_TRUE(reporter.validateMCDCRequirements(100.0));
    EXPECT_TRUE(reporter.getUncoveredDecisions().empty());
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
