/**
 * @file test_sps_mcdc_coverage_reporter.cpp
 * @brief Unit tests for SPS MC/DC Coverage Reporter
 *
 * Tests the MC/DC coverage reporting functionality for stall protection
 * to ensure compliance with DO-178C DAL A requirements.
 */

#include <gtest/gtest.h>
#include "sps_mcdc_coverage_reporter.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "test_utils.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class SPSMCDCCoverageReporterTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test configuration
        config_ = createTestAircraftConfiguration();
        config_.stall_params.base_stall_aoa_deg = 16.0;
        config_.stall_params.warning_margin_deg = 3.0;
        config_.stall_params.protection_margin_deg = 2.0;

        // Create SPS instance
        sps_ = createSPS(config_);
        ASSERT_NE(sps_, nullptr);
        ASSERT_EQ(sps_->initialize(), StatusCode::OK);

        // Create coverage reporter
        reporter_ = createSPSMCDCReporter();
        ASSERT_NE(reporter_, nullptr);
    }

    AircraftConfiguration config_;
    std::unique_ptr<StallProtectionSystem> sps_;
    std::unique_ptr<SPSMCDCCoverageReporter> reporter_;
};

/**
 * @test Test reporter initialization
 */
TEST_F(SPSMCDCCoverageReporterTest, Initialization) {
    // Initialize reporter with SPS instance
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);

    // Verify decision points are registered
    size_t decision_count = reporter_->registerDecisionPoints();
    EXPECT_GT(decision_count, 0) << "No decision points registered";

    // Verify initial coverage is 0%
    EXPECT_EQ(reporter_->getOverallCoverage(), 0.0);
    EXPECT_FALSE(reporter_->meetsDALARequirement());
}

/**
 * @test Test coverage collection lifecycle
 */
TEST_F(SPSMCDCCoverageReporterTest, CoverageCollectionLifecycle) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);

    // Start coverage collection
    ASSERT_EQ(reporter_->startCoverageCollection("TestSuite1"), StatusCode::OK);

    // Try to start again - should fail
    EXPECT_EQ(reporter_->startCoverageCollection("TestSuite2"), StatusCode::ALREADY_ACTIVE);

    // Stop collection
    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Try to stop again - should fail
    EXPECT_EQ(reporter_->stopCoverageCollection(), StatusCode::NOT_ACTIVE);
}

/**
 * @test Test recording MC/DC test cases
 */
TEST_F(SPSMCDCCoverageReporterTest, RecordTestCases) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("TestSuite"), StatusCode::OK);

    // Create test case for basic stall detection
    SPSMCDCTestCase test_case1;
    test_case1.test_id = "TC001";
    test_case1.decision_id = "SPS_STALL_DETECTION_BASIC";
    test_case1.condition_values = {true, true, true};  // All conditions true
    test_case1.decision_outcome = true;
    test_case1.execution_time = std::chrono::milliseconds(10);
    test_case1.passed = true;

    // Record the test case
    ASSERT_EQ(reporter_->recordTestCase(test_case1), StatusCode::OK);

    // Create another test case with different condition values
    SPSMCDCTestCase test_case2;
    test_case2.test_id = "TC002";
    test_case2.decision_id = "SPS_STALL_DETECTION_BASIC";
    test_case2.condition_values = {false, true, true};  // First condition false
    test_case2.decision_outcome = false;
    test_case2.execution_time = std::chrono::milliseconds(12);
    test_case2.passed = true;

    ASSERT_EQ(reporter_->recordTestCase(test_case2), StatusCode::OK);

    // Stop collection and check coverage
    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Get coverage for this decision
    auto coverage = reporter_->getDecisionCoverage("SPS_STALL_DETECTION_BASIC");
    EXPECT_EQ(coverage.test_cases.size(), 2);
    EXPECT_GT(coverage.coverage_percentage, 0.0);
}

/**
 * @test Test condition independence verification
 */
TEST_F(SPSMCDCCoverageReporterTest, ConditionIndependenceVerification) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("IndependenceTest"), StatusCode::OK);

    // Create test cases that demonstrate condition independence
    // For decision: (C1 && C2 && C3)
    std::vector<SPSMCDCTestCase> test_cases = {
        // Base case: all true
        {"TC1", "SPS_STALL_DETECTION_BASIC", {true, true, true}, true,
         std::chrono::milliseconds(10), true, ""},

        // Toggle C1 (shows C1 independence)
        {"TC2", "SPS_STALL_DETECTION_BASIC", {false, true, true}, false,
         std::chrono::milliseconds(10), true, ""},

        // Toggle C2 (shows C2 independence)
        {"TC3", "SPS_STALL_DETECTION_BASIC", {true, false, true}, false,
         std::chrono::milliseconds(10), true, ""},

        // Toggle C3 (shows C3 independence)
        {"TC4", "SPS_STALL_DETECTION_BASIC", {true, true, false}, false,
         std::chrono::milliseconds(10), true, ""}
    };

    // Record all test cases
    for (const auto& tc : test_cases) {
        ASSERT_EQ(reporter_->recordTestCase(tc), StatusCode::OK);
    }

    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Verify condition independence
    EXPECT_TRUE(reporter_->verifyConditionIndependence("SPS_STALL_DETECTION_BASIC"))
        << "Condition independence not verified";

    // Check coverage
    auto coverage = reporter_->getDecisionCoverage("SPS_STALL_DETECTION_BASIC");
    EXPECT_EQ(coverage.coverage_percentage, 100.0)
        << "Should have 100% MC/DC coverage with these test cases";
}

/**
 * @test Test missing test case identification
 */
TEST_F(SPSMCDCCoverageReporterTest, IdentifyMissingTestCases) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("MissingTest"), StatusCode::OK);

    // Record only partial test cases
    SPSMCDCTestCase test_case1;
    test_case1.test_id = "TC1";
    test_case1.decision_id = "SPS_STALL_DETECTION_BASIC";
    test_case1.condition_values = {true, true, true};
    test_case1.decision_outcome = true;
    test_case1.execution_time = std::chrono::milliseconds(10);
    test_case1.passed = true;

    ASSERT_EQ(reporter_->recordTestCase(test_case1), StatusCode::OK);

    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Get missing test cases
    auto missing = reporter_->identifyMissingTestCases();
    EXPECT_GT(missing.size(), 0) << "Should identify missing test cases";

    // Coverage should be less than 100%
    auto coverage = reporter_->getDecisionCoverage("SPS_STALL_DETECTION_BASIC");
    EXPECT_LT(coverage.coverage_percentage, 100.0);
    EXPECT_FALSE(coverage.meets_dal_a_requirement);
}

/**
 * @test Test DAL A requirement verification
 */
TEST_F(SPSMCDCCoverageReporterTest, DALARequirementVerification) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("DALATest"), StatusCode::OK);

    // Initially should not meet DAL A (no coverage)
    EXPECT_FALSE(reporter_->meetsDALARequirement());

    // Add comprehensive test cases for stick shaker decision
    std::vector<SPSMCDCTestCase> shaker_tests = {
        // Test all combinations that show independence
        {"ST1", "SPS_STICK_SHAKER_ACTIVATION", {true, true, true, true}, true,
         std::chrono::milliseconds(10), true, ""},
        {"ST2", "SPS_STICK_SHAKER_ACTIVATION", {false, true, true, true}, false,
         std::chrono::milliseconds(10), true, ""},
        {"ST3", "SPS_STICK_SHAKER_ACTIVATION", {true, false, true, true}, false,
         std::chrono::milliseconds(10), true, ""},
        {"ST4", "SPS_STICK_SHAKER_ACTIVATION", {true, true, false, true}, false,
         std::chrono::milliseconds(10), true, ""},
        {"ST5", "SPS_STICK_SHAKER_ACTIVATION", {true, true, true, false}, false,
         std::chrono::milliseconds(10), true, ""}
    };

    for (const auto& tc : shaker_tests) {
        ASSERT_EQ(reporter_->recordTestCase(tc), StatusCode::OK);
    }

    // Need to cover all critical decisions for DAL A
    // This is a partial test - in reality would need full coverage

    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Check specific decision coverage
    auto shaker_coverage = reporter_->getDecisionCoverage("SPS_STICK_SHAKER_ACTIVATION");
    EXPECT_EQ(shaker_coverage.coverage_percentage, 100.0);
    EXPECT_TRUE(shaker_coverage.meets_dal_a_requirement);
}

/**
 * @test Test DO-178C report generation
 */
TEST_F(SPSMCDCCoverageReporterTest, DO178CReportGeneration) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("ReportTest"), StatusCode::OK);

    // Add some test cases
    SPSMCDCTestCase test_case;
    test_case.test_id = "TC1";
    test_case.decision_id = "SPS_STALL_DETECTION_BASIC";
    test_case.condition_values = {true, true, true};
    test_case.decision_outcome = true;
    test_case.execution_time = std::chrono::milliseconds(10);
    test_case.passed = true;

    ASSERT_EQ(reporter_->recordTestCase(test_case), StatusCode::OK);

    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Generate report
    std::string report_path = "/tmp/sps_mcdc_report.txt";
    ASSERT_EQ(reporter_->generateDO178CReport(report_path), StatusCode::OK);

    // Verify report file exists
    std::ifstream report_file(report_path);
    EXPECT_TRUE(report_file.good()) << "Report file not created";
    report_file.close();

    // Generate certification evidence
    std::string export_dir = "/tmp/";
    ASSERT_EQ(reporter_->exportCertificationEvidence(export_dir), StatusCode::OK);
}

/**
 * @test Test detailed MC/DC analysis
 */
TEST_F(SPSMCDCCoverageReporterTest, DetailedMCDCAnalysis) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("AnalysisTest"), StatusCode::OK);

    // Add test cases
    SPSMCDCTestCase test_case;
    test_case.test_id = "TC1";
    test_case.decision_id = "SPS_STICK_PUSHER_ACTIVATION";
    test_case.condition_values = {true, true, true, true};
    test_case.decision_outcome = true;
    test_case.execution_time = std::chrono::milliseconds(10);
    test_case.passed = true;

    ASSERT_EQ(reporter_->recordTestCase(test_case), StatusCode::OK);

    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Get detailed analysis
    std::string analysis = reporter_->getDetailedMCDCAnalysis();
    EXPECT_FALSE(analysis.empty()) << "Analysis should not be empty";
    EXPECT_NE(analysis.find("MC/DC Analysis"), std::string::npos)
        << "Analysis should contain MC/DC header";
    EXPECT_NE(analysis.find("Condition Independence"), std::string::npos)
        << "Analysis should discuss condition independence";
}

/**
 * @test Test timing validation decisions
 */
TEST_F(SPSMCDCCoverageReporterTest, TimingValidationDecisions) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("TimingTest"), StatusCode::OK);

    // Test warning duration validation (3-second requirement)
    SPSMCDCTestCase warning_test;
    warning_test.test_id = "WT1";
    warning_test.decision_id = "SPS_WARNING_DURATION_VALIDATION";
    warning_test.condition_values = {true, true};  // In warning state, duration sufficient
    warning_test.decision_outcome = true;
    warning_test.execution_time = std::chrono::milliseconds(15);
    warning_test.passed = true;

    ASSERT_EQ(reporter_->recordTestCase(warning_test), StatusCode::OK);

    // Test pusher timing validation (1-second requirement)
    SPSMCDCTestCase pusher_test;
    pusher_test.test_id = "PT1";
    pusher_test.decision_id = "SPS_PUSHER_TIMING_VALIDATION";
    pusher_test.condition_values = {true, true, false};  // Critical AoA, time exceeded, not active
    pusher_test.decision_outcome = true;
    pusher_test.execution_time = std::chrono::milliseconds(20);
    pusher_test.passed = true;

    ASSERT_EQ(reporter_->recordTestCase(pusher_test), StatusCode::OK);

    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Verify timing decisions are tracked
    auto warning_coverage = reporter_->getDecisionCoverage("SPS_WARNING_DURATION_VALIDATION");
    EXPECT_GT(warning_coverage.test_cases.size(), 0);

    auto pusher_coverage = reporter_->getDecisionCoverage("SPS_PUSHER_TIMING_VALIDATION");
    EXPECT_GT(pusher_coverage.test_cases.size(), 0);
}

/**
 * @test Test protection coordination decisions
 */
TEST_F(SPSMCDCCoverageReporterTest, ProtectionCoordinationDecisions) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("CoordinationTest"), StatusCode::OK);

    // Test priority resolution decision
    SPSMCDCTestCase priority_test;
    priority_test.test_id = "PRI1";
    priority_test.decision_id = "SPS_PRIORITY_RESOLUTION";
    priority_test.condition_values = {true, true, true, false, false, false};
    priority_test.decision_outcome = true;
    priority_test.execution_time = std::chrono::milliseconds(5);
    priority_test.passed = true;

    ASSERT_EQ(reporter_->recordTestCase(priority_test), StatusCode::OK);

    // Test command protection decision
    SPSMCDCTestCase command_test;
    command_test.test_id = "CMD1";
    command_test.decision_id = "SPS_COMMAND_PROTECTION";
    command_test.condition_values = {false, true, false, true};
    command_test.decision_outcome = true;
    command_test.execution_time = std::chrono::milliseconds(8);
    command_test.passed = true;

    ASSERT_EQ(reporter_->recordTestCase(command_test), StatusCode::OK);

    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Verify coordination decisions are tracked
    auto priority_coverage = reporter_->getDecisionCoverage("SPS_PRIORITY_RESOLUTION");
    EXPECT_GT(priority_coverage.test_cases.size(), 0);

    auto command_coverage = reporter_->getDecisionCoverage("SPS_COMMAND_PROTECTION");
    EXPECT_GT(command_coverage.test_cases.size(), 0);
}

/**
 * @test Test overall coverage calculation
 */
TEST_F(SPSMCDCCoverageReporterTest, OverallCoverageCalculation) {
    ASSERT_EQ(reporter_->initialize(sps_.get()), StatusCode::OK);
    ASSERT_EQ(reporter_->startCoverageCollection("OverallTest"), StatusCode::OK);

    // Get initial coverage
    double initial_coverage = reporter_->getOverallCoverage();
    EXPECT_EQ(initial_coverage, 0.0);

    // Add test cases for multiple decisions
    std::vector<std::string> decisions = {
        "SPS_STALL_DETECTION_BASIC",
        "SPS_STICK_SHAKER_ACTIVATION",
        "SPS_STICK_PUSHER_ACTIVATION"
    };

    for (const auto& decision_id : decisions) {
        SPSMCDCTestCase test_case;
        test_case.test_id = "TC_" + decision_id;
        test_case.decision_id = decision_id;

        // Add appropriate number of conditions based on decision
        if (decision_id == "SPS_STALL_DETECTION_BASIC") {
            test_case.condition_values = {true, true, true};
        } else {
            test_case.condition_values = {true, true, true, true};
        }

        test_case.decision_outcome = true;
        test_case.execution_time = std::chrono::milliseconds(10);
        test_case.passed = true;

        ASSERT_EQ(reporter_->recordTestCase(test_case), StatusCode::OK);
    }

    ASSERT_EQ(reporter_->stopCoverageCollection(), StatusCode::OK);

    // Check overall coverage increased
    double final_coverage = reporter_->getOverallCoverage();
    EXPECT_GT(final_coverage, initial_coverage);
    EXPECT_GT(final_coverage, 0.0);
    EXPECT_LE(final_coverage, 100.0);
}

} // namespace test
} // namespace ap