/**
 * @file test_fep_mcdc_coverage_reporter.cpp
 * @brief Unit tests for FEP MC/DC Coverage Reporter
 *
 * Tests the FEPMCDCCoverageReporter class that provides MC/DC coverage
 * tracking and reporting for Flight Envelope Protection logic per DO-178C DAL A.
 *
 * Requirements tested:
 * - [SR-FEP-02]: DO-178C MC/DC coverage for all protective logic
 * - [VR-FEP-07]: All protective paths tested
 * - [CR-SW-01]: DAL A MC/DC structural coverage
 * - [PR-FEP-01]: 200ms intervention timing requirement
 */

#include <gtest/gtest.h>
#include "fep_mcdc_coverage_reporter.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include <memory>
#include <filesystem>
#include <fstream>
#include <thread>
#include <atomic>

using namespace ap;
using namespace testing;

class FEPMCDCCoverageReporterTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        config_ = AircraftConfiguration();
        config_.envelope_limits.max_speed_kts = 250.0;
        config_.envelope_limits.min_speed_kts = 80.0;
        config_.envelope_limits.max_aoa_deg = 18.0;
        config_.envelope_limits.max_bank_deg = 60.0;
        config_.envelope_limits.max_pitch_up_deg = 25.0;
        config_.envelope_limits.max_pitch_down_deg = -15.0;

        // Create FEP instance
        fep_ = createFEP(config_);

        // Create reporter instance
        reporter_ = createFEPMCDCReporter();

        // Create temp directory for test output
        test_output_dir_ = std::filesystem::temp_directory_path() / "fep_mcdc_test";
        std::filesystem::create_directories(test_output_dir_);
    }

    void TearDown() override {
        // Clean up temp directory
        std::filesystem::remove_all(test_output_dir_);
    }

    AircraftConfiguration config_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
    std::unique_ptr<FEPMCDCCoverageReporter> reporter_;
    std::filesystem::path test_output_dir_;
};

/**
 * @test Initialization test
 * Verifies reporter initializes correctly with FEP instance
 */
TEST_F(FEPMCDCCoverageReporterTest, Initialization) {
    StatusCode status = reporter_->initialize(fep_.get());
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Initialization with null pointer
 * Verifies proper error handling for null FEP instance
 */
TEST_F(FEPMCDCCoverageReporterTest, InitializationNullPointer) {
    StatusCode status = reporter_->initialize(nullptr);
    EXPECT_EQ(status, StatusCode::NULL_POINTER);
}

/**
 * @test Decision point registration
 * Verifies all FEP decision points are registered
 */
TEST_F(FEPMCDCCoverageReporterTest, DecisionPointRegistration) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    // Reporter should have registered multiple decision points
    // Specific number depends on FEP implementation
    double coverage = reporter_->getOverallCoverage();
    EXPECT_EQ(coverage, 0.0);  // No tests executed yet
}

/**
 * @test Coverage collection start and stop
 * Verifies coverage collection lifecycle
 */
TEST_F(FEPMCDCCoverageReporterTest, CoverageCollectionLifecycle) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    // Start collection
    status = reporter_->startCoverageCollection("TestSuite_01");
    EXPECT_EQ(status, StatusCode::OK);

    // Cannot start again while active
    status = reporter_->startCoverageCollection("TestSuite_02");
    EXPECT_EQ(status, StatusCode::ALREADY_ACTIVE);

    // Stop collection
    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    // Cannot stop when not active
    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::NOT_ACTIVE);
}

/**
 * @test Start collection without initialization
 * Verifies proper error handling
 */
TEST_F(FEPMCDCCoverageReporterTest, StartCollectionNotInitialized) {
    StatusCode status = reporter_->startCoverageCollection("TestSuite");
    EXPECT_EQ(status, StatusCode::NOT_INITIALIZED);
}

/**
 * @test Record test case
 * Verifies test case recording functionality
 */
TEST_F(FEPMCDCCoverageReporterTest, RecordTestCase) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_01");
    ASSERT_EQ(status, StatusCode::OK);

    // Record a test case for speed protection
    FEPMCDCTestCase test_case;
    test_case.test_id = "TEST_001";
    test_case.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test_case.condition_values = {true, false};  // overspeed, not underspeed
    test_case.decision_outcome = true;
    test_case.execution_time = std::chrono::milliseconds(15);
    test_case.passed = true;
    test_case.response_time_ms = 45.0;
    test_case.timing_compliant = true;

    status = reporter_->recordTestCase(test_case);
    EXPECT_EQ(status, StatusCode::OK);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Record test case without active collection
 * Verifies proper error handling
 */
TEST_F(FEPMCDCCoverageReporterTest, RecordTestCaseNotActive) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    FEPMCDCTestCase test_case;
    test_case.test_id = "TEST_001";
    test_case.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test_case.condition_values = {true, false};
    test_case.decision_outcome = true;

    status = reporter_->recordTestCase(test_case);
    EXPECT_EQ(status, StatusCode::NOT_ACTIVE);
}

/**
 * @test Record invalid test case
 * Verifies validation of test case data
 */
TEST_F(FEPMCDCCoverageReporterTest, RecordInvalidTestCase) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_01");
    ASSERT_EQ(status, StatusCode::OK);

    // Invalid decision ID
    FEPMCDCTestCase test_case;
    test_case.test_id = "TEST_001";
    test_case.decision_id = "INVALID_DECISION_ID";
    test_case.condition_values = {true, false};
    test_case.decision_outcome = true;

    status = reporter_->recordTestCase(test_case);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);

    // Wrong number of conditions
    FEPMCDCTestCase test_case2;
    test_case2.test_id = "TEST_002";
    test_case2.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test_case2.condition_values = {true};  // Should have 2 conditions
    test_case2.decision_outcome = true;

    status = reporter_->recordTestCase(test_case2);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test MC/DC coverage calculation with full coverage
 * Verifies coverage calculation for complete MC/DC
 */
TEST_F(FEPMCDCCoverageReporterTest, MCDCCoverageCalculationFull) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_MCDC");
    ASSERT_EQ(status, StatusCode::OK);

    // Record MC/DC test cases for FEP_SPEED_ENVELOPE_PROTECTION
    // Decision: (airspeed > max_speed) || (airspeed < min_speed)
    // Need 3 test cases for full MC/DC (n+1 where n=2)

    // Test 1: C1=true, C2=false -> D=true (shows C1 independence)
    FEPMCDCTestCase test1;
    test1.test_id = "MCDC_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 35.0;
    test1.timing_compliant = true;
    EXPECT_EQ(reporter_->recordTestCase(test1), StatusCode::OK);

    // Test 2: C1=false, C2=true -> D=true (shows C2 independence)
    FEPMCDCTestCase test2;
    test2.test_id = "MCDC_002";
    test2.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test2.condition_values = {false, true};
    test2.decision_outcome = true;
    test2.passed = true;
    test2.response_time_ms = 38.0;
    test2.timing_compliant = true;
    EXPECT_EQ(reporter_->recordTestCase(test2), StatusCode::OK);

    // Test 3: C1=false, C2=false -> D=false (base case for both)
    FEPMCDCTestCase test3;
    test3.test_id = "MCDC_003";
    test3.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test3.condition_values = {false, false};
    test3.decision_outcome = false;
    test3.passed = true;
    test3.response_time_ms = 32.0;
    test3.timing_compliant = true;
    EXPECT_EQ(reporter_->recordTestCase(test3), StatusCode::OK);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    // Check coverage for this decision
    auto coverage = reporter_->getDecisionCoverage("FEP_SPEED_ENVELOPE_PROTECTION");
    EXPECT_EQ(coverage.test_cases.size(), 3);
    EXPECT_EQ(coverage.decision.num_conditions, 2);
    EXPECT_EQ(coverage.mcdc_pairs_covered, 2);  // Both conditions show independence
    EXPECT_EQ(coverage.coverage_percentage, 100.0);
    EXPECT_TRUE(coverage.meets_dal_a_requirement);
}

/**
 * @test MC/DC coverage calculation with partial coverage
 * Verifies coverage calculation for incomplete MC/DC
 */
TEST_F(FEPMCDCCoverageReporterTest, MCDCCoverageCalculationPartial) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Partial");
    ASSERT_EQ(status, StatusCode::OK);

    // Record only one test case (insufficient for MC/DC)
    FEPMCDCTestCase test1;
    test1.test_id = "PARTIAL_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 40.0;
    test1.timing_compliant = true;
    EXPECT_EQ(reporter_->recordTestCase(test1), StatusCode::OK);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    auto coverage = reporter_->getDecisionCoverage("FEP_SPEED_ENVELOPE_PROTECTION");
    EXPECT_EQ(coverage.test_cases.size(), 1);
    EXPECT_LT(coverage.coverage_percentage, 100.0);
    EXPECT_FALSE(coverage.meets_dal_a_requirement);
}

/**
 * @test Overall coverage calculation
 * Verifies overall coverage across all decisions
 */
TEST_F(FEPMCDCCoverageReporterTest, OverallCoverageCalculation) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    // Before any tests, coverage should be 0
    EXPECT_EQ(reporter_->getOverallCoverage(), 0.0);

    // After some tests, coverage should reflect test results
    status = reporter_->startCoverageCollection("TestSuite_Overall");
    ASSERT_EQ(status, StatusCode::OK);

    // Add some test cases
    FEPMCDCTestCase test1;
    test1.test_id = "OVERALL_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 35.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    double coverage = reporter_->getOverallCoverage();
    EXPECT_GE(coverage, 0.0);
    EXPECT_LE(coverage, 100.0);
}

/**
 * @test DAL A requirement verification
 * Verifies meetsDALARequirement checks critical decisions
 */
TEST_F(FEPMCDCCoverageReporterTest, DALARequirementVerification) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    // Without any tests, should not meet DAL A
    EXPECT_FALSE(reporter_->meetsDALARequirement());
}

/**
 * @test DO-178C report generation
 * Verifies report file is created with proper content
 */
TEST_F(FEPMCDCCoverageReporterTest, DO178CReportGeneration) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Report");
    ASSERT_EQ(status, StatusCode::OK);

    // Add a test case
    FEPMCDCTestCase test1;
    test1.test_id = "REPORT_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 45.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    // Generate report
    std::string report_path = (test_output_dir_ / "fep_mcdc_report.txt").string();
    status = reporter_->generateDO178CReport(report_path);
    EXPECT_EQ(status, StatusCode::OK);

    // Verify file exists
    EXPECT_TRUE(std::filesystem::exists(report_path));

    // Verify file content
    std::ifstream report_file(report_path);
    std::string content((std::istreambuf_iterator<char>(report_file)),
                        std::istreambuf_iterator<char>());
    report_file.close();

    EXPECT_NE(content.find("DO-178C MC/DC Coverage Report"), std::string::npos);
    EXPECT_NE(content.find("Flight Envelope Protection"), std::string::npos);
    EXPECT_NE(content.find("DAL: A"), std::string::npos);
    EXPECT_NE(content.find("SR-FEP-02"), std::string::npos);
}

/**
 * @test Certification evidence export
 * Verifies evidence files are created correctly
 */
TEST_F(FEPMCDCCoverageReporterTest, CertificationEvidenceExport) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Evidence");
    ASSERT_EQ(status, StatusCode::OK);

    // Add test cases
    FEPMCDCTestCase test1;
    test1.test_id = "EVIDENCE_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 35.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    // Export evidence
    std::string export_dir = test_output_dir_.string();
    status = reporter_->exportCertificationEvidence(export_dir);
    EXPECT_EQ(status, StatusCode::OK);

    // Verify files exist
    EXPECT_TRUE(std::filesystem::exists(export_dir + "/fep_mcdc_coverage.xml"));
    EXPECT_TRUE(std::filesystem::exists(export_dir + "/fep_mcdc_analysis.txt"));
    EXPECT_TRUE(std::filesystem::exists(export_dir + "/fep_mcdc_test_matrix.csv"));
    EXPECT_TRUE(std::filesystem::exists(export_dir + "/fep_mcdc_evidence.json"));
}

/**
 * @test Missing test cases identification
 * Verifies identification of test cases needed for full coverage
 */
TEST_F(FEPMCDCCoverageReporterTest, MissingTestCasesIdentification) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Missing");
    ASSERT_EQ(status, StatusCode::OK);

    // Add partial test cases
    FEPMCDCTestCase test1;
    test1.test_id = "MISSING_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 40.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    auto missing = reporter_->identifyMissingTestCases();
    EXPECT_FALSE(missing.empty());

    // Should indicate missing independence pairs
    bool found_independence_needed = false;
    for (const auto& msg : missing) {
        if (msg.find("independence") != std::string::npos ||
            msg.find("Independence") != std::string::npos) {
            found_independence_needed = true;
            break;
        }
    }
    EXPECT_TRUE(found_independence_needed);
}

/**
 * @test Condition independence verification
 * Verifies detection of condition independence
 */
TEST_F(FEPMCDCCoverageReporterTest, ConditionIndependenceVerification) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Independence");
    ASSERT_EQ(status, StatusCode::OK);

    // Record test cases that demonstrate independence for C1
    // C1 changes, C2 stays false, outcome changes
    FEPMCDCTestCase test1;
    test1.test_id = "IND_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 35.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    FEPMCDCTestCase test2;
    test2.test_id = "IND_002";
    test2.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test2.condition_values = {false, false};
    test2.decision_outcome = false;
    test2.passed = true;
    test2.response_time_ms = 30.0;
    test2.timing_compliant = true;
    reporter_->recordTestCase(test2);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    // C1 should show independence (test1 and test2 differ only in C1, outcomes differ)
    auto coverage = reporter_->getDecisionCoverage("FEP_SPEED_ENVELOPE_PROTECTION");
    auto it = coverage.condition_independence_shown.find(0);  // C1
    EXPECT_TRUE(it != coverage.condition_independence_shown.end());
    EXPECT_TRUE(it->second);
}

/**
 * @test Detailed MC/DC analysis
 * Verifies detailed analysis generation
 */
TEST_F(FEPMCDCCoverageReporterTest, DetailedMCDCAnalysis) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Analysis");
    ASSERT_EQ(status, StatusCode::OK);

    FEPMCDCTestCase test1;
    test1.test_id = "ANALYSIS_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 35.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    std::string analysis = reporter_->getDetailedMCDCAnalysis();
    EXPECT_FALSE(analysis.empty());
    EXPECT_NE(analysis.find("Flight Envelope Protection"), std::string::npos);
    EXPECT_NE(analysis.find("MC/DC Coverage"), std::string::npos);
}

/**
 * @test Uncovered decisions listing
 * Verifies retrieval of decisions without full coverage
 */
TEST_F(FEPMCDCCoverageReporterTest, UncoveredDecisions) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Uncovered");
    ASSERT_EQ(status, StatusCode::OK);

    // Add partial coverage
    FEPMCDCTestCase test1;
    test1.test_id = "UNCOV_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 40.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    auto uncovered = reporter_->getUncoveredDecisions();
    EXPECT_FALSE(uncovered.empty());
}

/**
 * @test Coverage data clearing
 * Verifies coverage data can be cleared
 */
TEST_F(FEPMCDCCoverageReporterTest, CoverageDataClearing) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Clear");
    ASSERT_EQ(status, StatusCode::OK);

    FEPMCDCTestCase test1;
    test1.test_id = "CLEAR_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 35.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    // Clear data
    reporter_->clearCoverageData();

    // Coverage should be reset
    EXPECT_EQ(reporter_->getOverallCoverage(), 0.0);
}

/**
 * @test Timing compliance tracking
 * Verifies timing compliance is tracked correctly
 */
TEST_F(FEPMCDCCoverageReporterTest, TimingComplianceTracking) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Timing");
    ASSERT_EQ(status, StatusCode::OK);

    // Compliant test (under 200ms)
    FEPMCDCTestCase test1;
    test1.test_id = "TIMING_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 150.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    // Non-compliant test (over 200ms)
    FEPMCDCTestCase test2;
    test2.test_id = "TIMING_002";
    test2.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test2.condition_values = {false, true};
    test2.decision_outcome = true;
    test2.passed = true;
    test2.response_time_ms = 250.0;
    test2.timing_compliant = false;
    reporter_->recordTestCase(test2);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    auto stats = reporter_->getOverallStatistics();
    EXPECT_EQ(stats.timing_compliant_tests, 1);
    EXPECT_EQ(stats.timing_noncompliant_tests, 1);
    EXPECT_DOUBLE_EQ(stats.timing_compliance_percentage, 50.0);
}

/**
 * @test Timing compliance report generation
 * Verifies timing compliance report is created correctly
 */
TEST_F(FEPMCDCCoverageReporterTest, TimingComplianceReport) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_TimingReport");
    ASSERT_EQ(status, StatusCode::OK);

    FEPMCDCTestCase test1;
    test1.test_id = "TREPORT_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 100.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    std::string report_path = (test_output_dir_ / "timing_compliance.txt").string();
    status = reporter_->generateTimingComplianceReport(report_path);
    EXPECT_EQ(status, StatusCode::OK);

    EXPECT_TRUE(std::filesystem::exists(report_path));

    std::ifstream report_file(report_path);
    std::string content((std::istreambuf_iterator<char>(report_file)),
                        std::istreambuf_iterator<char>());
    report_file.close();

    EXPECT_NE(content.find("Timing Compliance"), std::string::npos);
    EXPECT_NE(content.find("200ms"), std::string::npos);
}

/**
 * @test Test case matrix generation
 * Verifies test case matrix file is created
 */
TEST_F(FEPMCDCCoverageReporterTest, TestCaseMatrixGeneration) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Matrix");
    ASSERT_EQ(status, StatusCode::OK);

    FEPMCDCTestCase test1;
    test1.test_id = "MATRIX_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 50.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    std::string matrix_path = (test_output_dir_ / "test_matrix.txt").string();
    bool success = reporter_->generateTestCaseMatrix("FEP_SPEED_ENVELOPE_PROTECTION", matrix_path);
    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(matrix_path));
}

/**
 * @test MC/DC requirements validation
 * Verifies requirement validation with custom threshold
 */
TEST_F(FEPMCDCCoverageReporterTest, MCDCRequirementsValidation) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    // With no tests, should not validate even at 0%
    EXPECT_FALSE(reporter_->validateMCDCRequirements(100.0));

    status = reporter_->startCoverageCollection("TestSuite_Validate");
    ASSERT_EQ(status, StatusCode::OK);

    // Add partial coverage
    FEPMCDCTestCase test1;
    test1.test_id = "VALIDATE_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 45.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    // Should not meet 100% but might meet lower threshold
    EXPECT_FALSE(reporter_->validateMCDCRequirements(100.0));
}

/**
 * @test Overall statistics calculation
 * Verifies comprehensive statistics are calculated correctly
 */
TEST_F(FEPMCDCCoverageReporterTest, OverallStatisticsCalculation) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_Stats");
    ASSERT_EQ(status, StatusCode::OK);

    FEPMCDCTestCase test1;
    test1.test_id = "STATS_001";
    test1.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    test1.condition_values = {true, false};
    test1.decision_outcome = true;
    test1.passed = true;
    test1.response_time_ms = 80.0;
    test1.timing_compliant = true;
    reporter_->recordTestCase(test1);

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    auto stats = reporter_->getOverallStatistics();
    EXPECT_GT(stats.total_decisions, 0);
    EXPECT_GT(stats.total_conditions, 0);
    EXPECT_EQ(stats.total_test_cases_executed, 1);

    // Coverage by protection type should include SPEED
    EXPECT_NE(stats.coverage_by_protection_type.find("SPEED"),
              stats.coverage_by_protection_type.end());
}

/**
 * @test Factory function
 * Verifies factory function creates valid reporter instance
 */
TEST_F(FEPMCDCCoverageReporterTest, FactoryFunction) {
    auto reporter = createFEPMCDCReporter();
    EXPECT_NE(reporter, nullptr);

    StatusCode status = reporter->initialize(fep_.get());
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @test Thread safety
 * Verifies reporter handles concurrent access
 */
TEST_F(FEPMCDCCoverageReporterTest, ThreadSafety) {
    StatusCode status = reporter_->initialize(fep_.get());
    ASSERT_EQ(status, StatusCode::OK);

    status = reporter_->startCoverageCollection("TestSuite_ThreadSafe");
    ASSERT_EQ(status, StatusCode::OK);

    // Record multiple test cases from multiple threads
    std::vector<std::thread> threads;
    std::atomic<int> success_count{0};

    for (int i = 0; i < 10; ++i) {
        threads.emplace_back([this, i, &success_count]() {
            FEPMCDCTestCase test;
            test.test_id = "THREAD_" + std::to_string(i);
            test.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
            test.condition_values = {i % 2 == 0, i % 3 == 0};
            test.decision_outcome = (i % 2 == 0) || (i % 3 == 0);
            test.passed = true;
            test.response_time_ms = 50.0 + i;
            test.timing_compliant = true;

            if (reporter_->recordTestCase(test) == StatusCode::OK) {
                success_count++;
            }
        });
    }

    for (auto& t : threads) {
        t.join();
    }

    status = reporter_->stopCoverageCollection();
    EXPECT_EQ(status, StatusCode::OK);

    EXPECT_EQ(success_count, 10);
}

