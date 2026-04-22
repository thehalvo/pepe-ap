/**
 * @file automated_test_case_generator_test.cpp
 * @brief Unit tests for the Automated Test Case Generator
 *
 * DO-178C DAL A Verification Evidence:
 * - [VR-FCC-02]: Structural coverage analysis shall meet DO-178C DAL A/B guidelines
 *                with no missed or partial paths for flight critical logic
 * - [CR-SW-01]: All DAL A software modules shall achieve MC/DC structural coverage
 * - [CR-SW-08]: Test cases shall be traceable to software requirements per DO-178C
 *
 * This test suite validates that the automated test case generator correctly:
 * - Parses coverage gap data from MC/DC reporters
 * - Generates valid C++ test fixtures and test cases
 * - Produces DO-178C compliant documentation
 * - Creates executable test code that targets identified coverage gaps
 */

#include <gtest/gtest.h>
#include "automated_test_case_generator.h"
#include <filesystem>
#include <fstream>

namespace ap {
namespace test {

using namespace testing;

/**
 * @class AutomatedTestCaseGeneratorTest
 * @brief Test fixture for AutomatedTestCaseGenerator
 */
class AutomatedTestCaseGeneratorTest : public ::testing::Test {
protected:
    void SetUp() override {
        generator_ = createTestCaseGenerator();

        // Create test configuration
        config_.output_directory = test_output_dir_;
        config_.test_file_prefix = "test_generated_";
        config_.namespace_name = "ap::test::generated";
        config_.generate_fixtures = true;
        config_.generate_mocks = false;
        config_.include_timing_tests = true;
        config_.include_certification_docs = true;
        config_.generate_cmake = false;
        config_.target_dal = DevelopmentAssuranceLevel::DAL_A;
        config_.max_tests_per_file = 50;
        config_.use_parametrized_tests = false;
        config_.base_fixture_class = "::testing::Test";

        // Ensure test output directory exists
        std::filesystem::create_directories(test_output_dir_);
    }

    void TearDown() override {
        // Clean up test output directory
        std::filesystem::remove_all(test_output_dir_);
    }

    CoverageGap createSampleCoverageGap(
        const std::string& decision_id = "test_decision_1",
        const std::string& component = "flight_control_computers") {

        CoverageGap gap;
        gap.decision_id = decision_id;
        gap.file_path = "src/" + component + "/test_file.cpp";
        gap.line_number = 100;
        gap.function_name = "testFunction";
        gap.decision_expression = "(a && b) || c";
        gap.conditions = {"a", "b", "c"};
        gap.missing_combination = {true, false, true};
        gap.gap_description = "Test case: a=T, b=F, c=T";
        gap.requirement_trace = "VR-FCC-02";
        gap.dal = DevelopmentAssuranceLevel::DAL_A;
        gap.is_independence_gap = false;
        gap.uncovered_condition_index = 0;

        return gap;
    }

    std::string createSampleCoverageDataXML() {
        return R"(<?xml version="1.0" encoding="UTF-8"?>
<MCDCCoverageData>
  <Decision id="test_decision_1">
    <File>src/flight_control_computers/test_file.cpp</File>
    <Line>100</Line>
    <Function>testFunction</Function>
    <Expression>(sensor_valid &amp;&amp; value_in_range)</Expression>
    <Condition expression="sensor_valid"/>
    <Condition expression="value_in_range"/>
    <TestCase id="1">
      <Conditions>TF</Conditions>
      <Outcome>F</Outcome>
    </TestCase>
  </Decision>
</MCDCCoverageData>)";
    }

    std::unique_ptr<AutomatedTestCaseGenerator> generator_;
    TestGenerationConfig config_;
    const std::string test_output_dir_ = "/tmp/ap_test_generator_test";
};

/**
 * @test Initialization_Success
 * @brief Test that the generator initializes successfully with valid config
 */
TEST_F(AutomatedTestCaseGeneratorTest, Initialization_Success) {
    StatusCode result = generator_->initialize(config_);

    EXPECT_EQ(result, StatusCode::OK);

    TestGenerationConfig retrieved_config = generator_->getConfig();
    EXPECT_EQ(retrieved_config.output_directory, config_.output_directory);
    EXPECT_EQ(retrieved_config.target_dal, DevelopmentAssuranceLevel::DAL_A);
}

/**
 * @test AddCoverageGap_ValidGap
 * @brief Test adding a valid coverage gap
 */
TEST_F(AutomatedTestCaseGeneratorTest, AddCoverageGap_ValidGap) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    StatusCode result = generator_->addCoverageGap(gap);

    EXPECT_EQ(result, StatusCode::OK);

    std::vector<CoverageGap> gaps = generator_->getCoverageGaps();
    EXPECT_EQ(gaps.size(), 1);
    EXPECT_EQ(gaps[0].decision_id, "test_decision_1");
}

/**
 * @test AddCoverageGap_InvalidGap_EmptyDecisionId
 * @brief Test that invalid gaps with empty decision_id are rejected
 */
TEST_F(AutomatedTestCaseGeneratorTest, AddCoverageGap_InvalidGap_EmptyDecisionId) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    gap.decision_id = "";

    StatusCode result = generator_->addCoverageGap(gap);

    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_TRUE(generator_->getCoverageGaps().empty());
}

/**
 * @test AddCoverageGap_InvalidGap_NoConditions
 * @brief Test that gaps without conditions are rejected
 */
TEST_F(AutomatedTestCaseGeneratorTest, AddCoverageGap_InvalidGap_NoConditions) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    gap.conditions.clear();

    StatusCode result = generator_->addCoverageGap(gap);

    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @test AddGapsFromDecisionResult_MultipleGaps
 * @brief Test adding multiple gaps from decision result
 */
TEST_F(AutomatedTestCaseGeneratorTest, AddGapsFromDecisionResult_MultipleGaps) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    std::vector<std::string> conditions = {"sensor_valid", "range_ok", "rate_ok"};
    std::vector<std::string> missing_cases = {
        "Test case: sensor_valid=T, range_ok=F, rate_ok=T",
        "Test case: sensor_valid=F, range_ok=T, rate_ok=T"
    };

    size_t added = generator_->addGapsFromDecisionResult(
        "fcc_sensor_validation",
        conditions,
        missing_cases,
        "src/flight_control_computers/sensor.cpp",
        150,
        "validateSensorInput",
        DevelopmentAssuranceLevel::DAL_A
    );

    EXPECT_EQ(added, 2);
    EXPECT_EQ(generator_->getCoverageGaps().size(), 2);
}

/**
 * @test GenerateTestCases_EmptyGaps
 * @brief Test that generating tests with no gaps returns failure
 */
TEST_F(AutomatedTestCaseGeneratorTest, GenerateTestCases_EmptyGaps) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();

    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.error_message.empty());
}

/**
 * @test GenerateTestCases_SingleGap
 * @brief Test generating a test case from a single gap
 */
TEST_F(AutomatedTestCaseGeneratorTest, GenerateTestCases_SingleGap) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();

    EXPECT_TRUE(result.success);
    EXPECT_GE(result.fixtures.size(), 1);
    EXPECT_EQ(result.statistics.test_cases_generated, 1);
    EXPECT_EQ(result.statistics.total_gaps_analyzed, 1);
}

/**
 * @test GenerateTestCases_MultipleComponents
 * @brief Test generating tests for multiple components
 */
TEST_F(AutomatedTestCaseGeneratorTest, GenerateTestCases_MultipleComponents) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    // Add gaps for different components
    CoverageGap fcc_gap = createSampleCoverageGap("fcc_decision", "flight_control_computers");
    CoverageGap fep_gap = createSampleCoverageGap("fep_decision", "flight_envelope_protection");
    CoverageGap sps_gap = createSampleCoverageGap("sps_decision", "stall_protection");

    ASSERT_EQ(generator_->addCoverageGap(fcc_gap), StatusCode::OK);
    ASSERT_EQ(generator_->addCoverageGap(fep_gap), StatusCode::OK);
    ASSERT_EQ(generator_->addCoverageGap(sps_gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.fixtures.size(), 3); // One fixture per component
    EXPECT_EQ(result.statistics.test_cases_generated, 3);
    EXPECT_EQ(result.statistics.tests_by_component.size(), 3);
}

/**
 * @test GenerateTestCasesForDecision_Specific
 * @brief Test generating tests for a specific decision
 */
TEST_F(AutomatedTestCaseGeneratorTest, GenerateTestCasesForDecision_Specific) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    // Add multiple gaps
    CoverageGap gap1 = createSampleCoverageGap("decision_1", "flight_control_computers");
    CoverageGap gap2 = createSampleCoverageGap("decision_2", "flight_control_computers");

    ASSERT_EQ(generator_->addCoverageGap(gap1), StatusCode::OK);
    ASSERT_EQ(generator_->addCoverageGap(gap2), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCasesForDecision("decision_1");

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.statistics.test_cases_generated, 1);
}

/**
 * @test GenerateTestCasesForComponent_Specific
 * @brief Test generating tests for a specific component
 */
TEST_F(AutomatedTestCaseGeneratorTest, GenerateTestCasesForComponent_Specific) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap fcc_gap1 = createSampleCoverageGap("fcc_1", "flight_control_computers");
    CoverageGap fcc_gap2 = createSampleCoverageGap("fcc_2", "flight_control_computers");
    CoverageGap fep_gap = createSampleCoverageGap("fep_1", "flight_envelope_protection");

    ASSERT_EQ(generator_->addCoverageGap(fcc_gap1), StatusCode::OK);
    ASSERT_EQ(generator_->addCoverageGap(fcc_gap2), StatusCode::OK);
    ASSERT_EQ(generator_->addCoverageGap(fep_gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCasesForComponent("flight_control_computers");

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.statistics.test_cases_generated, 2);
    EXPECT_EQ(result.fixtures.size(), 1);
}

/**
 * @test WriteTestFiles_CreatesFiles
 * @brief Test that test files are created correctly
 */
TEST_F(AutomatedTestCaseGeneratorTest, WriteTestFiles_CreatesFiles) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();
    ASSERT_TRUE(result.success);

    StatusCode write_status = generator_->writeTestFiles(result);
    EXPECT_EQ(write_status, StatusCode::OK);

    // Verify files were created
    EXPECT_FALSE(result.fixtures.empty());
    for (const auto& file : result.generated_files) {
        EXPECT_TRUE(std::filesystem::exists(file));
    }
}

/**
 * @test GeneratedTestCase_HasValidDocumentation
 * @brief Test that generated test cases have DO-178C compliant documentation
 */
TEST_F(AutomatedTestCaseGeneratorTest, GeneratedTestCase_HasValidDocumentation) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    gap.requirement_trace = "VR-FCC-02";
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();
    ASSERT_TRUE(result.success);
    ASSERT_FALSE(result.fixtures.empty());
    ASSERT_FALSE(result.fixtures[0].test_cases.empty());

    const GeneratedTestCase& test = result.fixtures[0].test_cases[0];

    // Verify documentation contains required elements
    EXPECT_FALSE(test.documentation.empty());
    EXPECT_NE(test.documentation.find("DO-178C"), std::string::npos);
    EXPECT_NE(test.documentation.find("MC/DC"), std::string::npos);
    EXPECT_NE(test.documentation.find("VR-FCC-02"), std::string::npos);
}

/**
 * @test GeneratedTestCase_HasValidSetupCode
 * @brief Test that generated test cases have valid setup code
 */
TEST_F(AutomatedTestCaseGeneratorTest, GeneratedTestCase_HasValidSetupCode) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    gap.conditions = {"airspeed > 100", "altitude < 15000", "sensor_valid"};
    gap.missing_combination = {true, false, true};
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();
    ASSERT_TRUE(result.success);
    ASSERT_FALSE(result.fixtures.empty());
    ASSERT_FALSE(result.fixtures[0].test_cases.empty());

    const GeneratedTestCase& test = result.fixtures[0].test_cases[0];

    // Verify setup code contains condition setup
    EXPECT_FALSE(test.setup_code.empty());
    EXPECT_NE(test.setup_code.find("Setup test conditions"), std::string::npos);
}

/**
 * @test GeneratedTestCase_HasValidVerificationCode
 * @brief Test that generated test cases have valid verification code
 */
TEST_F(AutomatedTestCaseGeneratorTest, GeneratedTestCase_HasValidVerificationCode) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();
    ASSERT_TRUE(result.success);
    ASSERT_FALSE(result.fixtures.empty());
    ASSERT_FALSE(result.fixtures[0].test_cases.empty());

    const GeneratedTestCase& test = result.fixtures[0].test_cases[0];

    // Verify verification code contains EXPECT statements
    EXPECT_FALSE(test.verification_code.empty());
    EXPECT_NE(test.verification_code.find("EXPECT"), std::string::npos);
}

/**
 * @test ValidateTestSyntax_ValidCase
 * @brief Test syntax validation for valid test cases
 */
TEST_F(AutomatedTestCaseGeneratorTest, ValidateTestSyntax_ValidCase) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();
    ASSERT_TRUE(result.success);
    ASSERT_FALSE(result.fixtures.empty());
    ASSERT_FALSE(result.fixtures[0].test_cases.empty());

    const GeneratedTestCase& test = result.fixtures[0].test_cases[0];
    bool valid = generator_->validateTestSyntax(test);

    EXPECT_TRUE(valid);
}

/**
 * @test EstimateCoverageImprovement_CalculatesCorrectly
 * @brief Test coverage improvement estimation
 */
TEST_F(AutomatedTestCaseGeneratorTest, EstimateCoverageImprovement_CalculatesCorrectly) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    // Add multiple gaps
    for (int i = 0; i < 5; i++) {
        CoverageGap gap = createSampleCoverageGap("decision_" + std::to_string(i));
        ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);
    }

    double improvement = generator_->estimateCoverageImprovement();

    EXPECT_GT(improvement, 0.0);
    EXPECT_LE(improvement, 100.0);
}

/**
 * @test GetComponentFixtureTemplate_FCC
 * @brief Test fixture template generation for FCC component
 */
TEST_F(AutomatedTestCaseGeneratorTest, GetComponentFixtureTemplate_FCC) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    GeneratedTestFixture fixture = generator_->getComponentFixtureTemplate("flight_control_computers");

    EXPECT_EQ(fixture.target_component, "flight_control_computers");
    EXPECT_EQ(fixture.base_class, "MCDCFlightControlComputerTest");
    EXPECT_FALSE(fixture.includes.empty());
}

/**
 * @test GetGapsForComponent_FiltersCorrectly
 * @brief Test filtering gaps by component
 */
TEST_F(AutomatedTestCaseGeneratorTest, GetGapsForComponent_FiltersCorrectly) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap fcc_gap = createSampleCoverageGap("fcc_1", "flight_control_computers");
    CoverageGap fep_gap = createSampleCoverageGap("fep_1", "flight_envelope_protection");

    ASSERT_EQ(generator_->addCoverageGap(fcc_gap), StatusCode::OK);
    ASSERT_EQ(generator_->addCoverageGap(fep_gap), StatusCode::OK);

    std::vector<CoverageGap> fcc_gaps = generator_->getGapsForComponent("flight_control_computers");

    EXPECT_EQ(fcc_gaps.size(), 1);
    EXPECT_EQ(fcc_gaps[0].decision_id, "fcc_1");
}

/**
 * @test ClearCoverageGaps_ClearsAll
 * @brief Test that clearCoverageGaps removes all gaps
 */
TEST_F(AutomatedTestCaseGeneratorTest, ClearCoverageGaps_ClearsAll) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);
    EXPECT_FALSE(generator_->getCoverageGaps().empty());

    generator_->clearCoverageGaps();

    EXPECT_TRUE(generator_->getCoverageGaps().empty());
}

/**
 * @test GenerateCertificationEvidence_CreatesXML
 * @brief Test certification evidence generation
 */
TEST_F(AutomatedTestCaseGeneratorTest, GenerateCertificationEvidence_CreatesXML) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();
    ASSERT_TRUE(result.success);

    std::string evidence_file = test_output_dir_ + "/certification_evidence.xml";
    StatusCode status = generator_->generateCertificationEvidence(result, evidence_file);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(std::filesystem::exists(evidence_file));

    // Verify XML content
    std::ifstream file(evidence_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_NE(content.find("CertificationEvidence"), std::string::npos);
    EXPECT_NE(content.find("DO-178C"), std::string::npos);
    EXPECT_NE(content.find("MC/DC"), std::string::npos);
}

/**
 * @test CreateConfigForDAL_DALA
 * @brief Test configuration preset for DAL A
 */
TEST_F(AutomatedTestCaseGeneratorTest, CreateConfigForDAL_DALA) {
    TestGenerationConfig config = createConfigForDAL(
        DevelopmentAssuranceLevel::DAL_A,
        "/tmp/test_output"
    );

    EXPECT_EQ(config.target_dal, DevelopmentAssuranceLevel::DAL_A);
    EXPECT_TRUE(config.include_timing_tests);
    EXPECT_TRUE(config.include_certification_docs);
    EXPECT_EQ(config.output_directory, "/tmp/test_output");
}

/**
 * @test IndependenceGap_Detection
 * @brief Test detection of MC/DC independence gaps
 */
TEST_F(AutomatedTestCaseGeneratorTest, IndependenceGap_Detection) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    std::vector<std::string> conditions = {"a", "b", "c"};
    std::vector<std::string> missing_cases = {
        "Condition 'b': Independence NOT shown - missing test case"
    };

    size_t added = generator_->addGapsFromDecisionResult(
        "independence_test",
        conditions,
        missing_cases,
        "src/flight_control_computers/test.cpp",
        200,
        "testIndependence",
        DevelopmentAssuranceLevel::DAL_A
    );

    EXPECT_EQ(added, 1);

    std::vector<CoverageGap> gaps = generator_->getCoverageGaps();
    ASSERT_EQ(gaps.size(), 1);
    EXPECT_TRUE(gaps[0].is_independence_gap);
}

/**
 * @test GeneratedTestName_UniquePerGap
 * @brief Test that generated test names are unique
 */
TEST_F(AutomatedTestCaseGeneratorTest, GeneratedTestName_UniquePerGap) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    // Add multiple gaps for the same function
    for (int i = 0; i < 5; i++) {
        CoverageGap gap = createSampleCoverageGap("same_decision");
        gap.missing_combination = {i % 2 == 0, i % 3 == 0, i % 5 == 0};
        ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);
    }

    TestGenerationResult result = generator_->generateTestCases();
    ASSERT_TRUE(result.success);
    ASSERT_FALSE(result.fixtures.empty());

    // Collect all test names
    std::set<std::string> test_names;
    for (const auto& test : result.fixtures[0].test_cases) {
        EXPECT_TRUE(test_names.insert(test.test_name).second)
            << "Duplicate test name: " << test.test_name;
    }
}

/**
 * @test CertificationReport_TraceabilityMatrix
 * @brief Test that certification report includes traceability matrix
 */
TEST_F(AutomatedTestCaseGeneratorTest, CertificationReport_TraceabilityMatrix) {
    ASSERT_EQ(generator_->initialize(config_), StatusCode::OK);

    CoverageGap gap = createSampleCoverageGap();
    gap.requirement_trace = "VR-FCC-02";
    ASSERT_EQ(generator_->addCoverageGap(gap), StatusCode::OK);

    TestGenerationResult result = generator_->generateTestCases();
    ASSERT_TRUE(result.success);

    EXPECT_FALSE(result.certification_report.empty());
    EXPECT_NE(result.certification_report.find("TraceabilityMatrix"), std::string::npos);
    EXPECT_NE(result.certification_report.find("VR-FCC-02"), std::string::npos);
}

} // namespace test
} // namespace ap
