/**
 * @file test_dal_a_sensor_correction_validator.cpp
 * @brief Unit tests for DAL A Sensor Correction Validator (SR-SIF-02)
 *
 * Tests the DALASensorCorrectionValidator class which validates that software
 * performing advanced sensor corrections meets DO-178C DAL A requirements per:
 * - SR-SIF-02: Software performing advanced corrections affecting safety shall
 *              meet DO-178C DAL A for functions with direct effect on safety
 * - CR-SW-01: All DAL A software modules shall achieve MC/DC structural coverage
 * - CR-SW-05: Software requirements traceable to system requirements
 * - CR-SW-08: Test cases traceable to software requirements
 */

#include <gtest/gtest.h>
#include "dal_a_sensor_correction_validator.h"

namespace ap {
namespace validation {
namespace test {

class DALASensorCorrectionValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        validator_ = std::make_unique<DALASensorCorrectionValidator>();

        DALAValidationConfig config;
        config.required_mcdc_coverage = 100.0;
        config.required_condition_coverage = 100.0;
        config.required_decision_coverage = 100.0;
        config.enforce_requirements_trace = true;
        config.enforce_test_case_trace = true;
        config.default_max_execution_us = 1000.0;

        validator_->initialize(config);
    }

    void TearDown() override {
        validator_->shutdown();
    }

    AdvancedCorrectionFunction createTestFunction(
        const std::string& id,
        AdvancedCorrectionCategory category,
        bool requires_dal_a = true) {

        AdvancedCorrectionFunction func;
        func.function_id = id;
        func.function_name = id;
        func.category = category;
        func.source_file = "test_file.cpp";
        func.affects_flight_control = true;
        func.requires_dal_a = requires_dal_a;
        if (requires_dal_a) {
            func.dal_a_justification = "Directly affects flight control per SR-SIF-02";
        }
        return func;
    }

    MCDCCoverageData createCoverageData(double coverage_percent) {
        MCDCCoverageData data;
        data.total_conditions = 100;
        data.covered_conditions = static_cast<uint32_t>(coverage_percent);
        data.total_decisions = 50;
        data.covered_decisions = static_cast<uint32_t>(coverage_percent / 2);
        data.condition_coverage_percent = coverage_percent;
        data.decision_coverage_percent = coverage_percent;
        data.mcdc_coverage_percent = coverage_percent;
        data.meets_dal_a_requirement = (coverage_percent >= 100.0);
        data.analysis_date = std::chrono::system_clock::now();
        return data;
    }

    std::unique_ptr<DALASensorCorrectionValidator> validator_;
};

// ============================================================================
// Initialization Tests
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, InitializationSucceeds) {
    auto new_validator = std::make_unique<DALASensorCorrectionValidator>();

    DALAValidationConfig config;
    config.required_mcdc_coverage = 100.0;

    auto status = new_validator->initialize(config);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    new_validator->shutdown();
}

TEST_F(DALASensorCorrectionValidatorTest, DoubleInitializationFails) {
    DALAValidationConfig config;
    auto status = validator_->initialize(config);
    EXPECT_EQ(status, StatusCode::ALREADY_INITIALIZED);
}

// ============================================================================
// Function Registration Tests
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, RegisterCorrectionFunctionSucceeds) {
    auto func = createTestFunction("kalmanFilterUpdate",
                                   AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);

    auto status = validator_->registerCorrectionFunction(func);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = validator_->getCorrectionFunction("kalmanFilterUpdate");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->function_id, "kalmanFilterUpdate");
    EXPECT_EQ(retrieved->category, AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    EXPECT_TRUE(retrieved->requires_dal_a);
}

TEST_F(DALASensorCorrectionValidatorTest, RegisterFunctionWithEmptyIdFails) {
    AdvancedCorrectionFunction func;
    func.function_id = "";

    auto status = validator_->registerCorrectionFunction(func);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

TEST_F(DALASensorCorrectionValidatorTest, UnregisterFunctionSucceeds) {
    auto func = createTestFunction("testFunc",
                                   AdvancedCorrectionCategory::BIAS_CORRECTION);
    validator_->registerCorrectionFunction(func);

    auto status = validator_->unregisterCorrectionFunction("testFunc");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = validator_->getCorrectionFunction("testFunc");
    EXPECT_FALSE(retrieved.has_value());
}

TEST_F(DALASensorCorrectionValidatorTest, GetFunctionsByCategory) {
    auto fusion_func = createTestFunction("fusionFunc",
                                          AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    auto bias_func = createTestFunction("biasFunc",
                                        AdvancedCorrectionCategory::BIAS_CORRECTION);
    auto voting_func = createTestFunction("votingFunc",
                                          AdvancedCorrectionCategory::VOTING_LOGIC);

    validator_->registerCorrectionFunction(fusion_func);
    validator_->registerCorrectionFunction(bias_func);
    validator_->registerCorrectionFunction(voting_func);

    auto fusion_funcs = validator_->getFunctionsByCategory(
        AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    EXPECT_EQ(fusion_funcs.size(), 1);
    EXPECT_EQ(fusion_funcs[0].function_id, "fusionFunc");

    auto bias_funcs = validator_->getFunctionsByCategory(
        AdvancedCorrectionCategory::BIAS_CORRECTION);
    EXPECT_EQ(bias_funcs.size(), 1);
}

TEST_F(DALASensorCorrectionValidatorTest, GetDALARequiredFunctions) {
    auto dal_a_func = createTestFunction("dalAFunc",
                                         AdvancedCorrectionCategory::VOTING_LOGIC, true);
    auto non_dal_a_func = createTestFunction("nonDalAFunc",
                                             AdvancedCorrectionCategory::QUANTIZATION_CORRECTION, false);

    validator_->registerCorrectionFunction(dal_a_func);
    validator_->registerCorrectionFunction(non_dal_a_func);

    auto dal_a_funcs = validator_->getDALARequiredFunctions();
    EXPECT_EQ(dal_a_funcs.size(), 1);
    EXPECT_EQ(dal_a_funcs[0].function_id, "dalAFunc");
}

// ============================================================================
// MC/DC Coverage Tests (CR-SW-01)
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, UpdateMCDCCoverageSucceeds) {
    auto func = createTestFunction("testFunc",
                                   AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    validator_->registerCorrectionFunction(func);

    auto coverage = createCoverageData(100.0);
    auto status = validator_->updateMCDCCoverage("testFunc", coverage);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = validator_->getMCDCCoverage("testFunc");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->mcdc_coverage_percent, 100.0);
    EXPECT_TRUE(retrieved->meets_dal_a_requirement);
}

TEST_F(DALASensorCorrectionValidatorTest, ValidateMCDCCoverage_MeetsRequirement) {
    auto func = createTestFunction("testFunc",
                                   AdvancedCorrectionCategory::VOTING_LOGIC);
    func.coverage_data = createCoverageData(100.0);
    validator_->registerCorrectionFunction(func);

    bool is_valid = validator_->validateMCDCCoverage("testFunc");
    EXPECT_TRUE(is_valid);
}

TEST_F(DALASensorCorrectionValidatorTest, ValidateMCDCCoverage_BelowRequirement) {
    auto func = createTestFunction("testFunc",
                                   AdvancedCorrectionCategory::VOTING_LOGIC);
    func.coverage_data = createCoverageData(85.0);  // Below 100% requirement
    validator_->registerCorrectionFunction(func);

    bool is_valid = validator_->validateMCDCCoverage("testFunc");
    EXPECT_FALSE(is_valid);
}

TEST_F(DALASensorCorrectionValidatorTest, GetFunctionsWithCoverageGaps) {
    // Function with full coverage
    auto full_coverage_func = createTestFunction("fullCoverageFunc",
                                                 AdvancedCorrectionCategory::VOTING_LOGIC);
    full_coverage_func.coverage_data = createCoverageData(100.0);
    validator_->registerCorrectionFunction(full_coverage_func);

    // Function with coverage gap
    auto gap_func = createTestFunction("gapFunc",
                                       AdvancedCorrectionCategory::VOTING_LOGIC);
    gap_func.coverage_data = createCoverageData(75.0);
    validator_->registerCorrectionFunction(gap_func);

    auto gaps = validator_->getFunctionsWithCoverageGaps();
    EXPECT_EQ(gaps.size(), 1);
    EXPECT_EQ(gaps[0].first, "gapFunc");
    EXPECT_EQ(gaps[0].second, 75.0);
}

// ============================================================================
// Requirements Traceability Tests (CR-SW-05, CR-SW-08)
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, LinkRequirementSucceeds) {
    auto func = createTestFunction("testFunc",
                                   AdvancedCorrectionCategory::CROSS_SENSOR_VALIDATION);
    validator_->registerCorrectionFunction(func);

    auto status = validator_->linkRequirement("testFunc", "SR-SIF-02");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    status = validator_->linkRequirement("testFunc", "FR-SIF-05");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto [reqs, tests] = validator_->getTraceability("testFunc");
    EXPECT_EQ(reqs.size(), 2);
    EXPECT_TRUE(std::find(reqs.begin(), reqs.end(), "SR-SIF-02") != reqs.end());
    EXPECT_TRUE(std::find(reqs.begin(), reqs.end(), "FR-SIF-05") != reqs.end());
}

TEST_F(DALASensorCorrectionValidatorTest, LinkTestCaseSucceeds) {
    auto func = createTestFunction("testFunc",
                                   AdvancedCorrectionCategory::DATA_SOURCE_SELECTION);
    validator_->registerCorrectionFunction(func);

    auto status = validator_->linkTestCase("testFunc", "TC-001");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    status = validator_->linkTestCase("testFunc", "TC-002");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto [reqs, tests] = validator_->getTraceability("testFunc");
    EXPECT_EQ(tests.size(), 2);
}

TEST_F(DALASensorCorrectionValidatorTest, ValidateRequirementsTraceability_NoTrace) {
    auto func = createTestFunction("testFunc",
                                   AdvancedCorrectionCategory::VOTING_LOGIC);
    // No requirement traces added
    validator_->registerCorrectionFunction(func);

    auto issues = validator_->validateRequirementsTraceability("testFunc");
    EXPECT_FALSE(issues.empty());
    EXPECT_TRUE(issues[0].find("CR-SW-05") != std::string::npos);
}

TEST_F(DALASensorCorrectionValidatorTest, ValidateTestCoverage_NoTests) {
    auto func = createTestFunction("testFunc",
                                   AdvancedCorrectionCategory::VOTING_LOGIC);
    // No test case traces added
    validator_->registerCorrectionFunction(func);

    auto issues = validator_->validateTestCoverage("testFunc");
    EXPECT_FALSE(issues.empty());
    EXPECT_TRUE(issues[0].find("CR-SW-08") != std::string::npos);
}

// ============================================================================
// Validation Tests (SR-SIF-02)
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, ValidateFunction_FullCompliance) {
    auto func = createTestFunction("compliantFunc",
                                   AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    func.coverage_data = createCoverageData(100.0);
    func.requirement_trace_ids = {"SR-SIF-02", "FR-SIF-05"};
    func.test_case_ids = {"TC-001", "TC-002"};
    validator_->registerCorrectionFunction(func);

    auto result = validator_->validateFunction("compliantFunc");

    EXPECT_TRUE(result.is_compliant);
    EXPECT_TRUE(result.mcdc_coverage_met);
    EXPECT_TRUE(result.requirements_traced);
    EXPECT_TRUE(result.test_coverage_met);
    EXPECT_TRUE(result.blocking_issues.empty());
    EXPECT_TRUE(result.compliance_status.find("COMPLIANT") != std::string::npos);
}

TEST_F(DALASensorCorrectionValidatorTest, ValidateFunction_CoverageGap) {
    auto func = createTestFunction("incompleteFunc",
                                   AdvancedCorrectionCategory::VOTING_LOGIC);
    func.coverage_data = createCoverageData(80.0);  // Below 100%
    func.requirement_trace_ids = {"SR-SIF-02"};
    func.test_case_ids = {"TC-001"};
    validator_->registerCorrectionFunction(func);

    auto result = validator_->validateFunction("incompleteFunc");

    EXPECT_FALSE(result.is_compliant);
    EXPECT_FALSE(result.mcdc_coverage_met);
    EXPECT_EQ(result.mcdc_coverage_achieved, 80.0);
    EXPECT_FALSE(result.blocking_issues.empty());
    EXPECT_TRUE(result.compliance_status.find("NON-COMPLIANT") != std::string::npos);
}

TEST_F(DALASensorCorrectionValidatorTest, ValidateFunction_MissingTraceability) {
    auto func = createTestFunction("untracedFunc",
                                   AdvancedCorrectionCategory::CROSS_SENSOR_VALIDATION);
    func.coverage_data = createCoverageData(100.0);
    // Missing requirement and test traces
    validator_->registerCorrectionFunction(func);

    auto result = validator_->validateFunction("untracedFunc");

    EXPECT_FALSE(result.is_compliant);
    EXPECT_FALSE(result.requirements_traced);
    EXPECT_FALSE(result.test_coverage_met);
}

TEST_F(DALASensorCorrectionValidatorTest, ValidateAllFunctions) {
    // Add compliant function
    auto compliant = createTestFunction("compliantFunc",
                                        AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    compliant.coverage_data = createCoverageData(100.0);
    compliant.requirement_trace_ids = {"SR-SIF-02"};
    compliant.test_case_ids = {"TC-001"};
    validator_->registerCorrectionFunction(compliant);

    // Add non-compliant function
    auto non_compliant = createTestFunction("nonCompliantFunc",
                                            AdvancedCorrectionCategory::VOTING_LOGIC);
    non_compliant.coverage_data = createCoverageData(50.0);
    validator_->registerCorrectionFunction(non_compliant);

    auto results = validator_->validateAllFunctions();

    EXPECT_EQ(results.size(), 2);
    EXPECT_TRUE(results["compliantFunc"].is_compliant);
    EXPECT_FALSE(results["nonCompliantFunc"].is_compliant);
}

// ============================================================================
// Compliance Statistics Tests
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, GetComplianceStatistics) {
    // Register functions
    auto func1 = createTestFunction("func1",
                                    AdvancedCorrectionCategory::KALMAN_FILTER_FUSION, true);
    func1.coverage_data = createCoverageData(100.0);
    func1.requirement_trace_ids = {"SR-SIF-02"};
    func1.test_case_ids = {"TC-001"};

    auto func2 = createTestFunction("func2",
                                    AdvancedCorrectionCategory::VOTING_LOGIC, true);
    func2.coverage_data = createCoverageData(80.0);

    auto func3 = createTestFunction("func3",
                                    AdvancedCorrectionCategory::QUANTIZATION_CORRECTION, false);
    func3.coverage_data = createCoverageData(50.0);

    validator_->registerCorrectionFunction(func1);
    validator_->registerCorrectionFunction(func2);
    validator_->registerCorrectionFunction(func3);

    // Validate functions
    validator_->validateAllFunctions();

    auto stats = validator_->getComplianceStatistics();

    EXPECT_EQ(stats.total_correction_functions, 3);
    EXPECT_EQ(stats.dal_a_required_functions, 2);
    EXPECT_GE(stats.compliant_functions, 1);
    EXPECT_GE(stats.non_compliant_functions, 1);
}

TEST_F(DALASensorCorrectionValidatorTest, GetNonCompliantFunctions) {
    auto compliant = createTestFunction("compliantFunc",
                                        AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    compliant.coverage_data = createCoverageData(100.0);
    compliant.requirement_trace_ids = {"SR-SIF-02"};
    compliant.test_case_ids = {"TC-001"};
    validator_->registerCorrectionFunction(compliant);

    auto non_compliant = createTestFunction("nonCompliantFunc",
                                            AdvancedCorrectionCategory::VOTING_LOGIC);
    non_compliant.coverage_data = createCoverageData(50.0);
    validator_->registerCorrectionFunction(non_compliant);

    validator_->validateAllFunctions();

    auto non_compliant_list = validator_->getNonCompliantFunctions();

    EXPECT_EQ(non_compliant_list.size(), 1);
    EXPECT_EQ(non_compliant_list[0].first, "nonCompliantFunc");
}

// ============================================================================
// Runtime Monitoring Tests
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, ExecutionMonitoring) {
    auto func = createTestFunction("timedFunc",
                                   AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    validator_->registerCorrectionFunction(func);

    // Simulate multiple executions
    for (int i = 0; i < 10; i++) {
        auto session_id = validator_->startExecutionMonitoring("timedFunc");
        validator_->endExecutionMonitoring(session_id, 100.0 + i * 10);
    }

    auto [min_time, max_time, avg_time] = validator_->getExecutionStatistics("timedFunc");

    EXPECT_EQ(min_time, 100.0);
    EXPECT_EQ(max_time, 190.0);
    EXPECT_GT(avg_time, 0.0);
}

TEST_F(DALASensorCorrectionValidatorTest, CheckTimingCompliance_Pass) {
    auto func = createTestFunction("fastFunc",
                                   AdvancedCorrectionCategory::BIAS_CORRECTION);
    validator_->registerCorrectionFunction(func);

    // Simulate fast executions
    for (int i = 0; i < 5; i++) {
        auto session_id = validator_->startExecutionMonitoring("fastFunc");
        validator_->endExecutionMonitoring(session_id, 500.0);  // 500us
    }

    bool compliant = validator_->checkTimingCompliance("fastFunc", 1000.0);  // 1ms limit
    EXPECT_TRUE(compliant);
}

TEST_F(DALASensorCorrectionValidatorTest, CheckTimingCompliance_Fail) {
    auto func = createTestFunction("slowFunc",
                                   AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    validator_->registerCorrectionFunction(func);

    // Simulate slow executions
    for (int i = 0; i < 5; i++) {
        auto session_id = validator_->startExecutionMonitoring("slowFunc");
        validator_->endExecutionMonitoring(session_id, 2000.0);  // 2ms
    }

    bool compliant = validator_->checkTimingCompliance("slowFunc", 1000.0);  // 1ms limit
    EXPECT_FALSE(compliant);
}

// ============================================================================
// SR-SIF-02 Compliance Report Tests
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, GenerateSRSIF02ComplianceReport) {
    // Register DAL A required functions
    auto func = createTestFunction("kalmanUpdate",
                                   AdvancedCorrectionCategory::KALMAN_FILTER_FUSION);
    func.coverage_data = createCoverageData(100.0);
    func.requirement_trace_ids = {"SR-SIF-02", "FR-SIF-05"};
    func.test_case_ids = {"TC-001"};
    validator_->registerCorrectionFunction(func);

    validator_->validateFunction("kalmanUpdate");

    std::string report = validator_->generateSRSIF02ComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("SR-SIF-02") != std::string::npos);
    EXPECT_TRUE(report.find("DAL A") != std::string::npos);
    EXPECT_TRUE(report.find("MC/DC") != std::string::npos);
    EXPECT_TRUE(report.find("CR-SW-01") != std::string::npos);
}

// ============================================================================
// Factory Tests
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, FactoryCreatesStandardValidator) {
    auto std_validator = DALASensorCorrectionValidatorFactory::createStandardValidator();
    ASSERT_NE(std_validator, nullptr);
    std_validator->shutdown();
}

TEST_F(DALASensorCorrectionValidatorTest, FactoryCreatesStandardFunction) {
    auto func = DALASensorCorrectionValidatorFactory::createStandardFunction(
        AdvancedCorrectionCategory::VOTING_LOGIC,
        "executeSensorVoting",
        "src/validation/sensor_voting.cpp");

    EXPECT_EQ(func.function_id, "executeSensorVoting");
    EXPECT_EQ(func.category, AdvancedCorrectionCategory::VOTING_LOGIC);
    EXPECT_TRUE(func.requires_dal_a);  // Voting logic requires DAL A
}

TEST_F(DALASensorCorrectionValidatorTest, FactoryRegistersStandardFunctions) {
    auto std_validator = DALASensorCorrectionValidatorFactory::createStandardValidator();

    DALASensorCorrectionValidatorFactory::registerStandardFusionFunctions(*std_validator);
    DALASensorCorrectionValidatorFactory::registerStandardCalibrationFunctions(*std_validator);
    DALASensorCorrectionValidatorFactory::registerStandardValidationFunctions(*std_validator);

    auto all_funcs = std_validator->getAllCorrectionFunctions();
    EXPECT_GE(all_funcs.size(), 6);  // At least 6 standard functions

    // Verify DAL A functions are registered
    auto dal_a_funcs = std_validator->getDALARequiredFunctions();
    EXPECT_GE(dal_a_funcs.size(), 4);  // Several fusion and validation functions require DAL A

    std_validator->shutdown();
}

// ============================================================================
// Callback Tests
// ============================================================================

TEST_F(DALASensorCorrectionValidatorTest, ComplianceViolationCallback) {
    bool callback_called = false;
    std::string callback_func_id;
    std::string callback_type;

    validator_->setComplianceViolationCallback(
        [&](const std::string& func_id, const std::string& type, const std::string& details) {
            callback_called = true;
            callback_func_id = func_id;
            callback_type = type;
        });

    // Register non-compliant DAL A function
    auto func = createTestFunction("nonCompliantFunc",
                                   AdvancedCorrectionCategory::VOTING_LOGIC, true);
    func.coverage_data = createCoverageData(50.0);  // Below requirement
    validator_->registerCorrectionFunction(func);

    validator_->validateFunction("nonCompliantFunc");

    EXPECT_TRUE(callback_called);
    EXPECT_EQ(callback_func_id, "nonCompliantFunc");
}

TEST_F(DALASensorCorrectionValidatorTest, CoverageThresholdCallback) {
    bool callback_called = false;
    std::string callback_func_id;
    double callback_current;
    double callback_required;

    validator_->setCoverageThresholdCallback(
        [&](const std::string& func_id, double current, double required) {
            callback_called = true;
            callback_func_id = func_id;
            callback_current = current;
            callback_required = required;
        });

    // Register function with low coverage
    auto func = createTestFunction("lowCoverageFunc",
                                   AdvancedCorrectionCategory::KALMAN_FILTER_FUSION, true);
    validator_->registerCorrectionFunction(func);

    // Update with low coverage - should trigger callback
    auto coverage = createCoverageData(75.0);
    validator_->updateMCDCCoverage("lowCoverageFunc", coverage);

    EXPECT_TRUE(callback_called);
    EXPECT_EQ(callback_func_id, "lowCoverageFunc");
    EXPECT_EQ(callback_current, 75.0);
    EXPECT_EQ(callback_required, 100.0);
}

} // namespace test
} // namespace validation
} // namespace ap
