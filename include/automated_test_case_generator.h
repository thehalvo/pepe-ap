#ifndef AUTOMATED_TEST_CASE_GENERATOR_H
#define AUTOMATED_TEST_CASE_GENERATOR_H

/**
 * @file automated_test_case_generator.h
 * @brief Automated Test Case Generator from MC/DC Coverage Gaps
 *
 * DO-178C DAL A Verification Evidence:
 * - [VR-FCC-02]: Structural coverage analysis shall meet DO-178C DAL A/B guidelines
 *                with no missed or partial paths for flight critical logic
 * - [DR-FCC-02]: Software shall achieve MC/DC (Modified Condition/Decision Coverage)
 *                for DAL A allocation
 * - [CR-SW-01]: All DAL A software modules shall achieve MC/DC structural coverage
 * - [CR-SW-08]: Test cases shall be traceable to software requirements per DO-178C objectives
 *
 * This module takes identified coverage gaps from MC/DC analysis tools and generates
 * compilable test code, test fixtures, and executable test cases to fill coverage holes.
 * It integrates with fcc_mcdc_coverage_reporter, fep_mcdc_coverage_reporter, and
 * mcdc_proof_generator to provide a complete test generation pipeline.
 */

#include "ap_types.h"
#include "certification.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <set>
#include <functional>

namespace ap {

/**
 * @brief Represents a single condition in a decision point
 */
struct TestCondition {
    std::string name;               // Condition variable name
    std::string expression;         // Full condition expression
    std::string type;               // Data type (bool, int, double, etc.)
    bool required_value;            // Value needed for this test case
    std::string setup_code;         // Code to set up this condition value
    std::string verification_code;  // Code to verify this condition
};

/**
 * @brief Represents a test vector for MC/DC coverage
 */
struct MCDCTestVector {
    std::string decision_id;                    // Decision identifier
    std::vector<bool> condition_values;         // Values for each condition
    bool expected_decision_outcome;             // Expected outcome of the decision
    size_t mcdc_pair_index;                     // Index of the paired test vector
    size_t condition_showing_independence;      // Which condition this pair demonstrates
    std::string description;                    // Human readable description
    bool covers_true_outcome;                   // True if this covers the true branch
    bool covers_false_outcome;                  // True if this covers the false branch
};

/**
 * @brief Represents a generated test case
 */
struct GeneratedTestCase {
    std::string test_name;                      // Google Test compliant test name
    std::string test_fixture_name;              // Test fixture class name
    std::string decision_id;                    // Associated decision ID
    std::string requirement_id;                 // Traced requirement ID
    MCDCTestVector test_vector;                 // The test vector being covered
    std::vector<TestCondition> conditions;      // Conditions to set up
    std::string setup_code;                     // Test setup code
    std::string execution_code;                 // Test execution code
    std::string verification_code;              // Test verification code (EXPECT/ASSERT)
    std::string teardown_code;                  // Test teardown code
    std::string documentation;                  // DO-178C documentation comment
    std::vector<std::string> includes;          // Required header includes
    std::vector<std::string> dependencies;      // Dependencies on other tests
    DevelopmentAssuranceLevel dal;              // DAL level for this test
};

/**
 * @brief Represents a generated test fixture
 */
struct GeneratedTestFixture {
    std::string fixture_name;                   // Test fixture class name
    std::string base_class;                     // Base class to inherit from
    std::string target_component;               // Component being tested (FCC, FEP, etc.)
    std::vector<std::string> member_variables;  // Member variables
    std::string setup_code;                     // SetUp() method body
    std::string teardown_code;                  // TearDown() method body
    std::vector<std::string> helper_methods;    // Helper method definitions
    std::vector<std::string> includes;          // Required header includes
    std::vector<GeneratedTestCase> test_cases;  // Test cases using this fixture
    std::string documentation;                  // Documentation comment
};

/**
 * @brief Coverage gap information from MC/DC analysis
 */
struct CoverageGap {
    std::string decision_id;                    // Decision identifier
    std::string file_path;                      // Source file path
    size_t line_number;                         // Line number
    std::string function_name;                  // Function name
    std::string decision_expression;            // Decision expression
    std::vector<std::string> conditions;        // Condition expressions
    std::vector<bool> missing_combination;      // Missing condition combination
    std::string gap_description;                // Description of the gap
    std::string requirement_trace;              // Associated requirement
    DevelopmentAssuranceLevel dal;              // DAL level
    bool is_independence_gap;                   // True if MC/DC independence not shown
    size_t uncovered_condition_index;           // Which condition lacks independence
};

/**
 * @brief Configuration for test generation
 */
struct TestGenerationConfig {
    std::string output_directory;               // Output directory for generated tests
    std::string test_file_prefix;               // Prefix for generated test files
    std::string namespace_name;                 // Namespace for generated code
    bool generate_fixtures;                     // Generate test fixtures
    bool generate_mocks;                        // Generate mock objects
    bool include_timing_tests;                  // Include timing verification
    bool include_certification_docs;            // Include DO-178C documentation
    bool generate_cmake;                        // Generate CMakeLists.txt entries
    DevelopmentAssuranceLevel target_dal;       // Target DAL for test rigor
    size_t max_tests_per_file;                  // Maximum tests per file
    bool use_parametrized_tests;                // Use Google Test INSTANTIATE_TEST_SUITE_P
    std::string base_fixture_class;             // Base fixture class to inherit
    std::vector<std::string> extra_includes;    // Additional includes
};

/**
 * @brief Statistics for test generation
 */
struct TestGenerationStatistics {
    size_t total_gaps_analyzed;                 // Total coverage gaps analyzed
    size_t test_cases_generated;                // Test cases generated
    size_t test_fixtures_generated;             // Test fixtures generated
    size_t test_files_generated;                // Test files generated
    size_t conditions_covered;                  // Conditions covered
    size_t decisions_covered;                   // Decisions covered
    double estimated_coverage_improvement;      // Estimated coverage improvement
    std::map<std::string, size_t> tests_by_component;  // Tests per component
    std::map<std::string, size_t> tests_by_dal;        // Tests per DAL level
    std::chrono::milliseconds generation_time;  // Time taken for generation
};

/**
 * @brief Result of test generation
 */
struct TestGenerationResult {
    bool success;                               // Overall success
    std::string error_message;                  // Error message if failed
    std::vector<GeneratedTestFixture> fixtures; // Generated fixtures
    std::vector<std::string> generated_files;   // Paths to generated files
    TestGenerationStatistics statistics;        // Generation statistics
    std::string certification_report;           // DO-178C certification report
    std::vector<std::string> warnings;          // Non fatal warnings
};

/**
 * @brief Callback for test generation progress
 */
using TestGenerationProgressCallback = std::function<void(
    size_t current, size_t total, const std::string& message)>;

/**
 * @brief Automated Test Case Generator
 *
 * Takes identified MC/DC coverage gaps and generates compilable test code,
 * test fixtures, and executable test cases. Integrates with coverage reporters
 * to provide a complete test generation pipeline for DO-178C compliance.
 *
 * @requirement [VR-FCC-02] Structural coverage analysis shall meet DO-178C DAL A/B
 *              guidelines with no missed or partial paths for flight critical logic
 * @requirement [CR-SW-08] Test cases shall be traceable to software requirements
 *
 * DAL: A (verification tool)
 */
class AutomatedTestCaseGenerator {
public:
    AutomatedTestCaseGenerator();
    ~AutomatedTestCaseGenerator() = default;

    /**
     * @brief Initialize the test generator with configuration
     * @param config Test generation configuration
     * @return Status code
     */
    StatusCode initialize(const TestGenerationConfig& config);

    /**
     * @brief Load coverage gaps from MC/DC coverage reporter data
     * @param coverage_data_path Path to coverage data file (XML or JSON)
     * @return Number of gaps loaded
     */
    size_t loadCoverageGaps(const std::string& coverage_data_path);

    /**
     * @brief Add a coverage gap manually
     * @param gap Coverage gap to add
     * @return Status code
     */
    StatusCode addCoverageGap(const CoverageGap& gap);

    /**
     * @brief Add coverage gaps from decision coverage result
     * @param decision_id Decision identifier
     * @param conditions Condition expressions
     * @param missing_test_cases Missing test case descriptions
     * @param file_path Source file path
     * @param line_number Line number
     * @param function_name Function name
     * @param dal DAL level
     * @return Number of gaps added
     */
    size_t addGapsFromDecisionResult(
        const std::string& decision_id,
        const std::vector<std::string>& conditions,
        const std::vector<std::string>& missing_test_cases,
        const std::string& file_path,
        size_t line_number,
        const std::string& function_name,
        DevelopmentAssuranceLevel dal
    );

    /**
     * @brief Generate test cases for all loaded coverage gaps
     * @param progress_callback Optional progress callback
     * @return Test generation result
     */
    TestGenerationResult generateTestCases(
        TestGenerationProgressCallback progress_callback = nullptr
    );

    /**
     * @brief Generate test cases for a specific decision
     * @param decision_id Decision identifier
     * @return Test generation result for that decision
     */
    TestGenerationResult generateTestCasesForDecision(const std::string& decision_id);

    /**
     * @brief Generate test cases for a specific component
     * @param component Component name (FCC, FEP, SPS, etc.)
     * @return Test generation result for that component
     */
    TestGenerationResult generateTestCasesForComponent(const std::string& component);

    /**
     * @brief Write generated tests to files
     * @param result Test generation result
     * @return Status code
     */
    StatusCode writeTestFiles(const TestGenerationResult& result);

    /**
     * @brief Generate CMakeLists.txt entries for the tests
     * @param result Test generation result
     * @param cmake_file Path to CMakeLists.txt file
     * @return Status code
     */
    StatusCode generateCMakeEntries(
        const TestGenerationResult& result,
        const std::string& cmake_file
    );

    /**
     * @brief Generate certification evidence for the generated tests
     * @param result Test generation result
     * @param output_path Path for evidence file
     * @return Status code
     */
    StatusCode generateCertificationEvidence(
        const TestGenerationResult& result,
        const std::string& output_path
    );

    /**
     * @brief Get the current configuration
     * @return Current configuration
     */
    TestGenerationConfig getConfig() const;

    /**
     * @brief Get all loaded coverage gaps
     * @return Vector of coverage gaps
     */
    std::vector<CoverageGap> getCoverageGaps() const;

    /**
     * @brief Get coverage gaps for a specific component
     * @param component Component name
     * @return Vector of coverage gaps for that component
     */
    std::vector<CoverageGap> getGapsForComponent(const std::string& component) const;

    /**
     * @brief Clear all loaded coverage gaps
     */
    void clearCoverageGaps();

    /**
     * @brief Validate generated test code syntax
     * @param test_case Test case to validate
     * @return true if syntax is valid
     */
    bool validateTestSyntax(const GeneratedTestCase& test_case) const;

    /**
     * @brief Estimate coverage improvement from generated tests
     * @return Estimated coverage improvement percentage
     */
    double estimateCoverageImprovement() const;

    /**
     * @brief Get component specific test fixture template
     * @param component Component name
     * @return Base fixture template for the component
     */
    GeneratedTestFixture getComponentFixtureTemplate(const std::string& component) const;

private:
    TestGenerationConfig config_;
    std::vector<CoverageGap> coverage_gaps_;
    std::map<std::string, std::vector<CoverageGap>> gaps_by_decision_;
    std::map<std::string, std::vector<CoverageGap>> gaps_by_component_;
    bool initialized_ = false;

    /**
     * @brief Generate test case for a single coverage gap
     * @param gap Coverage gap
     * @param fixture Associated test fixture
     * @return Generated test case
     */
    GeneratedTestCase generateSingleTestCase(
        const CoverageGap& gap,
        const GeneratedTestFixture& fixture
    );

    /**
     * @brief Generate test vectors for MC/DC independence
     * @param gap Coverage gap
     * @return Vector of MC/DC test vectors
     */
    std::vector<MCDCTestVector> generateMCDCTestVectors(const CoverageGap& gap);

    /**
     * @brief Generate setup code for test conditions
     * @param conditions Test conditions
     * @param component Target component
     * @return Setup code string
     */
    std::string generateSetupCode(
        const std::vector<TestCondition>& conditions,
        const std::string& component
    );

    /**
     * @brief Generate execution code for the test
     * @param gap Coverage gap
     * @param component Target component
     * @return Execution code string
     */
    std::string generateExecutionCode(
        const CoverageGap& gap,
        const std::string& component
    );

    /**
     * @brief Generate verification code (EXPECT/ASSERT statements)
     * @param gap Coverage gap
     * @param expected_outcome Expected decision outcome
     * @return Verification code string
     */
    std::string generateVerificationCode(
        const CoverageGap& gap,
        bool expected_outcome
    );

    /**
     * @brief Generate DO-178C compliant documentation comment
     * @param gap Coverage gap
     * @param test_name Test name
     * @return Documentation comment string
     */
    std::string generateDocumentation(
        const CoverageGap& gap,
        const std::string& test_name
    );

    /**
     * @brief Generate test name from gap information
     * @param gap Coverage gap
     * @param test_index Test index for uniqueness
     * @return Test name string
     */
    std::string generateTestName(const CoverageGap& gap, size_t test_index);

    /**
     * @brief Generate test fixture for a component
     * @param component Component name
     * @param gaps Coverage gaps for the component
     * @return Generated test fixture
     */
    GeneratedTestFixture generateTestFixture(
        const std::string& component,
        const std::vector<CoverageGap>& gaps
    );

    /**
     * @brief Extract component name from file path
     * @param file_path File path
     * @return Component name
     */
    std::string extractComponentName(const std::string& file_path) const;

    /**
     * @brief Parse missing test case description to condition values
     * @param description Missing test case description
     * @param num_conditions Number of conditions
     * @return Vector of condition values
     */
    std::vector<bool> parseTestCaseDescription(
        const std::string& description,
        size_t num_conditions
    ) const;

    /**
     * @brief Generate includes for a component
     * @param component Component name
     * @return Vector of include statements
     */
    std::vector<std::string> generateIncludes(const std::string& component) const;

    /**
     * @brief Format test file content
     * @param fixture Test fixture with test cases
     * @return Formatted file content
     */
    std::string formatTestFileContent(const GeneratedTestFixture& fixture) const;

    /**
     * @brief Get condition setup code based on condition expression
     * @param condition Condition expression
     * @param value Required value
     * @param component Target component
     * @return Setup code string
     */
    std::string getConditionSetupCode(
        const std::string& condition,
        bool value,
        const std::string& component
    ) const;

    /**
     * @brief Validate coverage gap data
     * @param gap Coverage gap to validate
     * @return true if valid
     */
    bool validateCoverageGap(const CoverageGap& gap) const;

    /**
     * @brief Generate certification traceability report
     * @param result Test generation result
     * @return Report string
     */
    std::string generateTraceabilityReport(const TestGenerationResult& result) const;
};

/**
 * @brief Factory function to create test generator with default configuration
 * @return Unique pointer to generator instance
 */
std::unique_ptr<AutomatedTestCaseGenerator> createTestCaseGenerator();

/**
 * @brief Create test generation configuration for a specific DAL
 * @param dal Target DAL level
 * @param output_dir Output directory
 * @return Configuration preset for the DAL
 */
TestGenerationConfig createConfigForDAL(
    DevelopmentAssuranceLevel dal,
    const std::string& output_dir
);

} // namespace ap

#endif // AUTOMATED_TEST_CASE_GENERATOR_H
