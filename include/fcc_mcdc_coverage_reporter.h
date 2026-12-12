#ifndef FCC_MCDC_COVERAGE_REPORTER_H
#define FCC_MCDC_COVERAGE_REPORTER_H

/**
 * @file fcc_mcdc_coverage_reporter.h
 * @brief MC/DC Coverage Reporter for Flight Control Computer
 *
 * DO-178C DAL A/B Verification Evidence:
 * - [VR-FCC-02]: Structural coverage analysis shall meet DO-178C DAL A/B guidelines
 *                with no missed or partial paths for flight-critical logic
 * - [DR-FCC-02]: Software shall achieve MC/DC (Modified Condition/Decision Coverage)
 *                for DAL A allocation
 * - [CR-SW-01]: All DAL A software modules shall achieve MC/DC structural coverage
 *
 * This module provides MC/DC coverage tracking and reporting for DO-178C
 * certification. MC/DC requires demonstrating that each condition in a decision
 * independently affects the decision outcome.
 */

#include "ap_types.h"
#include "certification.h"
#include "automated_certification_report_builder.h"
#include <atomic>
#include <chrono>
#include <map>
#include <vector>
#include <mutex>
#include <memory>
#include <set>

namespace ap {

/**
 * @brief MC/DC coverage point for a single decision
 */
struct MCDCCoveragePoint {
    std::string file_path;
    size_t line_number;
    std::string function_name;
    std::string decision_expression;
    std::vector<std::string> conditions;
    size_t num_conditions;
    bool is_complex_decision;  // More than 2 conditions
};

/**
 * @brief MC/DC test case for a specific decision
 */
struct MCDCTestCase {
    uint64_t test_id;
    std::string decision_id;
    std::vector<bool> condition_values;
    bool decision_outcome;
    bool is_independence_pair;  // Part of MC/DC pair showing independence
    std::string paired_test_id; // ID of paired test for MC/DC
    TimePoint execution_time;
    bool executed;
};

/**
 * @brief MC/DC coverage results for a decision
 */
struct MCDCCoverageResult {
    std::string decision_id;
    MCDCCoveragePoint coverage_point;
    size_t total_test_cases_required;
    size_t test_cases_executed;
    std::vector<MCDCTestCase> executed_tests;
    std::map<size_t, bool> condition_independence_shown;  // Condition index -> shown
    double coverage_percentage;
    bool fully_covered;
    std::vector<std::string> missing_test_cases;
};

/**
 * @brief Overall MC/DC coverage statistics
 */
struct MCDCCoverageStatistics {
    size_t total_decisions;
    size_t covered_decisions;
    size_t total_conditions;
    size_t independent_conditions_shown;
    double overall_coverage_percentage;
    double decision_coverage_percentage;
    double condition_coverage_percentage;
    size_t total_test_cases_required;
    size_t total_test_cases_executed;
    
    // Per-module statistics
    std::map<std::string, double> coverage_by_module;
    std::map<std::string, size_t> decisions_by_module;
    
    // Complexity analysis
    size_t simple_decisions;    // 1-2 conditions
    size_t complex_decisions;   // 3+ conditions
    double complex_decision_coverage;
};

/**
 * @brief FCC MC/DC Coverage Reporter
 *
 * Tracks and reports Modified Condition/Decision Coverage (MC/DC)
 * for DO-178C DAL A compliance. MC/DC requires showing that each
 * condition independently affects the decision outcome.
 *
 * @requirement [VR-FCC-02] Structural coverage analysis shall meet DO-178C DAL A/B
 *              guidelines with no missed or partial paths for flight-critical logic
 * @requirement [DR-FCC-02] Software shall achieve MC/DC for DAL A allocation
 *
 * DAL: A (certification-critical)
 */
class FCCMCDCCoverageReporter {
public:
    FCCMCDCCoverageReporter();
    ~FCCMCDCCoverageReporter() = default;

    /**
     * @brief Initialize the coverage reporter
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Register a decision point for coverage tracking
     * @param decision_id Unique identifier for the decision
     * @param coverage_point Coverage point details
     * @return Status code
     */
    StatusCode registerDecision(
        const std::string& decision_id,
        const MCDCCoveragePoint& coverage_point
    );

    /**
     * @brief Record execution of a test case
     * @param decision_id Decision identifier
     * @param condition_values Values of each condition
     * @param decision_outcome Overall decision result
     * @return Test case ID
     */
    uint64_t recordTestExecution(
        const std::string& decision_id,
        const std::vector<bool>& condition_values,
        bool decision_outcome
    );

    /**
     * @brief Analyze MC/DC coverage for a specific decision
     * @param decision_id Decision identifier
     * @return Coverage result
     */
    MCDCCoverageResult analyzeDecisionCoverage(const std::string& decision_id) const;

    /**
     * @brief Get overall MC/DC coverage statistics
     * @return Coverage statistics
     */
    MCDCCoverageStatistics getOverallStatistics() const;

    /**
     * @brief Generate DO-178C MC/DC coverage report
     * @param filename Output filename
     * @return true if report generated successfully
     */
    bool generateCoverageReport(const std::string& filename) const;

    /**
     * @brief Generate test case matrix for a decision
     * @param decision_id Decision identifier
     * @param filename Output filename
     * @return true if matrix generated successfully
     */
    bool generateTestCaseMatrix(
        const std::string& decision_id,
        const std::string& filename
    ) const;

    /**
     * @brief Get uncovered decisions
     * @return Vector of decision IDs with incomplete coverage
     */
    std::vector<std::string> getUncoveredDecisions() const;

    /**
     * @brief Get missing test cases for a decision
     * @param decision_id Decision identifier
     * @return Vector of test case descriptions
     */
    std::vector<std::string> getMissingTestCases(const std::string& decision_id) const;

    /**
     * @brief Check if MC/DC requirements are met
     * @param min_coverage Minimum coverage percentage required
     * @return true if requirements are met
     */
    bool validateMCDCRequirements(double min_coverage = 100.0) const;

    /**
     * @brief Import coverage data from instrumentation
     * @param coverage_file Path to coverage data file
     * @return Status code
     */
    StatusCode importCoverageData(const std::string& coverage_file);

    /**
     * @brief Export coverage data for archival
     * @param export_file Path to export file
     * @return Status code
     */
    StatusCode exportCoverageData(const std::string& export_file) const;

    /**
     * @brief Clear all coverage data
     */
    void clearCoverageData();

    /**
     * @brief Get certification evidence for MC/DC coverage
     * @return Certification evidence
     */
    certification::CertificationEvidence getCertificationEvidence() const;

private:
    // Coverage data storage
    mutable std::mutex data_mutex_;
    std::map<std::string, MCDCCoveragePoint> registered_decisions_;
    std::map<std::string, std::vector<MCDCTestCase>> executed_tests_;
    
    // Test case ID generator
    std::atomic<uint64_t> next_test_id_;
    
    // Statistics cache
    mutable std::mutex stats_mutex_;
    mutable MCDCCoverageStatistics cached_stats_;
    mutable std::atomic<bool> stats_valid_{false};
    mutable TimePoint last_stats_update_;

    /**
     * @brief Calculate statistics
     */
    void calculateStatistics() const;
    MCDCCoverageResult analyzeDecisionUnlocked(const std::string& decision_id) const;

    /**
     * @brief Generate MC/DC test requirements for a decision
     * @param num_conditions Number of conditions
     * @return Required test cases
     */
    std::vector<std::vector<bool>> generateMCDCTestRequirements(size_t num_conditions) const;

    /**
     * @brief Check if test case shows independence for a condition
     * @param test1 First test case
     * @param test2 Second test case
     * @param condition_index Condition to check
     * @return true if independence is shown
     */
    bool showsIndependence(
        const MCDCTestCase& test1,
        const MCDCTestCase& test2,
        size_t condition_index
    ) const;

    /**
     * @brief Find MC/DC pairs in executed tests
     * @param tests Executed test cases
     * @return Map of condition index to test pair IDs
     */
    std::map<size_t, std::pair<uint64_t, uint64_t>> findMCDCPairs(
        const std::vector<MCDCTestCase>& tests
    ) const;

    /**
     * @brief Generate truth table for a decision
     * @param decision_id Decision identifier
     * @return Truth table as string
     */
    std::string generateTruthTable(const std::string& decision_id) const;

    /**
     * @brief Format test case for reporting
     * @param test_case Test case to format
     * @param coverage_point Associated coverage point
     * @return Formatted string
     */
    std::string formatTestCase(
        const MCDCTestCase& test_case,
        const MCDCCoveragePoint& coverage_point
    ) const;

    /**
     * @brief Validate test case consistency
     * @param decision_id Decision identifier
     * @param condition_values Condition values
     * @return true if valid
     */
    bool validateTestCase(
        const std::string& decision_id,
        const std::vector<bool>& condition_values
    ) const;
};

} // namespace ap

#endif // FCC_MCDC_COVERAGE_REPORTER_H
