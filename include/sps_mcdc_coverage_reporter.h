#ifndef SPS_MCDC_COVERAGE_REPORTER_H
#define SPS_MCDC_COVERAGE_REPORTER_H

#include "ap_types.h"
#include "mcdc_coverage_tool_adapter.h"
#include "stall_protection.h"
#include <string>
#include <vector>
#include <map>
#include <chrono>
#include <fstream>
#include <memory>

namespace ap {

/**
 * @brief Decision point in stall protection logic
 * Represents a specific decision with multiple conditions
 */
struct SPSDecisionPoint {
    std::string decision_id;          // Unique identifier
    std::string description;          // Human-readable description
    std::string source_location;      // File:line information
    std::vector<std::string> conditions;  // Condition descriptions
    size_t num_conditions;           // Number of independent conditions
    bool requires_independence;      // True for DO-178C DAL A MC/DC
};

/**
 * @brief MC/DC test case execution result
 */
struct SPSMCDCTestCase {
    std::string test_id;
    std::string decision_id;
    std::vector<bool> condition_values;    // Values for each condition
    bool decision_outcome;                 // Overall decision result
    std::chrono::milliseconds execution_time;
    bool passed;
    std::string failure_reason;
};

/**
 * @brief MC/DC coverage statistics for a decision
 */
struct SPSDecisionCoverage {
    SPSDecisionPoint decision;
    size_t total_combinations;         // 2^n possible combinations
    size_t covered_combinations;       // Actually tested combinations
    size_t mcdc_pairs_required;       // n+1 minimum test cases
    size_t mcdc_pairs_covered;        // Independence pairs covered
    std::vector<SPSMCDCTestCase> test_cases;
    double coverage_percentage;
    bool meets_dal_a_requirement;     // 100% MC/DC for DAL A
};

/**
 * @brief Stall Protection System MC/DC Coverage Reporter
 *
 * Provides explicit MC/DC coverage reporting for stall protection logic
 * to meet DO-178C DAL A requirements. Tracks all decision points and
 * verifies that each condition independently affects the decision outcome.
 *
 * Requirements addressed:
 * - DO-178C Section 6.4.4.2: Modified Condition/Decision Coverage (MC/DC)
 * - Missing: Explicit MC/DC coverage reporting for stall protection logic
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSMCDCCoverageReporter {
public:
    SPSMCDCCoverageReporter();
    ~SPSMCDCCoverageReporter() = default;

    /**
     * @brief Initialize the coverage reporter
     * @param sps_instance Stall protection system instance to monitor
     * @return Status code
     */
    StatusCode initialize(StallProtectionSystem* sps_instance);

    /**
     * @brief Register all decision points in SPS logic
     * This must be called before running tests to identify all decisions
     * @return Number of decision points registered
     */
    size_t registerDecisionPoints();

    /**
     * @brief Start MC/DC coverage collection
     * @param test_suite_name Name of the test suite
     * @return Status code
     */
    StatusCode startCoverageCollection(const std::string& test_suite_name);

    /**
     * @brief Record a test case execution
     * @param test_case MC/DC test case data
     * @return Status code
     */
    StatusCode recordTestCase(const SPSMCDCTestCase& test_case);

    /**
     * @brief Stop coverage collection and generate report
     * @return Status code
     */
    StatusCode stopCoverageCollection();

    /**
     * @brief Get coverage statistics for a specific decision
     * @param decision_id Decision identifier
     * @return Decision coverage data
     */
    SPSDecisionCoverage getDecisionCoverage(const std::string& decision_id) const;

    /**
     * @brief Get overall MC/DC coverage percentage
     * @return Coverage percentage (0-100)
     */
    double getOverallCoverage() const;

    /**
     * @brief Check if DAL A MC/DC requirement is met (100% coverage)
     * @return true if all decisions have 100% MC/DC coverage
     */
    bool meetsDALARequirement() const;

    /**
     * @brief Generate DO-178C compliant coverage report
     * @param output_path Path for report file
     * @return Status code
     */
    StatusCode generateDO178CReport(const std::string& output_path);

    /**
     * @brief Export coverage data for certification evidence
     * @param export_dir Directory for export files
     * @return Status code
     */
    StatusCode exportCertificationEvidence(const std::string& export_dir);

    /**
     * @brief Identify missing MC/DC test cases
     * @return Vector of test case descriptions needed for full coverage
     */
    std::vector<std::string> identifyMissingTestCases() const;

    /**
     * @brief Verify condition independence for a decision
     * @param decision_id Decision to verify
     * @return true if all conditions show independence
     */
    bool verifyConditionIndependence(const std::string& decision_id) const;

    /**
     * @brief Get detailed MC/DC analysis for certification review
     * @return Detailed analysis text
     */
    std::string getDetailedMCDCAnalysis() const;

private:
    /**
     * @brief Register critical stall detection decisions
     */
    void registerStallDetectionDecisions();

    /**
     * @brief Register stick shaker activation decisions
     */
    void registerStickShakerDecisions();

    /**
     * @brief Register stick pusher activation decisions
     */
    void registerStickPusherDecisions();

    /**
     * @brief Register warning timing validation decisions
     */
    void registerTimingDecisions();

    /**
     * @brief Register protection coordination decisions
     */
    void registerCoordinationDecisions();

    /**
     * @brief Calculate MC/DC coverage for a decision
     * @param decision_id Decision to analyze
     * @return Coverage data
     */
    SPSDecisionCoverage calculateCoverage(const std::string& decision_id) const;

    /**
     * @brief Check if test cases demonstrate condition independence
     * @param test_cases Vector of test cases for a decision
     * @param condition_index Condition to check
     * @return true if condition shows independence
     */
    bool checkConditionIndependence(
        const std::vector<SPSMCDCTestCase>& test_cases,
        size_t condition_index) const;

    /**
     * @brief Generate MC/DC truth table for a decision
     * @param decision Decision point
     * @return Truth table as string
     */
    std::string generateTruthTable(const SPSDecisionPoint& decision) const;

    /**
     * @brief Validate test case consistency
     * @param test_case Test case to validate
     * @return true if test case is valid
     */
    bool validateTestCase(const SPSMCDCTestCase& test_case) const;

private:
    StallProtectionSystem* sps_;
    bool initialized_;
    bool collection_active_;
    std::string current_test_suite_;
    std::chrono::steady_clock::time_point collection_start_time_;

    // Registered decision points
    std::map<std::string, SPSDecisionPoint> decision_points_;

    // Coverage data
    std::map<std::string, std::vector<SPSMCDCTestCase>> test_cases_by_decision_;
    std::map<std::string, SPSDecisionCoverage> coverage_by_decision_;

    // Statistics
    size_t total_decisions_;
    size_t total_conditions_;
    size_t total_test_cases_executed_;
    size_t decisions_fully_covered_;

    // Integration with coverage tools
    std::unique_ptr<MCDCCoverageToolAdapter> tool_adapter_;

    // Critical decisions that must have 100% coverage for DAL A
    std::vector<std::string> dal_a_critical_decisions_;
};

/**
 * @brief Factory function to create SPS MC/DC reporter
 * @return Unique pointer to reporter instance
 */
std::unique_ptr<SPSMCDCCoverageReporter> createSPSMCDCReporter();

/**
 * @brief Instrumentation macros for MC/DC coverage
 * These macros can be inserted into SPS code for automatic coverage tracking
 */
#ifdef MCDC_COVERAGE_ENABLED

#define SPS_DECISION_POINT(id, description) \
    SPSMCDCCoverageReporter::recordDecisionPoint(id, description, __FILE__, __LINE__)

#define SPS_CONDITION(decision_id, condition_index, value) \
    SPSMCDCCoverageReporter::recordCondition(decision_id, condition_index, value)

#define SPS_DECISION_OUTCOME(decision_id, outcome) \
    SPSMCDCCoverageReporter::recordDecisionOutcome(decision_id, outcome)

#else

#define SPS_DECISION_POINT(id, description) ((void)0)
#define SPS_CONDITION(decision_id, condition_index, value) ((void)0)
#define SPS_DECISION_OUTCOME(decision_id, outcome) ((void)0)

#endif

} // namespace ap

#endif // SPS_MCDC_COVERAGE_REPORTER_H