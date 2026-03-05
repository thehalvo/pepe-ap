#ifndef FEP_MCDC_COVERAGE_REPORTER_H
#define FEP_MCDC_COVERAGE_REPORTER_H

#include "ap_types.h"
#include "mcdc_coverage_tool_adapter.h"
#include "flight_envelope_protection.h"
#include <string>
#include <vector>
#include <map>
#include <chrono>
#include <fstream>
#include <memory>
#include <set>
#include <mutex>
#include <atomic>

namespace ap {

/**
 * @brief Decision point in flight envelope protection logic
 * Represents a specific decision with multiple conditions for MC/DC analysis
 */
struct FEPDecisionPoint {
    std::string decision_id;          // Unique identifier
    std::string description;          // Human readable description
    std::string source_location;      // File:line information
    std::vector<std::string> conditions;  // Condition descriptions
    size_t num_conditions;            // Number of independent conditions
    bool requires_independence;       // True for DO-178C DAL A MC/DC
    std::string protection_type;      // Type of protection (speed, AoA, bank, etc.)
};

/**
 * @brief MC/DC test case execution result for FEP
 */
struct FEPMCDCTestCase {
    std::string test_id;
    std::string decision_id;
    std::vector<bool> condition_values;    // Values for each condition
    bool decision_outcome;                 // Overall decision result
    std::chrono::milliseconds execution_time;
    bool passed;
    std::string failure_reason;
    double response_time_ms;              // FEP response time for timing verification
    bool timing_compliant;                // True if response within 200ms requirement
};

/**
 * @brief MC/DC coverage statistics for a FEP decision
 */
struct FEPDecisionCoverage {
    FEPDecisionPoint decision;
    size_t total_combinations;         // 2^n possible combinations
    size_t covered_combinations;       // Actually tested combinations
    size_t mcdc_pairs_required;        // n+1 minimum test cases
    size_t mcdc_pairs_covered;         // Independence pairs covered
    std::vector<FEPMCDCTestCase> test_cases;
    double coverage_percentage;
    bool meets_dal_a_requirement;      // 100% MC/DC for DAL A
    std::map<size_t, bool> condition_independence_shown;  // Per condition independence
};

/**
 * @brief Overall FEP MC/DC coverage statistics
 */
struct FEPMCDCStatistics {
    size_t total_decisions;
    size_t covered_decisions;
    size_t total_conditions;
    size_t independent_conditions_shown;
    double overall_coverage_percentage;
    double decision_coverage_percentage;
    double condition_coverage_percentage;
    size_t total_test_cases_required;
    size_t total_test_cases_executed;

    // Per protection type statistics
    std::map<std::string, double> coverage_by_protection_type;
    std::map<std::string, size_t> decisions_by_protection_type;

    // Timing compliance statistics
    size_t timing_compliant_tests;
    size_t timing_noncompliant_tests;
    double timing_compliance_percentage;
};

/**
 * @brief Flight Envelope Protection MC/DC Coverage Reporter
 *
 * Provides explicit MC/DC coverage reporting for flight envelope protection logic
 * to meet DO-178C DAL A requirements. Tracks all decision points and verifies
 * that each condition independently affects the decision outcome.
 *
 * Requirements addressed:
 * - [SR-FEP-02]: The system shall achieve full DO-178C MC/DC coverage for all
 *                protective logic
 * - [VR-FEP-07]: All protective paths shall be tested to ensure no missed
 *                condition that could lead to an unsafe situation
 * - [CR-SW-01]: All DAL A software modules shall achieve MC/DC structural coverage
 * - [DR-FCC-02]: Software shall achieve MC/DC for DAL A allocation
 *
 * DAL: A (catastrophic failure condition)
 */
class FEPMCDCCoverageReporter {
public:
    FEPMCDCCoverageReporter();
    ~FEPMCDCCoverageReporter() = default;

    /**
     * @brief Initialize the coverage reporter
     * @param fep_instance Flight envelope protection instance to monitor
     * @return Status code
     */
    StatusCode initialize(FlightEnvelopeProtection* fep_instance);

    /**
     * @brief Register all decision points in FEP logic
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
    StatusCode recordTestCase(const FEPMCDCTestCase& test_case);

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
    FEPDecisionCoverage getDecisionCoverage(const std::string& decision_id) const;

    /**
     * @brief Get overall MC/DC coverage percentage
     * @return Coverage percentage (0 to 100)
     */
    double getOverallCoverage() const;

    /**
     * @brief Get overall MC/DC statistics
     * @return Coverage statistics
     */
    FEPMCDCStatistics getOverallStatistics() const;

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
     * @brief Clear all coverage data
     */
    void clearCoverageData();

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
     * @brief Generate timing compliance report
     * @param output_path Path for report file
     * @return Status code
     */
    StatusCode generateTimingComplianceReport(const std::string& output_path);

private:
    /**
     * @brief Register speed envelope protection decisions
     */
    void registerSpeedProtectionDecisions();

    /**
     * @brief Register angle of attack protection decisions
     */
    void registerAoAProtectionDecisions();

    /**
     * @brief Register bank angle protection decisions
     */
    void registerBankAngleProtectionDecisions();

    /**
     * @brief Register pitch angle protection decisions
     */
    void registerPitchProtectionDecisions();

    /**
     * @brief Register hysteresis logic decisions
     */
    void registerHysteresisDecisions();

    /**
     * @brief Register sensor validation decisions
     */
    void registerSensorValidationDecisions();

    /**
     * @brief Register pilot override decisions
     */
    void registerPilotOverrideDecisions();

    /**
     * @brief Register emergency recovery decisions
     */
    void registerEmergencyRecoveryDecisions();

    /**
     * @brief Register timing compliance decisions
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
    FEPDecisionCoverage calculateCoverage(const std::string& decision_id) const;

    /**
     * @brief Check if test cases demonstrate condition independence
     * @param test_cases Vector of test cases for a decision
     * @param condition_index Condition to check
     * @return true if condition shows independence
     */
    bool checkConditionIndependence(
        const std::vector<FEPMCDCTestCase>& test_cases,
        size_t condition_index) const;

    /**
     * @brief Generate MC/DC truth table for a decision
     * @param decision Decision point
     * @return Truth table as string
     */
    std::string generateTruthTable(const FEPDecisionPoint& decision) const;

    /**
     * @brief Validate test case consistency
     * @param test_case Test case to validate
     * @return true if test case is valid
     */
    bool validateTestCase(const FEPMCDCTestCase& test_case) const;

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
        const FEPMCDCTestCase& test1,
        const FEPMCDCTestCase& test2,
        size_t condition_index
    ) const;

    /**
     * @brief Find MC/DC pairs in executed tests
     * @param tests Executed test cases
     * @return Map of condition index to test pair IDs
     */
    std::map<size_t, std::pair<std::string, std::string>> findMCDCPairs(
        const std::vector<FEPMCDCTestCase>& tests
    ) const;

    /**
     * @brief Format test case for reporting
     * @param test_case Test case to format
     * @param coverage_point Associated coverage point
     * @return Formatted string
     */
    std::string formatTestCase(
        const FEPMCDCTestCase& test_case,
        const FEPDecisionPoint& coverage_point
    ) const;

    /**
     * @brief Calculate overall statistics
     */
    void calculateStatistics() const;

    /**
     * @brief Get current date time string for reports
     * @return Formatted date time string
     */
    std::string getCurrentDateTimeString() const;

private:
    FlightEnvelopeProtection* fep_;
    bool initialized_;
    bool collection_active_;
    std::string current_test_suite_;
    std::chrono::steady_clock::time_point collection_start_time_;

    // Registered decision points
    std::map<std::string, FEPDecisionPoint> decision_points_;

    // Coverage data
    std::map<std::string, std::vector<FEPMCDCTestCase>> test_cases_by_decision_;
    std::map<std::string, FEPDecisionCoverage> coverage_by_decision_;

    // Statistics
    size_t total_decisions_;
    size_t total_conditions_;
    size_t total_test_cases_executed_;
    size_t decisions_fully_covered_;

    // Statistics cache
    mutable std::mutex stats_mutex_;
    mutable FEPMCDCStatistics cached_stats_;
    mutable bool stats_valid_ = false;
    mutable TimePoint last_stats_update_;

    // Integration with coverage tools
    std::unique_ptr<MCDCCoverageToolAdapter> tool_adapter_;

    // Critical decisions that must have 100% coverage for DAL A
    std::vector<std::string> dal_a_critical_decisions_;

    // Test case ID generator
    std::atomic<uint64_t> next_test_id_;

    // Thread safety
    mutable std::mutex data_mutex_;
};

/**
 * @brief Factory function to create FEP MC/DC reporter
 * @return Unique pointer to reporter instance
 */
std::unique_ptr<FEPMCDCCoverageReporter> createFEPMCDCReporter();

/**
 * @brief Instrumentation macros for MC/DC coverage
 * These macros can be inserted into FEP code for automatic coverage tracking
 */
#ifdef MCDC_COVERAGE_ENABLED

#define FEP_DECISION_POINT(id, description) \
    FEPMCDCCoverageReporter::recordDecisionPoint(id, description, __FILE__, __LINE__)

#define FEP_CONDITION(decision_id, condition_index, value) \
    FEPMCDCCoverageReporter::recordCondition(decision_id, condition_index, value)

#define FEP_DECISION_OUTCOME(decision_id, outcome) \
    FEPMCDCCoverageReporter::recordDecisionOutcome(decision_id, outcome)

#else

#define FEP_DECISION_POINT(id, description) ((void)0)
#define FEP_CONDITION(decision_id, condition_index, value) ((void)0)
#define FEP_DECISION_OUTCOME(decision_id, outcome) ((void)0)

#endif

} // namespace ap

#endif // FEP_MCDC_COVERAGE_REPORTER_H
