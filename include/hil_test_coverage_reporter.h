#ifndef HIL_TEST_COVERAGE_REPORTER_H
#define HIL_TEST_COVERAGE_REPORTER_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <set>
#include "hil_test_framework.h"
#include "requirements_traceability_matrix.h"
#include "certification.h"

namespace ap {
namespace test {

/**
 * @brief HIL test scenario category
 */
enum class HILScenarioCategory {
    NOMINAL_OPERATION,           // Normal operating conditions
    SENSOR_FAILURES,            // Sensor fault scenarios
    ACTUATOR_FAILURES,         // Actuator fault scenarios
    SYSTEM_FAILURES,           // System-level failures
    ENVELOPE_PROTECTION,       // Flight envelope limits
    STALL_PROTECTION,         // Stall conditions
    MODE_TRANSITIONS,         // Autopilot mode changes
    PERFORMANCE_LIMITS,       // Performance boundary testing
    ENVIRONMENTAL,            // Environmental conditions
    INTEGRATION,              // System integration tests
    CERTIFICATION             // Certification-specific tests
};

/**
 * @brief HIL test scenario record
 */
struct HILScenarioRecord {
    std::string scenario_id;
    std::string scenario_name;
    std::string description;
    HILScenarioCategory category;
    std::vector<std::string> requirements_tested;  // Requirement IDs
    std::vector<std::string> preconditions;
    std::vector<std::string> test_steps;
    std::vector<std::string> expected_results;
    std::string pass_criteria;
    DesignAssuranceLevel dal_level;
    bool is_safety_critical;
    std::chrono::milliseconds expected_duration;
};

/**
 * @brief HIL test execution record
 */
struct HILTestExecution {
    std::string execution_id;
    std::string scenario_id;
    HILTestResults test_results;
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;
    std::string test_engineer;
    std::string test_configuration;
    std::map<std::string, std::string> environment_params;
    std::vector<std::string> deviations;
    std::string approval_status;
};

/**
 * @brief HIL test coverage metrics
 */
struct HILCoverageMetrics {
    // Scenario coverage
    size_t total_scenarios;
    size_t executed_scenarios;
    size_t passed_scenarios;
    size_t failed_scenarios;
    size_t blocked_scenarios;
    double scenario_coverage_percent;
    
    // Requirements coverage
    size_t total_requirements;
    size_t tested_requirements;
    size_t passed_requirements;
    double requirements_coverage_percent;
    
    // Category coverage
    std::map<HILScenarioCategory, size_t> scenarios_by_category;
    std::map<HILScenarioCategory, size_t> executed_by_category;
    std::map<HILScenarioCategory, double> coverage_by_category;
    
    // DAL coverage
    std::map<DesignAssuranceLevel, size_t> scenarios_by_dal;
    std::map<DesignAssuranceLevel, double> coverage_by_dal;
    
    // Timing compliance
    size_t timing_compliant_tests;
    size_t timing_violation_tests;
    double timing_compliance_percent;
    
    // Performance metrics
    double average_test_duration_minutes;
    double total_test_time_hours;
    size_t total_test_executions;
};

/**
 * @brief HIL test gap analysis
 */
struct HILTestGap {
    std::string gap_id;
    std::string gap_type; // untested_scenario, untested_requirement, etc.
    std::string description;
    std::vector<std::string> affected_requirements;
    HILScenarioCategory category;
    DesignAssuranceLevel required_dal;
    std::string recommended_action;
    std::string priority; // High, Medium, Low
};

/**
 * @brief HIL Test Coverage Reporter
 * 
 * Generates comprehensive coverage reports for Hardware-in-the-Loop testing,
 * tracking scenario execution, requirements coverage, and certification compliance.
 */
class HILTestCoverageReporter {
public:
    HILTestCoverageReporter();
    ~HILTestCoverageReporter();
    
    /**
     * @brief Initialize reporter with project configuration
     * @param project_name Project name
     * @param test_campaign Test campaign name
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name,
                         const std::string& test_campaign);
    
    /**
     * @brief Register HIL test scenario
     * @param scenario Test scenario record
     * @return Status code
     */
    StatusCode registerScenario(const HILScenarioRecord& scenario);
    
    /**
     * @brief Record test execution
     * @param execution Test execution record
     * @return Status code
     */
    StatusCode recordTestExecution(const HILTestExecution& execution);
    
    /**
     * @brief Import test scenarios from test plan
     * @param test_plan_file Test plan file path
     * @return Number of scenarios imported
     */
    size_t importTestPlan(const std::string& test_plan_file);
    
    /**
     * @brief Calculate coverage metrics
     * @return HIL coverage metrics
     */
    HILCoverageMetrics calculateCoverageMetrics() const;
    
    /**
     * @brief Find test gaps
     * @param dal_level Required DAL level
     * @return Vector of test gaps
     */
    std::vector<HILTestGap> findTestGaps(DesignAssuranceLevel dal_level) const;
    
    /**
     * @brief Generate HIL test coverage report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateCoverageReport(const std::string& output_file);
    
    /**
     * @brief Generate test execution summary
     * @param output_file Output file path
     * @param start_date Start date filter (optional)
     * @param end_date End date filter (optional)
     * @return true if successful
     */
    bool generateExecutionSummary(const std::string& output_file,
                                 const std::string& start_date = "",
                                 const std::string& end_date = "");
    
    /**
     * @brief Generate requirements traceability report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateRequirementsTraceability(const std::string& output_file);
    
    /**
     * @brief Generate certification test report
     * @param output_file Output file path
     * @param dal_level DAL level for certification
     * @return true if successful
     */
    bool generateCertificationReport(const std::string& output_file,
                                   DesignAssuranceLevel dal_level);
    
    /**
     * @brief Generate test gap analysis report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateGapAnalysisReport(const std::string& output_file);
    
    /**
     * @brief Get scenarios by category
     * @param category Scenario category
     * @return Vector of scenario IDs
     */
    std::vector<std::string> getScenariosByCategory(HILScenarioCategory category) const;
    
    /**
     * @brief Get untested scenarios
     * @return Vector of untested scenario IDs
     */
    std::vector<std::string> getUntestedScenarios() const;
    
    /**
     * @brief Get failed scenarios
     * @return Vector of failed scenario IDs with failure reasons
     */
    std::vector<std::pair<std::string, std::string>> getFailedScenarios() const;
    
    /**
     * @brief Check if requirements are fully tested
     * @param requirement_ids List of requirement IDs
     * @return true if all requirements are tested
     */
    bool areRequirementsTested(const std::vector<std::string>& requirement_ids) const;
    
    /**
     * @brief Integration with RTM
     * @param rtm Requirements Traceability Matrix
     */
    void integrateWithRTM(std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm);
    
    /**
     * @brief Export test results
     * @param export_file Export file path
     * @param format Export format (JSON, XML, CSV)
     * @return Status code
     */
    StatusCode exportTestResults(const std::string& export_file,
                                const std::string& format = "JSON");
    
    /**
     * @brief Generate test procedure document
     * @param scenario_id Scenario ID
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateTestProcedure(const std::string& scenario_id,
                              const std::string& output_file);

private:
    // Configuration
    std::string project_name_;
    std::string test_campaign_;
    std::chrono::system_clock::time_point campaign_start_;
    
    // Test data
    std::map<std::string, HILScenarioRecord> scenarios_;
    std::vector<HILTestExecution> executions_;
    std::map<std::string, std::vector<std::string>> requirement_to_scenarios_;
    std::map<std::string, std::set<std::string>> scenario_to_requirements_;
    
    // External integrations
    std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm_;
    
    // Helper methods
    std::string formatCategory(HILScenarioCategory category) const;
    std::string generateHTMLReport(const HILCoverageMetrics& metrics) const;
    std::string generateScenarioTable(const std::vector<std::string>& scenario_ids) const;
    std::string generateExecutionTable(const std::vector<HILTestExecution>& executions) const;
    std::string generateCoverageChart(const HILCoverageMetrics& metrics) const;
    
    // Analysis helpers
    bool isScenarioExecuted(const std::string& scenario_id) const;
    bool isScenarioPassed(const std::string& scenario_id) const;
    std::vector<std::string> getTestedRequirements() const;
    double calculateCategoryProgress(HILScenarioCategory category) const;
    
    // Validation helpers
    bool validateScenarioCompleteness(const HILScenarioRecord& scenario) const;
    bool validateExecutionResults(const HILTestExecution& execution) const;
    std::vector<std::string> checkTimingCompliance(const HILTestExecution& execution) const;
};

/**
 * @brief HIL test report formatter
 */
class HILReportFormatter {
public:
    /**
     * @brief Format test results as certification evidence
     * @param executions Test executions
     * @param dal_level DAL level
     * @return Formatted certification evidence
     */
    static std::string formatCertificationEvidence(
        const std::vector<HILTestExecution>& executions,
        DesignAssuranceLevel dal_level);
    
    /**
     * @brief Create test execution matrix
     * @param scenarios Test scenarios
     * @param executions Test executions
     * @return HTML formatted matrix
     */
    static std::string createExecutionMatrix(
        const std::map<std::string, HILScenarioRecord>& scenarios,
        const std::vector<HILTestExecution>& executions);
    
    /**
     * @brief Generate test summary dashboard
     * @param metrics Coverage metrics
     * @param output_file Output file path
     * @return true if successful
     */
    static bool generateDashboard(const HILCoverageMetrics& metrics,
                                 const std::string& output_file);
    
    /**
     * @brief Create DO-178C test compliance report
     * @param reporter Coverage reporter
     * @param output_file Output file path
     * @return true if successful
     */
    static bool createDO178CTestReport(const HILTestCoverageReporter& reporter,
                                      const std::string& output_file);
};

} // namespace test
} // namespace ap

#endif // HIL_TEST_COVERAGE_REPORTER_H