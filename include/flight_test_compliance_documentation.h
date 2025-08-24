#ifndef FLIGHT_TEST_COMPLIANCE_DOCUMENTATION_H
#define FLIGHT_TEST_COMPLIANCE_DOCUMENTATION_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include "ap_types.h"
#include "certification.h"
#include "requirements_traceability_matrix.h"
#include "hil_test_coverage_reporter.h"

namespace ap {
namespace flight_test {

/**
 * @brief Flight test phase classification
 */
enum class FlightTestPhase {
    GROUND_TESTING,        // Pre-flight ground tests
    TAXI_TESTS,           // Taxi and low-speed tests
    FIRST_FLIGHT,         // Initial flight tests
    ENVELOPE_EXPANSION,   // Flight envelope exploration
    PERFORMANCE_TESTING,  // Performance verification
    FAILURE_TESTING,      // Failure mode testing
    CERTIFICATION_DEMOS,  // Certification demonstration flights
    PRODUCTION_TESTING    // Production acceptance tests
};

/**
 * @brief Flight test condition
 */
struct FlightTestCondition {
    std::string condition_id;
    std::string description;
    double altitude_min_ft;
    double altitude_max_ft;
    double airspeed_min_kts;
    double airspeed_max_kts;
    double weight_min_lbs;
    double weight_max_lbs;
    double cg_forward_limit;
    double cg_aft_limit;
    std::string weather_requirements;
    std::vector<std::string> special_requirements;
};

/**
 * @brief Flight test point
 */
struct FlightTestPoint {
    std::string test_point_id;
    std::string test_description;
    FlightTestPhase phase;
    std::vector<std::string> requirements_verified;
    std::vector<FlightTestCondition> test_conditions;
    std::string test_procedure;
    std::string pass_criteria;
    std::string safety_considerations;
    bool is_certification_credit;
    DesignAssuranceLevel dal_level;
    std::chrono::minutes estimated_duration;
};

/**
 * @brief Flight test execution record
 */
struct FlightTestExecution {
    std::string execution_id;
    std::string test_point_id;
    std::string flight_number;
    std::chrono::system_clock::time_point test_date;
    std::string aircraft_registration;
    std::string test_pilot;
    std::string flight_test_engineer;
    
    // Test conditions
    double actual_altitude_ft;
    double actual_airspeed_kts;
    double actual_weight_lbs;
    double actual_cg_position;
    std::string weather_actual;
    
    // Results
    bool test_completed;
    bool test_passed;
    std::string test_results_summary;
    std::vector<std::string> deviations;
    std::vector<std::string> anomalies;
    
    // Data collected
    std::string data_package_id;
    std::vector<std::string> parameters_recorded;
    double data_quality_score;
    
    // Approvals
    std::string pilot_signature;
    std::string engineer_signature;
    std::string der_approval;
};

/**
 * @brief Flight test compliance metrics
 */
struct FlightTestComplianceMetrics {
    // Test point coverage
    size_t total_test_points;
    size_t completed_test_points;
    size_t passed_test_points;
    size_t failed_test_points;
    double test_point_coverage_percent;
    
    // Requirements verification
    size_t total_flight_requirements;
    size_t verified_requirements;
    double requirements_verification_percent;
    
    // Phase progress
    std::map<FlightTestPhase, size_t> test_points_by_phase;
    std::map<FlightTestPhase, size_t> completed_by_phase;
    std::map<FlightTestPhase, double> progress_by_phase;
    
    // Certification readiness
    size_t certification_test_points;
    size_t certification_completed;
    double certification_readiness_percent;
    
    // Flight statistics
    size_t total_test_flights;
    double total_flight_hours;
    size_t total_test_conditions;
    
    // Data quality
    double average_data_quality;
    size_t high_quality_tests;
    size_t low_quality_tests;
};

/**
 * @brief Flight test issue/finding
 */
struct FlightTestFinding {
    std::string finding_id;
    std::string test_point_id;
    std::string flight_number;
    std::string finding_type; // anomaly, discrepancy, safety
    std::string description;
    std::string impact_assessment;
    std::string corrective_action;
    bool affects_certification;
    std::string status; // open, closed, deferred
    std::chrono::system_clock::time_point discovery_date;
    std::chrono::system_clock::time_point closure_date;
};

/**
 * @brief Flight Test Compliance Documentation Generator
 * 
 * Generates comprehensive flight test documentation for certification compliance,
 * including test plans, execution records, compliance reports, and certification packages.
 */
class FlightTestComplianceDocumentation {
public:
    FlightTestComplianceDocumentation();
    ~FlightTestComplianceDocumentation();
    
    /**
     * @brief Initialize with project information
     * @param project_name Project name
     * @param aircraft_type Aircraft type/model
     * @param certification_basis Certification basis
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name,
                         const std::string& aircraft_type,
                         const std::string& certification_basis);
    
    /**
     * @brief Register flight test point
     * @param test_point Flight test point
     * @return Status code
     */
    StatusCode registerTestPoint(const FlightTestPoint& test_point);
    
    /**
     * @brief Record test execution
     * @param execution Test execution record
     * @return Status code
     */
    StatusCode recordTestExecution(const FlightTestExecution& execution);
    
    /**
     * @brief Record test finding
     * @param finding Test finding/issue
     * @return Status code
     */
    StatusCode recordTestFinding(const FlightTestFinding& finding);
    
    /**
     * @brief Import test plan
     * @param test_plan_file Test plan file path
     * @return Number of test points imported
     */
    size_t importTestPlan(const std::string& test_plan_file);
    
    /**
     * @brief Calculate compliance metrics
     * @return Flight test compliance metrics
     */
    FlightTestComplianceMetrics calculateComplianceMetrics() const;
    
    /**
     * @brief Generate flight test plan document
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateFlightTestPlan(const std::string& output_file);
    
    /**
     * @brief Generate test card for specific test point
     * @param test_point_id Test point ID
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateTestCard(const std::string& test_point_id,
                         const std::string& output_file);
    
    /**
     * @brief Generate flight test report
     * @param flight_number Flight number
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateFlightTestReport(const std::string& flight_number,
                                 const std::string& output_file);
    
    /**
     * @brief Generate compliance summary report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateComplianceSummary(const std::string& output_file);
    
    /**
     * @brief Generate certification flight test report
     * @param output_file Output file path
     * @param dal_level DAL level
     * @return true if successful
     */
    bool generateCertificationReport(const std::string& output_file,
                                   DesignAssuranceLevel dal_level);
    
    /**
     * @brief Generate findings and corrective actions report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateFindingsReport(const std::string& output_file);
    
    /**
     * @brief Generate data quality assessment report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateDataQualityReport(const std::string& output_file);
    
    /**
     * @brief Generate complete flight test package
     * @param output_directory Output directory
     * @return true if successful
     */
    bool generateCompleteTestPackage(const std::string& output_directory);
    
    /**
     * @brief Check if test point is complete
     * @param test_point_id Test point ID
     * @return true if complete
     */
    bool isTestPointComplete(const std::string& test_point_id) const;
    
    /**
     * @brief Get outstanding test points
     * @return Vector of incomplete test point IDs
     */
    std::vector<std::string> getOutstandingTestPoints() const;
    
    /**
     * @brief Get test points by phase
     * @param phase Flight test phase
     * @return Vector of test point IDs
     */
    std::vector<std::string> getTestPointsByPhase(FlightTestPhase phase) const;
    
    /**
     * @brief Integration with other systems
     */
    void integrateWithRTM(std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm);
    void integrateWithHILReporter(std::shared_ptr<test::HILTestCoverageReporter> hil_reporter);
    
    /**
     * @brief Export test results
     * @param export_file Export file path
     * @param format Export format (JSON, XML, CSV)
     * @return Status code
     */
    StatusCode exportTestResults(const std::string& export_file,
                                const std::string& format = "JSON");

private:
    // Configuration
    std::string project_name_;
    std::string aircraft_type_;
    std::string certification_basis_;
    std::chrono::system_clock::time_point program_start_;
    
    // Test data
    std::map<std::string, FlightTestPoint> test_points_;
    std::vector<FlightTestExecution> test_executions_;
    std::vector<FlightTestFinding> test_findings_;
    std::map<std::string, std::vector<std::string>> flight_to_tests_;
    std::map<std::string, std::set<std::string>> requirement_to_tests_;
    
    // External integrations
    std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<test::HILTestCoverageReporter> hil_reporter_;
    
    // Helper methods
    std::string formatPhase(FlightTestPhase phase) const;
    std::string generateHTMLHeader(const std::string& title) const;
    std::string generateTestPointTable(const std::vector<std::string>& test_ids) const;
    std::string generateExecutionSummary(const std::string& flight_number) const;
    
    // Analysis helpers
    std::vector<std::string> getTestsForFlight(const std::string& flight_number) const;
    std::vector<std::string> getRequirementsForTest(const std::string& test_id) const;
    bool hasOpenFindings(const std::string& test_id) const;
    double calculateDataQuality(const FlightTestExecution& execution) const;
    
    // Report generation helpers
    void generateTestMatrixSection(std::ofstream& file) const;
    void generateProgressSection(std::ofstream& file, const FlightTestComplianceMetrics& metrics) const;
    void generateFindingsSummary(std::ofstream& file) const;
    void generateCertificationStatement(std::ofstream& file) const;
};

/**
 * @brief Flight test report utilities
 */
class FlightTestReportUtils {
public:
    /**
     * @brief Generate test buildup diagram
     * @param test_points Test points
     * @param output_file Output file path
     * @return true if successful
     */
    static bool generateTestBuildupDiagram(
        const std::vector<FlightTestPoint>& test_points,
        const std::string& output_file);
    
    /**
     * @brief Create envelope expansion plot
     * @param executions Test executions
     * @param output_file Output file path
     * @return true if successful
     */
    static bool createEnvelopeExpansionPlot(
        const std::vector<FlightTestExecution>& executions,
        const std::string& output_file);
    
    /**
     * @brief Generate certification credit matrix
     * @param documentation Documentation instance
     * @param output_file Output file path
     * @return true if successful
     */
    static bool generateCertificationCreditMatrix(
        const FlightTestComplianceDocumentation& documentation,
        const std::string& output_file);
    
    /**
     * @brief Create flight test schedule
     * @param test_points Test points
     * @param output_file Output file path
     * @return true if successful
     */
    static bool createFlightTestSchedule(
        const std::map<std::string, FlightTestPoint>& test_points,
        const std::string& output_file);
};

} // namespace flight_test
} // namespace ap

#endif // FLIGHT_TEST_COMPLIANCE_DOCUMENTATION_H