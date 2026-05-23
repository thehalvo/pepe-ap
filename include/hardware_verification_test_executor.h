#ifndef HARDWARE_VERIFICATION_TEST_EXECUTOR_H
#define HARDWARE_VERIFICATION_TEST_EXECUTOR_H

/**
 * @file hardware_verification_test_executor.h
 * @brief DO-254 Hardware Verification Test Execution Framework
 *
 * This component provides test execution infrastructure for DO-254 hardware
 * verification with automated result file generation and pass/fail evidence
 * recording for certification submission.
 *
 * Requirements Addressed:
 * - CR-HW-01: Custom hardware boards shall align with DO-254 guidelines for Level A/B
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance
 * - VR-FCC-01: Lab and HIL tests demonstrating functional modes under fault conditions
 * - VR-FCC-03: Latency tests confirming 20 ms cycle time under worst case loads
 * - VR-FCC-04: Fault injection tests demonstrating correct channel failover
 * - VR-SIF-01: HIL testing injecting sensor drift, spikes, and dropouts
 * - VR-FEP-01: Simulator and HIL tests at flight envelope edges
 * - VR-SP-01: Simulator and flight tests inducing near stall conditions
 *
 * Generated Evidence Types:
 * - Test execution result files (JSON format)
 * - Pass/fail evidence records with timestamps
 * - Hardware verification summary reports
 * - Requirements coverage evidence
 * - Test procedure execution logs
 */

#include "ap_types.h"
#include "hardware_compliance_tracker.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <fstream>

namespace ap {
namespace hardware {
namespace verification {

/**
 * @brief Hardware verification test category
 */
enum class HardwareTestCategory {
    UNIT_TEST,               // Individual component verification
    INTEGRATION_TEST,        // Interface verification between components
    ENVIRONMENTAL_TEST,      // DO-160G environmental qualification
    EMI_EMC_TEST,           // Electromagnetic compatibility
    FAULT_INJECTION_TEST,    // Hardware fault scenarios
    TIMING_ANALYSIS_TEST,    // Worst case execution time
    SIGNAL_INTEGRITY_TEST,   // Signal quality measurements
    POWER_QUALITY_TEST,      // Power supply verification
    BIT_TEST,               // Built in test verification
    REGRESSION_TEST         // Regression after changes
};

/**
 * @brief Hardware verification test status
 */
enum class HardwareTestStatus {
    NOT_STARTED,
    IN_PROGRESS,
    PASSED,
    FAILED,
    BLOCKED,
    SKIPPED,
    INCONCLUSIVE
};

/**
 * @brief Test execution environment
 */
enum class TestEnvironment {
    SIMULATION,              // Software simulation
    HIL,                    // Hardware in the loop
    BENCH_TEST,             // Bench level testing
    AIRCRAFT_GROUND,        // Aircraft ground test
    AIRCRAFT_FLIGHT         // Aircraft flight test
};

/**
 * @brief Hardware test result detail
 */
struct HardwareTestResultDetail {
    std::string measurement_id;
    std::string measurement_name;
    std::string measurement_unit;
    double measured_value;
    double expected_min;
    double expected_max;
    double tolerance;
    bool within_limits;
    std::string notes;
    std::chrono::system_clock::time_point measurement_time;
};

/**
 * @brief Hardware test step result
 */
struct HardwareTestStepResult {
    std::string step_id;
    std::string step_description;
    int step_number;
    HardwareTestStatus status;
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;
    std::chrono::milliseconds duration_ms;
    std::vector<HardwareTestResultDetail> measurements;
    std::vector<std::string> observations;
    std::vector<std::string> anomalies;
    std::string failure_reason;
    bool requires_review;
};

/**
 * @brief Hardware test case result
 */
struct HardwareTestCaseResult {
    // Test identification
    std::string test_id;
    std::string test_name;
    std::string test_version;
    std::string procedure_id;
    std::string procedure_revision;

    // Classification
    HardwareTestCategory category;
    TestEnvironment environment;
    HardwareDAL dal_level;

    // Execution details
    HardwareTestStatus overall_status;
    std::chrono::system_clock::time_point execution_start;
    std::chrono::system_clock::time_point execution_end;
    std::chrono::milliseconds total_duration_ms;
    std::string executed_by;
    std::string witnessed_by;
    std::string test_station_id;
    std::string equipment_configuration;

    // Test steps
    std::vector<HardwareTestStepResult> step_results;

    // Requirements traceability
    std::vector<std::string> verified_requirements;
    std::string requirement_coverage_notes;

    // Result summary
    int total_steps;
    int passed_steps;
    int failed_steps;
    int skipped_steps;
    double pass_rate;

    // Evidence
    std::vector<std::string> attached_evidence_files;
    std::vector<std::string> screenshots;
    std::vector<std::string> waveform_captures;
    std::vector<std::string> log_files;

    // Issues
    std::vector<std::string> defect_ids;
    std::vector<std::string> anomaly_reports;

    // Approval
    bool approved;
    std::string approver;
    std::chrono::system_clock::time_point approval_date;
    std::string approval_comments;
};

/**
 * @brief Hardware verification test suite result
 */
struct HardwareTestSuiteResult {
    // Suite identification
    std::string suite_id;
    std::string suite_name;
    std::string suite_version;
    std::string configuration_baseline;

    // Execution summary
    std::chrono::system_clock::time_point execution_date;
    std::chrono::milliseconds total_execution_time;
    std::string execution_environment;

    // Component under test
    std::string component_id;
    std::string component_name;
    std::string part_number;
    std::string serial_number;
    std::string firmware_version;
    HardwareDAL dal_level;

    // Test results
    std::vector<HardwareTestCaseResult> test_results;

    // Summary statistics
    int total_tests;
    int passed_tests;
    int failed_tests;
    int blocked_tests;
    int skipped_tests;
    double overall_pass_rate;

    // Requirements coverage
    std::map<std::string, bool> requirement_status;
    double requirements_coverage_percent;
    std::vector<std::string> untested_requirements;

    // Certification status
    bool meets_dal_requirements;
    std::vector<std::string> certification_findings;
    std::vector<std::string> open_items;

    // Evidence files
    std::string results_file_path;
    std::string summary_report_path;
    std::string evidence_package_path;
};

/**
 * @brief Test procedure definition
 */
struct HardwareTestProcedure {
    std::string procedure_id;
    std::string procedure_name;
    std::string revision;
    std::string author;
    std::chrono::system_clock::time_point effective_date;

    // Procedure metadata
    HardwareTestCategory category;
    HardwareDAL minimum_dal;
    TestEnvironment required_environment;
    std::vector<std::string> required_equipment;
    std::vector<std::string> prerequisites;
    std::vector<std::string> safety_precautions;

    // Requirements coverage
    std::vector<std::string> verified_requirements;

    // Procedure steps
    struct ProcedureStep {
        std::string step_id;
        int step_number;
        std::string action;
        std::string expected_result;
        std::vector<std::string> acceptance_criteria;
        bool is_mandatory;
        std::chrono::seconds estimated_duration;
    };
    std::vector<ProcedureStep> steps;

    // Approval
    bool approved;
    std::string approver;
    std::chrono::system_clock::time_point approval_date;
};

/**
 * @brief Configuration for hardware test executor
 */
struct HardwareTestExecutorConfig {
    // Output configuration
    std::string output_directory;
    std::string results_subdirectory = "test_results";
    std::string evidence_subdirectory = "evidence";
    std::string reports_subdirectory = "reports";

    // Execution options
    bool auto_generate_evidence = true;
    bool capture_waveforms = true;
    bool capture_screenshots = true;
    bool generate_html_reports = true;
    bool generate_json_results = true;
    bool include_timestamps = true;

    // DAL compliance
    HardwareDAL minimum_dal = HardwareDAL::LEVEL_B;
    bool enforce_dal_compliance = true;
    bool require_witness_signature = true;

    // Timeout settings
    std::chrono::seconds default_step_timeout{60};
    std::chrono::minutes default_test_timeout{30};
    std::chrono::hours default_suite_timeout{8};

    // Evidence retention
    bool archive_evidence = true;
    int evidence_retention_days = 3650;
};

/**
 * @brief Callback types for test execution events
 */
using TestStartCallback = std::function<void(const std::string& test_id)>;
using TestCompleteCallback = std::function<void(const HardwareTestCaseResult& result)>;
using StepCompleteCallback = std::function<void(const std::string& test_id, const HardwareTestStepResult& step)>;
using MeasurementCallback = std::function<void(const HardwareTestResultDetail& measurement)>;

/**
 * @brief Hardware Verification Test Executor
 *
 * Provides automated execution of hardware verification tests with evidence
 * generation for DO-254 certification. Integrates with hardware test equipment
 * and generates certification ready result files.
 */
class HardwareVerificationTestExecutor {
public:
    HardwareVerificationTestExecutor();
    ~HardwareVerificationTestExecutor();

    /**
     * @brief Initialize the test executor
     * @param config Executor configuration
     * @param compliance_tracker Optional compliance tracker for integration
     * @return Status code
     */
    StatusCode initialize(
        const HardwareTestExecutorConfig& config,
        std::shared_ptr<HardwareComplianceTracker> compliance_tracker = nullptr);

    /**
     * @brief Shutdown the test executor
     * @return Status code
     */
    StatusCode shutdown();

    // Test Procedure Management

    /**
     * @brief Load test procedure from file
     * @param procedure_file Path to procedure file
     * @return Loaded procedure or nullopt on error
     */
    std::optional<HardwareTestProcedure> loadTestProcedure(const std::string& procedure_file);

    /**
     * @brief Register test procedure
     * @param procedure Procedure to register
     * @return Status code
     */
    StatusCode registerTestProcedure(const HardwareTestProcedure& procedure);

    /**
     * @brief Get registered procedure by ID
     * @param procedure_id Procedure identifier
     * @return Procedure if found
     */
    std::optional<HardwareTestProcedure> getTestProcedure(const std::string& procedure_id) const;

    // Test Execution

    /**
     * @brief Execute single test case
     * @param procedure_id Procedure to execute
     * @param test_id Unique test run identifier
     * @param environment Test environment
     * @param executed_by Tester name
     * @return Test case result
     */
    HardwareTestCaseResult executeTest(
        const std::string& procedure_id,
        const std::string& test_id,
        TestEnvironment environment,
        const std::string& executed_by);

    /**
     * @brief Execute test suite
     * @param procedure_ids List of procedures to execute
     * @param suite_id Suite identifier
     * @param component_id Component under test
     * @param environment Test environment
     * @param executed_by Tester name
     * @return Suite result
     */
    HardwareTestSuiteResult executeTestSuite(
        const std::vector<std::string>& procedure_ids,
        const std::string& suite_id,
        const std::string& component_id,
        TestEnvironment environment,
        const std::string& executed_by);

    /**
     * @brief Record test step result
     * @param test_id Test identifier
     * @param step_result Step result to record
     * @return Status code
     */
    StatusCode recordStepResult(
        const std::string& test_id,
        const HardwareTestStepResult& step_result);

    /**
     * @brief Record measurement result
     * @param test_id Test identifier
     * @param step_id Step identifier
     * @param measurement Measurement result
     * @return Status code
     */
    StatusCode recordMeasurement(
        const std::string& test_id,
        const std::string& step_id,
        const HardwareTestResultDetail& measurement);

    /**
     * @brief Mark test step as passed
     * @param test_id Test identifier
     * @param step_id Step identifier
     * @param notes Optional notes
     * @return Status code
     */
    StatusCode markStepPassed(
        const std::string& test_id,
        const std::string& step_id,
        const std::string& notes = "");

    /**
     * @brief Mark test step as failed
     * @param test_id Test identifier
     * @param step_id Step identifier
     * @param failure_reason Reason for failure
     * @return Status code
     */
    StatusCode markStepFailed(
        const std::string& test_id,
        const std::string& step_id,
        const std::string& failure_reason);

    /**
     * @brief Finalize test execution
     * @param test_id Test identifier
     * @param witnessed_by Witness name if applicable
     * @return Final test result
     */
    HardwareTestCaseResult finalizeTest(
        const std::string& test_id,
        const std::string& witnessed_by = "");

    // Evidence Generation

    /**
     * @brief Generate test result file
     * @param result Test case result
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateTestResultFile(
        const HardwareTestCaseResult& result,
        const std::string& output_path);

    /**
     * @brief Generate suite result file
     * @param result Suite result
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateSuiteResultFile(
        const HardwareTestSuiteResult& result,
        const std::string& output_path);

    /**
     * @brief Generate HTML test report
     * @param result Test case result
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateHTMLReport(
        const HardwareTestCaseResult& result,
        const std::string& output_path);

    /**
     * @brief Generate suite HTML report
     * @param result Suite result
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateSuiteHTMLReport(
        const HardwareTestSuiteResult& result,
        const std::string& output_path);

    /**
     * @brief Attach evidence file to test
     * @param test_id Test identifier
     * @param evidence_file Path to evidence file
     * @param evidence_type Type description
     * @return Status code
     */
    StatusCode attachEvidence(
        const std::string& test_id,
        const std::string& evidence_file,
        const std::string& evidence_type);

    /**
     * @brief Generate evidence package for test
     * @param test_id Test identifier
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode generateEvidencePackage(
        const std::string& test_id,
        const std::string& output_directory);

    /**
     * @brief Generate suite evidence package
     * @param result Suite result
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode generateSuiteEvidencePackage(
        const HardwareTestSuiteResult& result,
        const std::string& output_directory);

    // Requirements Traceability

    /**
     * @brief Link test to requirement
     * @param test_id Test identifier
     * @param requirement_id Requirement identifier
     * @return Status code
     */
    StatusCode linkToRequirement(
        const std::string& test_id,
        const std::string& requirement_id);

    /**
     * @brief Generate requirements coverage report
     * @param suite_id Suite identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateRequirementsCoverageReport(
        const std::string& suite_id,
        const std::string& output_path);

    // Result Retrieval

    /**
     * @brief Get test result by ID
     * @param test_id Test identifier
     * @return Test result if found
     */
    std::optional<HardwareTestCaseResult> getTestResult(const std::string& test_id) const;

    /**
     * @brief Get suite result by ID
     * @param suite_id Suite identifier
     * @return Suite result if found
     */
    std::optional<HardwareTestSuiteResult> getSuiteResult(const std::string& suite_id) const;

    /**
     * @brief Get all test results for component
     * @param component_id Component identifier
     * @return List of test results
     */
    std::vector<HardwareTestCaseResult> getTestResultsForComponent(
        const std::string& component_id) const;

    /**
     * @brief Get tests verifying requirement
     * @param requirement_id Requirement identifier
     * @return List of test IDs
     */
    std::vector<std::string> getTestsForRequirement(const std::string& requirement_id) const;

    // Callbacks

    /**
     * @brief Set test start callback
     * @param callback Callback function
     */
    void setTestStartCallback(TestStartCallback callback);

    /**
     * @brief Set test complete callback
     * @param callback Callback function
     */
    void setTestCompleteCallback(TestCompleteCallback callback);

    /**
     * @brief Set step complete callback
     * @param callback Callback function
     */
    void setStepCompleteCallback(StepCompleteCallback callback);

    /**
     * @brief Set measurement callback
     * @param callback Callback function
     */
    void setMeasurementCallback(MeasurementCallback callback);

    // Statistics

    /**
     * @brief Get execution statistics
     * @return Map of statistic name to value
     */
    std::map<std::string, double> getExecutionStatistics() const;

    /**
     * @brief Get pass rate for component
     * @param component_id Component identifier
     * @return Pass rate percentage
     */
    double getComponentPassRate(const std::string& component_id) const;

    /**
     * @brief Check if component meets DAL requirements
     * @param component_id Component identifier
     * @param dal Required DAL level
     * @return True if requirements met
     */
    bool meetsDALRequirements(const std::string& component_id, HardwareDAL dal) const;

private:
    // Initialization state
    bool initialized_;
    HardwareTestExecutorConfig config_;
    std::shared_ptr<HardwareComplianceTracker> compliance_tracker_;

    // Registered procedures
    mutable std::mutex procedures_mutex_;
    std::map<std::string, HardwareTestProcedure> procedures_;

    // Active test executions
    mutable std::mutex executions_mutex_;
    std::map<std::string, HardwareTestCaseResult> active_tests_;
    std::map<std::string, std::vector<HardwareTestStepResult>> test_steps_;

    // Completed results
    mutable std::mutex results_mutex_;
    std::map<std::string, HardwareTestCaseResult> completed_tests_;
    std::map<std::string, HardwareTestSuiteResult> completed_suites_;

    // Requirements mapping
    mutable std::mutex requirements_mutex_;
    std::map<std::string, std::vector<std::string>> requirement_to_tests_;
    std::map<std::string, std::vector<std::string>> test_to_requirements_;

    // Callbacks
    TestStartCallback test_start_callback_;
    TestCompleteCallback test_complete_callback_;
    StepCompleteCallback step_complete_callback_;
    MeasurementCallback measurement_callback_;

    // Internal helper methods
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string formatDuration(std::chrono::milliseconds duration) const;
    std::string testStatusToString(HardwareTestStatus status) const;
    std::string testCategoryToString(HardwareTestCategory category) const;
    std::string dalToString(HardwareDAL dal) const;
    std::string environmentToString(TestEnvironment env) const;

    // Evidence generation helpers
    std::string generateJSONResult(const HardwareTestCaseResult& result) const;
    std::string generateJSONSuiteResult(const HardwareTestSuiteResult& result) const;
    std::string generateHTMLTestReport(const HardwareTestCaseResult& result) const;
    std::string generateHTMLSuiteReport(const HardwareTestSuiteResult& result) const;

    // Calculation helpers
    void calculateTestStatistics(HardwareTestCaseResult& result);
    void calculateSuiteStatistics(HardwareTestSuiteResult& result);
    bool checkDALCompliance(const HardwareTestCaseResult& result, HardwareDAL dal) const;

    // File operations
    StatusCode writeToFile(const std::string& content, const std::string& path) const;
    StatusCode createDirectory(const std::string& path) const;
    StatusCode copyFile(const std::string& source, const std::string& dest) const;
};

/**
 * @brief Factory for creating hardware verification test executors
 */
class HardwareVerificationTestExecutorFactory {
public:
    /**
     * @brief Create executor for DAL A hardware verification
     * @param output_directory Output directory for results
     * @return Configured executor
     */
    static std::unique_ptr<HardwareVerificationTestExecutor> createDALAExecutor(
        const std::string& output_directory);

    /**
     * @brief Create executor for DAL B hardware verification
     * @param output_directory Output directory for results
     * @return Configured executor
     */
    static std::unique_ptr<HardwareVerificationTestExecutor> createDALBExecutor(
        const std::string& output_directory);

    /**
     * @brief Create standard test procedure for ARINC 429 interface
     * @param board_id Board identifier
     * @param channel_count Number of channels
     * @return Test procedure
     */
    static HardwareTestProcedure createARINC429TestProcedure(
        const std::string& board_id,
        int channel_count);

    /**
     * @brief Create standard test procedure for sensor interface
     * @param board_id Board identifier
     * @param sensor_type Sensor type
     * @return Test procedure
     */
    static HardwareTestProcedure createSensorInterfaceTestProcedure(
        const std::string& board_id,
        const std::string& sensor_type);

    /**
     * @brief Create standard test procedure for POST verification
     * @param board_id Board identifier
     * @return Test procedure
     */
    static HardwareTestProcedure createPOSTVerificationProcedure(
        const std::string& board_id);

    /**
     * @brief Create standard test procedure for signal integrity
     * @param board_id Board identifier
     * @return Test procedure
     */
    static HardwareTestProcedure createSignalIntegrityProcedure(
        const std::string& board_id);
};

} // namespace verification
} // namespace hardware
} // namespace ap

#endif // HARDWARE_VERIFICATION_TEST_EXECUTOR_H
