#ifndef FCC_FLIGHT_TEST_CERTIFICATION_H
#define FCC_FLIGHT_TEST_CERTIFICATION_H

/**
 * @file fcc_flight_test_certification.h
 * @brief Flight Control Computer Flight Test Certification Framework
 *
 * This module provides the integration layer between actual flight test data
 * and the certification evidence generation system. It directly addresses
 * VR-FCC-01 through VR-FCC-05 requirements by providing flight test validation
 * with real aircraft data rather than HIL simulation alone.
 *
 * Requirements addressed:
 * - VR-FCC-01: Lab and HIL tests shall demonstrate all functional modes
 *              under normal and fault conditions meet timing and performance
 *              constraints (EXTENDED to include actual flight test data)
 * - VR-FCC-02: Structural coverage analysis shall meet DO-178C DAL A/B
 *              guidelines (flight test execution path validation)
 * - VR-FCC-03: Latency tests shall confirm the 20 ms cycle time under
 *              worst case loads (actual flight timing measurement)
 * - VR-FCC-04: Fault injection tests shall demonstrate correct channel
 *              failover (flight test fault response verification)
 * - VR-FCC-05: Requirements traceability shall be maintained from system
 *              requirements through test cases (flight test evidence linkage)
 *
 * DAL: A (certification critical)
 */

#include "ap_types.h"
#include "airborne_telemetry_acquisition.h"
#include "flight_data_recorder_acquisition.h"
#include "flight_test_data_correlation.h"
#include "hil_test_framework.h"
#include "certification_test_framework.h"
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <functional>

namespace ap {
namespace certification {

/**
 * @brief Flight test validation requirement mapping
 */
struct FCCVerificationRequirement {
    std::string requirement_id;                 // e.g., "VR-FCC-01"
    std::string description;
    std::string verification_method;            // "Flight Test", "HIL", "Analysis"
    std::string acceptance_criteria;

    // Timing requirements (where applicable)
    bool has_timing_requirement;
    double timing_limit_ms;
    double timing_margin_percent;

    // Coverage requirements (where applicable)
    bool has_coverage_requirement;
    double required_coverage_percent;
    std::string coverage_type;                  // "MC/DC", "Decision", "Statement"

    // Traceability
    std::vector<std::string> parent_requirements;
    std::vector<std::string> derived_requirements;
    std::vector<std::string> test_case_ids;
};

/**
 * @brief Flight test point definition
 */
struct FlightTestPoint {
    std::string test_point_id;
    std::string test_card_number;
    std::vector<std::string> requirement_ids;   // Requirements being verified

    // Test conditions
    struct TestConditions {
        double altitude_ft_min;
        double altitude_ft_max;
        double airspeed_kts_min;
        double airspeed_kts_max;
        double aoa_deg_min;
        double aoa_deg_max;
        std::string aircraft_configuration;
        std::string atmospheric_conditions;
        std::string autopilot_mode;
    } conditions;

    // Test procedure
    std::vector<std::string> procedure_steps;
    double expected_duration_sec;
    std::vector<std::string> safety_limits;

    // Success criteria
    struct SuccessCriteria {
        bool timing_compliance_required;
        double max_cycle_time_ms;
        double max_latency_ms;
        bool fault_detection_required;
        double max_fault_detection_time_ms;
        bool performance_compliance_required;
        double altitude_tolerance_ft;
        double heading_tolerance_deg;
        double airspeed_tolerance_kts;
    } success_criteria;

    // Data requirements
    double min_sample_rate_hz;
    std::vector<std::string> required_parameters;
    double min_data_quality_percent;
};

/**
 * @brief Flight test execution record
 */
struct FlightTestExecution {
    std::string execution_id;
    FlightTestPoint test_point;
    std::string flight_number;
    std::string aircraft_registration;
    std::chrono::system_clock::time_point execution_time;

    // Test crew
    std::string test_pilot;
    std::string test_engineer;
    std::string safety_observer;

    // Actual conditions
    struct ActualConditions {
        double altitude_ft;
        double airspeed_kts;
        double aoa_deg;
        double outside_air_temp_c;
        double wind_speed_kts;
        double wind_direction_deg;
        std::string actual_configuration;
    } actual_conditions;

    // Test data source
    enum class DataSourceType {
        REALTIME_TELEMETRY,
        FDR_POSTFLIGHT,
        QAR_POSTFLIGHT,
        DAU_RECORDING,
        COMBINED_SOURCES
    } data_source_type;

    std::vector<flight_test::TelemetryFrame> telemetry_data;
    std::vector<flight_test::FDRDataFrame> fdr_data;

    // Execution status
    bool test_completed;
    bool test_aborted;
    std::string abort_reason;
    std::vector<std::string> deviations;
    std::vector<std::string> safety_events;
};

/**
 * @brief Flight test verification result
 */
struct FlightTestVerificationResult {
    std::string requirement_id;
    std::string test_execution_id;
    std::chrono::system_clock::time_point verification_date;

    // Verification status
    enum class Status {
        PASSED,
        FAILED,
        PARTIALLY_PASSED,
        INCONCLUSIVE,
        NOT_TESTED
    } status;

    // Timing verification results (VR-FCC-01, VR-FCC-03)
    struct TimingResults {
        bool timing_validated;
        double measured_cycle_time_ms;
        double required_cycle_time_ms;
        double cycle_time_margin_ms;
        double measured_latency_ms;
        double required_latency_ms;
        double latency_margin_ms;
        uint32_t timing_violations_observed;
        double worst_case_cycle_time_ms;
        double average_cycle_time_ms;
        bool meets_requirement;
        std::string timing_notes;
    } timing_results;

    // Fault detection results (VR-FCC-04)
    struct FaultDetectionResults {
        bool fault_detection_validated;
        uint32_t faults_injected;
        uint32_t faults_detected;
        uint32_t faults_missed;
        double detection_rate_percent;
        double average_detection_time_ms;
        double worst_case_detection_time_ms;
        double required_detection_time_ms;
        bool channel_failover_successful;
        double failover_transient_deg;
        double max_transient_allowed_deg;
        bool meets_requirement;
        std::string fault_detection_notes;
    } fault_detection_results;

    // Performance results (VR-FCC-01)
    struct PerformanceResults {
        bool performance_validated;
        double altitude_hold_error_ft;
        double altitude_hold_tolerance_ft;
        double heading_hold_error_deg;
        double heading_hold_tolerance_deg;
        double cpu_utilization_percent;
        double cpu_utilization_limit_percent;
        bool meets_requirement;
        std::string performance_notes;
    } performance_results;

    // Coverage verification (VR-FCC-02)
    struct CoverageResults {
        bool coverage_validated;
        double achieved_coverage_percent;
        double required_coverage_percent;
        std::string coverage_type;
        std::vector<std::string> uncovered_paths;
        bool flight_test_paths_exercised;
        std::string coverage_notes;
    } coverage_results;

    // Traceability verification (VR-FCC-05)
    struct TraceabilityResults {
        bool traceability_validated;
        std::vector<std::string> linked_requirements;
        std::vector<std::string> linked_test_cases;
        std::vector<std::string> evidence_artifacts;
        bool bidirectional_trace_complete;
        std::string traceability_notes;
    } traceability_results;

    // Evidence artifacts
    std::vector<std::string> data_file_paths;
    std::vector<std::string> plot_file_paths;
    std::string verification_report_path;
    std::string video_file_path;

    // Reviewer information
    std::string verified_by;
    std::string reviewed_by;
    std::chrono::system_clock::time_point review_date;
    std::string reviewer_comments;
};

/**
 * @brief HIL to flight test correlation result
 */
struct HILFlightTestCorrelation {
    std::string correlation_id;
    std::string hil_test_id;
    std::string flight_test_id;
    std::chrono::system_clock::time_point analysis_date;

    // Correlation metrics
    struct CorrelationMetrics {
        double timing_correlation;              // 0.0 to 1.0
        double performance_correlation;
        double fault_response_correlation;
        double overall_correlation;
        bool correlation_acceptable;            // >= 0.90 for certification
    } metrics;

    // Parameter by parameter comparison
    struct ParameterComparison {
        std::string parameter_name;
        double hil_value;
        double flight_value;
        double difference;
        double tolerance;
        bool within_tolerance;
    };
    std::vector<ParameterComparison> parameter_comparisons;

    // Timing comparison
    struct TimingComparison {
        std::string timing_metric;
        double hil_timing_ms;
        double flight_timing_ms;
        double difference_ms;
        double acceptable_difference_ms;
        bool acceptable;
    };
    std::vector<TimingComparison> timing_comparisons;

    // Discrepancies
    std::vector<std::string> discrepancies;
    std::vector<std::string> discrepancy_dispositions;
    bool all_discrepancies_resolved;

    // Certification statement
    bool suitable_for_certification_credit;
    std::string certification_statement;
};

/**
 * @brief Flight test certification evidence package
 */
struct FCCCertificationEvidencePackage {
    std::string package_id;
    std::string aircraft_type;
    std::string software_version;
    std::chrono::system_clock::time_point generation_date;

    // Verification requirements summary
    struct RequirementsSummary {
        uint32_t total_requirements;
        uint32_t requirements_verified;
        uint32_t requirements_passed;
        uint32_t requirements_failed;
        uint32_t requirements_partial;
        double verification_completeness_percent;
    } requirements_summary;

    // VR-FCC specific results
    FlightTestVerificationResult vr_fcc_01_result;
    FlightTestVerificationResult vr_fcc_02_result;
    FlightTestVerificationResult vr_fcc_03_result;
    FlightTestVerificationResult vr_fcc_04_result;
    FlightTestVerificationResult vr_fcc_05_result;

    // Flight test summary
    struct FlightTestSummary {
        uint32_t total_test_flights;
        double total_flight_hours;
        uint32_t test_points_executed;
        uint32_t test_points_passed;
        uint32_t test_points_failed;
        uint32_t test_points_incomplete;
        std::vector<std::string> flight_numbers;
    } flight_test_summary;

    // HIL correlation summary
    struct HILCorrelationSummary {
        uint32_t correlation_analyses_performed;
        double average_correlation_score;
        double minimum_correlation_score;
        bool all_correlations_acceptable;
        std::vector<std::string> discrepancy_resolutions;
    } hil_correlation_summary;

    // Evidence artifacts
    std::vector<std::string> test_reports;
    std::vector<std::string> data_packages;
    std::vector<std::string> analysis_reports;
    std::vector<std::string> correlation_reports;
    std::string requirements_traceability_matrix;
    std::string software_accomplishment_summary;

    // Certification statement
    bool ready_for_certification;
    std::string certification_statement;
    std::vector<std::string> open_issues;
    std::vector<std::string> deferred_items;
};

/**
 * @brief Configuration for flight test certification
 */
struct FCCFlightTestCertificationConfig {
    // Test campaign information
    std::string test_campaign_id;
    std::string aircraft_type;
    std::string software_part_number;
    std::string software_version;

    // Timing requirements per FCC specification
    double required_cycle_time_ms = 20.0;       // VR-FCC-03
    double required_latency_ms = 40.0;          // PR-FCC-02
    double required_cpu_headroom_percent = 30.0; // PR-FCC-05

    // Fault detection requirements
    double max_fault_detection_time_ms = 200.0; // SR-FCC-06
    double max_failover_transient_deg = 2.0;    // SR-FCC-07

    // Performance requirements
    double altitude_hold_tolerance_ft = 50.0;   // PR-FCC-03
    double heading_hold_tolerance_deg = 2.0;    // PR-FCC-04

    // Coverage requirements
    double required_mcdc_coverage_percent = 100.0; // DR-FCC-02

    // Correlation requirements
    double min_hil_correlation_score = 0.90;
    double max_timing_correlation_diff_ms = 5.0;

    // Output configuration
    std::string output_directory;
    bool generate_detailed_reports = true;
    bool generate_correlation_plots = true;
};

/**
 * @brief FCC Flight Test Certification Manager
 *
 * Manages the integration of actual flight test data with certification
 * evidence generation. Provides validation of VR-FCC requirements using
 * real aircraft data instead of simulation alone.
 *
 * DAL: A (certification critical)
 */
class FCCFlightTestCertificationManager {
public:
    FCCFlightTestCertificationManager();
    virtual ~FCCFlightTestCertificationManager();

    /**
     * @brief Initialize certification manager
     * @param config Configuration settings
     * @return Status code
     */
    virtual StatusCode initialize(const FCCFlightTestCertificationConfig& config);

    /**
     * @brief Shutdown manager
     * @return Status code
     */
    virtual StatusCode shutdown();

    // Test Point Management

    /**
     * @brief Register flight test point
     * @param test_point Test point definition
     * @return Status code
     */
    virtual StatusCode registerTestPoint(const FlightTestPoint& test_point);

    /**
     * @brief Load test points from file
     * @param filepath Test point definition file
     * @return Status code
     */
    virtual StatusCode loadTestPoints(const std::string& filepath);

    /**
     * @brief Get all registered test points
     * @return Vector of test points
     */
    virtual std::vector<FlightTestPoint> getTestPoints() const;

    // Flight Test Execution

    /**
     * @brief Record flight test execution
     * @param execution Test execution record
     * @return Status code
     */
    virtual StatusCode recordTestExecution(const FlightTestExecution& execution);

    /**
     * @brief Import telemetry data for test execution
     * @param execution_id Execution identifier
     * @param telemetry_acquisition Telemetry acquisition interface
     * @return Status code
     */
    virtual StatusCode importTelemetryData(
        const std::string& execution_id,
        std::shared_ptr<flight_test::AirborneTelemetryAcquisition> telemetry);

    /**
     * @brief Import FDR data for test execution
     * @param execution_id Execution identifier
     * @param fdr_acquisition FDR acquisition interface
     * @return Status code
     */
    virtual StatusCode importFDRData(
        const std::string& execution_id,
        std::shared_ptr<flight_test::FlightDataRecorderAcquisition> fdr);

    // Verification

    /**
     * @brief Verify VR-FCC-01: Timing and performance under normal/fault conditions
     * @param execution_ids List of test execution IDs to analyze
     * @return Verification result
     */
    virtual FlightTestVerificationResult verifyVRFCC01(
        const std::vector<std::string>& execution_ids);

    /**
     * @brief Verify VR-FCC-02: Structural coverage analysis
     * @param execution_ids List of test execution IDs
     * @param coverage_data Path to coverage analysis data
     * @return Verification result
     */
    virtual FlightTestVerificationResult verifyVRFCC02(
        const std::vector<std::string>& execution_ids,
        const std::string& coverage_data);

    /**
     * @brief Verify VR-FCC-03: 20ms cycle time under worst case loads
     * @param execution_ids List of test execution IDs
     * @return Verification result
     */
    virtual FlightTestVerificationResult verifyVRFCC03(
        const std::vector<std::string>& execution_ids);

    /**
     * @brief Verify VR-FCC-04: Fault injection and channel failover
     * @param execution_ids List of test execution IDs with fault conditions
     * @return Verification result
     */
    virtual FlightTestVerificationResult verifyVRFCC04(
        const std::vector<std::string>& execution_ids);

    /**
     * @brief Verify VR-FCC-05: Requirements traceability
     * @param requirements_matrix Path to requirements traceability matrix
     * @return Verification result
     */
    virtual FlightTestVerificationResult verifyVRFCC05(
        const std::string& requirements_matrix);

    // HIL Correlation

    /**
     * @brief Correlate flight test data with HIL results
     * @param flight_execution_id Flight test execution ID
     * @param hil_test_id HIL test ID
     * @return Correlation result
     */
    virtual HILFlightTestCorrelation correlateWithHIL(
        const std::string& flight_execution_id,
        const std::string& hil_test_id);

    /**
     * @brief Perform batch correlation analysis
     * @param correlation_pairs Pairs of (flight_test_id, hil_test_id)
     * @return Vector of correlation results
     */
    virtual std::vector<HILFlightTestCorrelation> performBatchCorrelation(
        const std::vector<std::pair<std::string, std::string>>& correlation_pairs);

    // Certification Package Generation

    /**
     * @brief Generate complete certification evidence package
     * @return Evidence package
     */
    virtual FCCCertificationEvidencePackage generateEvidencePackage();

    /**
     * @brief Export evidence package to files
     * @param package Evidence package
     * @param output_directory Output directory
     * @return Status code
     */
    virtual StatusCode exportEvidencePackage(
        const FCCCertificationEvidencePackage& package,
        const std::string& output_directory);

    /**
     * @brief Generate certification compliance matrix
     * @param filepath Output file path
     * @return Status code
     */
    virtual StatusCode generateComplianceMatrix(const std::string& filepath);

    /**
     * @brief Generate flight test summary report
     * @param filepath Output file path
     * @return Status code
     */
    virtual StatusCode generateSummaryReport(const std::string& filepath);

    // Status and Progress

    /**
     * @brief Get certification progress
     * @return Progress structure
     */
    struct CertificationProgress {
        double overall_progress_percent;
        uint32_t test_points_completed;
        uint32_t test_points_remaining;
        uint32_t verifications_complete;
        uint32_t verifications_remaining;
        uint32_t correlations_complete;
        uint32_t correlations_remaining;
        std::vector<std::string> blocking_issues;
        std::chrono::system_clock::time_point estimated_completion;
    };
    virtual CertificationProgress getProgress() const;

    /**
     * @brief Get list of open issues blocking certification
     * @return Vector of issue descriptions
     */
    virtual std::vector<std::string> getOpenIssues() const;

private:
    FCCFlightTestCertificationConfig config_;

    // Test points
    mutable std::mutex test_points_mutex_;
    std::map<std::string, FlightTestPoint> test_points_;

    // Test executions
    mutable std::mutex executions_mutex_;
    std::map<std::string, FlightTestExecution> test_executions_;

    // Verification results
    mutable std::mutex results_mutex_;
    std::map<std::string, FlightTestVerificationResult> verification_results_;

    // Correlations
    mutable std::mutex correlations_mutex_;
    std::vector<HILFlightTestCorrelation> correlations_;

    // State
    std::atomic<bool> initialized_{false};

    // Internal methods
    void analyzeTimingData(const FlightTestExecution& execution,
                          FlightTestVerificationResult::TimingResults& results);
    void analyzeFaultResponse(const FlightTestExecution& execution,
                             FlightTestVerificationResult::FaultDetectionResults& results);
    void analyzePerformance(const FlightTestExecution& execution,
                           FlightTestVerificationResult::PerformanceResults& results);
    void validateTraceability(const FlightTestExecution& execution,
                             FlightTestVerificationResult::TraceabilityResults& results);
    void generateVerificationReport(const FlightTestVerificationResult& result,
                                   const std::string& filepath);
    void computeCorrelationMetrics(const FlightTestExecution& flight_data,
                                  const ap::test::HILTestResults& hil_data,
                                  HILFlightTestCorrelation& correlation);
};

/**
 * @brief Factory function to create certification manager
 * @return Unique pointer to manager
 */
std::unique_ptr<FCCFlightTestCertificationManager> createCertificationManager();

/**
 * @brief Standard VR-FCC verification requirement definitions
 */
namespace StandardFCCVerificationRequirements {
    extern const FCCVerificationRequirement VR_FCC_01;
    extern const FCCVerificationRequirement VR_FCC_02;
    extern const FCCVerificationRequirement VR_FCC_03;
    extern const FCCVerificationRequirement VR_FCC_04;
    extern const FCCVerificationRequirement VR_FCC_05;

    std::vector<FCCVerificationRequirement> getAllRequirements();
    std::vector<FlightTestPoint> getRequiredTestPoints();
}

} // namespace certification
} // namespace ap

#endif // FCC_FLIGHT_TEST_CERTIFICATION_H
