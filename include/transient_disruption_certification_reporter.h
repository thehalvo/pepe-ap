#ifndef TRANSIENT_DISRUPTION_CERTIFICATION_REPORTER_H
#define TRANSIENT_DISRUPTION_CERTIFICATION_REPORTER_H

#include "ap_types.h"
#include "transient_disruption_validator.h"
#include "failover_transient_metrics_collector.h"
#include "channel_failover_transient_analyzer.h"
#include <string>
#include <vector>
#include <map>
#include <chrono>
#include <memory>
#include <sstream>

namespace ap {

/**
 * @brief Certification test result for a specific transient requirement
 */
struct TransientCertificationTestResult {
    std::string requirement_id;
    std::string requirement_text;
    std::string test_description;
    bool passed;
    double margin;
    std::string evidence;
    std::chrono::system_clock::time_point test_time;
    std::vector<std::string> deviations;
};

/**
 * @brief DO-178C compliance summary
 */
struct ComplianceSummary {
    int total_requirements;
    int requirements_passed;
    int requirements_failed;
    int requirements_not_tested;
    double compliance_percentage;
    std::vector<std::string> critical_failures;
    bool certification_ready;
    std::chrono::system_clock::time_point assessment_time;
};

/**
 * @brief Transient requirement coverage
 */
struct TransientRequirementCoverage {
    std::string requirement_id;
    std::string requirement_description;
    int test_count;
    int pass_count;
    int fail_count;
    double worst_case_margin;
    std::chrono::system_clock::time_point last_test;
    std::vector<std::string> test_scenarios;
};

/**
 * @brief Configuration for report generation
 */
struct ReportConfiguration {
    bool include_detailed_metrics = true;
    bool include_time_series_data = false;
    bool include_frequency_analysis = true;
    bool include_trend_analysis = true;
    bool include_test_evidence = true;
    bool generate_html = true;
    bool generate_pdf = false;
    std::string report_title = "FCC Channel Failover Transient Disruption Certification Report";
    std::string project_info = "Autopilot System DO-178C Compliance";
    std::string dal_level = "DAL A";
};

/**
 * @brief DO-178C certification reporter for transient disruptions
 *
 * Generates comprehensive certification evidence reports for channel
 * failover transient behavior compliance with DO-178C requirements.
 *
 * DAL: A (critical for certification)
 */
class TransientDisruptionCertificationReporter {
public:
    TransientDisruptionCertificationReporter();
    ~TransientDisruptionCertificationReporter() = default;

    /**
     * @brief Initialize the reporter
     * @param config Report configuration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const ReportConfiguration& config = ReportConfiguration());

    /**
     * @brief Add validation results to the report
     * @param report Validation report from TransientDisruptionValidator
     */
    void addValidationReport(const TransientValidationReport& report);

    /**
     * @brief Add metrics data to the report
     * @param metrics Metrics from FailoverTransientMetricsCollector
     */
    void addMetricsData(const FailoverEventMetrics& metrics);

    /**
     * @brief Add analysis results to the report
     * @param analysis Analysis from ChannelFailoverTransientAnalyzer
     */
    void addAnalysisResults(const TransientAnalysisResult& analysis);

    /**
     * @brief Generate comprehensive certification report
     * @param output_path Path to save the report
     * @return true if report generated successfully
     */
    bool generateReport(const std::string& output_path);

    /**
     * @brief Generate HTML format report
     * @return HTML formatted report string
     */
    std::string generateHTMLReport() const;

    /**
     * @brief Generate JSON format report
     * @return JSON formatted report string
     */
    std::string generateJSONReport() const;

    /**
     * @brief Generate executive summary
     * @return Executive summary string
     */
    std::string generateExecutiveSummary() const;

    /**
     * @brief Get compliance summary
     * @return Current compliance status
     */
    ComplianceSummary getComplianceSummary() const;

    /**
     * @brief Get requirement coverage
     * @return Map of requirement ID to coverage data
     */
    std::map<std::string, TransientRequirementCoverage> getRequirementCoverage() const;

    /**
     * @brief Check if system is certification ready
     * @return true if all requirements are met
     */
    bool isCertificationReady() const;

    /**
     * @brief Get critical issues preventing certification
     * @return Vector of critical issue descriptions
     */
    std::vector<std::string> getCriticalIssues() const;

    /**
     * @brief Clear all collected data
     */
    void clearData();

private:
    /**
     * @brief Initialize DO-178C requirements
     */
    void initializeRequirements();

    /**
     * @brief Map validation results to requirements
     * @param report Validation report
     */
    void mapValidationToRequirements(const TransientValidationReport& report);

    /**
     * @brief Generate requirement test evidence
     * @param req_id Requirement ID
     * @return Formatted test evidence
     */
    std::string generateTestEvidence(const std::string& req_id) const;

    /**
     * @brief Format timestamp for reports
     * @param time Time point to format
     * @return Formatted timestamp string
     */
    std::string formatTimestamp(const std::chrono::system_clock::time_point& time) const;

    /**
     * @brief Generate CSS for HTML reports
     * @return CSS style string
     */
    std::string generateCSS() const;

    /**
     * @brief Generate JavaScript for interactive charts
     * @return JavaScript code string
     */
    std::string generateJavaScript() const;

    /**
     * @brief Create compliance chart data
     * @return Chart data in JSON format
     */
    std::string createComplianceChartData() const;

    /**
     * @brief Create trend analysis chart data
     * @return Chart data in JSON format
     */
    std::string createTrendChartData() const;

    // Report configuration
    ReportConfiguration config_;

    // DO-178C requirements mapping
    std::map<std::string, std::string> do178c_requirements_;
    std::map<std::string, TransientRequirementCoverage> requirement_coverage_;
    std::map<std::string, std::vector<TransientCertificationTestResult>> test_results_;

    // Collected data
    std::vector<TransientValidationReport> validation_reports_;
    std::vector<FailoverEventMetrics> metrics_data_;
    std::vector<TransientAnalysisResult> analysis_results_;

    // Summary data
    ComplianceSummary compliance_summary_;
    std::vector<std::string> critical_issues_;

    // Report generation timestamp
    mutable std::chrono::system_clock::time_point report_timestamp_;

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // TRANSIENT_DISRUPTION_CERTIFICATION_REPORTER_H