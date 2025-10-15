#ifndef AUTOMATED_REQUIREMENTS_COVERAGE_REPORTER_H
#define AUTOMATED_REQUIREMENTS_COVERAGE_REPORTER_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include "requirements_traceability_matrix.h"
#include "issue_anomaly_tracker.h"
#include "structural_coverage_analyzer.h"
#include "certification.h"
#include "ap_types.h"

/**
 * @file automated_requirements_coverage_reporter.h
 * @brief Automated requirements coverage reporting system for DO-178C compliance
 *
 * This system provides automated generation of requirements coverage reports,
 * integrating with existing RTM, issue tracking, and coverage analysis tools
 * to provide comprehensive certification evidence.
 *
 * Key Features:
 * - Automated periodic coverage reporting
 * - Real-time coverage monitoring and alerts
 * - Integration with CI/CD pipeline
 * - Comprehensive coverage metrics and trends
 * - Gap analysis and recommendations
 * - Certification evidence generation
 *
 * Requirements Addressed:
 * - Automated requirements coverage reporting
 * - Continuous coverage monitoring
 * - Certification evidence generation
 * - Coverage trend analysis
 */

namespace ap {
namespace certification {

/**
 * @brief Coverage report configuration
 */
struct CoverageReportConfig {
    bool include_detailed_traces = true;
    bool include_gap_analysis = true;
    bool include_trend_analysis = true;
    bool include_recommendations = true;
    bool include_test_mapping = true;
    bool include_structural_coverage = true;
    bool include_issue_correlation = true;
    std::string report_format = "HTML"; // HTML, JSON, PDF, XML
    std::string report_template = "DEFAULT";
    int trend_window_days = 30;
    double coverage_threshold = 100.0; // Alert threshold
};

/**
 * @brief Coverage metrics snapshot
 */
struct CoverageMetrics {
    std::chrono::system_clock::time_point timestamp;
    double overall_coverage;
    double requirements_coverage;
    double test_coverage;
    double structural_coverage;
    double verification_coverage;
    int total_requirements;
    int traced_requirements;
    int verified_requirements;
    int untested_requirements;
    std::map<std::string, double> component_coverage;
    std::map<std::string, double> dal_level_coverage;
    std::map<std::string, int> coverage_by_type;
};

/**
 * @brief Coverage trend data point
 */
struct CoverageTrendPoint {
    std::chrono::system_clock::time_point timestamp;
    double coverage_percentage;
    std::string milestone;
    std::string notes;
};

/**
 * @brief Coverage gap identification
 */
struct CoverageGap {
    std::string gap_id;
    std::string gap_type; // MISSING_TRACE, MISSING_TEST, MISSING_VERIFICATION
    std::string requirement_id;
    std::string component;
    std::string description;
    std::string severity; // CRITICAL, HIGH, MEDIUM, LOW
    std::vector<std::string> recommendations;
    std::string estimated_effort;
};

/**
 * @brief Coverage alert
 */
struct CoverageAlert {
    std::string alert_id;
    std::chrono::system_clock::time_point timestamp;
    std::string alert_type; // COVERAGE_DROP, THRESHOLD_BREACH, NEW_GAP, TREND_WARNING
    std::string severity;
    std::string description;
    double current_coverage;
    double threshold;
    std::string component_affected;
    std::vector<std::string> actions_required;
};

/**
 * @brief Automated coverage report
 */
struct AutomatedCoverageReport {
    std::string report_id;
    std::chrono::system_clock::time_point generation_timestamp;
    std::string project_name;
    std::string certification_standard;
    CoverageMetrics current_metrics;
    std::vector<CoverageTrendPoint> trend_data;
    std::vector<CoverageGap> identified_gaps;
    std::vector<CoverageAlert> active_alerts;
    std::map<std::string, RequirementRecord> requirement_details;
    std::map<std::string, double> component_scores;
    std::vector<std::string> recommendations;
    std::string executive_summary;
    bool certification_ready;
};

/**
 * @brief Automated Requirements Coverage Reporter
 *
 * Provides automated generation of comprehensive requirements coverage reports
 * with real-time monitoring, trend analysis, and certification evidence generation.
 */
class AutomatedRequirementsCoverageReporter {
public:
    AutomatedRequirementsCoverageReporter();
    ~AutomatedRequirementsCoverageReporter();

    /**
     * @brief Initialize the automated reporter
     * @param rtm_instance Requirements Traceability Matrix instance
     * @param issue_tracker Issue/Anomaly Tracker instance
     * @param coverage_analyzer Structural Coverage Analyzer instance
     * @return Status code
     */
    StatusCode initialize(std::shared_ptr<RequirementsTraceabilityMatrix> rtm_instance,
                         std::shared_ptr<IssueAnomalyTracker> issue_tracker,
                         std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer);

    /**
     * @brief Configure report generation settings
     * @param config Report configuration
     * @return Status code
     */
    StatusCode configure(const CoverageReportConfig& config);

    /**
     * @brief Generate automated coverage report
     * @param output_file Output file path
     * @return Generated report
     */
    AutomatedCoverageReport generateReport(const std::string& output_file);

    /**
     * @brief Generate quick coverage summary
     * @return Coverage metrics summary
     */
    CoverageMetrics generateQuickSummary();

    /**
     * @brief Enable continuous monitoring
     * @param interval_minutes Monitoring interval in minutes
     * @param alert_callback Callback for coverage alerts
     * @return Status code
     */
    StatusCode enableContinuousMonitoring(int interval_minutes,
                                         std::function<void(const CoverageAlert&)> alert_callback);

    /**
     * @brief Disable continuous monitoring
     */
    void disableContinuousMonitoring();

    /**
     * @brief Analyze coverage trends
     * @param days Number of days to analyze
     * @return Trend analysis data
     */
    std::vector<CoverageTrendPoint> analyzeTrends(int days);

    /**
     * @brief Identify coverage gaps
     * @return List of identified gaps
     */
    std::vector<CoverageGap> identifyGaps();

    /**
     * @brief Generate coverage recommendations
     * @return List of recommendations
     */
    std::vector<std::string> generateRecommendations();

    /**
     * @brief Check certification readiness based on coverage
     * @return true if coverage meets certification requirements
     */
    bool checkCertificationReadiness();

    /**
     * @brief Generate executive summary
     * @return Executive summary text
     */
    std::string generateExecutiveSummary();

    /**
     * @brief Export coverage data for external tools
     * @param format Export format (CSV, JSON, XML)
     * @param output_file Output file path
     * @return Status code
     */
    StatusCode exportCoverageData(const std::string& format, const std::string& output_file);

    /**
     * @brief Generate certification evidence package
     * @param output_dir Output directory for evidence files
     * @return Status code
     */
    StatusCode generateCertificationEvidence(const std::string& output_dir);

    /**
     * @brief Get historical coverage metrics
     * @param start_date Start date for historical data
     * @param end_date End date for historical data
     * @return Historical metrics
     */
    std::vector<CoverageMetrics> getHistoricalMetrics(
        const std::chrono::system_clock::time_point& start_date,
        const std::chrono::system_clock::time_point& end_date);

    /**
     * @brief Set coverage alert thresholds
     * @param thresholds Map of metric name to threshold value
     */
    void setAlertThresholds(const std::map<std::string, double>& thresholds);

    /**
     * @brief Generate coverage heatmap data
     * @return Heatmap data for visualization
     */
    std::map<std::string, std::map<std::string, double>> generateHeatmapData();

    /**
     * @brief Schedule automated report generation
     * @param schedule_spec Cron-style schedule specification
     * @param output_dir Output directory for scheduled reports
     * @return Status code
     */
    StatusCode scheduleReportGeneration(const std::string& schedule_spec,
                                       const std::string& output_dir);

    /**
     * @brief Integration with CI/CD pipeline
     * @param pipeline_config CI/CD pipeline configuration
     * @return Status code
     */
    StatusCode integrateCICD(const std::map<std::string, std::string>& pipeline_config);

private:
    // Internal data structures
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<IssueAnomalyTracker> issue_tracker_;
    std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer_;

    CoverageReportConfig config_;
    std::vector<CoverageMetrics> metrics_history_;
    std::map<std::string, double> alert_thresholds_;
    std::vector<CoverageAlert> active_alerts_;

    bool monitoring_enabled_;
    std::thread monitoring_thread_;
    std::mutex monitoring_mutex_;
    std::function<void(const CoverageAlert&)> alert_callback_;

    // Helper methods
    CoverageMetrics calculateCurrentMetrics();
    std::vector<CoverageGap> analyzeGaps();
    void checkAlertConditions(const CoverageMetrics& metrics);
    void monitoringLoop(int interval_minutes);

    std::string generateHTMLReport(const AutomatedCoverageReport& report);
    std::string generateJSONReport(const AutomatedCoverageReport& report);
    std::string generatePDFReport(const AutomatedCoverageReport& report);
    std::string generateXMLReport(const AutomatedCoverageReport& report);

    void correlateWithIssues(AutomatedCoverageReport& report);
    void addTrendAnalysis(AutomatedCoverageReport& report);
    void generateGapRecommendations(CoverageGap& gap);

    double calculateComponentCoverage(const std::string& component);
    double calculateDALCoverage(const std::string& dal_level);
    bool meetsMinimumCoverage(const CoverageMetrics& metrics);

    void persistMetrics(const CoverageMetrics& metrics);
    void loadHistoricalMetrics();
};

/**
 * @brief Coverage report scheduler
 */
class CoverageReportScheduler {
public:
    /**
     * @brief Schedule periodic report generation
     * @param reporter Reporter instance
     * @param schedule Schedule specification
     * @param output_dir Output directory
     * @return Scheduler ID
     */
    static std::string schedulePeriodic(
        std::shared_ptr<AutomatedRequirementsCoverageReporter> reporter,
        const std::string& schedule,
        const std::string& output_dir);

    /**
     * @brief Cancel scheduled reports
     * @param scheduler_id Scheduler ID
     */
    static void cancelSchedule(const std::string& scheduler_id);

    /**
     * @brief Get next scheduled run time
     * @param scheduler_id Scheduler ID
     * @return Next run timestamp
     */
    static std::chrono::system_clock::time_point getNextRun(const std::string& scheduler_id);
};

/**
 * @brief Coverage visualization helper
 */
class CoverageVisualization {
public:
    /**
     * @brief Generate coverage dashboard HTML
     * @param report Coverage report
     * @param output_file Output HTML file
     */
    static void generateDashboard(const AutomatedCoverageReport& report,
                                 const std::string& output_file);

    /**
     * @brief Generate coverage trend chart
     * @param trend_data Trend data points
     * @param output_file Output chart file
     */
    static void generateTrendChart(const std::vector<CoverageTrendPoint>& trend_data,
                                  const std::string& output_file);

    /**
     * @brief Generate coverage heatmap
     * @param heatmap_data Heatmap data
     * @param output_file Output heatmap file
     */
    static void generateHeatmap(const std::map<std::string, std::map<std::string, double>>& heatmap_data,
                               const std::string& output_file);
};

} // namespace certification
} // namespace ap

#endif // AUTOMATED_REQUIREMENTS_COVERAGE_REPORTER_H