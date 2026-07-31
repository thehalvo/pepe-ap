/**
 * @file automated_coverage_report_generator.h
 * @brief Automated Structural Coverage Report Generation System
 *
 * This module provides comprehensive automated generation of structural
 * coverage reports for DO-178C compliance. It integrates MC/DC, decision,
 * and statement coverage analysis with automated report formatting.
 *
 * Key Features:
 * - Automated report generation in multiple formats
 * - Real-time coverage data collection and reporting
 * - DO-178C Table A-7 compliance matrices
 * - Integration with all coverage tools
 * - Customizable report templates
 *
 * Requirements Addressed:
 * - Automated structural coverage report generation
 * - DO-178C compliance reporting
 * - Multi-format certification evidence
 */

#ifndef AUTOMATED_COVERAGE_REPORT_GENERATOR_H
#define AUTOMATED_COVERAGE_REPORT_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include "ap_types.h"
#include "certification.h"
#include "structural_coverage_analyzer.h"
#include "mcdc_coverage_tool_adapter.h"
#include "do178c_decision_coverage_tool.h"
#include "requirements_traceability_matrix.h"
#include "formal_coverage_report_generator.h"
#include "fcc_mcdc_coverage_reporter.h"

namespace ap {
namespace certification {

using ap::MCDCCoveragePoint;
using ap::FCCMCDCCoverageReporter;
using autopilot::certification::ComponentCoverageData;

/**
 * @brief Report generation configuration
 */
struct ReportConfiguration {
    // Report metadata
    std::string project_name;
    std::string project_version;
    std::string company_name;
    std::string certification_authority;
    std::string report_title;
    TimePoint generation_time;

    // Coverage sources
    bool include_statement_coverage = true;
    bool include_decision_coverage = true;
    bool include_mcdc_coverage = true;
    bool include_function_coverage = true;
    bool include_call_coverage = true;

    // Report sections
    bool include_executive_summary = true;
    bool include_detailed_metrics = true;
    bool include_coverage_trends = true;
    bool include_gap_analysis = true;
    bool include_rtm_mapping = true;
    bool include_do178c_compliance = true;
    bool include_certification_checklist = true;

    // Formatting options
    bool use_color_coding = true;
    bool include_charts = true;
    bool include_code_snippets = true;
    size_t max_gap_listings = 50;

    // Output formats
    std::vector<std::string> output_formats; // HTML, PDF, DOCX, XML, JSON
};

/**
 * @brief Combined coverage data from all sources
 */
struct CombinedCoverageData {
    // Overall metrics
    StructuralCoverageMetrics structural_metrics;
    DecisionCoverageMetrics decision_metrics;

    // MC/DC specific
    std::map<std::string, MCDCCoveragePoint> mcdc_points;
    double overall_mcdc_coverage;

    // Function coverage
    size_t total_functions;
    size_t covered_functions;
    std::vector<std::string> uncovered_functions;

    // Component breakdown
    std::map<std::string, ComponentCoverageData> component_coverage;

    // File-level coverage
    std::map<std::string, double> file_coverage_map;

    // Historical data
    std::vector<std::pair<TimePoint, double>> coverage_history;

    // Compliance status
    std::map<DesignAssuranceLevel, bool> dal_compliance;
};

/**
 * @brief Report section content
 */
struct ReportSection {
    std::string id;
    std::string title;
    std::string content;      // HTML/Markdown content
    std::vector<std::string> subsections;
    std::map<std::string, std::string> data_tables;
    std::vector<std::string> charts;
    int priority;  // For ordering sections
};

/**
 * @brief Coverage trend analysis data
 */
struct CoverageTrendData {
    TimePoint start_date;
    TimePoint end_date;
    std::vector<std::pair<TimePoint, double>> statement_trend;
    std::vector<std::pair<TimePoint, double>> decision_trend;
    std::vector<std::pair<TimePoint, double>> mcdc_trend;
    double average_improvement_rate;
    std::string trend_summary;
};

/**
 * @brief Automated Coverage Report Generator
 *
 * Central system for generating comprehensive structural coverage
 * reports combining data from multiple coverage analysis tools.
 */
class AutomatedCoverageReportGenerator {
public:
    AutomatedCoverageReportGenerator();
    ~AutomatedCoverageReportGenerator();

    /**
     * @brief Initialize with project configuration
     * @param config Report configuration
     * @return Status code
     */
    StatusCode initialize(const ReportConfiguration& config);

    /**
     * @brief Set coverage data sources
     */
    void setStructuralAnalyzer(std::shared_ptr<StructuralCoverageAnalyzer> analyzer);
    void setMCDCAdapter(std::shared_ptr<MCDCCoverageToolAdapter> adapter);
    void setDecisionTool(std::shared_ptr<DO178CDecisionCoverageTool> tool);
    void setRTM(std::shared_ptr<RequirementsTraceabilityMatrix> rtm);

    /**
     * @brief Collect coverage data from all sources
     * @return Combined coverage data
     */
    CombinedCoverageData collectCoverageData();

    /**
     * @brief Generate automated coverage report
     * @param output_dir Output directory for reports
     * @return List of generated report files
     */
    std::vector<std::string> generateReports(const std::string& output_dir);

    /**
     * @brief Generate specific report format
     * @param format Output format (HTML, PDF, etc.)
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateReport(const std::string& format, const std::string& output_file);

    /**
     * @brief Generate DO-178C certification package
     * @param output_dir Output directory
     * @return List of generated certification files
     */
    std::vector<std::string> generateCertificationPackage(const std::string& output_dir);

    /**
     * @brief Schedule automated report generation
     * @param interval Generation interval
     * @param output_dir Output directory
     * @param callback Completion callback
     */
    void scheduleAutomatedReporting(std::chrono::hours interval,
                                   const std::string& output_dir,
                                   std::function<void(const std::vector<std::string>&)> callback);

    /**
     * @brief Generate incremental coverage report
     * @param baseline_data Previous coverage data
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateIncrementalReport(const CombinedCoverageData& baseline_data,
                                  const std::string& output_file);

    /**
     * @brief Analyze coverage trends
     * @param history_dir Directory with historical data
     * @return Coverage trend analysis
     */
    CoverageTrendData analyzeCoverageTrends(const std::string& history_dir);

    /**
     * @brief Export coverage data for archival
     * @param export_file Export file path
     * @return Status code
     */
    StatusCode exportCoverageData(const std::string& export_file);

    /**
     * @brief Import historical coverage data
     * @param import_file Import file path
     * @return Status code
     */
    StatusCode importHistoricalData(const std::string& import_file);

    /**
     * @brief Set custom report template
     * @param template_file Template file path
     * @return Status code
     */
    StatusCode setReportTemplate(const std::string& template_file);

    /**
     * @brief Generate coverage dashboard
     * @param output_file Dashboard file path
     * @return true if successful
     */
    bool generateCoverageDashboard(const std::string& output_file);

private:
    // Configuration
    ReportConfiguration config_;

    // Data sources
    std::shared_ptr<StructuralCoverageAnalyzer> structural_analyzer_;
    std::shared_ptr<MCDCCoverageToolAdapter> mcdc_adapter_;
    std::shared_ptr<DO178CDecisionCoverageTool> decision_tool_;
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;

    // Report sections
    std::vector<ReportSection> report_sections_;

    // Templates
    std::map<std::string, std::string> report_templates_;

    // Scheduling
    std::thread scheduler_thread_;
    std::atomic<bool> scheduling_active_;

    // Helper methods
    void collectStructuralCoverage(CombinedCoverageData& data);
    void collectDecisionCoverage(CombinedCoverageData& data);
    void collectMCDCCoverage(CombinedCoverageData& data);
    void collectFunctionCoverage(CombinedCoverageData& data);
    void analyzeComponentCoverage(CombinedCoverageData& data);
    void checkDALCompliance(CombinedCoverageData& data);

    // Report generation
    ReportSection generateExecutiveSummary(const CombinedCoverageData& data);
    ReportSection generateDetailedMetrics(const CombinedCoverageData& data);
    ReportSection generateCoverageTrends(const CoverageTrendData& trends);
    ReportSection generateGapAnalysis(const CombinedCoverageData& data);
    ReportSection generateRTMMapping(const CombinedCoverageData& data);
    ReportSection generateDO178CCompliance(const CombinedCoverageData& data);
    ReportSection generateCertificationChecklist(const CombinedCoverageData& data);

    // Format-specific generators
    bool generateHTMLReport(const std::vector<ReportSection>& sections,
                           const std::string& output_file);
    bool generatePDFReport(const std::vector<ReportSection>& sections,
                          const std::string& output_file);
    bool generateDOCXReport(const std::vector<ReportSection>& sections,
                           const std::string& output_file);
    bool generateXMLReport(const CombinedCoverageData& data,
                          const std::string& output_file);
    bool generateJSONReport(const CombinedCoverageData& data,
                           const std::string& output_file);

    // Utility methods
    std::string formatCoverageTable(const std::map<std::string, double>& coverage_map);
    std::string generateCoverageChart(const std::string& chart_type,
                                     const std::vector<std::pair<std::string, double>>& data);
    std::string colorCodeCoverage(double coverage_percent);
    void sortReportSections();
};

/**
 * @brief Report template manager
 */
class ReportTemplateManager {
public:
    /**
     * @brief Load template from file
     * @param template_file Template file path
     * @return Template content
     */
    static std::string loadTemplate(const std::string& template_file);

    /**
     * @brief Apply template substitutions
     * @param template_content Template content
     * @param substitutions Variable substitutions
     * @return Processed template
     */
    static std::string applyTemplate(const std::string& template_content,
                                    const std::map<std::string, std::string>& substitutions);

    /**
     * @brief Get default DO-178C template
     * @param dal_level DAL level
     * @return Template content
     */
    static std::string getDO178CTemplate(DesignAssuranceLevel dal_level);

    /**
     * @brief Validate template syntax
     * @param template_content Template to validate
     * @return Validation errors (empty if valid)
     */
    static std::vector<std::string> validateTemplate(const std::string& template_content);
};

/**
 * @brief Coverage report scheduler
 */
class CoverageReportScheduler {
public:
    CoverageReportScheduler();
    ~CoverageReportScheduler();

    /**
     * @brief Schedule periodic report generation
     * @param generator Report generator
     * @param interval Generation interval
     * @param output_dir Output directory
     */
    void schedulePeriodic(std::shared_ptr<AutomatedCoverageReportGenerator> generator,
                         std::chrono::hours interval,
                         const std::string& output_dir);

    /**
     * @brief Schedule report at specific time
     * @param generator Report generator
     * @param time Scheduled time
     * @param output_dir Output directory
     */
    void scheduleAt(std::shared_ptr<AutomatedCoverageReportGenerator> generator,
                   TimePoint time,
                   const std::string& output_dir);

    /**
     * @brief Stop scheduled reporting
     */
    void stop();

    /**
     * @brief Get next scheduled time
     * @return Next scheduled report time
     */
    std::optional<TimePoint> getNextScheduledTime() const;

private:
    struct ScheduledTask {
        std::shared_ptr<AutomatedCoverageReportGenerator> generator;
        std::string output_dir;
        TimePoint next_run;
        std::optional<std::chrono::hours> interval;
    };

    std::vector<ScheduledTask> scheduled_tasks_;
    std::thread scheduler_thread_;
    std::atomic<bool> running_;
    mutable std::mutex tasks_mutex_;

    void schedulerLoop();
    void executeTask(ScheduledTask& task);
};

/**
 * @brief Coverage report archiver
 */
class CoverageReportArchiver {
public:
    /**
     * @brief Archive coverage reports
     * @param reports List of report files
     * @param archive_dir Archive directory
     * @return Archive file path
     */
    static std::string archiveReports(const std::vector<std::string>& reports,
                                     const std::string& archive_dir);

    /**
     * @brief Compress reports for storage
     * @param report_dir Report directory
     * @param output_file Compressed file path
     * @return true if successful
     */
    static bool compressReports(const std::string& report_dir,
                               const std::string& output_file);

    /**
     * @brief Maintain report history
     * @param archive_dir Archive directory
     * @param retention_days Days to retain reports
     */
    static void maintainHistory(const std::string& archive_dir,
                               size_t retention_days);

    /**
     * @brief Index archived reports
     * @param archive_dir Archive directory
     * @return Index file path
     */
    static std::string indexArchive(const std::string& archive_dir);
};

} // namespace certification
} // namespace ap

#endif // AUTOMATED_COVERAGE_REPORT_GENERATOR_H