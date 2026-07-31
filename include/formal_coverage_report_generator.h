/**
 * @file formal_coverage_report_generator.h
 * @brief Formal Structural Coverage Report Generator for DO-178C Compliance
 *
 * This module generates formal structural coverage analysis reports
 * compliant with DO-178C Table A-7 requirements for certification.
 *
 * Key Features:
 * - Statement, Branch, and MC/DC coverage reporting
 * - DO-178C Table A-7 compliance matrices
 * - DAL-specific coverage requirement validation
 * - Gap analysis with remediation guidance
 * - Multi-format professional reports
 *
 * Requirements Addressed:
 * - Structural Coverage Analysis Reports
 * - Coverage measurement with formal reports
 * - DO-178C objective compliance reporting
 */

#ifndef FORMAL_COVERAGE_REPORT_GENERATOR_H
#define FORMAL_COVERAGE_REPORT_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include "structural_coverage_analyzer.h"
#include "certification_types.h"

namespace autopilot {
namespace certification {

using ap::certification::StructuralCoverageAnalyzer;

/**
 * @enum CoverageReportFormat
 * @brief Supported output formats for coverage reports
 */
enum class CoverageReportFormat {
    PDF,           // Professional PDF with charts
    HTML,          // Interactive HTML with drill-down
    EXCEL,         // Multi-sheet Excel workbook
    XML,           // Machine-readable XML
    JSON,          // JSON for tool integration
    LATEX,         // LaTeX for technical docs
    MARKDOWN       // Markdown for documentation
};

/**
 * @struct CoverageReportConfiguration
 * @brief Configuration for coverage report generation
 */
struct CoverageReportConfiguration {
    std::string project_name;
    std::string project_version;
    std::string company_name;
    std::string test_environment;
    DALLevel dal_level{DALLevel::A};

    // Report sections
    bool include_executive_summary{true};
    bool include_detailed_metrics{true};
    bool include_uncovered_code{true};
    bool include_mc_dc_analysis{true};
    bool include_trend_analysis{true};
    bool include_do178c_compliance{true};
    bool include_remediation_plan{true};

    // Visualization options
    bool include_coverage_charts{true};
    bool include_heat_maps{true};
    bool use_color_coding{true};

    // Compliance options
    bool strict_dal_compliance{true};
    bool include_deactivated_code{true};
    bool include_defensive_code{false};
};

/**
 * @struct ComponentCoverageData
 * @brief Coverage data for a single component
 */
struct ComponentCoverageData {
    std::string component_name;
    std::string file_path;

    // Coverage metrics
    float statement_coverage;
    float branch_coverage;
    float mcdc_coverage;
    float function_coverage;

    // Detailed counts
    size_t total_statements;
    size_t covered_statements;
    size_t total_branches;
    size_t covered_branches;
    size_t total_conditions;
    size_t covered_conditions;
    size_t total_functions;
    size_t covered_functions;

    // Uncovered elements
    std::vector<std::string> uncovered_functions;
    std::vector<std::pair<int, std::string>> uncovered_lines;
    std::vector<std::string> partial_mcdc_conditions;

    // Compliance status
    bool meets_dal_requirements;
    std::vector<std::string> compliance_issues;
};

/**
 * @struct CoverageAnalysisSummary
 * @brief Overall coverage analysis summary
 */
struct CoverageAnalysisSummary {
    // Overall metrics
    float overall_statement_coverage;
    float overall_branch_coverage;
    float overall_mcdc_coverage;
    float overall_function_coverage;

    // Component breakdown
    std::vector<ComponentCoverageData> components;

    // Compliance assessment
    bool dal_a_compliant;
    bool dal_b_compliant;
    bool dal_c_compliant;

    // Gap analysis
    size_t total_gaps;
    size_t critical_gaps;
    std::vector<std::string> gap_descriptions;

    // Trend data
    std::map<std::chrono::system_clock::time_point, float> coverage_trend;
};

/**
 * @struct DO178CObjectiveStatus
 * @brief Status of DO-178C Table A-7 objectives
 */
struct DO178CObjectiveStatus {
    std::string objective_id;
    std::string description;
    std::string required_coverage;
    std::string actual_coverage;
    bool satisfied;
    std::string evidence_reference;
    std::string notes;
};

/**
 * @class FormalCoverageReportGenerator
 * @brief Generates formal structural coverage reports for certification
 */
class FormalCoverageReportGenerator {
public:
    FormalCoverageReportGenerator();
    ~FormalCoverageReportGenerator();

    /**
     * @brief Load coverage data from analyzer
     * @param analyzer Structural coverage analyzer
     * @return Success status
     */
    bool loadCoverageData(const StructuralCoverageAnalyzer& analyzer);

    /**
     * @brief Load coverage data from file
     * @param coverage_file Path to coverage data file
     * @return Success status
     */
    bool loadCoverageDataFromFile(const std::string& coverage_file);

    /**
     * @brief Configure report generation
     * @param config Report configuration
     */
    void configure(const CoverageReportConfiguration& config);

    /**
     * @brief Generate formal coverage report
     * @param format Output format
     * @param output_path Output file path
     * @return Success status
     */
    bool generateReport(CoverageReportFormat format, const std::string& output_path);

    /**
     * @brief Generate DO-178C Table A-7 compliance report
     * @param output_path Output file path
     * @return Success status
     */
    bool generateTableA7Report(const std::string& output_path);

    /**
     * @brief Generate MC/DC analysis report
     * @param output_path Output file path
     * @return Success status
     */
    bool generateMCDCReport(const std::string& output_path);

    /**
     * @brief Get coverage analysis summary
     * @return Coverage summary
     */
    CoverageAnalysisSummary getAnalysisSummary() const;

    /**
     * @brief Validate coverage against DAL requirements
     * @param dal_level DAL level to validate against
     * @return Validation result with issues
     */
    std::pair<bool, std::vector<std::string>> validateDALCompliance(DALLevel dal_level) const;

    /**
     * @brief Generate remediation plan for coverage gaps
     * @return Remediation plan content
     */
    std::string generateRemediationPlan() const;

    /**
     * @brief Generate coverage trend analysis
     * @param history_dir Directory with historical coverage data
     * @return Trend analysis content
     */
    std::string generateTrendAnalysis(const std::string& history_dir) const;

    /**
     * @brief Check DO-178C objective compliance
     * @return List of objective statuses
     */
    std::vector<DO178CObjectiveStatus> checkDO178CObjectives() const;

    /**
     * @brief Generate executive summary
     * @return Executive summary content
     */
    std::string generateExecutiveSummary() const;

    /**
     * @brief Export coverage data for external tools
     * @param format Export format
     * @param output_path Output file path
     * @return Success status
     */
    bool exportCoverageData(const std::string& format, const std::string& output_path);

    /**
     * @brief Set custom thresholds for coverage requirements
     * @param dal_level DAL level
     * @param statement_threshold Statement coverage threshold
     * @param branch_threshold Branch coverage threshold
     * @param mcdc_threshold MC/DC coverage threshold
     */
    void setCustomThresholds(DALLevel dal_level, float statement_threshold,
                           float branch_threshold, float mcdc_threshold);

    /**
     * @brief Add component filter for focused reporting
     * @param component_pattern Component name pattern
     */
    void addComponentFilter(const std::string& component_pattern);

    /**
     * @brief Generate certification evidence package
     * @param output_dir Output directory
     * @return List of generated files
     */
    std::vector<std::string> generateCertificationEvidence(const std::string& output_dir);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl;

    // Report generation methods
    bool generatePDFReport(const std::string& output_path);
    bool generateHTMLReport(const std::string& output_path);
    bool generateExcelReport(const std::string& output_path);
    bool generateXMLReport(const std::string& output_path);

    // Analysis helpers
    void analyzeComponentCoverage(ComponentCoverageData& component);
    void identifyCoverageGaps();
    void calculateTrends();

    // Formatting helpers
    std::string formatCoverageTable(const std::vector<ComponentCoverageData>& components) const;
    std::string formatGapAnalysis() const;
    std::string formatDO178CCompliance() const;
};

/**
 * @class CoverageReportBuilder
 * @brief Builder for coverage report configuration
 */
class CoverageReportBuilder {
public:
    CoverageReportBuilder();

    CoverageReportBuilder& withProjectInfo(const std::string& name,
                                         const std::string& version,
                                         const std::string& company);

    CoverageReportBuilder& withTestEnvironment(const std::string& environment);

    CoverageReportBuilder& withDALLevel(DALLevel level);

    CoverageReportBuilder& includeExecutiveSummary(bool include = true);

    CoverageReportBuilder& includeDetailedMetrics(bool include = true);

    CoverageReportBuilder& includeUncoveredCode(bool include = true);

    CoverageReportBuilder& includeMCDCAnalysis(bool include = true);

    CoverageReportBuilder& includeTrendAnalysis(bool include = true);

    CoverageReportBuilder& includeRemediationPlan(bool include = true);

    CoverageReportBuilder& withStrictCompliance(bool strict = true);

    std::unique_ptr<FormalCoverageReportGenerator> build();

private:
    CoverageReportConfiguration config_;
};

/**
 * @class MCDCAnalyzer
 * @brief Specialized analyzer for MC/DC coverage
 */
class MCDCAnalyzer {
public:
    MCDCAnalyzer();

    /**
     * @brief Analyze MC/DC coverage for a decision
     * @param decision_id Decision identifier
     * @param conditions List of conditions
     * @param test_vectors Test vectors executed
     * @return MC/DC coverage percentage
     */
    float analyzeMCDCCoverage(const std::string& decision_id,
                            const std::vector<std::string>& conditions,
                            const std::vector<std::vector<bool>>& test_vectors);

    /**
     * @brief Generate MC/DC truth table
     * @param conditions List of conditions
     * @return HTML formatted truth table
     */
    std::string generateTruthTable(const std::vector<std::string>& conditions) const;

    /**
     * @brief Identify missing MC/DC test vectors
     * @param conditions List of conditions
     * @param executed_vectors Already executed vectors
     * @return Missing test vectors
     */
    std::vector<std::vector<bool>> identifyMissingVectors(
        const std::vector<std::string>& conditions,
        const std::vector<std::vector<bool>>& executed_vectors) const;

    /**
     * @brief Check if MC/DC is satisfied
     * @param test_vectors Executed test vectors
     * @return True if MC/DC satisfied
     */
    bool isMCDCSatisfied(const std::vector<std::vector<bool>>& test_vectors) const;

private:
    std::map<std::string, std::vector<std::vector<bool>>> decision_coverage_;
};

} // namespace certification
} // namespace autopilot

#endif // FORMAL_COVERAGE_REPORT_GENERATOR_H