#ifndef STRUCTURAL_COVERAGE_ANALYZER_H
#define STRUCTURAL_COVERAGE_ANALYZER_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <optional>
#include "ap_types.h"
#include "certification.h"
#include "fcc_mcdc_coverage_reporter.h"
#include "requirements_traceability_matrix.h"

namespace ap {
namespace certification {

/**
 * @brief Coverage level classification per DO-178C
 */
enum class CoverageLevel {
    STATEMENT,
    DECISION,
    MCDC,
    MULTIPLE_CONDITION,
    PATH,
    DATA_FLOW
};

enum class CoverageFormat {
    LCOV,
    GCOV,
    BULLSEYE,
    VECTORCAST,
    CUSTOM
};

/**
 * @brief Source code element for coverage tracking
 */
struct CodeElement {
    std::string id;
    std::string file_path;
    size_t start_line;
    size_t end_line;
    std::string function_name;
    std::string element_type; // statement, decision, condition
    bool is_executable;
    bool is_reachable;
    std::string parent_element_id;
};

/**
 * @brief Coverage execution record
 */
struct CoverageExecution {
    std::string element_id;
    std::string test_case_id;
    size_t execution_count;
    std::vector<bool> condition_values; // For MC/DC
    bool decision_outcome;
    TimePoint execution_time;
    std::string execution_context;
};

/**
 * @brief Structural coverage metrics
 */
struct StructuralCoverageMetrics {
    // Basic coverage metrics
    size_t total_statements;
    size_t covered_statements;
    double statement_coverage_percent;
    
    size_t total_decisions;
    size_t covered_decisions;
    double decision_coverage_percent;
    
    size_t total_conditions;
    size_t covered_conditions;
    double condition_coverage_percent;
    
    // MC/DC specific metrics
    size_t total_mcdc_pairs;
    size_t covered_mcdc_pairs;
    double mcdc_coverage_percent;
    
    // Function coverage
    size_t total_functions;
    size_t covered_functions;
    double function_coverage_percent;
    
    // Per-component metrics
    std::map<std::string, double> coverage_by_component;
    std::map<std::string, double> coverage_by_file;
    
    // DAL specific compliance
    bool meets_dal_a_requirements = false;
    bool meets_dal_b_requirements = false;
    bool meets_dal_c_requirements = false;
    bool dal_a_compliant = false;
    bool dal_b_compliant = false;
    bool dal_c_compliant = false;
};

/**
 * @brief Coverage gap analysis
 */
struct CoverageGap {
    std::string element_id;
    std::string file_path;
    size_t line_number;
    std::string description;
    std::string gap_type; // uncovered_statement, missing_mcdc_pair, etc.
    std::string suggested_test;
    DesignAssuranceLevel required_dal;
    std::string associated_requirement;
};

/**
 * @brief Structural Coverage Analyzer
 * 
 * Provides comprehensive structural coverage analysis for DO-178C compliance,
 * including statement, decision, and MC/DC coverage metrics with detailed
 * reporting capabilities.
 */
class StructuralCoverageAnalyzer {
public:
    StructuralCoverageAnalyzer();
    ~StructuralCoverageAnalyzer();
    
    /**
     * @brief Initialize analyzer with project settings
     * @param project_name Project name
     * @param dal_level Design Assurance Level
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name, 
                         DesignAssuranceLevel dal_level);
    
    /**
     * @brief Import code structure for analysis
     * @param source_directory Source code directory
     * @return Number of code elements imported
     */
    size_t importCodeStructure(const std::string& source_directory);
    
    /**
     * @brief Import coverage data from various tools
     */
    StatusCode importGCovData(const std::string& gcov_directory);
    StatusCode importLCovData(const std::string& lcov_file);
    StatusCode importBullseyeData(const std::string& bullseye_file);
    StatusCode importVectorCastData(const std::string& vectorcast_export);
    StatusCode importCustomCoverageData(const std::string& coverage_file);
    
    /**
     * @brief Record test execution coverage
     * @param execution Coverage execution record
     * @return Status code
     */
    StatusCode recordCoverageExecution(const CoverageExecution& execution);
    
    /**
     * @brief Analyze coverage for specific component
     * @param component_name Component to analyze
     * @return Coverage metrics
     */
    StructuralCoverageMetrics analyzeComponent(const std::string& component_name) const;
    
    /**
     * @brief Get overall coverage metrics
     * @return Overall structural coverage metrics
     */
    StructuralCoverageMetrics getOverallMetrics() const;
    
    /**
     * @brief Check if coverage meets DAL requirements
     * @param dal Design Assurance Level
     * @return true if coverage meets requirements
     */
    bool meetsDalRequirements(DesignAssuranceLevel dal) const;
    
    /**
     * @brief Find coverage gaps
     * @param dal Required DAL level
     * @return Vector of coverage gaps
     */
    std::vector<CoverageGap> findCoverageGaps(DesignAssuranceLevel dal) const;
    
    /**
     * @brief Generate DO-178C structural coverage report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateStructuralCoverageReport(const std::string& output_file);
    
    /**
     * @brief Generate MC/DC analysis report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateMCDCAnalysisReport(const std::string& output_file);
    
    /**
     * @brief Generate coverage gap analysis
     * @param output_file Output file path
     * @param dal Target DAL level
     * @return true if successful
     */
    bool generateGapAnalysisReport(const std::string& output_file, 
                                  DesignAssuranceLevel dal);
    
    /**
     * @brief Generate certification evidence package
     * @param output_directory Output directory
     * @return true if successful
     */
    bool generateCertificationEvidence(const std::string& output_directory);
    
    /**
     * @brief Integration with other tools
     */
    void integrateMCDCReporter(std::shared_ptr<FCCMCDCCoverageReporter> mcdc_reporter);
    void integrateRTM(std::shared_ptr<RequirementsTraceabilityMatrix> rtm);
    
    /**
     * @brief Get uncovered code elements
     * @param coverage_level Required coverage level
     * @return Vector of uncovered element IDs
     */
    std::vector<std::string> getUncoveredElements(CoverageLevel coverage_level) const;
    
    /**
     * @brief Get coverage for specific file
     * @param file_path File path
     * @return Coverage metrics for file
     */
    StructuralCoverageMetrics getFileCoverage(const std::string& file_path) const;
    
    /**
     * @brief Generate test case recommendations
     * @param uncovered_elements Elements needing coverage
     * @return Test case recommendations
     */
    std::vector<std::string> generateTestRecommendations(
        const std::vector<std::string>& uncovered_elements) const;
    
    /**
     * @brief Export coverage data
     * @param export_file Export file path
     * @param format Export format (JSON, XML, CSV)
     * @return Status code
     */
    StatusCode exportCoverageData(const std::string& export_file,
                                 const std::string& format = "JSON");

    /**
     * @brief Load coverage data from a directory in the specified format
     * @param coverage_dir Coverage data directory
     * @param format Coverage data format
     * @return Status code
     */
    StatusCode loadCoverageData(const std::string& coverage_dir, CoverageFormat format);

    /**
     * @brief Analyze coverage and return overall metrics
     * @return Overall coverage metrics
     */
    StructuralCoverageMetrics analyzeCoverage() const;

private:
    // Internal data structures
    std::map<std::string, CodeElement> code_elements_;
    std::vector<CoverageExecution> coverage_executions_;
    std::map<std::string, std::set<std::string>> element_to_tests_;
    std::map<std::string, StructuralCoverageMetrics> component_metrics_;
    
    // Configuration
    std::string project_name_;
    DesignAssuranceLevel dal_level_;
    std::chrono::system_clock::time_point analysis_timestamp_;
    
    // External integrations
    std::shared_ptr<FCCMCDCCoverageReporter> mcdc_reporter_;
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;
    
    // Helper methods
    void parseSourceFile(const std::string& file_path);
    void extractCodeElements(const std::string& file_content, 
                           const std::string& file_path);
    bool isElementCovered(const std::string& element_id) const;
    double calculateCoveragePercent(size_t covered, size_t total) const;
    
    // Coverage analysis helpers
    void calculateStatementCoverage(StructuralCoverageMetrics& metrics) const;
    void calculateDecisionCoverage(StructuralCoverageMetrics& metrics) const;
    void calculateMCDCCoverage(StructuralCoverageMetrics& metrics) const;
    void calculateFunctionCoverage(StructuralCoverageMetrics& metrics) const;
    
    // Report generation helpers
    std::string generateHTMLCoverageReport() const;
    std::string generateTextCoverageReport() const;
    std::string generateJSONCoverageReport() const;
    void generateCoverageHeatmap(const std::string& output_file) const;
    
    // Gap analysis helpers
    std::vector<CoverageGap> findStatementGaps() const;
    std::vector<CoverageGap> findDecisionGaps() const;
    std::vector<CoverageGap> findMCDCGaps() const;
    std::string suggestTestCase(const CodeElement& element) const;
};

/**
 * @brief Coverage report formatter for various output formats
 */
class CoverageReportFormatter {
public:
    /**
     * @brief Format coverage metrics as HTML table
     * @param metrics Coverage metrics
     * @return HTML string
     */
    static std::string formatAsHTMLTable(const StructuralCoverageMetrics& metrics);
    
    /**
     * @brief Format coverage gaps as actionable list
     * @param gaps Coverage gaps
     * @return Formatted string
     */
    static std::string formatGapsAsActionList(const std::vector<CoverageGap>& gaps);
    
    /**
     * @brief Generate coverage trend chart
     * @param historical_metrics Historical coverage data
     * @param output_file Output file for chart
     * @return true if successful
     */
    static bool generateCoverageTrendChart(
        const std::vector<StructuralCoverageMetrics>& historical_metrics,
        const std::string& output_file);
    
    /**
     * @brief Create DO-178C Table A-7 compliance matrix
     * @param analyzer Coverage analyzer
     * @param output_file Output file
     * @return true if successful
     */
    static bool createDO178CComplianceMatrix(
        const StructuralCoverageAnalyzer& analyzer,
        const std::string& output_file);
};

/**
 * @brief Coverage analysis utilities
 */
class CoverageAnalysisUtils {
public:
    /**
     * @brief Merge coverage data from multiple sources
     * @param coverage_files List of coverage files
     * @param output_file Merged output file
     * @return Status code
     */
    static StatusCode mergeCoverageData(
        const std::vector<std::string>& coverage_files,
        const std::string& output_file);
    
    /**
     * @brief Compare coverage between versions
     * @param baseline_coverage Baseline coverage file
     * @param current_coverage Current coverage file
     * @return Coverage delta report
     */
    static std::string compareCoverage(
        const std::string& baseline_coverage,
        const std::string& current_coverage);
    
    /**
     * @brief Validate coverage data integrity
     * @param coverage_file Coverage data file
     * @return Validation errors (empty if valid)
     */
    static std::vector<std::string> validateCoverageData(
        const std::string& coverage_file);
    
    /**
     * @brief Generate coverage badge for CI/CD
     * @param metrics Coverage metrics
     * @param badge_file Output badge file
     * @return true if successful
     */
    static bool generateCoverageBadge(
        const StructuralCoverageMetrics& metrics,
        const std::string& badge_file);
};

} // namespace certification
} // namespace ap

#endif // STRUCTURAL_COVERAGE_ANALYZER_H