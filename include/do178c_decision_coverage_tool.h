/**
 * @file do178c_decision_coverage_tool.h
 * @brief Automated DO-178C Decision Coverage Measurement Tool
 *
 * This module provides automated decision coverage measurement and analysis
 * specifically designed for DO-178C DAL A/B compliance. It integrates with
 * existing coverage tools and provides real-time coverage metrics.
 *
 * Key Features:
 * - Real-time decision coverage tracking
 * - Automated coverage metric calculation
 * - DO-178C Table A-7 compliance checking
 * - Integration with common coverage tools
 * - Detailed decision path analysis
 *
 * Requirements Addressed:
 * - Decision coverage measurement for DAL B components
 * - Automated structural coverage report generation
 * - DO-178C compliance verification
 */

#ifndef DO178C_DECISION_COVERAGE_TOOL_H
#define DO178C_DECISION_COVERAGE_TOOL_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <set>
#include <atomic>
#include <mutex>
#include "ap_types.h"
#include "certification.h"

namespace ap {
namespace certification {

/**
 * @brief Decision point in code
 */
struct DecisionPoint {
    std::string id;                    // Unique decision ID
    std::string file_path;             // Source file path
    size_t line_number;                // Line number in file
    std::string function_name;         // Containing function
    std::string expression;            // Decision expression
    std::vector<std::string> conditions; // Individual conditions
    bool is_compound;                  // Has multiple conditions
    std::string requirement_id;        // Linked requirement
    DesignAssuranceLevel dal_level;    // Required DAL level
};

/**
 * @brief Decision execution record
 */
struct DecisionExecution {
    std::string decision_id;           // Decision point ID
    std::string test_case_id;          // Executing test case
    bool outcome;                      // Decision outcome (T/F)
    std::vector<bool> condition_values; // Individual condition values
    TimePoint execution_time;          // When executed
    std::string execution_context;     // Additional context
    size_t thread_id;                  // Executing thread
};

/**
 * @brief Decision coverage metrics
 */
struct DecisionCoverageMetrics {
    // Basic metrics
    size_t total_decisions;
    size_t covered_decisions;
    size_t partially_covered_decisions;
    double decision_coverage_percent;

    // Branch metrics
    size_t total_branches;
    size_t covered_branches;
    double branch_coverage_percent;

    // Condition metrics
    size_t total_conditions;
    size_t covered_true_conditions;
    size_t covered_false_conditions;
    double condition_coverage_percent;

    // Complex decision metrics
    size_t compound_decisions;
    size_t fully_covered_compound_decisions;

    // DAL compliance
    bool meets_dal_a_decision_requirements;
    bool meets_dal_b_decision_requirements;
    bool meets_dal_c_decision_requirements;

    // Per-component breakdown
    std::map<std::string, double> coverage_by_component;
    std::map<DesignAssuranceLevel, double> coverage_by_dal;
};

/**
 * @brief Coverage gap for decisions
 */
struct DecisionCoverageGap {
    std::string decision_id;
    std::string file_path;
    size_t line_number;
    std::string description;
    std::vector<bool> missing_outcomes;  // Which branches not covered
    std::string suggested_test_input;
    DesignAssuranceLevel required_dal;
    std::string linked_requirement;
};

/**
 * @brief DO-178C Decision Coverage Tool
 *
 * Provides automated decision coverage measurement and analysis
 * for DO-178C compliance. Supports real-time coverage collection
 * and comprehensive reporting.
 */
class DO178CDecisionCoverageTool {
public:
    DO178CDecisionCoverageTool();
    ~DO178CDecisionCoverageTool();

    /**
     * @brief Initialize the coverage tool
     * @param project_name Project name
     * @param build_path Build directory path
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name,
                         const std::string& build_path);

    /**
     * @brief Start coverage collection
     * @param test_run_id Test run identifier
     * @return Status code
     */
    StatusCode startCoverageCollection(const std::string& test_run_id);

    /**
     * @brief Stop coverage collection
     * @return Status code
     */
    StatusCode stopCoverageCollection();

    /**
     * @brief Parse source code for decision points
     * @param source_directory Source code directory
     * @return Number of decision points found
     */
    size_t parseDecisionPoints(const std::string& source_directory);

    /**
     * @brief Record decision execution (runtime hook)
     * @param execution Decision execution record
     * @return Status code
     */
    StatusCode recordDecisionExecution(const DecisionExecution& execution);

    /**
     * @brief Import coverage data from external tools
     */
    StatusCode importGCovDecisionData(const std::string& gcov_dir);
    StatusCode importLCovDecisionData(const std::string& lcov_file);
    StatusCode importBullseyeDecisionData(const std::string& bullseye_file);
    StatusCode importLDRADecisionData(const std::string& ldra_file);

    /**
     * @brief Get current coverage metrics
     * @return Current decision coverage metrics
     */
    DecisionCoverageMetrics getCurrentMetrics() const;

    /**
     * @brief Get coverage for specific component
     * @param component_name Component name
     * @return Component coverage metrics
     */
    DecisionCoverageMetrics getComponentMetrics(const std::string& component_name) const;

    /**
     * @brief Find coverage gaps
     * @param dal_level Target DAL level
     * @return Vector of coverage gaps
     */
    std::vector<DecisionCoverageGap> findCoverageGaps(DesignAssuranceLevel dal_level) const;

    /**
     * @brief Check if coverage meets DAL requirements
     * @param dal_level DAL level to check
     * @return true if requirements met
     */
    bool meetsDALRequirements(DesignAssuranceLevel dal_level) const;

    /**
     * @brief Generate decision coverage report
     * @param output_file Output file path
     * @param format Report format (HTML, PDF, JSON)
     * @return true if successful
     */
    bool generateDecisionCoverageReport(const std::string& output_file,
                                       const std::string& format = "HTML");

    /**
     * @brief Generate DO-178C compliance report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateDO178CComplianceReport(const std::string& output_file);

    /**
     * @brief Get uncovered decision paths
     * @return Map of decision ID to uncovered branches
     */
    std::map<std::string, std::vector<bool>> getUncoveredPaths() const;

    /**
     * @brief Export coverage data
     * @param export_file Export file path
     * @param format Export format
     * @return Status code
     */
    StatusCode exportCoverageData(const std::string& export_file,
                                 const std::string& format = "JSON");

    /**
     * @brief Link decisions to requirements
     * @param decision_id Decision ID
     * @param requirement_id Requirement ID
     * @return Status code
     */
    StatusCode linkToRequirement(const std::string& decision_id,
                                const std::string& requirement_id);

    /**
     * @brief Get real-time coverage updates
     * @param callback Callback for coverage updates
     */
    void subscribeToUpdates(std::function<void(const DecisionCoverageMetrics&)> callback);

    /**
     * @brief Runtime instrumentation hook
     * @param file Source file
     * @param line Line number
     * @param decision_id Decision ID
     * @param outcome Decision outcome
     * @param conditions Condition values
     */
    static void coverageHook(const char* file, int line,
                            const char* decision_id, bool outcome,
                            const bool* conditions, size_t num_conditions);

private:
    // Decision point registry
    std::map<std::string, DecisionPoint> decision_points_;
    std::vector<DecisionExecution> executions_;
    std::map<std::string, std::set<bool>> covered_outcomes_;

    // Configuration
    std::string project_name_;
    std::string build_path_;
    std::string current_test_run_;
    std::atomic<bool> collection_active_;

    // Real-time tracking
    mutable std::mutex data_mutex_;
    std::vector<std::function<void(const DecisionCoverageMetrics&)>> update_callbacks_;

    // Coverage thresholds by DAL
    std::map<DesignAssuranceLevel, double> dal_thresholds_;

    // Helper methods
    void parseSourceFile(const std::string& file_path);
    DecisionPoint extractDecisionPoint(const std::string& code_line,
                                      const std::string& file_path,
                                      size_t line_num);
    bool isDecisionCovered(const std::string& decision_id) const;
    double calculateCoveragePercent(size_t covered, size_t total) const;

    // Analysis methods
    void analyzeDecisionCoverage(DecisionCoverageMetrics& metrics) const;
    void analyzeBranchCoverage(DecisionCoverageMetrics& metrics) const;
    void analyzeConditionCoverage(DecisionCoverageMetrics& metrics) const;
    void analyzeDALCompliance(DecisionCoverageMetrics& metrics) const;

    // Report generation
    std::string generateHTMLReport(const DecisionCoverageMetrics& metrics) const;
    std::string generateJSONReport(const DecisionCoverageMetrics& metrics) const;
    std::string generateComplianceMatrix() const;

    // Coverage gap analysis
    std::vector<DecisionCoverageGap> analyzeSimpleDecisionGaps() const;
    std::vector<DecisionCoverageGap> analyzeCompoundDecisionGaps() const;
    std::string suggestTestForGap(const DecisionCoverageGap& gap) const;

    // Tool integration parsers
    StatusCode parseGCovDecision(const std::string& gcov_data);
    StatusCode parseLCovDecision(const std::string& lcov_data);
    StatusCode parseBullseyeDecision(const std::string& bullseye_data);

    // Static instance for hook
    static DO178CDecisionCoverageTool* instance_;
};

/**
 * @brief Decision coverage analyzer for complex expressions
 */
class ComplexDecisionAnalyzer {
public:
    /**
     * @brief Analyze coverage for complex decision
     * @param expression Decision expression
     * @param executions Execution records
     * @return Coverage analysis result
     */
    struct AnalysisResult {
        bool fully_covered;
        std::vector<std::vector<bool>> missing_combinations;
        std::string coverage_summary;
        double coverage_percentage;
    };

    AnalysisResult analyzeComplexDecision(const std::string& expression,
                                         const std::vector<DecisionExecution>& executions);

    /**
     * @brief Generate minimal test set for full coverage
     * @param expression Decision expression
     * @return Minimal test vectors
     */
    std::vector<std::vector<bool>> generateMinimalTestSet(const std::string& expression);

    /**
     * @brief Check if decision is independently testable
     * @param expression Decision expression
     * @return true if independently testable
     */
    bool isIndependentlyTestable(const std::string& expression);

private:
    // Expression parsing and analysis
    struct ParsedExpression {
        std::vector<std::string> conditions;
        std::string logic_operator; // AND, OR, mixed
        bool has_negation;
    };

    ParsedExpression parseExpression(const std::string& expression);
    std::vector<std::vector<bool>> generateTruthTable(size_t num_conditions);
    bool evaluateExpression(const ParsedExpression& parsed,
                           const std::vector<bool>& values);
};

/**
 * @brief Real-time decision coverage monitor
 */
class DecisionCoverageMonitor {
public:
    DecisionCoverageMonitor();

    /**
     * @brief Start monitoring coverage
     * @param tool Coverage tool instance
     * @param update_interval Update interval in milliseconds
     */
    void startMonitoring(std::shared_ptr<DO178CDecisionCoverageTool> tool,
                        std::chrono::milliseconds update_interval);

    /**
     * @brief Stop monitoring
     */
    void stopMonitoring();

    /**
     * @brief Get coverage trend data
     * @return Time-series coverage data
     */
    std::vector<std::pair<TimePoint, DecisionCoverageMetrics>> getCoverageTrend() const;

    /**
     * @brief Set coverage alert threshold
     * @param threshold Coverage percentage threshold
     * @param callback Alert callback
     */
    void setAlertThreshold(double threshold,
                          std::function<void(const std::string&)> callback);

private:
    std::shared_ptr<DO178CDecisionCoverageTool> tool_;
    std::atomic<bool> monitoring_active_;
    std::thread monitor_thread_;
    std::chrono::milliseconds update_interval_;

    // Coverage history
    std::vector<std::pair<TimePoint, DecisionCoverageMetrics>> coverage_history_;
    mutable std::mutex history_mutex_;

    // Alerting
    double alert_threshold_;
    std::function<void(const std::string&)> alert_callback_;

    void monitorLoop();
    void checkAlerts(const DecisionCoverageMetrics& metrics);
};

} // namespace certification
} // namespace ap

#endif // DO178C_DECISION_COVERAGE_TOOL_H