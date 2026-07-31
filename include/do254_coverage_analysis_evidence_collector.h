#ifndef DO254_COVERAGE_ANALYSIS_EVIDENCE_COLLECTOR_H
#define DO254_COVERAGE_ANALYSIS_EVIDENCE_COLLECTOR_H

/**
 * @file do254_coverage_analysis_evidence_collector.h
 * @brief DO-254 Coverage Analysis Evidence Collection for CR-HW-03/CR-DEL-02 Compliance
 *
 * This component implements evidence collection for hardware coverage analysis
 * per DO-254 certification requirements. It captures structural coverage data,
 * functional coverage metrics, toggle coverage for HDL, and generates coverage
 * analysis reports for certification submission.
 *
 * Requirements Addressed:
 * - CR-HW-01: Custom hardware boards shall align with DO-254 guidelines for Level A/B
 * - CR-HW-03: Hardware design verification shall demonstrate compliance
 * - CR-DEL-02: Structural Coverage Analysis Report ensuring DO-178C/DO-254 objectives
 *
 * Evidence Types Collected:
 * - Structural Coverage Analysis (statement, branch, condition, toggle)
 * - Functional Coverage Metrics
 * - Requirements Coverage Analysis
 * - FSM Coverage Analysis
 * - Coverage Gap Analysis
 * - Coverage Closure Evidence
 *
 * Reference Standards:
 * - DO-254 Section 6.2: Verification of Hardware Design
 * - DO-254 Section 6.2.4: Hardware/Software Integration Verification
 * - DO-254 Appendix B: Hardware Verification Process Data Items
 */

#include "ap_types.h"
#include "hardware_compliance_tracker.h"
#include "hardware_evidence_aggregator.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <set>

namespace ap {
namespace hardware {
namespace evidence {

/**
 * @brief Coverage metric type classification per DO-254
 */
enum class CoverageMetricType {
    STATEMENT,              // Statement/line coverage
    BRANCH,                 // Branch/decision coverage
    CONDITION,              // Condition coverage
    MCDC,                   // Modified condition/decision coverage
    TOGGLE,                 // Signal toggle coverage
    FSM_STATE,              // FSM state coverage
    FSM_TRANSITION,         // FSM transition coverage
    FUNCTIONAL,             // Functional coverage
    ASSERTION,              // Assertion coverage
    REQUIREMENTS            // Requirements coverage
};

/**
 * @brief Coverage status classification
 */
enum class CoverageStatus {
    FULLY_COVERED,          // 100% coverage achieved
    PARTIALLY_COVERED,      // Some coverage achieved
    NOT_COVERED,            // No coverage
    EXCLUDED,               // Excluded from coverage (with justification)
    WAIVED,                 // Coverage requirement waived
    IN_PROGRESS             // Coverage analysis in progress
};

/**
 * @brief Coverage analysis tool type
 */
enum class CoverageToolType {
    MODELSIM,               // Mentor ModelSim
    QUESTA,                 // Mentor Questa
    VCS,                    // Synopsys VCS
    XCELIUM,                // Cadence Xcelium
    VIVADO,                 // Xilinx Vivado Simulator
    ACTIVE_HDL,             // Aldec Active-HDL
    RIVIERA_PRO,            // Aldec Riviera-PRO
    CUSTOM                  // Custom coverage tool
};

/**
 * @brief Coverage data point
 */
struct CoverageDataPoint {
    std::string item_id;
    std::string item_name;
    std::string source_file;
    int source_line;
    CoverageMetricType metric_type;
    CoverageStatus status;
    int hit_count;
    bool covered;
    std::string description;
    std::string exclusion_reason;
};

/**
 * @brief Module coverage summary
 */
struct ModuleCoverageSummary {
    std::string module_id;
    std::string module_name;
    HardwareDAL dal_level;

    // Coverage metrics
    double statement_coverage;
    double branch_coverage;
    double condition_coverage;
    double mcdc_coverage;
    double toggle_coverage;
    double fsm_state_coverage;
    double fsm_transition_coverage;
    double functional_coverage;
    double assertion_coverage;

    // Coverage counts
    int total_statements;
    int covered_statements;
    int total_branches;
    int covered_branches;
    int total_conditions;
    int covered_conditions;
    int total_toggles;
    int covered_toggles;
    int total_fsm_states;
    int covered_fsm_states;
    int total_fsm_transitions;
    int covered_fsm_transitions;

    // Exclusions
    int excluded_items;
    std::vector<std::string> exclusion_justifications;

    // Holes (uncovered items)
    std::vector<CoverageDataPoint> coverage_holes;

    // DAL compliance
    bool meets_dal_requirements;
    std::vector<std::string> dal_compliance_gaps;
};

/**
 * @brief Coverage analysis run record
 */
struct CoverageAnalysisRun {
    std::string run_id;
    std::string run_name;
    std::chrono::system_clock::time_point run_date;
    std::string run_by;

    // Analysis configuration
    CoverageToolType tool_type;
    std::string tool_name;
    std::string tool_version;
    HardwareDAL target_dal;

    // Scope
    std::vector<std::string> module_ids;
    std::string test_suite_id;
    std::vector<std::string> test_case_ids;

    // Results
    std::vector<ModuleCoverageSummary> module_summaries;
    double overall_statement_coverage;
    double overall_branch_coverage;
    double overall_toggle_coverage;
    double overall_functional_coverage;

    // Status
    std::string run_status;
    bool analysis_complete;
    std::chrono::seconds analysis_duration;

    // Evidence
    std::string coverage_database_path;
    std::string coverage_report_path;
    std::vector<std::string> evidence_file_ids;
};

/**
 * @brief Coverage gap record
 */
struct CoverageGapRecord {
    std::string gap_id;
    std::string module_id;
    std::string source_file;
    int source_line;
    CoverageMetricType metric_type;
    std::string description;
    std::string code_snippet;

    // Gap analysis
    std::string root_cause;
    std::string gap_category;
    bool is_dead_code;
    bool is_defensive_code;
    bool is_error_handler;

    // Resolution
    std::string resolution_type;
    std::string resolution_description;
    std::string resolution_evidence;
    bool resolved;

    // Justification (if excluded)
    std::string exclusion_justification;
    std::string safety_impact_assessment;
    bool exclusion_approved;
    std::string exclusion_approver;
    std::chrono::system_clock::time_point exclusion_date;
};

/**
 * @brief Coverage closure record
 */
struct CoverageClosureRecord {
    std::string closure_id;
    std::string component_id;
    HardwareDAL dal_level;
    std::chrono::system_clock::time_point closure_date;
    std::string closure_engineer;
    std::string reviewer;
    std::string approver;

    // Final coverage metrics
    double final_statement_coverage;
    double final_branch_coverage;
    double final_toggle_coverage;
    double final_functional_coverage;

    // Gap closure status
    int total_gaps_identified;
    int gaps_closed_by_test;
    int gaps_justified_excluded;
    int gaps_waived;

    // DAL requirements
    double required_coverage_percent;
    bool meets_dal_requirements;
    std::vector<std::string> remaining_gaps;

    // Approval
    bool approved;
    std::chrono::system_clock::time_point approval_date;
    std::string approval_comments;

    // Evidence
    std::string closure_report_path;
    std::vector<std::string> evidence_file_ids;
};

/**
 * @brief Coverage analysis evidence summary
 */
struct CoverageAnalysisEvidenceSummary {
    std::string component_id;
    HardwareDAL dal_level;

    // Analysis runs
    int total_analysis_runs;
    int completed_analysis_runs;
    std::chrono::system_clock::time_point last_analysis_date;

    // Coverage statistics
    double current_statement_coverage;
    double current_branch_coverage;
    double current_toggle_coverage;
    double current_functional_coverage;

    // DAL requirements
    double required_coverage_percent;
    bool meets_dal_requirements;

    // Gap statistics
    int total_gaps_identified;
    int gaps_resolved;
    int gaps_excluded;
    int gaps_pending;

    // Closure status
    bool closure_achieved;
    std::string closure_record_id;

    // Evidence completeness
    int total_evidence_files;
    int approved_evidence_files;
    std::vector<std::string> missing_evidence;

    // Compliance status
    bool phase_complete;
    std::vector<std::string> compliance_gaps;

    std::chrono::system_clock::time_point last_update;
};

/**
 * @brief Coverage analysis evidence collector configuration
 */
struct CoverageAnalysisCollectorConfig {
    std::string output_directory;
    std::string evidence_archive_directory;

    HardwareDAL minimum_dal;
    bool enforce_dal_requirements;

    // DAL specific coverage requirements
    double dal_a_statement_coverage;
    double dal_a_branch_coverage;
    double dal_a_toggle_coverage;
    double dal_b_statement_coverage;
    double dal_b_branch_coverage;
    double dal_b_toggle_coverage;
    double dal_c_statement_coverage;

    // Gap handling
    bool require_gap_justification;
    bool require_safety_impact_assessment;
    bool require_exclusion_approval;

    bool generate_html_reports;
    bool generate_json_summaries;
    bool generate_coverage_matrix;
};

/**
 * @brief DO-254 Coverage Analysis Evidence Collector
 *
 * Collects and manages evidence for hardware coverage analysis per DO-254
 * certification. Implements structural coverage collection, gap analysis,
 * and coverage closure evidence generation per CR-HW-03 and CR-DEL-02.
 */
class CoverageAnalysisEvidenceCollector {
public:
    CoverageAnalysisEvidenceCollector();
    ~CoverageAnalysisEvidenceCollector();

    /**
     * @brief Initialize the coverage analysis evidence collector
     * @param config Collector configuration
     * @param evidence_aggregator Optional evidence aggregator for integration
     * @return Status code
     */
    StatusCode initialize(
        const CoverageAnalysisCollectorConfig& config,
        std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator = nullptr);

    /**
     * @brief Shutdown the collector
     * @return Status code
     */
    StatusCode shutdown();

    // =========================================================================
    // Coverage Analysis Run Management
    // =========================================================================

    /**
     * @brief Record coverage analysis run
     * @param run Coverage analysis run record
     * @return Status code
     */
    StatusCode recordAnalysisRun(const CoverageAnalysisRun& run);

    /**
     * @brief Update analysis run status
     * @param run_id Run ID
     * @param status New status
     * @param analysis_complete Completion flag
     * @return Status code
     */
    StatusCode updateAnalysisRunStatus(
        const std::string& run_id,
        const std::string& status,
        bool analysis_complete);

    /**
     * @brief Get analysis run by ID
     * @param run_id Run ID
     * @return Analysis run if found
     */
    std::optional<CoverageAnalysisRun> getAnalysisRun(const std::string& run_id) const;

    /**
     * @brief Get all analysis runs for component
     * @param component_id Component ID
     * @return List of analysis runs
     */
    std::vector<CoverageAnalysisRun> getAnalysisRunsForComponent(
        const std::string& component_id) const;

    /**
     * @brief Import coverage data from tool
     * @param coverage_db_path Path to coverage database
     * @param tool_type Coverage tool type
     * @param component_id Component ID
     * @return Run ID of imported analysis
     */
    std::string importCoverageData(
        const std::string& coverage_db_path,
        CoverageToolType tool_type,
        const std::string& component_id);

    // =========================================================================
    // Module Coverage Management
    // =========================================================================

    /**
     * @brief Record module coverage summary
     * @param summary Module coverage summary
     * @return Status code
     */
    StatusCode recordModuleCoverage(const ModuleCoverageSummary& summary);

    /**
     * @brief Get module coverage summary
     * @param module_id Module ID
     * @return Coverage summary if found
     */
    std::optional<ModuleCoverageSummary> getModuleCoverage(
        const std::string& module_id) const;

    /**
     * @brief Get all module coverages for component
     * @param component_id Component ID
     * @return List of module coverage summaries
     */
    std::vector<ModuleCoverageSummary> getModuleCoveragesForComponent(
        const std::string& component_id) const;

    /**
     * @brief Calculate aggregate coverage for component
     * @param component_id Component ID
     * @return Map of coverage type to percentage
     */
    std::map<std::string, double> calculateAggregateCoverage(
        const std::string& component_id) const;

    // =========================================================================
    // Coverage Gap Management
    // =========================================================================

    /**
     * @brief Record coverage gap
     * @param gap Coverage gap record
     * @return Status code
     */
    StatusCode recordCoverageGap(const CoverageGapRecord& gap);

    /**
     * @brief Update gap resolution
     * @param gap_id Gap ID
     * @param resolution_type Resolution type
     * @param resolution_description Resolution description
     * @param resolution_evidence Evidence reference
     * @return Status code
     */
    StatusCode updateGapResolution(
        const std::string& gap_id,
        const std::string& resolution_type,
        const std::string& resolution_description,
        const std::string& resolution_evidence);

    /**
     * @brief Approve gap exclusion
     * @param gap_id Gap ID
     * @param justification Exclusion justification
     * @param safety_assessment Safety impact assessment
     * @param approver Approver name
     * @return Status code
     */
    StatusCode approveGapExclusion(
        const std::string& gap_id,
        const std::string& justification,
        const std::string& safety_assessment,
        const std::string& approver);

    /**
     * @brief Get coverage gap by ID
     * @param gap_id Gap ID
     * @return Gap record if found
     */
    std::optional<CoverageGapRecord> getCoverageGap(const std::string& gap_id) const;

    /**
     * @brief Get all gaps for module
     * @param module_id Module ID
     * @return List of gap records
     */
    std::vector<CoverageGapRecord> getGapsForModule(const std::string& module_id) const;

    /**
     * @brief Get unresolved gaps for component
     * @param component_id Component ID
     * @return List of unresolved gap records
     */
    std::vector<CoverageGapRecord> getUnresolvedGaps(const std::string& component_id) const;

    /**
     * @brief Analyze gaps for dead code
     * @param component_id Component ID
     * @return List of dead code gap IDs
     */
    std::vector<std::string> analyzeDeadCodeGaps(const std::string& component_id) const;

    // =========================================================================
    // Coverage Closure
    // =========================================================================

    /**
     * @brief Record coverage closure
     * @param closure Coverage closure record
     * @return Status code
     */
    StatusCode recordCoverageClosure(const CoverageClosureRecord& closure);

    /**
     * @brief Approve coverage closure
     * @param closure_id Closure ID
     * @param approver Approver name
     * @param comments Approval comments
     * @return Status code
     */
    StatusCode approveCoverageClosure(
        const std::string& closure_id,
        const std::string& approver,
        const std::string& comments);

    /**
     * @brief Get coverage closure by ID
     * @param closure_id Closure ID
     * @return Closure record if found
     */
    std::optional<CoverageClosureRecord> getCoverageClosure(
        const std::string& closure_id) const;

    /**
     * @brief Check if coverage closure achieved
     * @param component_id Component ID
     * @param dal Required DAL level
     * @return True if closure achieved
     */
    bool isCoverageClosureAchieved(
        const std::string& component_id,
        HardwareDAL dal) const;

    // =========================================================================
    // Evidence Collection
    // =========================================================================

    /**
     * @brief Collect coverage report as evidence
     * @param run_id Analysis run ID
     * @param report_path Report file path
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectCoverageReportEvidence(
        const std::string& run_id,
        const std::string& report_path,
        const std::string& collected_by);

    /**
     * @brief Collect coverage database as evidence
     * @param run_id Analysis run ID
     * @param db_path Database path
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectCoverageDatabaseEvidence(
        const std::string& run_id,
        const std::string& db_path,
        const std::string& collected_by);

    /**
     * @brief Collect gap justification as evidence
     * @param gap_id Gap ID
     * @param justification_path Justification document path
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectGapJustificationEvidence(
        const std::string& gap_id,
        const std::string& justification_path,
        const std::string& collected_by);

    // =========================================================================
    // Evidence Generation and Reporting
    // =========================================================================

    /**
     * @brief Generate coverage analysis evidence summary
     * @param component_id Component ID
     * @return Evidence summary
     */
    CoverageAnalysisEvidenceSummary generateEvidenceSummary(
        const std::string& component_id);

    /**
     * @brief Generate structural coverage analysis report (CR-DEL-02)
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateStructuralCoverageReport(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Generate coverage HTML report
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateHTMLReport(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Generate coverage JSON summary
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateJSONSummary(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Generate gap analysis report
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateGapAnalysisReport(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Export all coverage analysis evidence for component
     * @param component_id Component ID
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode exportCoverageAnalysisEvidence(
        const std::string& component_id,
        const std::string& output_directory);

    // =========================================================================
    // Compliance Validation
    // =========================================================================

    /**
     * @brief Validate coverage compliance for DAL
     * @param component_id Component ID
     * @param dal Required DAL level
     * @return List of compliance gaps
     */
    std::vector<std::string> validateDALCompliance(
        const std::string& component_id,
        HardwareDAL dal) const;

    /**
     * @brief Get required coverage for DAL
     * @param dal DAL level
     * @param metric_type Coverage metric type
     * @return Required coverage percentage
     */
    double getRequiredCoverageForDAL(
        HardwareDAL dal,
        CoverageMetricType metric_type) const;

    /**
     * @brief Check if coverage phase is complete
     * @param component_id Component ID
     * @return True if phase complete
     */
    bool isCoveragePhaseComplete(const std::string& component_id);

    /**
     * @brief Get coverage phase completion percentage
     * @param component_id Component ID
     * @return Completion percentage
     */
    double getPhaseCompletionPercent(const std::string& component_id) const;

    // =========================================================================
    // Statistics
    // =========================================================================

    /**
     * @brief Get coverage statistics for component
     * @param component_id Component ID
     * @return Map of statistic name to value
     */
    std::map<std::string, double> getCoverageStatistics(
        const std::string& component_id) const;

    /**
     * @brief Get overall evidence statistics
     * @return Map of statistic name to value
     */
    std::map<std::string, double> getOverallStatistics() const;

private:
    bool initialized_;
    CoverageAnalysisCollectorConfig config_;
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator_;

    mutable std::mutex data_mutex_;

    // Analysis run storage
    std::map<std::string, CoverageAnalysisRun> analysis_runs_;
    std::map<std::string, std::vector<std::string>> component_runs_;

    // Module coverage storage
    std::map<std::string, ModuleCoverageSummary> module_coverages_;
    std::map<std::string, std::vector<std::string>> component_modules_;

    // Gap storage
    std::map<std::string, CoverageGapRecord> coverage_gaps_;
    std::map<std::string, std::vector<std::string>> module_gaps_;

    // Closure storage
    std::map<std::string, CoverageClosureRecord> closure_records_;

    // Evidence tracking
    std::set<std::string> collected_evidence_ids_;

    // Internal helper methods
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string calculateFileHash(const std::string& file_path) const;
    std::string dalToString(HardwareDAL dal) const;
    std::string metricTypeToString(CoverageMetricType type) const;
    std::string coverageStatusToString(CoverageStatus status) const;
    std::string toolTypeToString(CoverageToolType type) const;

    // Report generation helpers
    std::string generateHTMLReportContent(const std::string& component_id) const;
    std::string generateJSONContent(const std::string& component_id) const;
    std::string generateStructuralCoverageReportContent(const std::string& component_id) const;
    std::string generateGapAnalysisReportContent(const std::string& component_id) const;

    // Validation helpers
    bool validateModuleCoverageForDAL(const ModuleCoverageSummary& summary, HardwareDAL dal) const;
    bool validateGapJustification(const CoverageGapRecord& gap, HardwareDAL dal) const;

    // File operations
    StatusCode createDirectory(const std::string& path) const;
    StatusCode writeToFile(const std::string& content, const std::string& path) const;
};

/**
 * @brief Factory for creating coverage analysis evidence collectors
 */
class CoverageAnalysisEvidenceCollectorFactory {
public:
    /**
     * @brief Create collector for DAL A certification
     * @param output_directory Output directory
     * @return Configured collector
     */
    static std::unique_ptr<CoverageAnalysisEvidenceCollector> createDALACollector(
        const std::string& output_directory);

    /**
     * @brief Create collector for DAL B certification
     * @param output_directory Output directory
     * @return Configured collector
     */
    static std::unique_ptr<CoverageAnalysisEvidenceCollector> createDALBCollector(
        const std::string& output_directory);

    /**
     * @brief Create integrated collector with evidence aggregator
     * @param output_directory Output directory
     * @param evidence_aggregator Evidence aggregator
     * @return Configured collector
     */
    static std::unique_ptr<CoverageAnalysisEvidenceCollector> createIntegratedCollector(
        const std::string& output_directory,
        std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator);
};

} // namespace evidence
} // namespace hardware
} // namespace ap

#endif // DO254_COVERAGE_ANALYSIS_EVIDENCE_COLLECTOR_H
