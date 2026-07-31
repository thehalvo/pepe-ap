/**
 * @file coverage_rtm_integration.h
 * @brief Integration layer between MC/DC Coverage Analysis and Requirements Traceability Matrix
 *
 * This module provides seamless integration between coverage analysis tools
 * and the requirements traceability matrix to ensure complete bidirectional
 * traceability for DO-178C compliance.
 *
 * Key Features:
 * - Automatic requirement-to-coverage mapping
 * - Coverage status tracking per requirement
 * - Gap identification between requirements and tests
 * - Integrated reporting for certification
 * - Real-time synchronization
 *
 * Requirements Addressed:
 * - Requirements traceability matrix generation
 * - MC/DC coverage analysis tools integration
 * - Bidirectional traceability verification
 */

#ifndef COVERAGE_RTM_INTEGRATION_H
#define COVERAGE_RTM_INTEGRATION_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <set>
#include <chrono>
#include "automated_coverage_report_generator.h"
#include "ap_types.h"
#include "certification.h"
#include "requirements_traceability_matrix.h"
#include "mcdc_coverage_tool_adapter.h"
#include "do178c_decision_coverage_tool.h"
#include "structural_coverage_analyzer.h"

namespace ap {
namespace certification {

class AutomatedCoverageReportGenerator;

/**
 * @brief Coverage status for a requirement
 */
struct RequirementCoverageStatus {
    std::string requirement_id;
    std::string requirement_title;
    RequirementType type;
    DesignAssuranceLevel dal_level;

    // Coverage metrics
    double statement_coverage = 0.0;
    double decision_coverage = 0.0;
    double mcdc_coverage = 0.0;
    double function_coverage = 0.0;

    // Test case mapping
    std::set<std::string> covering_test_cases;
    std::set<std::string> implementing_files;
    std::map<std::string, std::vector<size_t>> file_line_coverage;

    // Compliance status
    bool meets_dal_requirements = false;
    std::vector<std::string> coverage_gaps;

    // Verification evidence
    std::set<std::string> coverage_reports;
    TimePoint last_verified;
};

/**
 * @brief Test case coverage mapping
 */
struct TestCaseCoverageMapping {
    std::string test_case_id;
    std::string test_case_name;
    std::set<std::string> covered_requirements;
    std::set<std::string> covered_files;
    std::map<std::string, std::vector<size_t>> covered_lines;
    std::map<std::string, double> component_coverage;

    // Coverage achieved
    double achieved_statement_coverage = 0.0;
    double achieved_decision_coverage = 0.0;
    double achieved_mcdc_coverage = 0.0;

    TimePoint execution_time;
    std::string test_result; // PASS/FAIL
};

/**
 * @brief Integrated coverage analysis result
 */
struct IntegratedCoverageAnalysis {
    // Overall metrics
    size_t total_requirements;
    size_t covered_requirements;
    size_t partially_covered_requirements;
    size_t uncovered_requirements;

    // Coverage by requirement type
    std::map<RequirementType, double> coverage_by_type;

    // Coverage by DAL level
    std::map<DesignAssuranceLevel, double> coverage_by_dal;

    // Gaps and issues
    std::vector<std::string> orphaned_code;  // Code without requirements
    std::vector<std::string> untested_requirements;  // Requirements without tests
    std::vector<std::string> insufficient_coverage;  // Requirements not meeting DAL

    // Compliance summary
    bool do178c_compliant = false;
    std::vector<std::string> compliance_issues;
};

/**
 * @brief Coverage-RTM Integration Manager
 *
 * Provides comprehensive integration between coverage analysis
 * and requirements traceability for certification evidence.
 */
class CoverageRTMIntegration {
public:
    CoverageRTMIntegration();
    ~CoverageRTMIntegration();

    /**
     * @brief Initialize integration with components
     * @param rtm Requirements traceability matrix
     * @param structural_analyzer Structural coverage analyzer
     * @param mcdc_adapter MC/DC coverage adapter
     * @param decision_tool Decision coverage tool
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<RequirementsTraceabilityMatrix> rtm,
        std::shared_ptr<StructuralCoverageAnalyzer> structural_analyzer,
        std::shared_ptr<MCDCCoverageToolAdapter> mcdc_adapter,
        std::shared_ptr<DO178CDecisionCoverageTool> decision_tool);

    /**
     * @brief Synchronize coverage data with RTM
     * @return Number of requirements updated
     */
    size_t synchronizeCoverageData();

    /**
     * @brief Map test execution to requirements
     * @param test_case_id Test case identifier
     * @param coverage_data Coverage data from test execution
     * @return Status code
     */
    StatusCode mapTestCoverageToRequirements(
        const std::string& test_case_id,
        const CombinedCoverageData& coverage_data);

    /**
     * @brief Get coverage status for requirement
     * @param requirement_id Requirement ID
     * @return Coverage status
     */
    RequirementCoverageStatus getRequirementCoverageStatus(
        const std::string& requirement_id) const;

    /**
     * @brief Get all requirements with coverage status
     * @return Map of requirement ID to coverage status
     */
    std::map<std::string, RequirementCoverageStatus> getAllRequirementsCoverage() const;

    /**
     * @brief Find requirements not meeting DAL coverage
     * @param dal_level DAL level to check
     * @return List of non-compliant requirements
     */
    std::vector<RequirementCoverageStatus> findNonCompliantRequirements(
        DesignAssuranceLevel dal_level) const;

    /**
     * @brief Get test cases covering a requirement
     * @param requirement_id Requirement ID
     * @return List of test case mappings
     */
    std::vector<TestCaseCoverageMapping> getTestCasesForRequirement(
        const std::string& requirement_id) const;

    /**
     * @brief Perform integrated coverage analysis
     * @return Integrated analysis results
     */
    IntegratedCoverageAnalysis performIntegratedAnalysis();

    /**
     * @brief Generate integrated RTM-Coverage report
     * @param output_file Output file path
     * @param format Report format (HTML, PDF, Excel)
     * @return true if successful
     */
    bool generateIntegratedReport(const std::string& output_file,
                                 const std::string& format = "HTML");

    /**
     * @brief Generate requirement coverage matrix
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateRequirementCoverageMatrix(const std::string& output_file);

    /**
     * @brief Generate test traceability report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateTestTraceabilityReport(const std::string& output_file);

    /**
     * @brief Validate bidirectional traceability
     * @return Validation issues (empty if valid)
     */
    std::vector<std::string> validateBidirectionalTraceability();

    /**
     * @brief Export integrated data for certification
     * @param export_dir Export directory
     * @return List of exported files
     */
    std::vector<std::string> exportCertificationEvidence(const std::string& export_dir);

    /**
     * @brief Link coverage point to requirement
     * @param coverage_point_id Coverage point ID
     * @param requirement_id Requirement ID
     * @return Status code
     */
    StatusCode linkCoverageToRequirement(const std::string& coverage_point_id,
                                        const std::string& requirement_id);

    /**
     * @brief Update requirement verification status
     * @param requirement_id Requirement ID
     * @param verification_evidence Verification evidence path
     * @return Status code
     */
    StatusCode updateRequirementVerification(const std::string& requirement_id,
                                            const std::string& verification_evidence);

    /**
     * @brief Get coverage trend for requirement
     * @param requirement_id Requirement ID
     * @param start_date Start date for trend
     * @param end_date End date for trend
     * @return Coverage trend data
     */
    std::vector<std::pair<TimePoint, double>> getRequirementCoverageTrend(
        const std::string& requirement_id,
        const TimePoint& start_date,
        const TimePoint& end_date) const;

private:
    // Component references
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<StructuralCoverageAnalyzer> structural_analyzer_;
    std::shared_ptr<MCDCCoverageToolAdapter> mcdc_adapter_;
    std::shared_ptr<DO178CDecisionCoverageTool> decision_tool_;

    // Cached data
    std::map<std::string, RequirementCoverageStatus> requirement_coverage_cache_;
    std::map<std::string, TestCaseCoverageMapping> test_case_mappings_;
    std::map<std::string, std::set<std::string>> file_to_requirements_;

    // Synchronization
    TimePoint last_sync_time_;
    std::mutex data_mutex_;

    // Helper methods
    void updateRequirementCoverage(const std::string& requirement_id);
    double calculateRequirementCoverage(const RequirementRecord& requirement);
    void mapCodeCoverageToRequirements();
    void analyzeTestCaseCoverage(TestCaseCoverageMapping& mapping);
    bool meetsDALCoverageRequirements(const RequirementCoverageStatus& status,
                                      DesignAssuranceLevel dal) const;

    // Report generation helpers
    std::string generateHTMLIntegratedReport(const IntegratedCoverageAnalysis& analysis);
    std::string generateExcelCoverageMatrix();
    std::string generateTestTraceabilityMatrix();
    std::string formatRequirementCoverageRow(const RequirementCoverageStatus& status);
};

/**
 * @brief Coverage gap analyzer for requirements
 */
class RequirementCoverageGapAnalyzer {
public:
    /**
     * @brief Analyze coverage gaps for requirements
     * @param integration Integration manager
     * @param dal_level Target DAL level
     * @return Gap analysis report
     */
    struct GapAnalysisReport {
        std::vector<std::string> uncovered_requirements;
        std::vector<std::string> partially_covered_requirements;
        std::vector<std::string> missing_mcdc_requirements;
        std::vector<std::string> missing_decision_requirements;
        std::map<std::string, std::vector<std::string>> suggested_tests;
        double overall_gap_percentage;
    };

    static GapAnalysisReport analyzeGaps(const CoverageRTMIntegration& integration,
                                         DesignAssuranceLevel dal_level);

    /**
     * @brief Generate test recommendations for gaps
     * @param gap_report Gap analysis report
     * @return Test recommendations
     */
    static std::vector<std::string> generateTestRecommendations(
        const GapAnalysisReport& gap_report);

    /**
     * @brief Prioritize requirements for testing
     * @param uncovered_requirements List of uncovered requirements
     * @return Prioritized list
     */
    static std::vector<std::string> prioritizeRequirements(
        const std::vector<std::string>& uncovered_requirements);
};

/**
 * @brief Automated requirement coverage validator
 */
class RequirementCoverageValidator {
public:
    /**
     * @brief Validate requirement coverage completeness
     * @param integration Integration manager
     * @return Validation errors (empty if valid)
     */
    static std::vector<std::string> validateCompleteness(
        const CoverageRTMIntegration& integration);

    /**
     * @brief Validate coverage consistency
     * @param integration Integration manager
     * @return Consistency issues
     */
    static std::vector<std::string> validateConsistency(
        const CoverageRTMIntegration& integration);

    /**
     * @brief Check for circular dependencies
     * @param rtm Requirements traceability matrix
     * @return Circular dependencies found
     */
    static std::vector<std::vector<std::string>> findCircularDependencies(
        const RequirementsTraceabilityMatrix& rtm);

    /**
     * @brief Validate DO-178C compliance
     * @param integration Integration manager
     * @param dal_level Target DAL level
     * @return Compliance violations
     */
    static std::vector<std::string> validateDO178CCompliance(
        const CoverageRTMIntegration& integration,
        DesignAssuranceLevel dal_level);
};

/**
 * @brief Real-time coverage-RTM synchronizer
 */
class CoverageRTMSynchronizer {
public:
    CoverageRTMSynchronizer();
    ~CoverageRTMSynchronizer();

    /**
     * @brief Start real-time synchronization
     * @param integration Integration manager
     * @param sync_interval Synchronization interval
     */
    void startSynchronization(std::shared_ptr<CoverageRTMIntegration> integration,
                             std::chrono::seconds sync_interval);

    /**
     * @brief Stop synchronization
     */
    void stopSynchronization();

    /**
     * @brief Register sync event callback
     * @param callback Callback for sync events
     */
    void onSyncComplete(std::function<void(size_t)> callback);

    /**
     * @brief Get last sync status
     * @return Sync status information
     */
    struct SyncStatus {
        TimePoint last_sync;
        size_t requirements_updated;
        size_t tests_mapped;
        bool sync_active;
    };
    SyncStatus getStatus() const;

private:
    std::shared_ptr<CoverageRTMIntegration> integration_;
    std::thread sync_thread_;
    std::atomic<bool> running_;
    std::chrono::seconds sync_interval_;
    mutable std::mutex status_mutex_;
    SyncStatus current_status_;
    std::vector<std::function<void(size_t)>> callbacks_;

    void syncLoop();
};

} // namespace certification
} // namespace ap

#endif // COVERAGE_RTM_INTEGRATION_H