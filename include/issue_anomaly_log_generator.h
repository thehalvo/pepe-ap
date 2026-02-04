#ifndef ISSUE_ANOMALY_LOG_GENERATOR_H
#define ISSUE_ANOMALY_LOG_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <optional>
#include "ap_types.h"
#include "certification.h"
#include "issue_anomaly_tracker.h"

/**
 * @file issue_anomaly_log_generator.h
 * @brief DO-178C Issue and Anomaly Log Generator (CR-DEL-04)
 *
 * This module generates the formal Issue and Anomaly Log deliverable required
 * by DO-178C for certification submission. Per CR-DEL-04, this log provides:
 * - Complete record of all problems discovered during development
 * - Classification by severity (Catastrophic, Hazardous, Major, Minor, No Effect)
 * - Root cause analysis for each issue
 * - Resolution status and verification of corrections
 * - Certification compliance attestation (no open catastrophic/hazardous defects)
 *
 * Requirements Traceability:
 * - CR-DEL-04: Issue and Anomaly Log shall be produced with no open
 *   catastrophic or hazardous defects at release
 * - VR-FEP-06: No open critical anomalies of Category 1 or Category 2
 */

namespace ap {
namespace certification {

/**
 * @brief Export format for Issue and Anomaly Log
 */
enum class IssueLogExportFormat {
    HTML,           ///< HTML format for human-readable documentation
    XML,            ///< XML format for tool integration
    JSON,           ///< JSON format for API consumption
    PDF_READY,      ///< HTML formatted for PDF conversion
    CSV             ///< CSV for spreadsheet analysis
};

/**
 * @brief Compliance status for certification release
 */
enum class CertificationComplianceStatus {
    COMPLIANT,              ///< All requirements met, ready for release
    NON_COMPLIANT,          ///< Open critical defects exist
    CONDITIONAL,            ///< Minor issues with approved waivers
    PENDING_VERIFICATION    ///< Issues resolved but verification incomplete
};

/**
 * @brief Root cause category for defect analysis
 */
enum class RootCauseCategory {
    REQUIREMENTS_ERROR,         ///< Error in requirements specification
    DESIGN_ERROR,               ///< Error in software/system design
    IMPLEMENTATION_ERROR,       ///< Coding or implementation mistake
    INTERFACE_ERROR,            ///< Interface specification or implementation error
    DATA_HANDLING_ERROR,        ///< Data format or processing error
    TIMING_ERROR,               ///< Timing or synchronization issue
    RESOURCE_ERROR,             ///< Memory, CPU, or resource management issue
    CONFIGURATION_ERROR,        ///< Build or configuration management error
    TESTING_ERROR,              ///< Error in test case or procedure
    PROCESS_ERROR,              ///< Development process deviation
    EXTERNAL_FACTOR,            ///< External system or environmental factor
    UNKNOWN                     ///< Root cause not yet determined
};

/**
 * @brief Defect trend analysis data
 */
struct DefectTrendData {
    std::string period;                     ///< Analysis period (e.g., "2025-Q1")
    size_t defects_found;                   ///< Defects discovered in period
    size_t defects_closed;                  ///< Defects closed in period
    size_t cumulative_open;                 ///< Cumulative open defects
    double defect_density;                  ///< Defects per KLOC
    double mean_time_to_resolution_days;    ///< Average resolution time
};

/**
 * @brief Root cause analysis summary
 */
struct RootCauseAnalysisSummary {
    std::string issue_id;
    RootCauseCategory category;
    std::string root_cause_description;
    std::vector<std::string> contributing_factors;
    std::string corrective_action;
    std::string preventive_action;
    bool recurrence_prevention_verified;
    std::string analysis_date;
    std::string analyst_name;
};

/**
 * @brief Issue resolution verification record
 */
struct ResolutionVerificationRecord {
    std::string issue_id;
    std::string resolution_description;
    std::string verification_method;            ///< Test, analysis, review, inspection
    std::string verification_date;
    std::string verifier_name;
    bool verification_passed;
    std::vector<std::string> test_case_ids;     ///< Related test cases
    std::vector<std::string> evidence_files;    ///< Evidence file paths
    std::string regression_test_status;         ///< Pass/Fail/Not Required
    std::string notes;
};

/**
 * @brief Certification waiver record for deferred issues
 */
struct CertificationWaiver {
    std::string waiver_id;
    std::string issue_id;
    std::string waiver_justification;
    std::string safety_impact_assessment;
    std::string operational_restriction;
    std::string approval_authority;
    std::string approval_date;
    std::string expiration_date;
    bool is_active;
};

/**
 * @brief Issue and Anomaly Log summary statistics
 */
struct IssueLogStatistics {
    // Total counts
    size_t total_issues_discovered;
    size_t total_issues_closed;
    size_t total_issues_open;
    size_t total_issues_deferred;
    size_t total_issues_rejected;

    // Severity breakdown
    size_t catastrophic_total;
    size_t catastrophic_open;
    size_t catastrophic_closed;

    size_t hazardous_total;
    size_t hazardous_open;
    size_t hazardous_closed;

    size_t major_total;
    size_t major_open;
    size_t major_closed;

    size_t minor_total;
    size_t minor_open;
    size_t minor_closed;

    size_t no_effect_total;
    size_t no_effect_open;
    size_t no_effect_closed;

    // Category breakdown
    std::map<IssueCategory, size_t> issues_by_category;

    // Component breakdown
    std::map<std::string, size_t> issues_by_component;

    // Root cause breakdown
    std::map<RootCauseCategory, size_t> issues_by_root_cause;

    // DAL impact breakdown
    std::map<DesignAssuranceLevel, size_t> issues_by_dal;

    // Resolution metrics
    double mean_time_to_resolution_days;
    double median_time_to_resolution_days;
    double defect_detection_rate;           ///< Defects found per test hour
    double defect_resolution_rate;          ///< Defects closed per week

    // Quality metrics
    double first_pass_resolution_rate;      ///< Issues resolved on first attempt
    double regression_rate;                 ///< Issues that reopened after closure

    // Trend data
    std::vector<DefectTrendData> monthly_trends;

    // Timestamp
    std::chrono::system_clock::time_point generated_at;
};

/**
 * @brief Certification compliance assessment result
 */
struct ComplianceAssessmentResult {
    CertificationComplianceStatus status;
    bool certification_ready;

    // Blocking issues
    std::vector<std::string> open_catastrophic_issues;
    std::vector<std::string> open_hazardous_issues;
    std::vector<std::string> unverified_resolutions;
    std::vector<std::string> missing_root_cause_analysis;

    // Warnings
    std::vector<std::string> open_major_issues;
    std::vector<std::string> deferred_issues;
    std::vector<std::string> incomplete_verification;

    // Approved waivers
    std::vector<CertificationWaiver> active_waivers;

    // Compliance statement
    std::string compliance_statement;
    std::string assessment_date;
    std::string assessor_name;
    std::string assessor_title;
    std::string organization;

    // Signature information
    bool digitally_signed;
    std::string signature_id;
};

/**
 * @brief Configuration for Issue and Anomaly Log generation
 */
struct IssueLogGeneratorConfig {
    std::string project_name;
    std::string project_version;
    std::string system_name;
    DesignAssuranceLevel dal_level;
    std::string certification_authority;        ///< FAA, EASA, etc.
    std::string applicant_organization;
    std::string document_number;
    std::string revision;

    // Output configuration
    std::string output_directory;
    bool include_closed_issues;
    bool include_rejected_issues;
    bool include_root_cause_analysis;
    bool include_verification_records;
    bool include_trend_analysis;
    bool include_executive_summary;

    // Filtering options
    std::optional<std::chrono::system_clock::time_point> start_date;
    std::optional<std::chrono::system_clock::time_point> end_date;
    std::vector<std::string> component_filter;
    std::vector<IssueSeverity> severity_filter;
};

/**
 * @brief Issue and Anomaly Log Generator
 *
 * Generates the formal DO-178C Issue and Anomaly Log deliverable (CR-DEL-04).
 * This is a mandatory certification artifact that must demonstrate no open
 * catastrophic or hazardous defects exist at release.
 */
class IssueAndAnomalyLogGenerator {
public:
    IssueAndAnomalyLogGenerator();
    ~IssueAndAnomalyLogGenerator();

    /**
     * @brief Initialize the generator with configuration
     * @param config Generator configuration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const IssueLogGeneratorConfig& config);

    /**
     * @brief Integrate with issue tracker for data source
     * @param tracker Pointer to IssueAnomalyTracker instance
     */
    void integrateIssueTracker(std::shared_ptr<IssueAnomalyTracker> tracker);

    /**
     * @brief Add root cause analysis for an issue
     * @param analysis Root cause analysis summary
     * @return StatusCode indicating success or failure
     */
    StatusCode addRootCauseAnalysis(const RootCauseAnalysisSummary& analysis);

    /**
     * @brief Add resolution verification record
     * @param verification Verification record
     * @return StatusCode indicating success or failure
     */
    StatusCode addResolutionVerification(const ResolutionVerificationRecord& verification);

    /**
     * @brief Register a certification waiver
     * @param waiver Waiver record
     * @return StatusCode indicating success or failure
     */
    StatusCode registerWaiver(const CertificationWaiver& waiver);

    /**
     * @brief Calculate issue log statistics
     * @return IssueLogStatistics with all metrics
     */
    IssueLogStatistics calculateStatistics() const;

    /**
     * @brief Perform certification compliance assessment
     * @return ComplianceAssessmentResult with compliance status
     */
    ComplianceAssessmentResult assessCompliance() const;

    /**
     * @brief Validate that log is ready for certification release
     * @return true if no open catastrophic/hazardous defects and all verified
     */
    bool validateCertificationReadiness() const;

    /**
     * @brief Get all open critical issues (catastrophic and hazardous)
     * @return Vector of issue IDs blocking certification
     */
    std::vector<std::string> getCertificationBlockingIssues() const;

    /**
     * @brief Generate the Issue and Anomaly Log document
     * @param format Export format
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateIssueLog(IssueLogExportFormat format,
                                const std::string& output_path) const;

    /**
     * @brief Generate executive summary document
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateExecutiveSummary(const std::string& output_path) const;

    /**
     * @brief Generate certification compliance report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateComplianceReport(const std::string& output_path) const;

    /**
     * @brief Generate root cause analysis report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateRootCauseReport(const std::string& output_path) const;

    /**
     * @brief Generate defect trend analysis report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateTrendReport(const std::string& output_path) const;

    /**
     * @brief Generate complete certification evidence package
     * @param output_directory Directory for all generated files
     * @return StatusCode indicating success or failure
     */
    StatusCode generateCertificationEvidencePackage(
        const std::string& output_directory) const;

    /**
     * @brief Export log to CSV for analysis
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode exportToCSV(const std::string& output_path) const;

    /**
     * @brief Get issues by severity
     * @param severity Severity level
     * @return Vector of issue records
     */
    std::vector<IssueRecord> getIssuesBySeverity(IssueSeverity severity) const;

    /**
     * @brief Get issues by status
     * @param status Issue status
     * @return Vector of issue records
     */
    std::vector<IssueRecord> getIssuesByStatus(IssueStatus status) const;

    /**
     * @brief Get root cause analysis for an issue
     * @param issue_id Issue identifier
     * @return Optional root cause analysis summary
     */
    std::optional<RootCauseAnalysisSummary> getRootCauseAnalysis(
        const std::string& issue_id) const;

    /**
     * @brief Get verification record for an issue
     * @param issue_id Issue identifier
     * @return Optional verification record
     */
    std::optional<ResolutionVerificationRecord> getVerificationRecord(
        const std::string& issue_id) const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const IssueLogGeneratorConfig& getConfig() const;

    /**
     * @brief Set certification signatory information
     * @param name Signatory name
     * @param title Signatory title (e.g., DER, CVE)
     * @param organization Organization name
     */
    void setSignatory(const std::string& name,
                      const std::string& title,
                      const std::string& organization);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    // Helper methods for report generation
    std::string generateHTMLLog() const;
    std::string generateXMLLog() const;
    std::string generateJSONLog() const;
    std::string generateCSVLog() const;
    std::string generateHTMLHeader(const std::string& title) const;
    std::string generateHTMLFooter() const;
    std::string generateIssueTableHTML(const std::vector<IssueRecord>& issues) const;
    std::string generateStatisticsHTML(const IssueLogStatistics& stats) const;
    std::string generateComplianceStatementHTML(
        const ComplianceAssessmentResult& result) const;

    // Formatting helpers
    std::string formatTimestamp(
        const std::chrono::system_clock::time_point& time) const;
    std::string formatSeverity(IssueSeverity severity) const;
    std::string formatStatus(IssueStatus status) const;
    std::string formatCategory(IssueCategory category) const;
    std::string formatRootCauseCategory(RootCauseCategory category) const;
    std::string formatDAL(DesignAssuranceLevel dal) const;

    // Validation helpers
    bool validateIssueHasRootCauseAnalysis(const std::string& issue_id) const;
    bool validateIssueHasVerification(const std::string& issue_id) const;
};

/**
 * @brief Factory class for creating standard log entries
 */
class IssueLogEntryFactory {
public:
    /**
     * @brief Create a standard root cause analysis entry
     * @param issue_id Issue identifier
     * @param category Root cause category
     * @param description Root cause description
     * @param analyst Analyst name
     * @return RootCauseAnalysisSummary
     */
    static RootCauseAnalysisSummary createRootCauseAnalysis(
        const std::string& issue_id,
        RootCauseCategory category,
        const std::string& description,
        const std::string& analyst);

    /**
     * @brief Create a standard verification record
     * @param issue_id Issue identifier
     * @param method Verification method
     * @param verifier Verifier name
     * @param passed Whether verification passed
     * @return ResolutionVerificationRecord
     */
    static ResolutionVerificationRecord createVerificationRecord(
        const std::string& issue_id,
        const std::string& method,
        const std::string& verifier,
        bool passed);

    /**
     * @brief Create a certification waiver
     * @param issue_id Issue identifier
     * @param justification Waiver justification
     * @param approver Approval authority
     * @return CertificationWaiver
     */
    static CertificationWaiver createWaiver(
        const std::string& issue_id,
        const std::string& justification,
        const std::string& approver);
};

/**
 * @brief Utility class for Issue and Anomaly Log operations
 */
class IssueLogUtils {
public:
    /**
     * @brief Validate compliance with CR-DEL-04 requirements
     * @param log_generator Log generator instance
     * @return Vector of validation findings
     */
    static std::vector<std::string> validateCRDEL04Compliance(
        const IssueAndAnomalyLogGenerator& log_generator);

    /**
     * @brief Calculate defect density
     * @param total_defects Total number of defects
     * @param lines_of_code Lines of code
     * @return Defects per KLOC
     */
    static double calculateDefectDensity(size_t total_defects,
                                         size_t lines_of_code);

    /**
     * @brief Categorize root cause from description
     * @param description Root cause description text
     * @return Inferred root cause category
     */
    static RootCauseCategory inferRootCauseCategory(
        const std::string& description);

    /**
     * @brief Generate DO-178C compliant issue ID
     * @param sequence_number Sequence number
     * @param component Component identifier
     * @return Formatted issue ID
     */
    static std::string generateIssueId(size_t sequence_number,
                                       const std::string& component);

    /**
     * @brief Merge multiple issue logs
     * @param logs Vector of log generators to merge
     * @param output_config Output configuration
     * @return Merged log generator
     */
    static std::unique_ptr<IssueAndAnomalyLogGenerator> mergeLogs(
        const std::vector<std::shared_ptr<IssueAndAnomalyLogGenerator>>& logs,
        const IssueLogGeneratorConfig& output_config);
};

// String conversion functions for serialization
std::string RootCauseCategoryToString(RootCauseCategory category);
RootCauseCategory StringToRootCauseCategory(const std::string& str);
std::string CertificationComplianceStatusToString(CertificationComplianceStatus status);
std::string IssueLogExportFormatToString(IssueLogExportFormat format);

} // namespace certification
} // namespace ap

#endif // ISSUE_ANOMALY_LOG_GENERATOR_H
