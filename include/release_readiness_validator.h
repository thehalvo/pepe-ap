#ifndef RELEASE_READINESS_VALIDATOR_H
#define RELEASE_READINESS_VALIDATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include "requirements_traceability_matrix.h"
#include "issue_anomaly_tracker.h"
#include "automated_requirements_coverage_reporter.h"
#include "structural_coverage_analyzer.h"
#include "certification.h"
#include "ap_types.h"

/**
 * @file release_readiness_validator.h
 * @brief Release Readiness Validation System for DO-178C certification
 *
 * This system provides comprehensive validation of release readiness,
 * ensuring all certification requirements are met before software release.
 * Integrates with all certification components to provide a unified
 * go/no-go decision for release.
 *
 * Key Features:
 * - Comprehensive readiness checklist validation
 * - Integration with all certification components
 * - Real-time readiness status monitoring
 * - Detailed validation reports
 * - Automated approval workflow
 * - Regulatory compliance verification
 *
 * Requirements Addressed:
 * - Release readiness validation system
 * - No open catastrophic/hazardous defects requirement
 * - Complete certification evidence validation
 * - Automated release approval process
 */

namespace ap {
namespace certification {

/**
 * @brief Release validation criteria
 */
struct ReleaseValidationCriteria {
    // Coverage requirements
    double min_requirements_coverage = 100.0;
    double min_test_coverage = 100.0;
    double min_structural_coverage = 100.0;  // MC/DC for DAL A
    double min_verification_coverage = 100.0;

    // Issue requirements
    int max_open_catastrophic_issues = 0;
    int max_open_hazardous_issues = 0;
    int max_open_major_issues = 0;
    int max_open_minor_issues = 10;

    // Documentation requirements
    bool require_rtm_complete = true;
    bool require_safety_assessment = true;
    bool require_verification_evidence = true;
    bool require_configuration_records = true;

    // Approval requirements
    bool require_technical_approval = true;
    bool require_quality_approval = true;
    bool require_management_approval = true;
    bool require_regulatory_approval = false;  // Set true for final submission

    // Custom criteria
    std::map<std::string, std::function<bool()>> custom_criteria;
};

/**
 * @brief Validation check result
 */
struct ValidationCheck {
    std::string check_id;
    std::string check_name;
    std::string category;  // COVERAGE, ISSUES, DOCUMENTATION, APPROVAL, CUSTOM
    bool passed;
    std::string status_message;
    std::string severity;  // CRITICAL, HIGH, MEDIUM, LOW
    std::vector<std::string> failure_reasons;
    std::map<std::string, std::string> evidence;
    std::chrono::system_clock::time_point check_timestamp;
};

/**
 * @brief Release readiness status
 */
enum class ReleaseReadinessStatus {
    NOT_READY,           // Critical failures exist
    CONDITIONAL_READY,   // Minor issues exist but can proceed with approval
    READY,              // All criteria met
    APPROVED,           // Ready and approved for release
    BLOCKED             // Explicitly blocked by management/regulatory
};

/**
 * @brief Release readiness report
 */
struct ReleaseReadinessReport {
    std::string report_id;
    std::chrono::system_clock::time_point validation_timestamp;
    ReleaseReadinessStatus overall_status;
    std::string project_name;
    std::string software_version;
    std::string certification_standard;

    // Validation results
    std::vector<ValidationCheck> validation_checks;
    int total_checks;
    int passed_checks;
    int critical_failures;
    int warnings;

    // Component statuses
    std::map<std::string, bool> component_readiness;

    // Detailed metrics
    CoverageMetrics coverage_metrics;
    IssueMetrics issue_metrics;
    std::map<std::string, std::string> documentation_status;

    // Approvals
    std::map<std::string, bool> approvals;
    std::vector<std::string> approval_comments;

    // Recommendations and actions
    std::vector<std::string> blocking_items;
    std::vector<std::string> recommendations;
    std::vector<std::string> required_actions;

    // Executive summary
    std::string executive_summary;
    std::string release_recommendation;
};

/**
 * @brief Approval record
 */
struct ApprovalRecord {
    std::string approval_id;
    std::string approver_name;
    std::string approver_role;
    std::string approval_type;  // TECHNICAL, QUALITY, MANAGEMENT, REGULATORY
    bool approved;
    std::string approval_date;
    std::string comments;
    std::string signature;  // Digital signature reference
};

/**
 * @brief Release Readiness Validator
 *
 * Comprehensive validation system that ensures all certification
 * requirements are met before software release.
 */
class ReleaseReadinessValidator {
public:
    ReleaseReadinessValidator();
    ~ReleaseReadinessValidator();

    /**
     * @brief Initialize the validator with required components
     * @param rtm Requirements Traceability Matrix
     * @param issue_tracker Issue/Anomaly Tracker
     * @param coverage_reporter Coverage Reporter
     * @param coverage_analyzer Structural Coverage Analyzer
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<RequirementsTraceabilityMatrix> rtm,
        std::shared_ptr<IssueAnomalyTracker> issue_tracker,
        std::shared_ptr<AutomatedRequirementsCoverageReporter> coverage_reporter,
        std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer);

    /**
     * @brief Set validation criteria
     * @param criteria Validation criteria to use
     */
    void setValidationCriteria(const ReleaseValidationCriteria& criteria);

    /**
     * @brief Perform comprehensive release readiness validation
     * @return Release readiness report
     */
    ReleaseReadinessReport validateReleaseReadiness();

    /**
     * @brief Get current readiness status
     * @return Current readiness status
     */
    ReleaseReadinessStatus getCurrentStatus();

    /**
     * @brief Perform quick readiness check
     * @return true if ready for release
     */
    bool isReadyForRelease();

    /**
     * @brief Validate specific component
     * @param component_name Component to validate
     * @return Validation result
     */
    ValidationCheck validateComponent(const std::string& component_name);

    /**
     * @brief Add custom validation check
     * @param check_name Name of the check
     * @param validator Validation function
     * @param severity Check severity
     */
    void addCustomCheck(
        const std::string& check_name,
        std::function<ValidationCheck()> validator,
        const std::string& severity = "HIGH");

    /**
     * @brief Submit approval
     * @param approval Approval record
     * @return Status code
     */
    StatusCode submitApproval(const ApprovalRecord& approval);

    /**
     * @brief Get pending approvals
     * @return List of pending approval types
     */
    std::vector<std::string> getPendingApprovals();

    /**
     * @brief Generate release readiness report
     * @param output_file Output file path
     * @param format Report format (HTML, PDF, JSON)
     * @return Status code
     */
    StatusCode generateReadinessReport(
        const std::string& output_file,
        const std::string& format = "HTML");

    /**
     * @brief Generate release checklist
     * @param output_file Output file path
     * @return Status code
     */
    StatusCode generateReleaseChecklist(const std::string& output_file);

    /**
     * @brief Export validation evidence
     * @param output_dir Output directory
     * @return Status code
     */
    StatusCode exportValidationEvidence(const std::string& output_dir);

    /**
     * @brief Enable continuous validation monitoring
     * @param interval_minutes Check interval
     * @param status_callback Callback for status changes
     */
    void enableContinuousValidation(
        int interval_minutes,
        std::function<void(ReleaseReadinessStatus)> status_callback);

    /**
     * @brief Disable continuous validation
     */
    void disableContinuousValidation();

    /**
     * @brief Get validation history
     * @param days Number of days of history
     * @return Historical validation reports
     */
    std::vector<ReleaseReadinessReport> getValidationHistory(int days);

    /**
     * @brief Block release (management override)
     * @param reason Blocking reason
     * @param blocker_name Person blocking the release
     */
    void blockRelease(const std::string& reason, const std::string& blocker_name);

    /**
     * @brief Unblock release
     * @param unblocker_name Person unblocking the release
     */
    void unblockRelease(const std::string& unblocker_name);

    /**
     * @brief Get release package manifest
     * @return List of all deliverables and their status
     */
    std::map<std::string, std::string> getReleasePackageManifest();

    /**
     * @brief Perform final release validation
     * @return true if all final checks pass
     */
    bool performFinalValidation();

private:
    // Component references
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<IssueAnomalyTracker> issue_tracker_;
    std::shared_ptr<AutomatedRequirementsCoverageReporter> coverage_reporter_;
    std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer_;

    // Configuration
    ReleaseValidationCriteria criteria_;
    std::map<std::string, std::function<ValidationCheck()>> custom_checks_;

    // State
    ReleaseReadinessStatus current_status_;
    std::map<std::string, ApprovalRecord> approvals_;
    bool release_blocked_;
    std::string block_reason_;
    std::vector<ReleaseReadinessReport> validation_history_;

    // Continuous validation
    bool continuous_validation_enabled_;
    std::thread validation_thread_;
    std::mutex validation_mutex_;
    std::function<void(ReleaseReadinessStatus)> status_callback_;

    // Validation methods
    ValidationCheck validateRequirementsCoverage();
    ValidationCheck validateTestCoverage();
    ValidationCheck validateStructuralCoverage();
    ValidationCheck validateVerificationCoverage();

    ValidationCheck validateCatastrophicIssues();
    ValidationCheck validateHazardousIssues();
    ValidationCheck validateMajorIssues();
    ValidationCheck validateMinorIssues();

    ValidationCheck validateRTMCompleteness();
    ValidationCheck validateSafetyAssessment();
    ValidationCheck validateVerificationEvidence();
    ValidationCheck validateConfigurationRecords();

    ValidationCheck validateTechnicalApproval();
    ValidationCheck validateQualityApproval();
    ValidationCheck validateManagementApproval();
    ValidationCheck validateRegulatoryApproval();

    // Helper methods
    std::string generateExecutiveSummary(const ReleaseReadinessReport& report);
    std::string generateReleaseRecommendation(const ReleaseReadinessReport& report);
    void categorizeValidationChecks(ReleaseReadinessReport& report);
    void identifyBlockingItems(ReleaseReadinessReport& report);
    void generateRecommendations(ReleaseReadinessReport& report);

    std::string generateHTMLReport(const ReleaseReadinessReport& report);
    std::string generatePDFReport(const ReleaseReadinessReport& report);
    std::string generateJSONReport(const ReleaseReadinessReport& report);

    void continuousValidationLoop(int interval_minutes);
    void notifyStatusChange(ReleaseReadinessStatus new_status);
    void persistValidationReport(const ReleaseReadinessReport& report);
};

/**
 * @brief Release package builder
 */
class ReleasePackageBuilder {
public:
    /**
     * @brief Build release package
     * @param validator Release validator instance
     * @param output_dir Output directory
     * @param package_name Package name
     * @return Package path
     */
    static std::string buildReleasePackage(
        ReleaseReadinessValidator& validator,
        const std::string& output_dir,
        const std::string& package_name);

    /**
     * @brief Validate package integrity
     * @param package_path Package path
     * @return true if package is valid
     */
    static bool validatePackageIntegrity(const std::string& package_path);

    /**
     * @brief Sign release package
     * @param package_path Package path
     * @param signer_key Signing key
     * @return Signature
     */
    static std::string signPackage(
        const std::string& package_path,
        const std::string& signer_key);
};

/**
 * @brief Release notification system
 */
class ReleaseNotificationSystem {
public:
    /**
     * @brief Notify stakeholders of release status
     * @param report Release readiness report
     * @param stakeholders List of stakeholder emails
     */
    static void notifyStakeholders(
        const ReleaseReadinessReport& report,
        const std::vector<std::string>& stakeholders);

    /**
     * @brief Send approval request
     * @param approver_email Approver email
     * @param approval_type Type of approval needed
     * @param report Current readiness report
     */
    static void sendApprovalRequest(
        const std::string& approver_email,
        const std::string& approval_type,
        const ReleaseReadinessReport& report);
};

} // namespace certification
} // namespace ap

#endif // RELEASE_READINESS_VALIDATOR_H