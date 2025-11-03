#ifndef CERTIFICATION_AUTHORITY_LIAISON_H
#define CERTIFICATION_AUTHORITY_LIAISON_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include "ap_types.h"
#include "certification.h"
#include "certification_package_generator.h"
#include "automated_certification_report_builder.h"
#include "certification_evidence_database.h"
#include "release_readiness_validator.h"
#include "arp4754a_ssa_integration.h"
#include "dal_allocation_documentation.h"

/**
 * @file certification_authority_liaison.h
 * @brief Certification Authority Liaison Documentation System
 *
 * This module provides formal certification submission package generation
 * and authority liaison management for FAA, EASA, and other certification
 * authorities. It manages the complete lifecycle of certification submissions
 * including correspondence, findings, responses, and approval tracking.
 *
 * Key Features:
 * - Authority-specific submission package formatting (FAA/EASA)
 * - Formal transmittal letter generation
 * - Correspondence and finding tracking
 * - DER (Designated Engineering Representative) review packages
 * - Authority meeting documentation
 * - Finding response management
 * - Compliance statement generation
 * - Submission status tracking
 * - Multi-authority support
 *
 * Requirements Addressed:
 * - Certification authority liaison documentation (General Acceptance & Certification)
 * - Formal certification submission packages
 * - Authority correspondence management
 * - Finding response tracking and documentation
 * - DER review package generation
 */

namespace ap {
namespace certification {

/**
 * @brief Certification authority types
 */
enum class CertificationAuthority {
    FAA,        // Federal Aviation Administration (USA)
    EASA,       // European Union Aviation Safety Agency
    TCCA,       // Transport Canada Civil Aviation
    CAAC,       // Civil Aviation Administration of China
    ANAC,       // Brazilian National Civil Aviation Agency
    CASA,       // Civil Aviation Safety Authority (Australia)
    OTHER       // Other certification authorities
};

/**
 * @brief Authority submission types
 */
enum class SubmissionType {
    INITIAL_SUBMISSION,           // Initial certification submission
    AMENDMENT,                    // Amendment to previous submission
    SUPPLEMENTAL_TYPE_CERTIFICATE, // STC submission
    TECHNICAL_STANDARD_ORDER,      // TSO submission
    DESIGN_APPROVAL,              // Design approval
    PRODUCTION_APPROVAL,          // Production approval
    FINDING_RESPONSE,             // Response to authority findings
    CHANGE_REQUEST,               // Engineering change submission
    COMPLIANCE_DEMONSTRATION      // Compliance demonstration
};

/**
 * @brief Finding severity levels
 */
enum class FindingSeverity {
    CRITICAL,       // Must be resolved before approval
    MAJOR,          // Significant concern requiring resolution
    MINOR,          // Recommendation for improvement
    OBSERVATION,    // Noted for awareness
    COMMENT        // General comment
};

/**
 * @brief Finding status
 */
enum class FindingStatus {
    OPEN,           // Finding received, not addressed
    IN_PROGRESS,    // Being addressed
    RESOLVED,       // Addressed, awaiting authority acceptance
    ACCEPTED,       // Authority accepted the resolution
    REJECTED,       // Authority rejected the resolution
    CLOSED,         // Finding closed
    DEFERRED        // Deferred to later phase
};

/**
 * @brief Submission status tracking
 */
enum class SubmissionStatus {
    IN_PREPARATION,  // Being prepared
    READY,          // Ready for submission
    SUBMITTED,      // Submitted to authority
    UNDER_REVIEW,   // Under authority review
    FINDINGS_ISSUED, // Findings received
    RESUBMITTED,    // Resubmitted after findings
    APPROVED,       // Approved by authority
    CONDITIONALLY_APPROVED, // Approved with conditions
    REJECTED,       // Rejected
    WITHDRAWN       // Withdrawn by applicant
};

/**
 * @brief Authority finding record
 */
struct AuthorityFinding {
    std::string finding_id;
    std::string submission_id;
    CertificationAuthority authority;
    std::string finding_reference;  // Authority reference number
    FindingSeverity severity;
    FindingStatus status;

    std::string finding_title;
    std::string finding_description;
    std::string affected_section;  // Section of submission affected
    std::vector<std::string> affected_requirements;

    std::chrono::system_clock::time_point received_date;
    std::chrono::system_clock::time_point due_date;
    std::chrono::system_clock::time_point resolution_date;

    std::string assigned_to;
    std::string response_summary;
    std::string resolution_evidence;
    std::vector<std::string> supporting_documents;

    std::string reviewer_notes;
    std::string authority_feedback;
};

/**
 * @brief Correspondence record with authority
 */
struct AuthorityCorrespondence {
    std::string correspondence_id;
    std::string submission_id;
    CertificationAuthority authority;

    std::string correspondence_type;  // letter, email, meeting, telecon
    std::string direction;  // inbound, outbound
    std::string subject;
    std::string summary;

    std::chrono::system_clock::time_point date;
    std::string sender;
    std::string recipient;
    std::vector<std::string> cc_list;

    std::vector<std::string> attachments;
    std::vector<std::string> related_findings;
    std::string action_items;
    bool requires_response;
    std::chrono::system_clock::time_point response_due_date;
};

/**
 * @brief Authority meeting record
 */
struct AuthorityMeeting {
    std::string meeting_id;
    std::string submission_id;
    CertificationAuthority authority;

    std::string meeting_type;  // kickoff, technical, findings, approval
    std::chrono::system_clock::time_point meeting_date;
    std::string location;

    std::vector<std::string> attendees;
    std::vector<std::string> agenda_items;
    std::vector<std::string> decisions;
    std::vector<std::string> action_items;

    std::string meeting_minutes_path;
    std::vector<std::string> presentation_materials;
    std::string follow_up_required;
};

/**
 * @brief Formal submission package
 */
struct SubmissionPackage {
    std::string package_id;
    std::string submission_reference;  // Authority-assigned reference
    CertificationAuthority authority;
    SubmissionType submission_type;
    SubmissionStatus status;

    std::string applicant_name;
    std::string project_name;
    std::string aircraft_model;
    std::string system_name;
    std::string software_version;

    std::chrono::system_clock::time_point submission_date;
    std::chrono::system_clock::time_point target_approval_date;

    std::vector<std::string> deliverable_documents;
    std::map<std::string, std::string> document_versions;

    std::string package_directory;
    std::string transmittal_letter_path;
    std::string compliance_statement_path;
    std::string checklist_path;

    std::vector<AuthorityFinding> findings;
    std::vector<AuthorityCorrespondence> correspondence;
    std::vector<AuthorityMeeting> meetings;

    std::string der_representative;  // DER if applicable
    std::string project_manager;
    std::string technical_lead;
};

/**
 * @brief DER Review Package
 */
struct DERReviewPackage {
    std::string package_id;
    std::string der_name;
    std::string der_authorization_number;

    std::string review_scope;
    std::vector<std::string> review_items;
    std::vector<std::string> review_checklists;

    std::chrono::system_clock::time_point review_date;
    std::string review_location;

    std::map<std::string, std::string> findings;
    std::map<std::string, std::string> approvals;

    std::string review_report_path;
    std::string der_statement_path;
};

/**
 * @brief Authority-specific requirements
 */
struct AuthorityRequirements {
    CertificationAuthority authority;
    std::string authority_name;
    std::string regulatory_basis;  // 14 CFR Part 25, CS-25, etc.

    std::vector<std::string> required_documents;
    std::vector<std::string> required_formats;
    std::map<std::string, std::string> specific_requirements;

    std::string submission_process;
    std::string contact_information;
    std::vector<std::string> applicable_advisories;
};

/**
 * @brief Certification Authority Liaison Manager
 *
 * Central system for managing all interactions with certification authorities
 * including submission package generation, correspondence, findings, and approvals.
 */
class CertificationAuthorityLiaison {
public:
    CertificationAuthorityLiaison();
    ~CertificationAuthorityLiaison();

    /**
     * @brief Initialize with certification components
     * @param package_gen Certification package generator
     * @param report_builder Automated report builder
     * @param evidence_db Evidence database
     * @param readiness_validator Release readiness validator
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<CertificationPackageGenerator> package_gen,
        std::shared_ptr<AutomatedCertificationReportBuilder> report_builder,
        std::shared_ptr<CertificationEvidenceDatabase> evidence_db,
        std::shared_ptr<ReleaseReadinessValidator> readiness_validator);

    // Submission Package Management

    /**
     * @brief Create new submission package
     * @param authority Certification authority
     * @param type Submission type
     * @param config Package configuration
     * @return Package ID
     */
    std::string createSubmissionPackage(
        CertificationAuthority authority,
        SubmissionType type,
        const CertificationPackageConfig& config);

    /**
     * @brief Generate formal submission package
     * @param package_id Package identifier
     * @param output_dir Output directory
     * @return true if successful
     */
    bool generateSubmissionPackage(
        const std::string& package_id,
        const std::string& output_dir);

    /**
     * @brief Generate transmittal letter
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateTransmittalLetter(
        const std::string& package_id,
        const std::string& output_file);

    /**
     * @brief Generate compliance statement
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateComplianceStatement(
        const std::string& package_id,
        const std::string& output_file);

    /**
     * @brief Generate authority-specific checklist
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateAuthorityChecklist(
        const std::string& package_id,
        const std::string& output_file);

    /**
     * @brief Validate submission package completeness
     * @param package_id Package identifier
     * @return Validation issues (empty if complete)
     */
    std::vector<std::string> validateSubmissionPackage(
        const std::string& package_id);

    /**
     * @brief Update submission status
     * @param package_id Package identifier
     * @param new_status New status
     * @param notes Status update notes
     * @return Status code
     */
    StatusCode updateSubmissionStatus(
        const std::string& package_id,
        SubmissionStatus new_status,
        const std::string& notes);

    // Finding Management

    /**
     * @brief Record authority finding
     * @param finding Finding record
     * @return Finding ID
     */
    std::string recordFinding(const AuthorityFinding& finding);

    /**
     * @brief Update finding status
     * @param finding_id Finding identifier
     * @param new_status New status
     * @param notes Update notes
     * @return Status code
     */
    StatusCode updateFindingStatus(
        const std::string& finding_id,
        FindingStatus new_status,
        const std::string& notes);

    /**
     * @brief Generate finding response document
     * @param finding_id Finding identifier
     * @param response_summary Response summary
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateFindingResponse(
        const std::string& finding_id,
        const std::string& response_summary,
        const std::string& output_file);

    /**
     * @brief Generate findings summary report
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateFindingsSummaryReport(
        const std::string& package_id,
        const std::string& output_file);

    /**
     * @brief Get open findings
     * @param package_id Package identifier
     * @return List of open findings
     */
    std::vector<AuthorityFinding> getOpenFindings(
        const std::string& package_id) const;

    /**
     * @brief Get overdue findings
     * @param package_id Package identifier
     * @return List of overdue findings
     */
    std::vector<AuthorityFinding> getOverdueFindings(
        const std::string& package_id) const;

    // Correspondence Management

    /**
     * @brief Record correspondence with authority
     * @param correspondence Correspondence record
     * @return Correspondence ID
     */
    std::string recordCorrespondence(
        const AuthorityCorrespondence& correspondence);

    /**
     * @brief Generate correspondence log
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateCorrespondenceLog(
        const std::string& package_id,
        const std::string& output_file);

    /**
     * @brief Get correspondence history
     * @param package_id Package identifier
     * @return List of correspondence records
     */
    std::vector<AuthorityCorrespondence> getCorrespondenceHistory(
        const std::string& package_id) const;

    // Meeting Management

    /**
     * @brief Record authority meeting
     * @param meeting Meeting record
     * @return Meeting ID
     */
    std::string recordMeeting(const AuthorityMeeting& meeting);

    /**
     * @brief Generate meeting minutes template
     * @param meeting_id Meeting identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateMeetingMinutesTemplate(
        const std::string& meeting_id,
        const std::string& output_file);

    /**
     * @brief Generate meeting action items tracker
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateMeetingActionItemsTracker(
        const std::string& package_id,
        const std::string& output_file);

    // DER Review Package

    /**
     * @brief Generate DER review package
     * @param package_id Submission package identifier
     * @param der_info DER information
     * @param output_dir Output directory
     * @return DER package ID
     */
    std::string generateDERReviewPackage(
        const std::string& package_id,
        const DERReviewPackage& der_info,
        const std::string& output_dir);

    /**
     * @brief Generate DER checklist
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateDERChecklist(
        const std::string& package_id,
        const std::string& output_file);

    /**
     * @brief Generate DER statement of compliance
     * @param der_package DER review package
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateDERStatement(
        const DERReviewPackage& der_package,
        const std::string& output_file);

    // Authority-Specific Formatting

    /**
     * @brief Format package for FAA submission
     * @param package_id Package identifier
     * @param output_dir Output directory
     * @return true if successful
     */
    bool formatForFAASubmission(
        const std::string& package_id,
        const std::string& output_dir);

    /**
     * @brief Format package for EASA submission
     * @param package_id Package identifier
     * @param output_dir Output directory
     * @return true if successful
     */
    bool formatForEASASubmission(
        const std::string& package_id,
        const std::string& output_dir);

    /**
     * @brief Get authority-specific requirements
     * @param authority Certification authority
     * @return Authority requirements
     */
    AuthorityRequirements getAuthorityRequirements(
        CertificationAuthority authority) const;

    // Reporting and Status

    /**
     * @brief Generate submission status report
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateSubmissionStatusReport(
        const std::string& package_id,
        const std::string& output_file);

    /**
     * @brief Generate certification timeline
     * @param package_id Package identifier
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateCertificationTimeline(
        const std::string& package_id,
        const std::string& output_file);

    /**
     * @brief Generate authority liaison summary
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateLiaisonSummary(const std::string& output_file);

    /**
     * @brief Get submission package
     * @param package_id Package identifier
     * @return Submission package
     */
    SubmissionPackage getSubmissionPackage(
        const std::string& package_id) const;

    /**
     * @brief Get all submission packages
     * @return List of submission packages
     */
    std::vector<SubmissionPackage> getAllSubmissionPackages() const;

    /**
     * @brief Export liaison data
     * @param export_dir Export directory
     * @return List of exported files
     */
    std::vector<std::string> exportLiaisonData(
        const std::string& export_dir);

private:
    // Component integrations
    std::shared_ptr<CertificationPackageGenerator> package_gen_;
    std::shared_ptr<AutomatedCertificationReportBuilder> report_builder_;
    std::shared_ptr<CertificationEvidenceDatabase> evidence_db_;
    std::shared_ptr<ReleaseReadinessValidator> readiness_validator_;

    // Submission data
    std::map<std::string, SubmissionPackage> submissions_;
    std::map<std::string, AuthorityFinding> findings_;
    std::map<std::string, AuthorityCorrespondence> correspondence_;
    std::map<std::string, AuthorityMeeting> meetings_;
    std::map<std::string, DERReviewPackage> der_packages_;

    // Authority-specific configurations
    std::map<CertificationAuthority, AuthorityRequirements> authority_requirements_;

    // Helper methods - Package Generation
    std::string generatePackageID();
    bool createPackageStructure(const std::string& package_id, const std::string& output_dir);
    bool copyDeliverablesForAuthority(const std::string& package_id, const std::string& output_dir);
    bool generatePackageIndex(const std::string& package_id, const std::string& output_file);

    // Helper methods - Document Generation
    std::string formatTransmittalLetter(const SubmissionPackage& package);
    std::string formatComplianceStatement(const SubmissionPackage& package);
    std::string formatFindingResponse(const AuthorityFinding& finding);
    std::string formatMeetingMinutes(const AuthorityMeeting& meeting);
    std::string formatDERStatement(const DERReviewPackage& der_package);

    // Helper methods - Authority-Specific
    std::string getFAADocumentFormat(const std::string& doc_type);
    std::string getEASADocumentFormat(const std::string& doc_type);
    std::vector<std::string> getFAARequiredDocuments(SubmissionType type);
    std::vector<std::string> getEASARequiredDocuments(SubmissionType type);

    // Helper methods - Validation
    bool validateFAASubmission(const std::string& package_id);
    bool validateEASASubmission(const std::string& package_id);
    std::vector<std::string> checkAuthoritySpecificRequirements(
        const std::string& package_id,
        CertificationAuthority authority);

    // Helper methods - Reporting
    std::string generateHTMLReport(const std::string& title, const std::string& content);
    std::string formatAuthorityName(CertificationAuthority authority) const;
    std::string formatSubmissionType(SubmissionType type) const;
    std::string formatSubmissionStatus(SubmissionStatus status) const;
    std::string formatFindingSeverity(FindingSeverity severity) const;
    std::string formatFindingStatus(FindingStatus status) const;

    // Initialization
    void initializeAuthorityRequirements();
    void loadAuthorityTemplates();
};

/**
 * @brief Authority-specific submission formatter
 */
class AuthoritySubmissionFormatter {
public:
    /**
     * @brief Format submission for specific authority
     * @param package Submission package
     * @param authority Target authority
     * @param output_dir Output directory
     * @return true if successful
     */
    static bool formatSubmission(
        const SubmissionPackage& package,
        CertificationAuthority authority,
        const std::string& output_dir);

    /**
     * @brief Generate authority-specific cover letter
     * @param package Submission package
     * @param authority Target authority
     * @return Cover letter content
     */
    static std::string generateCoverLetter(
        const SubmissionPackage& package,
        CertificationAuthority authority);

    /**
     * @brief Generate authority-specific document index
     * @param package Submission package
     * @param authority Target authority
     * @return Document index content
     */
    static std::string generateDocumentIndex(
        const SubmissionPackage& package,
        CertificationAuthority authority);
};

/**
 * @brief Finding response generator
 */
class FindingResponseGenerator {
public:
    /**
     * @brief Generate formal finding response
     * @param finding Finding record
     * @param response Response details
     * @param evidence Supporting evidence
     * @return Response document content
     */
    static std::string generateResponse(
        const AuthorityFinding& finding,
        const std::string& response,
        const std::vector<std::string>& evidence);

    /**
     * @brief Generate finding closure request
     * @param finding Finding record
     * @return Closure request content
     */
    static std::string generateClosureRequest(
        const AuthorityFinding& finding);
};

/**
 * @brief Compliance statement generator
 */
class ComplianceStatementGenerator {
public:
    /**
     * @brief Generate compliance statement
     * @param package Submission package
     * @param regulatory_basis Regulatory basis (e.g., 14 CFR 25.1329)
     * @return Compliance statement content
     */
    static std::string generateStatement(
        const SubmissionPackage& package,
        const std::string& regulatory_basis);

    /**
     * @brief Generate means of compliance document
     * @param package Submission package
     * @return MOC document content
     */
    static std::string generateMeansOfCompliance(
        const SubmissionPackage& package);
};

} // namespace certification
} // namespace ap

#endif // CERTIFICATION_AUTHORITY_LIAISON_H
