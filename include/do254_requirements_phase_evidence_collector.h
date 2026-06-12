#ifndef DO254_REQUIREMENTS_PHASE_EVIDENCE_COLLECTOR_H
#define DO254_REQUIREMENTS_PHASE_EVIDENCE_COLLECTOR_H

/**
 * @file do254_requirements_phase_evidence_collector.h
 * @brief DO-254 Requirements Phase Evidence Collection for CR-HW-02 Compliance
 *
 * This component implements evidence collection for the hardware requirements phase
 * of DO-254 certification. It captures PHAC documents, hardware requirements,
 * system to hardware requirements traceability, and requirements validation evidence.
 *
 * Requirements Addressed:
 * - CR-HW-01: Custom hardware boards shall align with DO-254 guidelines for Level A/B
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance
 * - CR-DEL-01: Requirements Traceability Matrix showing coverage
 *
 * Evidence Types Collected:
 * - PHAC (Plan for Hardware Aspects of Certification)
 * - HRD (Hardware Requirements Document)
 * - HRDS (Hardware Requirements Design Standards)
 * - System to Hardware Requirements Traceability Matrix
 * - Requirements Review Records
 * - Requirements Validation Evidence
 *
 * Reference Standards:
 * - DO-254 Section 5.1: Hardware Planning Process
 * - DO-254 Section 5.2: Hardware Requirements Process
 * - DO-254 Appendix B: Hardware Planning Process Data Items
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
 * @brief Hardware requirement type classification per DO-254
 */
enum class HardwareRequirementType {
    FUNCTIONAL,             // Functional requirements
    PERFORMANCE,            // Performance requirements
    TIMING,                 // Timing requirements
    INTERFACE,              // Interface requirements
    SAFETY,                 // Safety requirements
    ENVIRONMENTAL,          // Environmental requirements
    TESTABILITY,            // Testability requirements
    RELIABILITY,            // Reliability requirements
    DERIVED                 // Derived requirements (not traced to system)
};

/**
 * @brief Requirement validation status
 */
enum class RequirementValidationStatus {
    NOT_VALIDATED,          // Not yet validated
    VALIDATED,              // Successfully validated
    VALIDATION_FAILED,      // Validation failed
    VALIDATION_IN_PROGRESS, // Validation in progress
    VALIDATION_DEFERRED,    // Validation deferred
    NOT_APPLICABLE          // Validation not applicable
};

/**
 * @brief Hardware requirement record
 */
struct HardwareRequirementRecord {
    std::string requirement_id;
    std::string requirement_text;
    HardwareRequirementType requirement_type;
    HardwareDAL dal_level;

    // Source traceability (CR-HW-02)
    std::string source_system_requirement_id;
    std::string source_document;
    std::string source_section;
    std::string traceability_rationale;

    // Derived requirement handling
    bool is_derived;
    std::string derivation_rationale;
    std::string safety_impact_assessment;

    // Requirement attributes
    std::string priority;
    std::string verification_method;
    std::string acceptance_criteria;
    std::vector<std::string> associated_tests;

    // Validation status
    RequirementValidationStatus validation_status;
    std::string validation_evidence_id;
    std::chrono::system_clock::time_point validation_date;
    std::string validated_by;

    // Review information
    bool reviewed;
    std::string reviewer;
    std::chrono::system_clock::time_point review_date;
    std::string review_comments;

    // Metadata
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point modified_date;
    std::string version;
    std::string status;
};

/**
 * @brief System to hardware requirement traceability link
 */
struct SystemToHardwareTraceabilityLink {
    std::string link_id;
    std::string system_requirement_id;
    std::string system_requirement_text;
    std::string hardware_requirement_id;
    std::string hardware_requirement_text;

    // Traceability attributes
    std::string traceability_type;
    std::string allocation_rationale;
    bool bidirectional_verified;

    // Coverage tracking
    bool hardware_req_verified;
    std::vector<std::string> verification_evidence_ids;

    // Review
    bool reviewed;
    std::string reviewer;
    std::chrono::system_clock::time_point review_date;
};

/**
 * @brief PHAC (Plan for Hardware Aspects of Certification) document record
 */
struct PHACDocumentRecord {
    std::string document_id;
    std::string document_title;
    std::string version;
    std::chrono::system_clock::time_point date;
    std::string author;
    std::string approver;
    std::chrono::system_clock::time_point approval_date;

    // PHAC content sections per DO-254
    std::string system_overview;
    std::string certification_basis;
    std::string hardware_overview;
    HardwareDAL assigned_dal;
    std::string hardware_design_lifecycle;
    std::string hardware_design_environment;
    std::string hardware_verification_approach;
    std::string hardware_configuration_management;
    std::string hardware_process_assurance;
    std::string hardware_certification_liaison;

    // Document status
    std::string status;
    bool approved;
    std::string file_path;
    std::string file_hash;
};

/**
 * @brief HRD (Hardware Requirements Document) record
 */
struct HRDDocumentRecord {
    std::string document_id;
    std::string document_title;
    std::string version;
    std::chrono::system_clock::time_point date;
    std::string author;
    std::string checker;
    std::string approver;

    // Associated component
    std::string component_id;
    HardwareDAL dal_level;

    // Requirements contained
    std::vector<std::string> requirement_ids;
    int total_requirements;
    int functional_requirements;
    int safety_requirements;
    int derived_requirements;

    // Traceability completeness
    double system_traceability_percent;
    int untraceable_requirements;

    // Document status
    std::string status;
    bool approved;
    std::chrono::system_clock::time_point approval_date;
    std::string file_path;
    std::string file_hash;
};

/**
 * @brief Requirements review record
 */
struct RequirementsReviewRecord {
    std::string review_id;
    std::string review_type;
    std::chrono::system_clock::time_point review_date;
    std::string review_lead;
    std::vector<std::string> reviewers;

    // Review scope
    std::string document_id;
    std::vector<std::string> requirement_ids_reviewed;

    // Review results
    std::string overall_disposition;
    int total_findings;
    int critical_findings;
    int major_findings;
    int minor_findings;
    std::vector<std::string> finding_descriptions;

    // Review checklist results
    struct ChecklistItem {
        std::string item_id;
        std::string description;
        bool passed;
        std::string comments;
    };
    std::vector<ChecklistItem> checklist_results;

    // Action items
    struct ActionItem {
        std::string action_id;
        std::string description;
        std::string assignee;
        std::chrono::system_clock::time_point due_date;
        std::string status;
    };
    std::vector<ActionItem> action_items;

    // Evidence
    std::string minutes_file_path;
    std::string evidence_file_id;
};

/**
 * @brief Requirements phase evidence summary
 */
struct RequirementsPhaseEvidenceSummary {
    std::string component_id;
    HardwareDAL dal_level;

    // PHAC status
    bool phac_approved;
    std::string phac_document_id;
    std::string phac_version;

    // HRD status
    bool hrd_approved;
    std::string hrd_document_id;
    std::string hrd_version;

    // Requirements statistics
    int total_requirements;
    int validated_requirements;
    int derived_requirements;
    int safety_critical_requirements;

    // Traceability statistics (CR-HW-02)
    int total_traceability_links;
    int verified_traceability_links;
    double traceability_coverage_percent;
    std::vector<std::string> untraceable_requirements;

    // Review status
    int total_reviews_required;
    int reviews_completed;
    int open_findings;
    int open_action_items;

    // Evidence completeness
    int total_evidence_files;
    int approved_evidence_files;
    std::vector<std::string> missing_evidence;

    // Compliance status
    bool meets_dal_requirements;
    bool phase_complete;
    std::vector<std::string> compliance_gaps;

    std::chrono::system_clock::time_point last_update;
};

/**
 * @brief Requirements phase evidence collector configuration
 */
struct RequirementsPhaseCollectorConfig {
    std::string output_directory;
    std::string evidence_archive_directory;

    HardwareDAL minimum_dal;
    bool enforce_dal_requirements;
    bool require_bidirectional_traceability;
    bool require_derived_requirement_rationale;
    bool require_safety_impact_assessment;

    size_t minimum_reviews_per_hrd;
    size_t minimum_reviewers_per_review;

    bool generate_html_reports;
    bool generate_json_summaries;
    bool generate_traceability_matrix;
};

/**
 * @brief DO-254 Requirements Phase Evidence Collector
 *
 * Collects and manages evidence for the hardware requirements phase of DO-254
 * certification. Implements bidirectional traceability from system requirements
 * to hardware requirements per CR-HW-02.
 */
class RequirementsPhaseEvidenceCollector {
public:
    RequirementsPhaseEvidenceCollector();
    ~RequirementsPhaseEvidenceCollector();

    /**
     * @brief Initialize the requirements phase evidence collector
     * @param config Collector configuration
     * @param evidence_aggregator Optional evidence aggregator for integration
     * @return Status code
     */
    StatusCode initialize(
        const RequirementsPhaseCollectorConfig& config,
        std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator = nullptr);

    /**
     * @brief Shutdown the collector
     * @return Status code
     */
    StatusCode shutdown();

    // =========================================================================
    // PHAC Document Management
    // =========================================================================

    /**
     * @brief Register PHAC document
     * @param phac PHAC document record
     * @return Status code
     */
    StatusCode registerPHACDocument(const PHACDocumentRecord& phac);

    /**
     * @brief Update PHAC document status
     * @param document_id Document ID
     * @param approved Approval status
     * @param approver Approver name
     * @return Status code
     */
    StatusCode updatePHACStatus(
        const std::string& document_id,
        bool approved,
        const std::string& approver);

    /**
     * @brief Get PHAC document by ID
     * @param document_id Document ID
     * @return PHAC record if found
     */
    std::optional<PHACDocumentRecord> getPHACDocument(const std::string& document_id) const;

    /**
     * @brief Collect PHAC document as evidence
     * @param document_id Document ID
     * @param file_path File path to PHAC document
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectPHACEvidence(
        const std::string& document_id,
        const std::string& file_path,
        const std::string& collected_by);

    // =========================================================================
    // HRD Document Management
    // =========================================================================

    /**
     * @brief Register HRD document
     * @param hrd HRD document record
     * @return Status code
     */
    StatusCode registerHRDDocument(const HRDDocumentRecord& hrd);

    /**
     * @brief Update HRD document status
     * @param document_id Document ID
     * @param approved Approval status
     * @param approver Approver name
     * @return Status code
     */
    StatusCode updateHRDStatus(
        const std::string& document_id,
        bool approved,
        const std::string& approver);

    /**
     * @brief Get HRD document by ID
     * @param document_id Document ID
     * @return HRD record if found
     */
    std::optional<HRDDocumentRecord> getHRDDocument(const std::string& document_id) const;

    /**
     * @brief Collect HRD document as evidence
     * @param document_id Document ID
     * @param file_path File path to HRD document
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectHRDEvidence(
        const std::string& document_id,
        const std::string& file_path,
        const std::string& collected_by);

    // =========================================================================
    // Hardware Requirements Management
    // =========================================================================

    /**
     * @brief Register hardware requirement
     * @param requirement Hardware requirement record
     * @return Status code
     */
    StatusCode registerHardwareRequirement(const HardwareRequirementRecord& requirement);

    /**
     * @brief Update requirement validation status
     * @param requirement_id Requirement ID
     * @param status Validation status
     * @param evidence_id Evidence file ID
     * @param validated_by Validator name
     * @return Status code
     */
    StatusCode updateRequirementValidation(
        const std::string& requirement_id,
        RequirementValidationStatus status,
        const std::string& evidence_id,
        const std::string& validated_by);

    /**
     * @brief Get hardware requirement by ID
     * @param requirement_id Requirement ID
     * @return Requirement record if found
     */
    std::optional<HardwareRequirementRecord> getHardwareRequirement(
        const std::string& requirement_id) const;

    /**
     * @brief Get all hardware requirements for component
     * @param component_id Component ID
     * @return List of requirement records
     */
    std::vector<HardwareRequirementRecord> getRequirementsForComponent(
        const std::string& component_id) const;

    /**
     * @brief Get derived requirements requiring safety assessment
     * @return List of derived requirement IDs
     */
    std::vector<std::string> getDerivedRequirementsRequiringAssessment() const;

    // =========================================================================
    // System to Hardware Traceability (CR-HW-02)
    // =========================================================================

    /**
     * @brief Register traceability link between system and hardware requirement
     * @param link Traceability link record
     * @return Status code
     */
    StatusCode registerTraceabilityLink(const SystemToHardwareTraceabilityLink& link);

    /**
     * @brief Verify bidirectional traceability for requirement
     * @param hardware_requirement_id Hardware requirement ID
     * @return True if bidirectional traceability verified
     */
    bool verifyBidirectionalTraceability(const std::string& hardware_requirement_id);

    /**
     * @brief Get all traceability links for hardware requirement
     * @param hardware_requirement_id Hardware requirement ID
     * @return List of traceability links
     */
    std::vector<SystemToHardwareTraceabilityLink> getTraceabilityLinksForRequirement(
        const std::string& hardware_requirement_id) const;

    /**
     * @brief Get untraceable hardware requirements
     * @return List of requirement IDs with no system requirement traceability
     */
    std::vector<std::string> getUntraceableRequirements() const;

    /**
     * @brief Calculate traceability coverage percentage
     * @param component_id Component ID
     * @return Traceability coverage percentage
     */
    double calculateTraceabilityCoverage(const std::string& component_id) const;

    // =========================================================================
    // Requirements Review Management
    // =========================================================================

    /**
     * @brief Record requirements review
     * @param review Review record
     * @return Status code
     */
    StatusCode recordRequirementsReview(const RequirementsReviewRecord& review);

    /**
     * @brief Update review action item status
     * @param review_id Review ID
     * @param action_id Action item ID
     * @param status New status
     * @return Status code
     */
    StatusCode updateReviewActionItem(
        const std::string& review_id,
        const std::string& action_id,
        const std::string& status);

    /**
     * @brief Get review records for document
     * @param document_id Document ID
     * @return List of review records
     */
    std::vector<RequirementsReviewRecord> getReviewsForDocument(
        const std::string& document_id) const;

    /**
     * @brief Get open action items from reviews
     * @param component_id Component ID
     * @return List of open action items
     */
    std::vector<RequirementsReviewRecord::ActionItem> getOpenActionItems(
        const std::string& component_id) const;

    // =========================================================================
    // Evidence Generation and Reporting
    // =========================================================================

    /**
     * @brief Generate requirements phase evidence summary
     * @param component_id Component ID
     * @return Evidence summary
     */
    RequirementsPhaseEvidenceSummary generateEvidenceSummary(
        const std::string& component_id);

    /**
     * @brief Generate system to hardware traceability matrix
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateTraceabilityMatrix(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Generate requirements phase HTML report
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateHTMLReport(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Generate requirements phase JSON summary
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateJSONSummary(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Export all requirements phase evidence for component
     * @param component_id Component ID
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode exportRequirementsPhaseEvidence(
        const std::string& component_id,
        const std::string& output_directory);

    // =========================================================================
    // Compliance Validation
    // =========================================================================

    /**
     * @brief Validate requirements phase compliance for DAL
     * @param component_id Component ID
     * @param dal Required DAL level
     * @return List of compliance gaps
     */
    std::vector<std::string> validateDALCompliance(
        const std::string& component_id,
        HardwareDAL dal);

    /**
     * @brief Check if requirements phase is complete
     * @param component_id Component ID
     * @return True if phase complete
     */
    bool isRequirementsPhaseComplete(const std::string& component_id);

    /**
     * @brief Get requirements phase completion percentage
     * @param component_id Component ID
     * @return Completion percentage
     */
    double getPhaseCompletionPercent(const std::string& component_id) const;

    // =========================================================================
    // Statistics
    // =========================================================================

    /**
     * @brief Get requirements statistics for component
     * @param component_id Component ID
     * @return Map of statistic name to value
     */
    std::map<std::string, double> getRequirementsStatistics(
        const std::string& component_id) const;

    /**
     * @brief Get overall evidence statistics
     * @return Map of statistic name to value
     */
    std::map<std::string, double> getOverallStatistics() const;

private:
    bool initialized_;
    RequirementsPhaseCollectorConfig config_;
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator_;

    mutable std::mutex data_mutex_;

    // Document storage
    std::map<std::string, PHACDocumentRecord> phac_documents_;
    std::map<std::string, HRDDocumentRecord> hrd_documents_;

    // Requirements storage
    std::map<std::string, HardwareRequirementRecord> hardware_requirements_;
    std::map<std::string, std::vector<std::string>> component_requirements_;

    // Traceability storage
    std::map<std::string, SystemToHardwareTraceabilityLink> traceability_links_;
    std::map<std::string, std::vector<std::string>> requirement_to_links_;

    // Review storage
    std::map<std::string, RequirementsReviewRecord> review_records_;
    std::map<std::string, std::vector<std::string>> document_reviews_;

    // Evidence tracking
    std::set<std::string> collected_evidence_ids_;

    // Internal helper methods
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string calculateFileHash(const std::string& file_path) const;
    std::string dalToString(HardwareDAL dal) const;
    std::string requirementTypeToString(HardwareRequirementType type) const;
    std::string validationStatusToString(RequirementValidationStatus status) const;

    // Report generation helpers
    std::string generateHTMLReportContent(const std::string& component_id) const;
    std::string generateJSONContent(const std::string& component_id) const;
    std::string generateTraceabilityMatrixHTML(const std::string& component_id) const;

    // Validation helpers
    bool validatePHACCompleteness(const PHACDocumentRecord& phac, HardwareDAL dal) const;
    bool validateHRDCompleteness(const HRDDocumentRecord& hrd, HardwareDAL dal) const;
    bool validateRequirementCompleteness(const HardwareRequirementRecord& req, HardwareDAL dal) const;

    // File operations
    StatusCode createDirectory(const std::string& path) const;
    StatusCode writeToFile(const std::string& content, const std::string& path) const;
};

/**
 * @brief Factory for creating requirements phase evidence collectors
 */
class RequirementsPhaseEvidenceCollectorFactory {
public:
    /**
     * @brief Create collector for DAL A certification
     * @param output_directory Output directory
     * @return Configured collector
     */
    static std::unique_ptr<RequirementsPhaseEvidenceCollector> createDALACollector(
        const std::string& output_directory);

    /**
     * @brief Create collector for DAL B certification
     * @param output_directory Output directory
     * @return Configured collector
     */
    static std::unique_ptr<RequirementsPhaseEvidenceCollector> createDALBCollector(
        const std::string& output_directory);

    /**
     * @brief Create integrated collector with evidence aggregator
     * @param output_directory Output directory
     * @param evidence_aggregator Evidence aggregator
     * @return Configured collector
     */
    static std::unique_ptr<RequirementsPhaseEvidenceCollector> createIntegratedCollector(
        const std::string& output_directory,
        std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator);
};

} // namespace evidence
} // namespace hardware
} // namespace ap

#endif // DO254_REQUIREMENTS_PHASE_EVIDENCE_COLLECTOR_H
