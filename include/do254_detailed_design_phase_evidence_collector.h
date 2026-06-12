#ifndef DO254_DETAILED_DESIGN_PHASE_EVIDENCE_COLLECTOR_H
#define DO254_DETAILED_DESIGN_PHASE_EVIDENCE_COLLECTOR_H

/**
 * @file do254_detailed_design_phase_evidence_collector.h
 * @brief DO-254 Detailed Design Phase Evidence Collection for CR-HW-01/CR-HW-03 Compliance
 *
 * This component implements evidence collection for the hardware detailed design phase
 * of DO-254 certification. It captures conceptual design documents, detailed design
 * specifications, HDL code artifacts, design review records, and design verification evidence.
 *
 * Requirements Addressed:
 * - CR-HW-01: Custom hardware boards shall align with DO-254 guidelines for Level A/B
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance
 * - CR-DEL-02: Structural Coverage Analysis Report
 *
 * Evidence Types Collected:
 * - Conceptual Design Documents (HAS: Hardware Architecture Specification)
 * - Detailed Design Documents (HDD: Hardware Detailed Design)
 * - HDL Source Code (VHDL, Verilog, SystemVerilog)
 * - Constraint Files (SDC, XDC timing constraints)
 * - Design Review Records
 * - Design Verification Reports
 * - Design to Requirements Traceability
 *
 * Reference Standards:
 * - DO-254 Section 5.3: Hardware Design Process
 * - DO-254 Section 5.3.1: Conceptual Design
 * - DO-254 Section 5.3.2: Detailed Design
 * - DO-254 Appendix B: Hardware Design Process Data Items
 */

#include "ap_types.h"
#include "hardware_compliance_tracker.h"
#include "hardware_evidence_aggregator.h"
#include "hardware_design_artifacts_generator.h"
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
 * @brief Design document type classification per DO-254
 */
enum class DesignDocumentType {
    HARDWARE_ARCHITECTURE_SPEC,    // HAS: Top level hardware architecture
    HARDWARE_DETAILED_DESIGN,      // HDD: Detailed design specification
    INTERFACE_SPECIFICATION,       // ICD: Interface control document
    HDL_SOURCE_CODE,               // VHDL/Verilog source files
    TIMING_CONSTRAINTS,            // SDC/XDC constraint files
    SCHEMATIC_DESIGN,              // Schematic capture files
    PCB_LAYOUT_DESIGN,             // PCB layout files
    SIMULATION_MODEL,              // Simulation and testbench files
    SYNTHESIS_REPORT,              // Synthesis tool reports
    IMPLEMENTATION_REPORT          // Implementation/P&R reports
};

/**
 * @brief Design review type classification
 */
enum class DesignReviewType {
    CONCEPTUAL_DESIGN_REVIEW,      // CDR: Review of conceptual design
    PRELIMINARY_DESIGN_REVIEW,     // PDR: Preliminary design review
    CRITICAL_DESIGN_REVIEW,        // Critical design review
    HARDWARE_DESIGN_REVIEW,        // HDR: DO-254 hardware design review
    PEER_REVIEW,                   // Informal peer review
    FINAL_DESIGN_REVIEW            // FDR: Final design review
};

/**
 * @brief Design element traceability status
 */
enum class DesignTraceabilityStatus {
    FULLY_TRACED,           // All design elements traced to requirements
    PARTIALLY_TRACED,       // Some design elements traced
    NOT_TRACED,             // No traceability established
    TRACEABILITY_PENDING    // Traceability under review
};

/**
 * @brief HDL code artifact record
 */
struct HDLCodeArtifact {
    std::string artifact_id;
    std::string file_path;
    std::string file_name;
    std::string module_name;
    HDLLanguage language;
    std::string version;
    std::string file_hash;
    size_t file_size_bytes;
    size_t lines_of_code;
    size_t comment_lines;

    // Traceability to requirements
    std::vector<std::string> traced_requirements;
    DesignTraceabilityStatus traceability_status;

    // Design hierarchy
    std::string parent_module;
    std::vector<std::string> child_modules;
    std::vector<std::string> instantiated_components;

    // Port information
    int input_port_count;
    int output_port_count;
    int inout_port_count;
    int internal_signal_count;
    int process_count;

    // Review status
    bool peer_reviewed;
    std::string reviewer;
    std::chrono::system_clock::time_point review_date;
    std::string review_comments;

    // Synthesis status
    bool synthesizable;
    std::string target_device;
    std::string synthesis_tool;

    // Metadata
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point modified_date;
    std::string author;
    HardwareDAL dal_level;
};

/**
 * @brief Hardware architecture specification record
 */
struct HardwareArchitectureSpec {
    std::string document_id;
    std::string document_title;
    std::string version;
    std::chrono::system_clock::time_point date;
    std::string author;
    std::string approver;
    std::chrono::system_clock::time_point approval_date;

    // Component identification
    std::string component_id;
    HardwareDAL dal_level;

    // Architecture content
    std::string system_context;
    std::string hardware_overview;
    std::vector<std::string> functional_blocks;
    std::vector<std::string> interfaces;
    std::string timing_architecture;
    std::string power_architecture;
    std::string safety_architecture;

    // Traceability
    std::vector<std::string> traced_requirements;
    double requirements_coverage_percent;

    // Document status
    std::string status;
    bool approved;
    std::string file_path;
    std::string file_hash;
};

/**
 * @brief Hardware detailed design document record
 */
struct HardwareDetailedDesign {
    std::string document_id;
    std::string document_title;
    std::string version;
    std::chrono::system_clock::time_point date;
    std::string author;
    std::string checker;
    std::string approver;

    // Component identification
    std::string component_id;
    std::string architecture_spec_id;
    HardwareDAL dal_level;

    // Design content
    struct DesignModule {
        std::string module_name;
        std::string description;
        std::string functionality;
        std::vector<std::string> interfaces;
        std::vector<std::string> traced_requirements;
    };
    std::vector<DesignModule> modules;

    // Timing information
    struct TimingSpecification {
        std::string signal_name;
        std::string timing_constraint;
        double min_value;
        double max_value;
        std::string unit;
    };
    std::vector<TimingSpecification> timing_specs;

    // Interface definitions
    struct InterfaceDefinition {
        std::string interface_name;
        std::string interface_type;
        std::string protocol;
        std::vector<std::string> signals;
    };
    std::vector<InterfaceDefinition> interfaces;

    // Traceability
    int total_design_elements;
    int traced_design_elements;
    double design_traceability_percent;
    std::vector<std::string> untraced_elements;

    // Document status
    std::string status;
    bool approved;
    std::chrono::system_clock::time_point approval_date;
    std::string file_path;
    std::string file_hash;
};

/**
 * @brief Design review record
 */
struct DesignReviewRecord {
    std::string review_id;
    DesignReviewType review_type;
    std::chrono::system_clock::time_point review_date;
    std::string review_lead;
    std::vector<std::string> reviewers;

    // Review scope
    std::string design_document_id;
    std::vector<std::string> hdl_artifacts_reviewed;
    std::string review_scope_description;

    // Review criteria (DO-254 objectives)
    struct ReviewCriterion {
        std::string criterion_id;
        std::string description;
        bool met;
        std::string evidence;
        std::string comments;
    };
    std::vector<ReviewCriterion> criteria_results;

    // Review findings
    std::string overall_disposition;
    int total_findings;
    int critical_findings;
    int major_findings;
    int minor_findings;
    std::vector<std::string> finding_descriptions;

    // DO-254 checklist items
    struct DO254ChecklistItem {
        std::string objective_id;
        std::string objective_description;
        bool satisfied;
        std::string evidence_reference;
    };
    std::vector<DO254ChecklistItem> do254_checklist;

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
    std::vector<std::string> supporting_documents;
};

/**
 * @brief Design verification record
 */
struct DesignVerificationRecord {
    std::string verification_id;
    std::string design_document_id;
    std::chrono::system_clock::time_point verification_date;
    std::string verified_by;

    // Verification type
    std::string verification_type;
    std::string verification_method;

    // Verification results
    bool verification_passed;
    std::string verification_status;
    std::vector<std::string> issues_found;

    // Coverage metrics
    double statement_coverage;
    double branch_coverage;
    double condition_coverage;
    double toggle_coverage;
    double fsm_coverage;

    // Evidence
    std::string verification_report_path;
    std::vector<std::string> evidence_file_ids;
};

/**
 * @brief Design phase evidence summary
 */
struct DetailedDesignPhaseEvidenceSummary {
    std::string component_id;
    HardwareDAL dal_level;

    // Architecture specification status
    bool has_approved;
    std::string has_document_id;
    std::string has_version;

    // Detailed design status
    bool hdd_approved;
    std::string hdd_document_id;
    std::string hdd_version;

    // HDL artifacts
    int total_hdl_files;
    int reviewed_hdl_files;
    int synthesized_hdl_files;
    int total_lines_of_code;

    // Traceability statistics
    int total_design_elements;
    int traced_design_elements;
    double design_traceability_percent;
    std::vector<std::string> untraced_elements;

    // Review status
    int total_reviews_required;
    int reviews_completed;
    int open_findings;
    int open_action_items;

    // Verification status
    int total_verifications;
    int passed_verifications;
    double verification_pass_rate;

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
 * @brief Detailed design phase evidence collector configuration
 */
struct DetailedDesignPhaseCollectorConfig {
    std::string output_directory;
    std::string evidence_archive_directory;

    HardwareDAL minimum_dal;
    bool enforce_dal_requirements;
    bool require_design_traceability;
    bool require_hdl_reviews;
    bool require_synthesis_verification;

    size_t minimum_design_reviews;
    size_t minimum_reviewers_per_review;
    double minimum_coverage_percent;

    bool generate_html_reports;
    bool generate_json_summaries;
    bool generate_traceability_matrix;
};

/**
 * @brief DO-254 Detailed Design Phase Evidence Collector
 *
 * Collects and manages evidence for the hardware detailed design phase of DO-254
 * certification. Implements design to requirements traceability and design
 * verification evidence collection per CR-HW-03.
 */
class DetailedDesignPhaseEvidenceCollector {
public:
    DetailedDesignPhaseEvidenceCollector();
    ~DetailedDesignPhaseEvidenceCollector();

    /**
     * @brief Initialize the detailed design phase evidence collector
     * @param config Collector configuration
     * @param evidence_aggregator Optional evidence aggregator for integration
     * @return Status code
     */
    StatusCode initialize(
        const DetailedDesignPhaseCollectorConfig& config,
        std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator = nullptr);

    /**
     * @brief Shutdown the collector
     * @return Status code
     */
    StatusCode shutdown();

    // =========================================================================
    // Architecture Specification Management
    // =========================================================================

    /**
     * @brief Register hardware architecture specification
     * @param has Hardware architecture specification
     * @return Status code
     */
    StatusCode registerArchitectureSpec(const HardwareArchitectureSpec& has);

    /**
     * @brief Update architecture specification status
     * @param document_id Document ID
     * @param approved Approval status
     * @param approver Approver name
     * @return Status code
     */
    StatusCode updateArchitectureSpecStatus(
        const std::string& document_id,
        bool approved,
        const std::string& approver);

    /**
     * @brief Get architecture specification by ID
     * @param document_id Document ID
     * @return Architecture spec if found
     */
    std::optional<HardwareArchitectureSpec> getArchitectureSpec(
        const std::string& document_id) const;

    /**
     * @brief Collect architecture specification as evidence
     * @param document_id Document ID
     * @param file_path File path to document
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectArchitectureSpecEvidence(
        const std::string& document_id,
        const std::string& file_path,
        const std::string& collected_by);

    // =========================================================================
    // Detailed Design Document Management
    // =========================================================================

    /**
     * @brief Register hardware detailed design document
     * @param hdd Hardware detailed design
     * @return Status code
     */
    StatusCode registerDetailedDesign(const HardwareDetailedDesign& hdd);

    /**
     * @brief Update detailed design status
     * @param document_id Document ID
     * @param approved Approval status
     * @param approver Approver name
     * @return Status code
     */
    StatusCode updateDetailedDesignStatus(
        const std::string& document_id,
        bool approved,
        const std::string& approver);

    /**
     * @brief Get detailed design by ID
     * @param document_id Document ID
     * @return Detailed design if found
     */
    std::optional<HardwareDetailedDesign> getDetailedDesign(
        const std::string& document_id) const;

    /**
     * @brief Collect detailed design as evidence
     * @param document_id Document ID
     * @param file_path File path to document
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectDetailedDesignEvidence(
        const std::string& document_id,
        const std::string& file_path,
        const std::string& collected_by);

    // =========================================================================
    // HDL Code Artifact Management
    // =========================================================================

    /**
     * @brief Register HDL code artifact
     * @param artifact HDL code artifact record
     * @return Status code
     */
    StatusCode registerHDLArtifact(const HDLCodeArtifact& artifact);

    /**
     * @brief Update HDL artifact review status
     * @param artifact_id Artifact ID
     * @param reviewed Review status
     * @param reviewer Reviewer name
     * @param comments Review comments
     * @return Status code
     */
    StatusCode updateHDLReviewStatus(
        const std::string& artifact_id,
        bool reviewed,
        const std::string& reviewer,
        const std::string& comments);

    /**
     * @brief Get HDL artifact by ID
     * @param artifact_id Artifact ID
     * @return HDL artifact if found
     */
    std::optional<HDLCodeArtifact> getHDLArtifact(const std::string& artifact_id) const;

    /**
     * @brief Get all HDL artifacts for component
     * @param component_id Component ID
     * @return List of HDL artifacts
     */
    std::vector<HDLCodeArtifact> getHDLArtifactsForComponent(
        const std::string& component_id) const;

    /**
     * @brief Collect HDL code as evidence
     * @param artifact_id Artifact ID
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectHDLEvidence(
        const std::string& artifact_id,
        const std::string& collected_by);

    /**
     * @brief Import HDL files from directory
     * @param directory Directory path
     * @param component_id Component ID
     * @param dal DAL level
     * @return Number of files imported
     */
    int importHDLFilesFromDirectory(
        const std::string& directory,
        const std::string& component_id,
        HardwareDAL dal);

    /**
     * @brief Link HDL artifact to requirement
     * @param artifact_id Artifact ID
     * @param requirement_id Requirement ID
     * @return Status code
     */
    StatusCode linkHDLToRequirement(
        const std::string& artifact_id,
        const std::string& requirement_id);

    // =========================================================================
    // Design Review Management
    // =========================================================================

    /**
     * @brief Record design review
     * @param review Design review record
     * @return Status code
     */
    StatusCode recordDesignReview(const DesignReviewRecord& review);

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
     * @brief Get review records for design document
     * @param document_id Document ID
     * @return List of review records
     */
    std::vector<DesignReviewRecord> getReviewsForDocument(
        const std::string& document_id) const;

    /**
     * @brief Get open action items from reviews
     * @param component_id Component ID
     * @return List of open action items
     */
    std::vector<DesignReviewRecord::ActionItem> getOpenActionItems(
        const std::string& component_id) const;

    // =========================================================================
    // Design Verification Management
    // =========================================================================

    /**
     * @brief Record design verification
     * @param verification Design verification record
     * @return Status code
     */
    StatusCode recordDesignVerification(const DesignVerificationRecord& verification);

    /**
     * @brief Get verifications for design document
     * @param document_id Document ID
     * @return List of verification records
     */
    std::vector<DesignVerificationRecord> getVerificationsForDocument(
        const std::string& document_id) const;

    /**
     * @brief Calculate average coverage metrics
     * @param component_id Component ID
     * @return Map of coverage type to percentage
     */
    std::map<std::string, double> calculateAverageCoverage(
        const std::string& component_id) const;

    // =========================================================================
    // Design Traceability
    // =========================================================================

    /**
     * @brief Calculate design to requirements traceability coverage
     * @param component_id Component ID
     * @return Traceability coverage percentage
     */
    double calculateDesignTraceabilityCoverage(const std::string& component_id) const;

    /**
     * @brief Get untraced design elements
     * @param component_id Component ID
     * @return List of untraced element IDs
     */
    std::vector<std::string> getUntracedDesignElements(
        const std::string& component_id) const;

    /**
     * @brief Verify design element traceability
     * @param element_id Design element ID
     * @return True if properly traced
     */
    bool verifyDesignTraceability(const std::string& element_id) const;

    // =========================================================================
    // Evidence Generation and Reporting
    // =========================================================================

    /**
     * @brief Generate detailed design phase evidence summary
     * @param component_id Component ID
     * @return Evidence summary
     */
    DetailedDesignPhaseEvidenceSummary generateEvidenceSummary(
        const std::string& component_id);

    /**
     * @brief Generate design to requirements traceability matrix
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateDesignTraceabilityMatrix(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Generate detailed design phase HTML report
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateHTMLReport(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Generate detailed design phase JSON summary
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateJSONSummary(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Export all detailed design phase evidence for component
     * @param component_id Component ID
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode exportDetailedDesignPhaseEvidence(
        const std::string& component_id,
        const std::string& output_directory);

    // =========================================================================
    // Compliance Validation
    // =========================================================================

    /**
     * @brief Validate detailed design phase compliance for DAL
     * @param component_id Component ID
     * @param dal Required DAL level
     * @return List of compliance gaps
     */
    std::vector<std::string> validateDALCompliance(
        const std::string& component_id,
        HardwareDAL dal);

    /**
     * @brief Check if detailed design phase is complete
     * @param component_id Component ID
     * @return True if phase complete
     */
    bool isDetailedDesignPhaseComplete(const std::string& component_id);

    /**
     * @brief Get detailed design phase completion percentage
     * @param component_id Component ID
     * @return Completion percentage
     */
    double getPhaseCompletionPercent(const std::string& component_id) const;

    // =========================================================================
    // Statistics
    // =========================================================================

    /**
     * @brief Get design statistics for component
     * @param component_id Component ID
     * @return Map of statistic name to value
     */
    std::map<std::string, double> getDesignStatistics(
        const std::string& component_id) const;

    /**
     * @brief Get overall evidence statistics
     * @return Map of statistic name to value
     */
    std::map<std::string, double> getOverallStatistics() const;

private:
    bool initialized_;
    DetailedDesignPhaseCollectorConfig config_;
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator_;

    mutable std::mutex data_mutex_;

    // Document storage
    std::map<std::string, HardwareArchitectureSpec> architecture_specs_;
    std::map<std::string, HardwareDetailedDesign> detailed_designs_;

    // HDL artifact storage
    std::map<std::string, HDLCodeArtifact> hdl_artifacts_;
    std::map<std::string, std::vector<std::string>> component_hdl_artifacts_;

    // Review storage
    std::map<std::string, DesignReviewRecord> review_records_;
    std::map<std::string, std::vector<std::string>> document_reviews_;

    // Verification storage
    std::map<std::string, DesignVerificationRecord> verification_records_;
    std::map<std::string, std::vector<std::string>> document_verifications_;

    // Traceability tracking
    std::map<std::string, std::vector<std::string>> design_to_requirements_;
    std::map<std::string, std::vector<std::string>> requirement_to_designs_;

    // Evidence tracking
    std::set<std::string> collected_evidence_ids_;

    // Internal helper methods
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string calculateFileHash(const std::string& file_path) const;
    size_t getFileSize(const std::string& file_path) const;
    std::string dalToString(HardwareDAL dal) const;
    std::string documentTypeToString(DesignDocumentType type) const;
    std::string reviewTypeToString(DesignReviewType type) const;
    std::string hdlLanguageToString(HDLLanguage lang) const;

    // HDL analysis helpers
    int countLinesOfCode(const std::string& file_path) const;
    int countCommentLines(const std::string& file_path, HDLLanguage lang) const;
    std::string extractModuleName(const std::string& file_path, HDLLanguage lang) const;
    HDLLanguage detectHDLLanguage(const std::string& file_path) const;

    // Report generation helpers
    std::string generateHTMLReportContent(const std::string& component_id) const;
    std::string generateJSONContent(const std::string& component_id) const;
    std::string generateTraceabilityMatrixHTML(const std::string& component_id) const;

    // Validation helpers
    bool validateArchitectureSpecCompleteness(const HardwareArchitectureSpec& has, HardwareDAL dal) const;
    bool validateDetailedDesignCompleteness(const HardwareDetailedDesign& hdd, HardwareDAL dal) const;
    bool validateHDLArtifactCompleteness(const HDLCodeArtifact& artifact, HardwareDAL dal) const;

    // File operations
    StatusCode createDirectory(const std::string& path) const;
    StatusCode writeToFile(const std::string& content, const std::string& path) const;
};

/**
 * @brief Factory for creating detailed design phase evidence collectors
 */
class DetailedDesignPhaseEvidenceCollectorFactory {
public:
    /**
     * @brief Create collector for DAL A certification
     * @param output_directory Output directory
     * @return Configured collector
     */
    static std::unique_ptr<DetailedDesignPhaseEvidenceCollector> createDALACollector(
        const std::string& output_directory);

    /**
     * @brief Create collector for DAL B certification
     * @param output_directory Output directory
     * @return Configured collector
     */
    static std::unique_ptr<DetailedDesignPhaseEvidenceCollector> createDALBCollector(
        const std::string& output_directory);

    /**
     * @brief Create integrated collector with evidence aggregator
     * @param output_directory Output directory
     * @param evidence_aggregator Evidence aggregator
     * @return Configured collector
     */
    static std::unique_ptr<DetailedDesignPhaseEvidenceCollector> createIntegratedCollector(
        const std::string& output_directory,
        std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator);
};

} // namespace evidence
} // namespace hardware
} // namespace ap

#endif // DO254_DETAILED_DESIGN_PHASE_EVIDENCE_COLLECTOR_H
