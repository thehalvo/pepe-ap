#ifndef CERTIFICATION_ARTIFACTS_COMPLETE_H
#define CERTIFICATION_ARTIFACTS_COMPLETE_H

#include "ap_types.h"
#include "subsystem_errors.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <unordered_map>
#include <set>
#include <optional>
#include <variant>
#include <future>

namespace ap {
namespace certification {

/**
 * @brief Complete DO-178C/DO-254 Certification Artifacts Management System
 * 
 * This comprehensive system manages all required certification artifacts including:
 * - Hardware/Software Interface Control Documents (ICD)
 * - Formal Methods Verification Evidence
 * - Problem Report Tracking Integration
 * - Configuration Index Management
 * - Software Accomplishment Summary (SAS)
 * - Parameter Data Item (PDI) File Management
 * - Field Loadable Software Provisions
 */

// Forward declarations
class ICDManager;
class FormalMethodsVerification;
class ProblemReportTracker;
class ConfigurationIndexManager;
class SoftwareAccomplishmentSummary;
class ParameterDataItemManager;
class FieldLoadableSoftwareManager;

/**
 * @brief Hardware/Software Interface Control Document (ICD) types
 */
enum class ICDType {
    HARDWARE_SOFTWARE,      // HW/SW interface specification
    SOFTWARE_SOFTWARE,      // SW/SW interface specification
    SYSTEM_SYSTEM,         // System level interfaces
    EXTERNAL_INTERFACE,    // External system interfaces
    DATA_INTERFACE,        // Data format specifications
    PROTOCOL_INTERFACE     // Communication protocol specs
};

/**
 * @brief Formal methods verification types
 */
enum class FormalMethodType {
    MODEL_CHECKING,        // State space exploration
    THEOREM_PROVING,       // Mathematical proof
    ABSTRACT_INTERPRETATION, // Sound approximation
    STATIC_ANALYSIS,       // Code analysis
    RUNTIME_VERIFICATION,  // Runtime monitoring
    EQUIVALENCE_CHECKING   // Functional equivalence
};

/**
 * @brief Problem report categories per DO-178C
 */
enum class ProblemReportCategory {
    CATEGORY_1,  // Safety impact - must be resolved
    CATEGORY_2,  // Non-safety impact - should be resolved
    CATEGORY_3,  // No impact - may be deferred
    TBD          // To be determined
};

/**
 * @brief Configuration item types
 */
enum class ConfigurationItemType {
    SOURCE_CODE,
    OBJECT_CODE,
    EXECUTABLE,
    REQUIREMENT,
    DESIGN_DOCUMENT,
    TEST_PROCEDURE,
    TEST_RESULT,
    TOOL,
    LIBRARY,
    DATA_FILE
};

/**
 * @brief Parameter data item types
 */
enum class PDIType {
    CONFIGURATION,     // Aircraft configuration parameters
    CALIBRATION,       // Sensor calibration data
    PERFORMANCE,       // Performance tables/curves
    LIMIT_VALUES,      // Operating limits
    CONTROL_GAINS,     // Control law parameters
    DATABASE           // Navigation/terrain database
};

/**
 * @brief Interface Control Document structure
 */
struct InterfaceControlDocument {
    std::string icd_id;
    std::string title;
    std::string version;
    ICDType type;
    std::chrono::system_clock::time_point issue_date;
    std::chrono::system_clock::time_point effective_date;
    
    // Interface definition
    struct InterfaceDefinition {
        std::string interface_name;
        std::string source_component;
        std::string target_component;
        std::string protocol;
        std::string data_format;
        
        // Signal definitions
        struct Signal {
            std::string name;
            std::string type;
            std::string units;
            double min_value;
            double max_value;
            double resolution;
            double update_rate_hz;
            std::string validity_criteria;
        };
        std::vector<Signal> signals;
        
        // Timing requirements
        struct TimingRequirement {
            std::string requirement_id;
            double max_latency_ms;
            double min_update_rate_hz;
            double max_jitter_ms;
            std::string synchronization_method;
        };
        std::vector<TimingRequirement> timing_requirements;
        
        // Data integrity
        struct DataIntegrity {
            bool crc_required;
            std::string crc_polynomial;
            bool sequence_numbering;
            bool timestamp_required;
            std::string timestamp_format;
            bool redundancy_required;
            uint32_t redundancy_level;
        };
        DataIntegrity data_integrity;
        
        // Error handling
        struct ErrorHandling {
            std::string error_detection_method;
            std::string error_correction_method;
            std::string failure_mode_behavior;
            double timeout_ms;
            uint32_t max_retries;
        };
        ErrorHandling error_handling;
    };
    std::vector<InterfaceDefinition> interfaces;
    
    // Compliance and verification
    std::vector<std::string> applicable_standards;
    std::vector<std::string> verification_methods;
    std::map<std::string, bool> verification_status;
    
    // Change history
    struct ChangeRecord {
        std::string change_id;
        std::chrono::system_clock::time_point date;
        std::string author;
        std::string description;
        std::vector<std::string> affected_interfaces;
    };
    std::vector<ChangeRecord> change_history;
    
    // Approvals
    struct Approval {
        std::string role;
        std::string name;
        std::chrono::system_clock::time_point date;
        std::string signature_hash;
    };
    std::vector<Approval> approvals;
};

/**
 * @brief Formal methods verification evidence
 */
struct FormalMethodsEvidence {
    std::string evidence_id;
    FormalMethodType method_type;
    std::string tool_name;
    std::string tool_version;
    std::string tool_qualification_id;
    
    // Model/specification
    struct FormalModel {
        std::string model_id;
        std::string model_language;  // e.g., "TLA+", "Alloy", "PROMELA"
        std::string model_file_path;
        std::string specification_text;
        std::vector<std::string> properties_verified;
        std::vector<std::string> assumptions;
        std::vector<std::string> invariants;
    };
    FormalModel formal_model;
    
    // Verification results
    struct VerificationResult {
        std::chrono::system_clock::time_point verification_date;
        std::string verifier_name;
        bool verification_passed;
        std::vector<std::string> properties_proven;
        std::vector<std::string> properties_failed;
        std::string counterexample_path;  // If verification failed
        
        // Performance metrics
        double verification_time_seconds;
        uint64_t states_explored;
        uint64_t memory_used_mb;
        uint32_t proof_steps;
    };
    VerificationResult result;
    
    // Coverage metrics
    struct FormalCoverage {
        double state_coverage_percent;
        double transition_coverage_percent;
        double property_coverage_percent;
        std::vector<std::string> uncovered_scenarios;
    };
    FormalCoverage coverage;
    
    // Traceability
    std::vector<std::string> traced_requirements;
    std::vector<std::string> traced_design_elements;
    std::vector<std::string> traced_source_files;
};

/**
 * @brief Problem report structure per DO-178C
 */
struct ProblemReport {
    std::string problem_id;
    std::string title;
    std::string description;
    ProblemReportCategory category;
    std::string severity;  // "Critical", "Major", "Minor"
    std::string priority;  // "High", "Medium", "Low"
    
    // Problem details
    struct ProblemDetails {
        std::string detected_by;  // Person/process that found it
        std::chrono::system_clock::time_point detection_date;
        std::string detection_method;  // "Testing", "Review", "Analysis"
        std::string affected_component;
        std::string affected_version;
        std::vector<std::string> affected_requirements;
        std::string reproducibility;  // "Always", "Sometimes", "Rare"
        std::string reproduction_steps;
    };
    ProblemDetails details;
    
    // Analysis
    struct RootCauseAnalysis {
        std::string root_cause;
        std::string contributing_factors;
        std::string impact_analysis;
        std::vector<std::string> affected_artifacts;
        bool safety_impact;
        std::string safety_assessment;
    };
    RootCauseAnalysis analysis;
    
    // Resolution
    struct Resolution {
        std::string status;  // "Open", "In Progress", "Resolved", "Verified", "Closed", "Deferred"
        std::string assigned_to;
        std::string resolution_description;
        std::vector<std::string> changed_artifacts;
        std::chrono::system_clock::time_point resolution_date;
        std::string verified_by;
        std::chrono::system_clock::time_point verification_date;
        std::string verification_method;
    };
    Resolution resolution;
    
    // Change control
    std::vector<std::string> related_change_requests;
    std::vector<std::string> related_problem_reports;
    
    // Audit trail
    struct AuditEntry {
        std::chrono::system_clock::time_point timestamp;
        std::string user;
        std::string action;
        std::string old_value;
        std::string new_value;
    };
    std::vector<AuditEntry> audit_trail;
};

/**
 * @brief Configuration index entry
 */
struct ConfigurationIndexEntry {
    std::string item_id;
    std::string item_name;
    ConfigurationItemType type;
    std::string version;
    std::string baseline_id;
    
    // Item details
    struct ItemDetails {
        std::string file_path;
        std::string sha256_hash;
        uint64_t size_bytes;
        std::chrono::system_clock::time_point creation_date;
        std::chrono::system_clock::time_point modification_date;
        std::string author;
        std::string description;
    };
    ItemDetails details;
    
    // Dependencies
    std::vector<std::string> depends_on;
    std::vector<std::string> required_by;
    
    // Certification data
    struct CertificationData {
        std::string dal_level;
        bool reviewed;
        std::string reviewer;
        std::chrono::system_clock::time_point review_date;
        bool approved;
        std::string approver;
        std::chrono::system_clock::time_point approval_date;
        std::vector<std::string> applicable_standards;
    };
    CertificationData certification;
    
    // Change control
    bool under_change_control;
    std::string change_control_board;
    std::vector<std::string> change_history;
};

/**
 * @brief Software Accomplishment Summary per DO-178C
 */
struct SoftwareAccomplishmentSummaryData {
    // System overview
    struct SystemOverview {
        std::string system_name;
        std::string system_function;
        std::string certification_basis;
        std::string software_level;  // DAL A-E
        std::vector<std::string> applicable_standards;
        std::string target_aircraft;
        std::string certification_authority;
    };
    SystemOverview system_overview;
    
    // Software overview
    struct SoftwareOverview {
        std::string software_id;
        std::string software_version;
        std::string software_description;
        std::vector<std::string> software_components;
        std::string architecture_summary;
        uint32_t total_lines_of_code;
        std::vector<std::string> programming_languages;
    };
    SoftwareOverview software_overview;
    
    // Certification compliance
    struct ComplianceMatrix {
        struct Objective {
            std::string objective_id;
            std::string objective_text;
            std::string compliance_method;  // "Satisfied", "Satisfied with Independence", "Not Applicable"
            std::vector<std::string> evidence_references;
            std::string compliance_notes;
        };
        std::vector<Objective> do178c_objectives;
        std::vector<Objective> additional_objectives;
    };
    ComplianceMatrix compliance;
    
    // Life cycle data
    struct LifeCycleData {
        std::vector<std::string> plans;
        std::vector<std::string> standards;
        std::vector<std::string> requirements;
        std::vector<std::string> design_documents;
        std::vector<std::string> source_code;
        std::vector<std::string> verification_results;
        std::vector<std::string> configuration_index;
        std::vector<std::string> accomplishment_summary;
    };
    LifeCycleData lifecycle_data;
    
    // Tool qualification
    struct ToolQualification {
        std::string tool_name;
        std::string tool_version;
        std::string tool_qualification_level;  // "TQL-1" through "TQL-5"
        std::vector<std::string> qualification_data;
    };
    std::vector<ToolQualification> qualified_tools;
    
    // Open items
    struct OpenItem {
        std::string item_id;
        std::string description;
        std::string impact_assessment;
        std::string closure_plan;
        std::chrono::system_clock::time_point target_date;
    };
    std::vector<OpenItem> open_items;
    
    // Deviations
    struct Deviation {
        std::string deviation_id;
        std::string standard_reference;
        std::string deviation_description;
        std::string justification;
        std::string mitigation;
        bool approved;
        std::string approval_reference;
    };
    std::vector<Deviation> deviations;
    
    // Certification statement
    struct CertificationStatement {
        std::string statement_text;
        std::string signatory_name;
        std::string signatory_title;
        std::chrono::system_clock::time_point signature_date;
        std::string organization;
    };
    CertificationStatement statement;
};

/**
 * @brief Parameter Data Item (PDI) file structure
 */
struct ParameterDataItem {
    std::string pdi_id;
    std::string pdi_name;
    PDIType type;
    std::string version;
    std::string part_number;
    
    // Data definition
    struct DataDefinition {
        std::string parameter_name;
        std::string parameter_type;  // "float", "int", "bool", "enum", "table"
        std::string units;
        std::string description;
        
        // Value constraints
        std::variant<double, int64_t, bool, std::string> default_value;
        std::variant<double, int64_t> min_value;
        std::variant<double, int64_t> max_value;
        std::vector<std::string> allowed_values;  // For enums
        
        // Table data (if applicable)
        struct TableData {
            std::vector<std::string> axis_names;
            std::vector<std::vector<double>> axis_values;
            std::vector<std::vector<double>> table_values;
            std::string interpolation_method;
        };
        std::optional<TableData> table_data;
        
        // Validation rules
        std::vector<std::string> validation_rules;
        std::string validation_method;
    };
    std::vector<DataDefinition> parameters;
    
    // Aircraft configuration
    struct AircraftConfiguration {
        std::string aircraft_type;
        std::string aircraft_model;
        std::string engine_type;
        std::vector<std::string> applicable_msns;  // Manufacturer Serial Numbers
        std::string configuration_notes;
    };
    AircraftConfiguration configuration;
    
    // Loading constraints
    struct LoadingConstraints {
        std::vector<std::string> prerequisite_software;
        std::vector<std::string> incompatible_versions;
        std::string loading_sequence;
        bool ground_loading_only;
        bool maintenance_mode_required;
    };
    LoadingConstraints constraints;
    
    // Verification
    struct VerificationData {
        std::string verification_method;
        std::vector<std::string> test_procedures;
        std::chrono::system_clock::time_point verification_date;
        std::string verified_by;
        bool verification_passed;
        std::string verification_report;
    };
    VerificationData verification;
    
    // File information
    struct FileInfo {
        std::string file_format;  // "XML", "JSON", "Binary", "S-Record"
        std::string file_path;
        std::string file_hash;
        uint64_t file_size;
        std::string compression;
        std::string encryption;
        std::vector<uint8_t> digital_signature;
    };
    FileInfo file_info;
};

/**
 * @brief Hardware/Software Interface Control Document Manager
 */
class ICDManager {
public:
    ICDManager();
    ~ICDManager();
    
    // ICD management
    StatusCode createICD(const InterfaceControlDocument& icd);
    StatusCode updateICD(const std::string& icd_id, const InterfaceControlDocument& icd);
    StatusCode approveICD(const std::string& icd_id, const InterfaceControlDocument::Approval& approval);
    std::optional<InterfaceControlDocument> getICD(const std::string& icd_id) const;
    std::vector<std::string> listICDs(ICDType type = ICDType::HARDWARE_SOFTWARE) const;
    
    // Interface validation
    StatusCode validateInterface(const std::string& icd_id, const std::string& interface_name);
    std::vector<std::string> checkInterfaceCompatibility(const std::string& source_component,
                                                        const std::string& target_component) const;
    
    // Verification tracking
    StatusCode recordVerificationResult(const std::string& icd_id,
                                      const std::string& verification_method,
                                      bool passed);
    double getVerificationCoverage(const std::string& icd_id) const;
    
    // Change management
    StatusCode addChangeRecord(const std::string& icd_id,
                              const InterfaceControlDocument::ChangeRecord& change);
    std::vector<InterfaceControlDocument::ChangeRecord> getChangeHistory(const std::string& icd_id) const;
    
    // Export/Import
    StatusCode exportICDToXML(const std::string& icd_id, const std::string& file_path) const;
    StatusCode importICDFromXML(const std::string& file_path);
    
    // Compliance checking
    std::vector<std::string> checkDO178CCompliance(const std::string& icd_id) const;
    std::vector<std::string> checkARP4754ACompliance(const std::string& icd_id) const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

/**
 * @brief Formal Methods Verification Manager
 */
class FormalMethodsVerification {
public:
    FormalMethodsVerification();
    ~FormalMethodsVerification();
    
    // Evidence management
    StatusCode addEvidence(const FormalMethodsEvidence& evidence);
    StatusCode updateEvidence(const std::string& evidence_id, const FormalMethodsEvidence& evidence);
    std::optional<FormalMethodsEvidence> getEvidence(const std::string& evidence_id) const;
    std::vector<std::string> listEvidence(FormalMethodType type = FormalMethodType::MODEL_CHECKING) const;
    
    // Verification execution
    std::future<FormalMethodsEvidence> runVerification(
        const std::string& model_path,
        const std::vector<std::string>& properties,
        FormalMethodType method);
    
    // Tool qualification
    StatusCode registerTool(const std::string& tool_name,
                          const std::string& tool_version,
                          const std::string& qualification_data);
    bool isToolQualified(const std::string& tool_name) const;
    
    // Coverage analysis
    double getPropertyCoverage(const std::string& component) const;
    std::vector<std::string> getUncoveredProperties(const std::string& component) const;
    
    // Traceability
    StatusCode linkToRequirement(const std::string& evidence_id, const std::string& requirement_id);
    StatusCode linkToDesign(const std::string& evidence_id, const std::string& design_element);
    std::vector<std::string> getLinkedRequirements(const std::string& evidence_id) const;
    
    // Reporting
    StatusCode generateFormalMethodsReport(const std::string& output_path) const;
    StatusCode generateDO333Supplement(const std::string& output_path) const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

/**
 * @brief Problem Report Tracking System
 */
class ProblemReportTracker {
public:
    ProblemReportTracker();
    ~ProblemReportTracker();
    
    // Problem report management
    StatusCode createProblemReport(const ProblemReport& report);
    StatusCode updateProblemReport(const std::string& problem_id, const ProblemReport& report);
    std::optional<ProblemReport> getProblemReport(const std::string& problem_id) const;
    std::vector<std::string> listProblemReports(ProblemReportCategory category = ProblemReportCategory::TBD) const;
    
    // Workflow management
    StatusCode assignProblem(const std::string& problem_id, const std::string& assignee);
    StatusCode updateStatus(const std::string& problem_id, const std::string& new_status);
    StatusCode addResolution(const std::string& problem_id, const ProblemReport::Resolution& resolution);
    
    // Root cause analysis
    StatusCode addRootCauseAnalysis(const std::string& problem_id, const ProblemReport::RootCauseAnalysis& rca);
    std::vector<std::string> getSimilarProblems(const std::string& problem_id) const;
    
    // Verification
    StatusCode verifyResolution(const std::string& problem_id,
                               const std::string& verifier,
                               const std::string& method);
    std::vector<std::string> getPendingVerifications() const;
    
    // Metrics and reporting
    struct ProblemReportMetrics {
        uint32_t total_reports;
        uint32_t open_reports;
        uint32_t category_1_open;
        uint32_t category_2_open;
        uint32_t category_3_open;
        double average_resolution_time_days;
        std::map<std::string, uint32_t> reports_by_component;
        std::map<std::string, uint32_t> reports_by_severity;
    };
    ProblemReportMetrics getMetrics() const;
    
    // DO-178C compliance
    StatusCode generateProblemReportSummary(const std::string& output_path) const;
    bool checkCategory1Closure() const;  // All Cat 1 must be closed for certification
    
    // Integration
    StatusCode linkToChangeRequest(const std::string& problem_id, const std::string& cr_id);
    StatusCode linkToTestCase(const std::string& problem_id, const std::string& test_id);
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

/**
 * @brief Configuration Index Manager
 */
class ConfigurationIndexManager {
public:
    ConfigurationIndexManager();
    ~ConfigurationIndexManager();
    
    // Configuration item management
    StatusCode addConfigurationItem(const ConfigurationIndexEntry& item);
    StatusCode updateConfigurationItem(const std::string& item_id, const ConfigurationIndexEntry& item);
    std::optional<ConfigurationIndexEntry> getConfigurationItem(const std::string& item_id) const;
    std::vector<std::string> listConfigurationItems(ConfigurationItemType type) const;
    
    // Baseline management
    StatusCode createBaseline(const std::string& baseline_id,
                            const std::vector<std::string>& item_ids);
    StatusCode tagBaseline(const std::string& baseline_id, const std::string& tag);
    std::vector<std::string> getBaselineItems(const std::string& baseline_id) const;
    
    // Dependency tracking
    StatusCode addDependency(const std::string& item_id, const std::string& depends_on_id);
    std::vector<std::string> getDependencies(const std::string& item_id) const;
    std::vector<std::string> getDependents(const std::string& item_id) const;
    bool checkCircularDependencies(const std::string& item_id) const;
    
    // Change control
    StatusCode placeUnderChangeControl(const std::string& item_id, const std::string& ccb);
    StatusCode releaseFromChangeControl(const std::string& item_id);
    std::vector<std::string> getItemsUnderChangeControl() const;
    
    // Integrity checking
    StatusCode verifyItemIntegrity(const std::string& item_id) const;
    std::vector<std::string> verifyBaselineIntegrity(const std::string& baseline_id) const;
    
    // Certification support
    StatusCode markAsReviewed(const std::string& item_id,
                             const std::string& reviewer,
                             const std::chrono::system_clock::time_point& date);
    StatusCode markAsApproved(const std::string& item_id,
                             const std::string& approver,
                             const std::chrono::system_clock::time_point& date);
    double getReviewCoverage() const;
    double getApprovalCoverage() const;
    
    // Export
    StatusCode exportConfigurationIndex(const std::string& output_path) const;
    StatusCode exportBaseline(const std::string& baseline_id, const std::string& output_path) const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

/**
 * @brief Software Accomplishment Summary Generator
 */
class SoftwareAccomplishmentSummaryGenerator {
public:
    SoftwareAccomplishmentSummaryGenerator();
    ~SoftwareAccomplishmentSummaryGenerator();
    
    // SAS data management
    StatusCode setSystemOverview(const SoftwareAccomplishmentSummaryData::SystemOverview& overview);
    StatusCode setSoftwareOverview(const SoftwareAccomplishmentSummaryData::SoftwareOverview& overview);
    StatusCode setComplianceMatrix(const SoftwareAccomplishmentSummaryData::ComplianceMatrix& matrix);
    StatusCode setLifeCycleData(const SoftwareAccomplishmentSummaryData::LifeCycleData& data);
    
    // Tool qualification
    StatusCode addQualifiedTool(const SoftwareAccomplishmentSummaryData::ToolQualification& tool);
    std::vector<SoftwareAccomplishmentSummaryData::ToolQualification> getQualifiedTools() const;
    
    // Open items and deviations
    StatusCode addOpenItem(const SoftwareAccomplishmentSummaryData::OpenItem& item);
    StatusCode addDeviation(const SoftwareAccomplishmentSummaryData::Deviation& deviation);
    StatusCode closeOpenItem(const std::string& item_id);
    
    // Compliance checking
    StatusCode checkDO178CCompliance() const;
    std::vector<std::string> getMissingObjectives() const;
    std::vector<std::string> getIncompleteObjectives() const;
    
    // Generation
    StatusCode generateSAS(const std::string& output_path) const;
    StatusCode generateExecutiveSummary(const std::string& output_path) const;
    StatusCode generateComplianceMatrix(const std::string& output_path) const;
    
    // Certification statement
    StatusCode setCertificationStatement(const SoftwareAccomplishmentSummaryData::CertificationStatement& statement);
    bool isReadyForCertification() const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

/**
 * @brief Parameter Data Item (PDI) Manager
 */
class ParameterDataItemManager {
public:
    ParameterDataItemManager();
    ~ParameterDataItemManager();
    
    // PDI management
    StatusCode createPDI(const ParameterDataItem& pdi);
    StatusCode updatePDI(const std::string& pdi_id, const ParameterDataItem& pdi);
    std::optional<ParameterDataItem> getPDI(const std::string& pdi_id) const;
    std::vector<std::string> listPDIs(PDIType type = PDIType::CONFIGURATION) const;
    
    // Parameter operations
    StatusCode setParameterValue(const std::string& pdi_id,
                                const std::string& parameter_name,
                                const std::variant<double, int64_t, bool, std::string>& value);
    std::optional<std::variant<double, int64_t, bool, std::string>> 
        getParameterValue(const std::string& pdi_id, const std::string& parameter_name) const;
    
    // Validation
    StatusCode validatePDI(const std::string& pdi_id) const;
    StatusCode validateParameter(const std::string& pdi_id, const std::string& parameter_name) const;
    std::vector<std::string> getValidationErrors(const std::string& pdi_id) const;
    
    // Aircraft configuration
    bool isApplicableToAircraft(const std::string& pdi_id,
                               const std::string& aircraft_type,
                               const std::string& msn) const;
    std::vector<std::string> getApplicablePDIs(const std::string& aircraft_type) const;
    
    // File operations
    StatusCode loadPDIFromFile(const std::string& file_path);
    StatusCode savePDIToFile(const std::string& pdi_id, const std::string& file_path) const;
    StatusCode exportPDIToFormat(const std::string& pdi_id,
                                const std::string& file_path,
                                const std::string& format) const; // "XML", "JSON", "Binary"
    
    // Security
    StatusCode signPDI(const std::string& pdi_id, const std::string& private_key_path);
    StatusCode verifyPDISignature(const std::string& pdi_id, const std::string& public_key_path) const;
    
    // Loading constraints
    bool checkLoadingConstraints(const std::string& pdi_id,
                                const std::vector<std::string>& installed_software) const;
    std::vector<std::string> getLoadingSequence(const std::vector<std::string>& pdi_ids) const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

/**
 * @brief Unified Certification Artifacts Manager
 */
class CertificationArtifactsManager {
public:
    CertificationArtifactsManager();
    ~CertificationArtifactsManager();
    
    // Initialize system
    StatusCode initialize(const std::string& project_config_path);
    
    // Component managers
    ICDManager& getICDManager();
    FormalMethodsVerification& getFormalMethodsVerification();
    ProblemReportTracker& getProblemReportTracker();
    ConfigurationIndexManager& getConfigurationIndexManager();
    SoftwareAccomplishmentSummaryGenerator& getSASGenerator();
    ParameterDataItemManager& getPDIManager();
    
    // Project-wide operations
    StatusCode performComplianceCheck() const;
    StatusCode generateCertificationPackage(const std::string& output_directory) const;
    StatusCode exportAllArtifacts(const std::string& output_directory) const;
    
    // Metrics and status
    struct CertificationReadiness {
        double overall_readiness_percent;
        std::map<std::string, double> component_readiness;
        std::vector<std::string> blocking_issues;
        std::vector<std::string> warnings;
        bool ready_for_submission;
    };
    CertificationReadiness assessReadiness() const;
    
    // Audit and compliance
    StatusCode performInternalAudit() const;
    std::vector<std::string> getComplianceGaps() const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

} // namespace certification
} // namespace ap

#endif // CERTIFICATION_ARTIFACTS_COMPLETE_H