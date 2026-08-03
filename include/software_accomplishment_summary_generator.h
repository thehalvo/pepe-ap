#ifndef SOFTWARE_ACCOMPLISHMENT_SUMMARY_GENERATOR_H
#define SOFTWARE_ACCOMPLISHMENT_SUMMARY_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <optional>
#include "ap_types.h"
#include "certification.h"
#include "requirements_traceability_matrix.h"
#include "structural_coverage_analyzer.h"
#include "issue_anomaly_tracker.h"
#include "issue_anomaly_log_generator.h"
#include "software_configuration_index_generator.h"

/**
 * @file software_accomplishment_summary_generator.h
 * @brief DO-178C Software Accomplishment Summary Generator (CR-DEL-06)
 *
 * This module generates the formal Software Accomplishment Summary (SAS) deliverable
 * required by DO-178C for certification submission. Per CR-DEL-06, the SAS provides:
 * - Summary of how software development and verification processes satisfied
 *   all applicable DO-178C objectives for the assigned DAL
 * - References to all certification documents (PSAC, SDP, SVP, RTM, etc.)
 * - Compliance declaration for all DO-178C Table A objectives
 * - Software identification and configuration summary
 * - Deviations and alternative means of compliance
 *
 * The SAS is the primary certification deliverable submitted to authorities (FAA/EASA)
 * as the definitive compliance statement for the software product.
 *
 * Requirements Traceability:
 * - CR-DEL-06: Software Accomplishment Summary shall be produced documenting
 *   compliance with all DO-178C objectives
 * - CR-SW-01 through CR-SW-08: Software compliance objectives
 * - CR-SYS-01 through CR-SYS-05: System compliance objectives
 */

namespace ap {
namespace certification {

/**
 * @brief Export format for Software Accomplishment Summary
 */
enum class SASExportFormat {
    HTML,           ///< HTML format for human-readable documentation
    XML,            ///< XML format for tool integration
    JSON,           ///< JSON format for API consumption
    PDF_READY,      ///< HTML formatted for PDF conversion
    CSV             ///< CSV for spreadsheet analysis
};

/**
 * @brief DO-178C Table reference for objectives
 */
enum class DO178CTable {
    TABLE_A1,       ///< Software Planning Process
    TABLE_A2,       ///< Software Development Process (Requirements)
    TABLE_A3,       ///< Software Development Process (Design)
    TABLE_A4,       ///< Software Development Process (Coding)
    TABLE_A5,       ///< Verification of Outputs of Software Requirements
    TABLE_A6,       ///< Verification of Outputs of Software Design
    TABLE_A7,       ///< Verification of Outputs of Software Coding & Integration
    TABLE_A8,       ///< Software Configuration Management Process
    TABLE_A9,       ///< Software Quality Assurance Process
    TABLE_A10       ///< Certification Liaison Process
};

/**
 * @brief Objective applicability for DAL levels
 */
struct ObjectiveApplicability {
    bool dal_a;
    bool dal_b;
    bool dal_c;
    bool dal_d;
    bool with_independence;     ///< Requires independence for this DAL
};

/**
 * @brief DO-178C objective status
 */
enum class ObjectiveStatus {
    SATISFIED,              ///< Objective fully satisfied
    PARTIALLY_SATISFIED,    ///< Objective partially satisfied (with justification)
    NOT_SATISFIED,          ///< Objective not satisfied
    NOT_APPLICABLE,         ///< Objective not applicable for this DAL/project
    ALTERNATIVE_MEANS       ///< Satisfied via alternative means of compliance
};

/**
 * @brief Individual DO-178C objective record
 */
struct DO178CObjective {
    std::string objective_id;           ///< Unique ID (e.g., "A-1.1", "A-7.3")
    std::string objective_text;         ///< Full objective description
    DO178CTable table;                  ///< Table reference
    ObjectiveApplicability applicability;
    ObjectiveStatus status;

    // Compliance evidence
    std::vector<std::string> evidence_documents;    ///< Referenced documents
    std::vector<std::string> evidence_artifacts;    ///< Supporting artifacts
    std::string verification_method;                ///< How compliance verified
    std::string compliance_statement;               ///< Compliance explanation

    // For partial or alternative compliance
    std::string deviation_description;
    std::string alternative_means_description;
    std::string rationale;

    // Verification info
    std::string verifier_name;
    std::string verification_date;
    bool independently_verified;
};

/**
 * @brief Software lifecycle data reference
 */
struct SoftwareLifecycleDataRef {
    std::string document_id;
    std::string document_title;
    std::string document_number;
    std::string revision;
    std::string date;
    std::string location;               ///< File path or repository location
    std::string description;
    DO178CTable primary_table;          ///< Primary DO-178C table reference
    std::vector<std::string> objective_refs;    ///< Objectives this document supports
    bool is_approved;
    std::string approver;
    std::string approval_date;
};

/**
 * @brief Deviation or alternative means of compliance record
 */
struct ComplianceDeviation {
    std::string deviation_id;
    std::string objective_id;           ///< Affected DO-178C objective
    std::string deviation_type;         ///< "Deviation" or "Alternative Means"
    std::string description;
    std::string justification;
    std::string safety_impact_analysis;
    std::string mitigation_measures;

    // Approval information
    bool is_approved;
    std::string approval_authority;     ///< FAA, EASA, DER
    std::string approval_reference;     ///< Issue Paper, Equiv Safety Finding
    std::string approval_date;
    std::vector<std::string> conditions; ///< Conditions of approval
};

/**
 * @brief Software identification and description
 */
struct SoftwareIdentification {
    std::string software_name;
    std::string part_number;
    std::string version;
    std::string build_id;
    std::string baseline_id;
    std::string release_date;

    // System context
    std::string system_name;
    std::string aircraft_type;
    std::string ata_chapter;
    std::string function_description;

    // Safety classification
    DesignAssuranceLevel dal_level;
    std::string failure_condition;
    std::string safety_assessment_ref;

    // Size metrics
    size_t total_source_files;
    size_t total_lines_of_code;
    size_t total_executable_statements;
};

/**
 * @brief Certification basis and authority information
 */
struct CertificationBasis {
    std::string certification_authority;    ///< FAA, EASA, TCCA, etc.
    std::string certification_type;         ///< TC, STC, TSO, etc.
    std::string certification_project;      ///< Type Certificate project number
    std::string regulation_reference;       ///< 14 CFR 25.1309, CS 25.1309
    std::string compliance_document;        ///< DO-178C, ED-12C
    std::string supplement;                 ///< DO-330, DO-331, etc. if applicable
    std::string psac_reference;             ///< PSAC document reference
    std::string psac_approval_date;
};

/**
 * @brief SAS statistics and compliance summary
 */
struct SASStatistics {
    // Objective compliance counts
    size_t total_objectives;
    size_t satisfied_objectives;
    size_t partially_satisfied;
    size_t not_satisfied;
    size_t not_applicable;
    size_t alternative_means;

    // Per-table compliance
    std::map<DO178CTable, size_t> objectives_by_table;
    std::map<DO178CTable, size_t> satisfied_by_table;

    // Coverage summary
    double requirements_coverage_percent;
    double design_coverage_percent;
    double code_coverage_percent;          ///< Statement coverage
    double decision_coverage_percent;
    double mcdc_coverage_percent;          ///< For DAL A

    // Verification summary
    size_t total_requirements;
    size_t verified_requirements;
    size_t total_test_cases;
    size_t passed_test_cases;
    size_t failed_test_cases;

    // Issue summary
    size_t total_issues_found;
    size_t open_issues;
    size_t closed_issues;
    size_t deferred_issues;

    // Document references
    size_t lifecycle_data_count;
    size_t approved_documents;

    // Deviations
    size_t total_deviations;
    size_t approved_deviations;

    std::chrono::system_clock::time_point generated_at;
};

/**
 * @brief Compliance assessment result for SAS
 */
struct SASComplianceResult {
    bool is_compliant;
    bool is_certification_ready;
    double compliance_percentage;

    std::vector<std::string> unsatisfied_objectives;
    std::vector<std::string> pending_approvals;
    std::vector<std::string> missing_documents;
    std::vector<std::string> missing_evidence;
    std::vector<std::string> open_deviations;

    std::string compliance_statement;
    std::string assessment_date;
    std::string assessor_name;
    std::string assessor_organization;
};

/**
 * @brief Configuration for SAS generation
 */
struct SASGeneratorConfig {
    std::string project_name;
    std::string project_version;
    std::string system_name;
    DesignAssuranceLevel dal_level;
    std::string certification_authority;    ///< FAA, EASA, etc.
    std::string applicant_organization;
    std::string document_number;
    std::string revision;

    // Certification info
    CertificationBasis certification_basis;
    SoftwareIdentification software_id;

    // Output configuration
    std::string output_directory;
    bool include_executive_summary;
    bool include_compliance_matrix;
    bool include_coverage_summary;
    bool include_issue_summary;
    bool include_document_references;
    bool include_deviation_list;
    bool include_signature_page;

    // Detail level
    bool verbose_compliance_statements;
    bool include_all_evidence_refs;
};

enum class SASRequiredSection;

/**
 * @brief Software Accomplishment Summary Generator
 *
 * Generates the formal DO-178C Software Accomplishment Summary deliverable (CR-DEL-06).
 * This is the primary certification document submitted to authorities summarizing
 * how the software development and verification processes satisfied all applicable
 * DO-178C objectives for the assigned Design Assurance Level.
 */
class SoftwareAccomplishmentSummaryGenerator {
public:
    SoftwareAccomplishmentSummaryGenerator();
    virtual ~SoftwareAccomplishmentSummaryGenerator();

    /**
     * @brief Initialize the generator with configuration
     * @param config Generator configuration
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode initialize(const SASGeneratorConfig& config);

    /**
     * @brief Initialize standard DO-178C objectives for DAL level
     * @param dal Design Assurance Level
     */
    void initializeObjectivesForDAL(DesignAssuranceLevel dal);

    /**
     * @brief Integrate with RTM for requirements compliance
     * @param rtm Requirements Traceability Matrix instance
     */
    void integrateRTM(std::shared_ptr<RequirementsTraceabilityMatrix> rtm);

    /**
     * @brief Integrate with coverage analyzer for structural coverage
     * @param coverage Structural Coverage Analyzer instance
     */
    void integrateCoverageAnalyzer(std::shared_ptr<StructuralCoverageAnalyzer> coverage);

    /**
     * @brief Integrate with issue tracker for anomaly summary
     * @param tracker Issue and Anomaly Tracker instance
     */
    void integrateIssueTracker(std::shared_ptr<IssueAnomalyTracker> tracker);

    /**
     * @brief Integrate with issue log generator
     * @param log_generator Issue and Anomaly Log Generator instance
     */
    void integrateIssueLogGenerator(std::shared_ptr<IssueAndAnomalyLogGenerator> log_generator);

    /**
     * @brief Integrate with SCI generator for configuration summary
     * @param sci_generator Software Configuration Index Generator instance
     */
    void integrateSCIGenerator(std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator);

    /**
     * @brief Update status for a DO-178C objective
     * @param objective_id Objective identifier
     * @param status New status
     * @param evidence Evidence documents supporting status
     * @return StatusCode indicating success or failure
     */
    StatusCode updateObjectiveStatus(const std::string& objective_id,
                                     ObjectiveStatus status,
                                     const std::vector<std::string>& evidence);

    /**
     * @brief Add compliance evidence for an objective
     * @param objective_id Objective identifier
     * @param evidence_ref Evidence reference (document or artifact)
     * @param compliance_statement How this evidence demonstrates compliance
     * @return StatusCode indicating success or failure
     */
    StatusCode addComplianceEvidence(const std::string& objective_id,
                                     const std::string& evidence_ref,
                                     const std::string& compliance_statement);

    /**
     * @brief Register a software lifecycle data document
     * @param document Document reference
     * @return StatusCode indicating success or failure
     */
    StatusCode registerLifecycleData(const SoftwareLifecycleDataRef& document);

    /**
     * @brief Register a compliance deviation
     * @param deviation Deviation record
     * @return StatusCode indicating success or failure
     */
    StatusCode registerDeviation(const ComplianceDeviation& deviation);

    /**
     * @brief Mark deviation as approved
     * @param deviation_id Deviation identifier
     * @param approval_authority Approving authority
     * @param approval_reference Approval document reference
     * @return StatusCode indicating success or failure
     */
    StatusCode approveDeviation(const std::string& deviation_id,
                                const std::string& approval_authority,
                                const std::string& approval_reference);

    /**
     * @brief Calculate SAS statistics
     * @return SASStatistics with all metrics
     */
    SASStatistics calculateStatistics() const;

    /**
     * @brief Perform compliance assessment
     * @return SASComplianceResult with compliance status
     */
    SASComplianceResult assessCompliance() const;

    /**
     * @brief Validate that SAS is ready for certification submission
     * @return true if all objectives satisfied and no blocking issues
     */
    bool validateCertificationReadiness() const;

    /**
     * @brief Get all unsatisfied objectives
     * @return Vector of unsatisfied objective IDs
     */
    std::vector<std::string> getUnsatisfiedObjectives() const;

    /**
     * @brief Generate the Software Accomplishment Summary document
     * @param format Export format
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateSAS(SASExportFormat format,
                           const std::string& output_path) const;

    /**
     * @brief Generate executive summary document
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateExecutiveSummary(const std::string& output_path) const;

    /**
     * @brief Generate DO-178C objectives compliance matrix
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateComplianceMatrix(const std::string& output_path) const;

    /**
     * @brief Generate software lifecycle data index
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateLifecycleDataIndex(const std::string& output_path) const;

    /**
     * @brief Generate deviation summary report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateDeviationReport(const std::string& output_path) const;

    /**
     * @brief Generate certification evidence package
     * @param output_directory Directory for all generated files
     * @return StatusCode indicating success or failure
     */
    StatusCode generateCertificationEvidencePackage(
        const std::string& output_directory) const;

    /**
     * @brief Export SAS data to CSV for analysis
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode exportToCSV(const std::string& output_path) const;

    /**
     * @brief Get all DO-178C objectives
     * @return Vector of all objective records
     */
    std::vector<DO178CObjective> getAllObjectives() const;

    /**
     * @brief Get objectives by table
     * @param table DO-178C table reference
     * @return Vector of matching objectives
     */
    std::vector<DO178CObjective> getObjectivesByTable(DO178CTable table) const;

    /**
     * @brief Get objectives by status
     * @param status Objective status
     * @return Vector of matching objectives
     */
    std::vector<DO178CObjective> getObjectivesByStatus(ObjectiveStatus status) const;

    /**
     * @brief Get specific objective
     * @param objective_id Objective identifier
     * @return Optional objective record
     */
    std::optional<DO178CObjective> getObjective(const std::string& objective_id) const;

    /**
     * @brief Get all lifecycle data references
     * @return Vector of all document references
     */
    std::vector<SoftwareLifecycleDataRef> getAllLifecycleData() const;

    /**
     * @brief Get all deviations
     * @return Vector of all deviation records
     */
    std::vector<ComplianceDeviation> getAllDeviations() const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const SASGeneratorConfig& getConfig() const;

    /**
     * @brief Set designated engineering representative (DER) information
     * @param name DER name
     * @param designation DER designation number
     * @param organization Organization name
     */
    void setDER(const std::string& name,
                const std::string& designation,
                const std::string& organization);

    /**
     * @brief Set software quality assurance signatory
     * @param name SQA representative name
     * @param title Title
     * @param organization Organization name
     */
    void setSQASignatory(const std::string& name,
                         const std::string& title,
                         const std::string& organization);

    /**
     * @brief Set software configuration management signatory
     * @param name SCM representative name
     * @param title Title
     * @param organization Organization name
     */
    void setSCMSignatory(const std::string& name,
                         const std::string& title,
                         const std::string& organization);

    /**
     * @brief Load objectives and data from file
     * @param file_path Path to configuration file (JSON/XML)
     * @return StatusCode indicating success or failure
     */
    StatusCode loadFromFile(const std::string& file_path);

    /**
     * @brief Save objectives and data to file
     * @param file_path Path to output file
     * @return StatusCode indicating success or failure
     */
    StatusCode saveToFile(const std::string& file_path) const;

    virtual std::optional<double> getCustomSectionCompleteness(
        SASRequiredSection section) const;

protected:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    // Helper methods for report generation
    std::string generateHTMLSummary() const;
    std::string generateXMLSummary() const;
    std::string generateJSONSummary() const;
    std::string generateCSVSummary() const;
    std::string generateHTMLHeader(const std::string& title) const;
    std::string generateHTMLFooter() const;
    std::string generateObjectiveTableHTML(const std::vector<DO178CObjective>& objectives) const;
    std::string generateStatisticsHTML(const SASStatistics& stats) const;
    std::string generateComplianceStatementHTML(const SASComplianceResult& result) const;
    std::string generateLifecycleDataTableHTML(const std::vector<SoftwareLifecycleDataRef>& docs) const;
    std::string generateDeviationTableHTML(const std::vector<ComplianceDeviation>& deviations) const;
    std::string generateSignatureBlockHTML() const;

    // Formatting helpers
    std::string formatTimestamp(const std::chrono::system_clock::time_point& time) const;
    std::string formatTable(DO178CTable table) const;
    std::string formatObjectiveStatus(ObjectiveStatus status) const;
    std::string formatDAL(DesignAssuranceLevel dal) const;

private:

    SASStatistics calculateStatisticsUnlocked() const;
    SASComplianceResult assessComplianceUnlocked() const;

    // Initialization helpers
    void initializeTableA1Objectives();  // Planning process
    void initializeTableA2Objectives();  // Requirements process
    void initializeTableA3Objectives();  // Design process
    void initializeTableA4Objectives();  // Coding process
    void initializeTableA5Objectives();  // Requirements verification
    void initializeTableA6Objectives();  // Design verification
    void initializeTableA7Objectives();  // Code verification
    void initializeTableA8Objectives();  // Configuration management
    void initializeTableA9Objectives();  // Quality assurance
    void initializeTableA10Objectives(); // Certification liaison

    // Validation helpers
    bool validateObjectiveHasEvidence(const std::string& objective_id) const;
    bool validateAllMandatoryObjectives() const;
    bool validateDeviationsApproved() const;
};

/**
 * @brief Factory class for creating standard SAS entries
 */
class SASEntryFactory {
public:
    /**
     * @brief Create a standard DO-178C objective
     * @param objective_id Objective identifier
     * @param text Objective text
     * @param table Table reference
     * @param applicability DAL applicability
     * @return DO178CObjective
     */
    static DO178CObjective createObjective(
        const std::string& objective_id,
        const std::string& text,
        DO178CTable table,
        const ObjectiveApplicability& applicability);

    /**
     * @brief Create a lifecycle data reference
     * @param doc_id Document identifier
     * @param title Document title
     * @param location File/repository location
     * @return SoftwareLifecycleDataRef
     */
    static SoftwareLifecycleDataRef createLifecycleDataRef(
        const std::string& doc_id,
        const std::string& title,
        const std::string& location);

    /**
     * @brief Create a compliance deviation record
     * @param objective_id Affected objective
     * @param deviation_type Type (Deviation or Alternative Means)
     * @param description Description
     * @param justification Justification
     * @return ComplianceDeviation
     */
    static ComplianceDeviation createDeviation(
        const std::string& objective_id,
        const std::string& deviation_type,
        const std::string& description,
        const std::string& justification);

    /**
     * @brief Create standard certification basis for FAA
     * @param project_name Project name
     * @param tc_number Type Certificate number
     * @param dal DAL level
     * @return CertificationBasis
     */
    static CertificationBasis createFAACertificationBasis(
        const std::string& project_name,
        const std::string& tc_number,
        DesignAssuranceLevel dal);

    /**
     * @brief Create standard certification basis for EASA
     * @param project_name Project name
     * @param tc_number Type Certificate number
     * @param dal DAL level
     * @return CertificationBasis
     */
    static CertificationBasis createEASACertificationBasis(
        const std::string& project_name,
        const std::string& tc_number,
        DesignAssuranceLevel dal);
};

/**
 * @brief Utility class for SAS operations
 */
class SASUtils {
public:
    /**
     * @brief Validate compliance with CR-DEL-06 requirements
     * @param sas_generator SAS generator instance
     * @return Vector of validation findings
     */
    static std::vector<std::string> validateCRDEL06Compliance(
        const SoftwareAccomplishmentSummaryGenerator& sas_generator);

    /**
     * @brief Get required objectives for DAL level
     * @param dal Design Assurance Level
     * @return Vector of required objective IDs
     */
    static std::vector<std::string> getRequiredObjectivesForDAL(
        DesignAssuranceLevel dal);

    /**
     * @brief Get objectives requiring independence for DAL level
     * @param dal Design Assurance Level
     * @return Vector of objective IDs requiring independence
     */
    static std::vector<std::string> getIndependenceRequiredObjectives(
        DesignAssuranceLevel dal);

    /**
     * @brief Calculate compliance percentage
     * @param satisfied Number of satisfied objectives
     * @param total Total applicable objectives
     * @return Compliance percentage
     */
    static double calculateCompliancePercentage(size_t satisfied, size_t total);

    /**
     * @brief Get standard DO-178C document list
     * @return Map of document type to standard document name
     */
    static std::map<std::string, std::string> getStandardLifecycleDocuments();

    /**
     * @brief Validate objective ID format
     * @param objective_id Objective ID to validate
     * @return true if valid format
     */
    static bool validateObjectiveId(const std::string& objective_id);

    /**
     * @brief Get table name from DO-178C table enum
     * @param table Table enum value
     * @return Table name string
     */
    static std::string getTableName(DO178CTable table);

    /**
     * @brief Get table description from DO-178C table enum
     * @param table Table enum value
     * @return Table description string
     */
    static std::string getTableDescription(DO178CTable table);
};

// String conversion functions for serialization
std::string DO178CTableToString(DO178CTable table);
DO178CTable StringToDO178CTable(const std::string& str);
std::string ObjectiveStatusToString(ObjectiveStatus status);
ObjectiveStatus StringToObjectiveStatus(const std::string& str);
std::string SASExportFormatToString(SASExportFormat format);

/**
 * @brief DO-178C Table A-10 required section identifier
 *
 * Per DO-178C Table A-10, the Software Accomplishment Summary must contain
 * specific sections documenting compliance. These identifiers map to the
 * required sections in the formal SAS document structure.
 */
enum class SASRequiredSection {
    SYSTEM_OVERVIEW,                    ///< Overview of the system containing the software
    SOFTWARE_OVERVIEW,                  ///< Description of software function and architecture
    CERTIFICATION_CONSIDERATIONS,       ///< Certification basis and authority coordination
    SOFTWARE_LIFECYCLE_SUMMARY,         ///< Summary of development and integral processes
    SOFTWARE_VERIFICATION_SUMMARY,      ///< Summary of verification activities and results
    SOFTWARE_CM_SUMMARY,                ///< Software configuration management summary
    SOFTWARE_QA_SUMMARY,                ///< Software quality assurance summary
    COMPLIANCE_STATEMENT,               ///< Compliance declaration by DAL
    SOFTWARE_IDENTIFICATION,            ///< Software part number, version, and configuration
    DEVIATIONS_SUMMARY,                 ///< Deviations and alternative means of compliance
    OPEN_PROBLEM_REPORTS,               ///< Status of open problem reports
    CERTIFICATION_SIGNATURES            ///< Required approval signatures
};

/**
 * @brief Section content requirement for Table A-10 compliance
 */
struct SectionContentRequirement {
    SASRequiredSection section;
    std::string section_name;
    std::string section_description;
    std::vector<std::string> required_elements;     ///< Required content elements
    std::vector<std::string> optional_elements;     ///< Optional but recommended elements
    bool is_mandatory;                               ///< Whether section must be present
    std::string table_a10_reference;                ///< DO-178C Table A-10 reference
};

/**
 * @brief Validation finding from format compliance check
 */
struct SASFormatFinding {
    std::string finding_id;
    std::string finding_type;           ///< ERROR, WARNING, INFO
    SASRequiredSection section;
    std::string description;
    std::string remediation;
    std::string table_a10_reference;
};

/**
 * @brief Result of DO-178C Table A-10 format validation
 */
struct SASFormatValidationResult {
    bool is_format_compliant;
    bool meets_table_a10_requirements;
    std::vector<SASFormatFinding> findings;
    std::map<SASRequiredSection, bool> section_present;
    std::map<SASRequiredSection, double> section_completeness;
    double overall_format_score;
    std::string validation_timestamp;
    std::string validator_version;
};

/**
 * @brief DO-178C Table A-10 Format Compliance Validator
 *
 * Validates that generated Software Accomplishment Summary documents meet
 * the format requirements specified in DO-178C Table A-10. This ensures
 * the SAS structure matches certification authority expectations before
 * submission.
 *
 * Per CR-DEL-06, the SAS must document compliance with all DO-178C objectives.
 * This validator ensures the document format enables that compliance to be
 * verified by the certification authority.
 *
 * Table A-10 Required Sections:
 * 1. System Overview
 * 2. Software Overview
 * 3. Certification Considerations
 * 4. Software Lifecycle Summary
 * 5. Software Verification Summary
 * 6. Software Configuration Management Summary
 * 7. Software Quality Assurance Summary
 * 8. Compliance Statement for each applicable objective organized by DAL
 */
class SASFormatValidator {
public:
    SASFormatValidator();
    ~SASFormatValidator();

    /**
     * @brief Initialize validator with section requirements
     * @param dal Design Assurance Level determines required sections
     */
    void initialize(DesignAssuranceLevel dal);

    /**
     * @brief Validate SAS document format against Table A-10 requirements
     * @param sas_generator The SAS generator instance to validate
     * @return SASFormatValidationResult with compliance status and findings
     */
    SASFormatValidationResult validateFormat(
        const SoftwareAccomplishmentSummaryGenerator& sas_generator) const;

    /**
     * @brief Validate generated HTML document structure
     * @param html_content The generated HTML SAS content
     * @return SASFormatValidationResult with structure findings
     */
    SASFormatValidationResult validateHTMLStructure(
        const std::string& html_content) const;

    /**
     * @brief Validate generated XML document structure
     * @param xml_content The generated XML SAS content
     * @return SASFormatValidationResult with structure findings
     */
    SASFormatValidationResult validateXMLStructure(
        const std::string& xml_content) const;

    /**
     * @brief Get all Table A-10 section requirements
     * @return Vector of section content requirements
     */
    std::vector<SectionContentRequirement> getSectionRequirements() const;

    /**
     * @brief Get required sections for a specific DAL
     * @param dal Design Assurance Level
     * @return Vector of required sections
     */
    std::vector<SASRequiredSection> getRequiredSectionsForDAL(
        DesignAssuranceLevel dal) const;

    /**
     * @brief Check if a specific section is complete
     * @param sas_generator The SAS generator instance
     * @param section The section to check
     * @return Completeness percentage (0.0 to 1.0)
     */
    double checkSectionCompleteness(
        const SoftwareAccomplishmentSummaryGenerator& sas_generator,
        SASRequiredSection section) const;

    /**
     * @brief Generate format compliance report
     * @param result Validation result to report on
     * @param output_path Output file path for HTML report
     * @return StatusCode indicating success or failure
     */
    StatusCode generateFormatComplianceReport(
        const SASFormatValidationResult& result,
        const std::string& output_path) const;

    /**
     * @brief Validate certification authority specific requirements
     * @param sas_generator The SAS generator instance
     * @param authority Certification authority (FAA, EASA, TCCA)
     * @return SASFormatValidationResult with authority specific findings
     */
    SASFormatValidationResult validateAuthoritySpecificFormat(
        const SoftwareAccomplishmentSummaryGenerator& sas_generator,
        const std::string& authority) const;

    /**
     * @brief Get section name string from enum
     * @param section Section enum value
     * @return Human readable section name
     */
    static std::string getSectionName(SASRequiredSection section);

    /**
     * @brief Get section description
     * @param section Section enum value
     * @return Section description per DO-178C
     */
    static std::string getSectionDescription(SASRequiredSection section);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    // Validation helpers
    bool validateSystemOverview(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
    bool validateSoftwareOverview(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
    bool validateCertificationConsiderations(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
    bool validateLifecycleSummary(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
    bool validateVerificationSummary(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
    bool validateCMSummary(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
    bool validateQASummary(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
    bool validateComplianceStatement(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
    bool validateSignatures(
        const SoftwareAccomplishmentSummaryGenerator& sas) const;
};

/**
 * @brief Extended SAS generator with Table A-10 format compliance
 *
 * This extended generator adds the missing Table A-10 required sections
 * and includes format validation before final output.
 */
class SASTableA10CompliantGenerator : public SoftwareAccomplishmentSummaryGenerator {
public:
    SASTableA10CompliantGenerator();
    ~SASTableA10CompliantGenerator();

    StatusCode initialize(const SASGeneratorConfig& config) override;

    /**
     * @brief Set software verification summary data
     * @param test_procedures_count Number of test procedures
     * @param test_cases_executed Total test cases executed
     * @param test_cases_passed Test cases passed
     * @param requirements_tested Requirements with test coverage
     * @param coverage_summary Structural coverage summary text
     */
    void setVerificationSummary(
        size_t test_procedures_count,
        size_t test_cases_executed,
        size_t test_cases_passed,
        size_t requirements_tested,
        const std::string& coverage_summary);

    /**
     * @brief Set software configuration management summary
     * @param baseline_id Current baseline identifier
     * @param total_cis Total configuration items
     * @param controlled_cis Configuration items under control
     * @param cm_tool CM tool used (e.g., Git)
     * @param cm_activities Summary of CM activities
     */
    void setCMSummary(
        const std::string& baseline_id,
        size_t total_cis,
        size_t controlled_cis,
        const std::string& cm_tool,
        const std::string& cm_activities);

    /**
     * @brief Set software quality assurance summary
     * @param audits_conducted Number of audits conducted
     * @param audits_passed Audits with no findings
     * @param findings_total Total findings identified
     * @param findings_closed Findings resolved
     * @param qa_activities Summary of QA activities
     */
    void setQASummary(
        size_t audits_conducted,
        size_t audits_passed,
        size_t findings_total,
        size_t findings_closed,
        const std::string& qa_activities);

    /**
     * @brief Set system overview information
     * @param system_description Description of the system
     * @param system_function System function summary
     * @param safety_classification Safety classification per SSA
     * @param interfaces External interfaces list
     */
    void setSystemOverview(
        const std::string& system_description,
        const std::string& system_function,
        const std::string& safety_classification,
        const std::vector<std::string>& interfaces);

    /**
     * @brief Generate Table A-10 compliant SAS with all required sections
     * @param format Export format
     * @param output_path Output file path
     * @param validate_before_output If true, validate format before writing
     * @return StatusCode indicating success or failure
     */
    StatusCode generateTableA10CompliantSAS(
        SASExportFormat format,
        const std::string& output_path,
        bool validate_before_output = true) const;

    /**
     * @brief Validate generated SAS meets Table A-10 format requirements
     * @return SASFormatValidationResult with compliance status
     */
    SASFormatValidationResult validateTableA10Compliance() const;

    /**
     * @brief Get the format validator instance
     * @return Reference to internal validator
     */
    const SASFormatValidator& getValidator() const;

    std::optional<double> getCustomSectionCompleteness(
        SASRequiredSection section) const override;

private:
    struct TableA10Data;
    std::unique_ptr<TableA10Data> tableA10Data_;
    std::unique_ptr<SASFormatValidator> validator_;

    // Generate extended sections
    std::string generateVerificationSummaryHTML() const;
    std::string generateCMSummaryHTML() const;
    std::string generateQASummaryHTML() const;
    std::string generateSystemOverviewHTML() const;
    std::string generateComplianceByDALHTML() const;

    // Generate complete Table A-10 compliant HTML
    std::string generateTableA10CompliantHTML() const;
};

} // namespace certification
} // namespace ap

#endif // SOFTWARE_ACCOMPLISHMENT_SUMMARY_GENERATOR_H
