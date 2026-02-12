/**
 * @file automated_certification_report_builder.h
 * @brief Automated Certification Report Builder for DO-178C Compliance
 *
 * This module provides a comprehensive automated system for building
 * complete certification report packages including all required DO-178C
 * evidence, traceability, and compliance documentation.
 *
 * Key Features:
 * - Automated evidence collection from all tools
 * - DO-178C document generation (SDP, SVP, etc.)
 * - Complete certification package assembly
 * - Compliance checking and validation
 * - Multi-format professional reports
 *
 * Requirements Addressed:
 * - Automated structural coverage report generation
 * - Requirements traceability matrix generation
 * - DO-178C compliance documentation
 * - Certification evidence packaging
 */

#ifndef AUTOMATED_CERTIFICATION_REPORT_BUILDER_H
#define AUTOMATED_CERTIFICATION_REPORT_BUILDER_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include "ap_types.h"
#include "certification.h"
#include "coverage_rtm_integration.h"
#include "automated_coverage_report_generator.h"
#include "issue_anomaly_tracker.h"
#include "system_safety_assessment.h"

namespace ap {
namespace certification {

/**
 * @brief DO-178C document types
 */
enum class DO178CDocument {
    PSAC,    // Plan for Software Aspects of Certification
    SDP,     // Software Development Plan
    SVP,     // Software Verification Plan
    SCMP,    // Software Configuration Management Plan
    SQAP,    // Software Quality Assurance Plan
    SRD,     // Software Requirements Document
    SDD,     // Software Design Document
    SCS,     // Source Code Standards
    SVCP,    // Software Verification Cases and Procedures
    SVR,     // Software Verification Results
    SCI,     // Software Configuration Index
    SAS,     // Software Accomplishment Summary
    RTM,     // Requirements Traceability Matrix
    COVERAGE // Structural Coverage Analysis
};

/**
 * @brief Certification package configuration
 */
struct CertificationPackageConfig {
    std::string project_name;
    std::string project_version;
    std::string company_name;
    std::string certification_authority;  // FAA, EASA, etc.
    std::string aircraft_model;
    std::string system_name;

    DesignAssuranceLevel dal_level;
    std::string certification_basis;  // DO-178C, ED-12C, etc.

    // Document generation options
    std::vector<DO178CDocument> documents_to_generate;
    bool include_all_evidence = true;
    bool include_test_results = true;
    bool include_coverage_data = true;
    bool include_issue_reports = true;
    bool include_review_records = true;

    // Formatting options
    std::string document_template_dir;
    bool use_company_branding = true;
    std::string output_format = "PDF";  // PDF, DOCX, HTML

    // Compliance checking
    bool perform_completeness_check = true;
    bool validate_traceability = true;
    bool check_open_issues = true;
};

/**
 * @brief Certification evidence item
 */
struct CertificationEvidence {
    std::string evidence_id;
    std::string evidence_type;  // test_result, review_record, analysis_report
    std::string description;
    std::string file_path;
    std::string referenced_requirement;
    std::string referenced_objective;  // DO-178C objective
    TimePoint creation_date;
    std::string author;
    bool approved = false;
};

/**
 * @brief Certification report section
 */
struct CertificationReportSection {
    std::string section_id;
    std::string section_title;
    std::string section_number;
    std::string content;
    std::vector<std::string> subsections;
    std::vector<CertificationEvidence> evidence_items;
    std::map<std::string, std::string> references;
    bool mandatory_for_dal;
};

/**
 * @brief Certification package build result
 */
struct CertificationPackageBuildResult {
    bool success;
    std::vector<std::string> generated_documents;
    std::vector<std::string> evidence_files;
    std::string package_archive;

    // Validation results
    size_t total_requirements;
    size_t verified_requirements;
    size_t total_objectives;
    size_t satisfied_objectives;

    // Issues found
    std::vector<std::string> completeness_issues;
    std::vector<std::string> traceability_issues;
    std::vector<std::string> compliance_issues;

    TimePoint build_timestamp;
    std::string build_log;
};

/**
 * @brief Automated Certification Report Builder
 *
 * Central system for building complete DO-178C certification
 * packages with all required documentation and evidence.
 */
class AutomatedCertificationReportBuilder {
public:
    AutomatedCertificationReportBuilder();
    ~AutomatedCertificationReportBuilder();

    /**
     * @brief Initialize with configuration
     * @param config Certification package configuration
     * @return Status code
     */
    StatusCode initialize(const CertificationPackageConfig& config);

    /**
     * @brief Set component integrations
     */
    void setCoverageRTMIntegration(std::shared_ptr<CoverageRTMIntegration> integration);
    void setCoverageReportGenerator(std::shared_ptr<AutomatedCoverageReportGenerator> generator);
    void setIssueTracker(std::shared_ptr<IssueAnomalyTracker> tracker);
    void setSSA(std::shared_ptr<SystemSafetyAssessment> ssa);

    /**
     * @brief Build complete certification package
     * @param output_dir Output directory for package
     * @return Build result with generated files
     */
    CertificationPackageBuildResult buildCertificationPackage(const std::string& output_dir);

    /**
     * @brief Generate specific DO-178C document
     * @param document Document type
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateDO178CDocument(DO178CDocument document, const std::string& output_file);

    /**
     * @brief Collect all certification evidence
     * @return Vector of evidence items
     */
    std::vector<CertificationEvidence> collectCertificationEvidence();

    /**
     * @brief Validate certification readiness
     * @return Validation issues (empty if ready)
     */
    std::vector<std::string> validateCertificationReadiness();

    /**
     * @brief Generate certification checklist
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateCertificationChecklist(const std::string& output_file);

    /**
     * @brief Generate objective compliance matrix
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateObjectiveComplianceMatrix(const std::string& output_file);

    /**
     * @brief Schedule automated builds
     * @param schedule Build schedule (daily, weekly, etc.)
     * @param output_dir Output directory
     * @param callback Completion callback
     */
    void scheduleAutomatedBuilds(const std::string& schedule,
                                const std::string& output_dir,
                                std::function<void(const CertificationPackageBuildResult&)> callback);

    /**
     * @brief Get build progress
     * @return Progress percentage (0-100)
     */
    double getBuildProgress() const;

    /**
     * @brief Cancel ongoing build
     */
    void cancelBuild();

private:
    // Configuration
    CertificationPackageConfig config_;

    // Component integrations
    std::shared_ptr<CoverageRTMIntegration> coverage_rtm_;
    std::shared_ptr<AutomatedCoverageReportGenerator> coverage_generator_;
    std::shared_ptr<IssueAnomalyTracker> issue_tracker_;
    std::shared_ptr<SystemSafetyAssessment> ssa_;

    // Build state
    std::atomic<bool> build_in_progress_;
    std::atomic<double> current_progress_;
    std::thread build_thread_;

    // Evidence cache
    std::vector<CertificationEvidence> evidence_cache_;
    TimePoint evidence_cache_time_;

    // Document generators
    bool generatePSAC(const std::string& output_file);
    bool generateSDP(const std::string& output_file);
    bool generateSVP(const std::string& output_file);
    bool generateSCMP(const std::string& output_file);
    bool generateSQAP(const std::string& output_file);
    bool generateSRD(const std::string& output_file);
    bool generateSDD(const std::string& output_file);
    bool generateSCS(const std::string& output_file);
    bool generateSVCP(const std::string& output_file);
    bool generateSVR(const std::string& output_file);
    bool generateSCI(const std::string& output_file);
    bool generateSAS(const std::string& output_file);

    // Helper methods
    void collectRequirementsData(std::vector<CertificationReportSection>& sections);
    void collectDesignData(std::vector<CertificationReportSection>& sections);
    void collectVerificationData(std::vector<CertificationReportSection>& sections);
    void collectCoverageData(std::vector<CertificationReportSection>& sections);
    void collectConfigurationData(std::vector<CertificationReportSection>& sections);

    // Validation helpers
    std::vector<std::string> checkRequirementsCompleteness();
    std::vector<std::string> checkVerificationCompleteness();
    std::vector<std::string> checkCoverageCompleteness();
    std::vector<std::string> checkOpenIssues();

    // Document formatting
    std::string formatDocument(const std::vector<CertificationReportSection>& sections,
                              DO178CDocument document_type);
    std::string formatPSACDocument(const std::vector<CertificationReportSection>& sections);
    std::string generateTableOfContents(const std::vector<CertificationReportSection>& sections);
    std::string generateSignatureBlock();
    std::string generateRevisionHistory();
};

/**
 * @brief DO-178C objective tracker
 */
class DO178CObjectiveTracker {
public:
    /**
     * @brief Track objective satisfaction
     * @param objective_id DO-178C objective ID (e.g., "A-1", "A-7.1")
     * @param evidence Evidence for satisfaction
     * @return Status code
     */
    StatusCode trackObjective(const std::string& objective_id,
                             const CertificationEvidence& evidence);

    /**
     * @brief Get objective status
     * @param objective_id Objective ID
     * @return Satisfaction status
     */
    struct ObjectiveStatus {
        std::string objective_id;
        std::string description;
        std::string table_reference;  // Table A-1, A-7, etc.
        bool applicable_dal_a;
        bool applicable_dal_b;
        bool applicable_dal_c;
        bool satisfied;
        std::vector<std::string> evidence_ids;
        std::string notes;
    };
    ObjectiveStatus getObjectiveStatus(const std::string& objective_id) const;

    /**
     * @brief Get all objectives for DAL level
     * @param dal_level DAL level
     * @return List of applicable objectives
     */
    std::vector<ObjectiveStatus> getObjectivesForDAL(DesignAssuranceLevel dal_level) const;

    /**
     * @brief Generate objective compliance report
     * @param dal_level DAL level
     * @return Compliance report content
     */
    std::string generateComplianceReport(DesignAssuranceLevel dal_level) const;

    /**
     * @brief Get unsatisfied objectives
     * @param dal_level DAL level
     * @return List of unsatisfied objectives
     */
    std::vector<ObjectiveStatus> getUnsatisfiedObjectives(DesignAssuranceLevel dal_level) const;

private:
    std::map<std::string, ObjectiveStatus> objectives_;
    std::map<std::string, std::vector<CertificationEvidence>> objective_evidence_;

    void initializeDO178CObjectives();
};

/**
 * @brief Certification document template manager
 */
class CertificationDocumentTemplates {
public:
    /**
     * @brief Load document template
     * @param document Document type
     * @param template_file Template file path
     * @return true if loaded successfully
     */
    static bool loadTemplate(DO178CDocument document, const std::string& template_file);

    /**
     * @brief Get default template
     * @param document Document type
     * @param dal_level DAL level
     * @return Template content
     */
    static std::string getDefaultTemplate(DO178CDocument document,
                                         DesignAssuranceLevel dal_level);

    /**
     * @brief Apply template variables
     * @param template_content Template content
     * @param variables Variable substitutions
     * @return Processed template
     */
    static std::string applyTemplateVariables(const std::string& template_content,
                                             const std::map<std::string, std::string>& variables);

    /**
     * @brief Validate document structure
     * @param document_content Document content
     * @param document_type Document type
     * @return Validation errors (empty if valid)
     */
    static std::vector<std::string> validateDocumentStructure(
        const std::string& document_content,
        DO178CDocument document_type);
};

/**
 * @brief Certification package archiver
 */
class CertificationPackageArchiver {
public:
    /**
     * @brief Create certification package archive
     * @param package_dir Package directory
     * @param archive_file Output archive file
     * @param include_source Include source code
     * @return true if successful
     */
    static bool createPackageArchive(const std::string& package_dir,
                                    const std::string& archive_file,
                                    bool include_source = false);

    /**
     * @brief Create incremental package
     * @param base_package Previous package
     * @param new_items New/updated items
     * @param delta_file Delta package file
     * @return true if successful
     */
    static bool createDeltaPackage(const std::string& base_package,
                                  const std::vector<std::string>& new_items,
                                  const std::string& delta_file);

    /**
     * @brief Verify package integrity
     * @param package_file Package file
     * @return Verification errors (empty if valid)
     */
    static std::vector<std::string> verifyPackageIntegrity(const std::string& package_file);

    /**
     * @brief Generate package manifest
     * @param package_dir Package directory
     * @return Manifest content
     */
    static std::string generatePackageManifest(const std::string& package_dir);
};

} // namespace certification
} // namespace ap

#endif // AUTOMATED_CERTIFICATION_REPORT_BUILDER_H