#ifndef FORMAL_VERIFICATION_EVIDENCE_GENERATOR_H
#define FORMAL_VERIFICATION_EVIDENCE_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <optional>
#include <functional>
#include <filesystem>
#include <variant>
#include <future>

#include "ap_types.h"
#include "certification.h"
#include "formal_verification_integration.h"
#include "certification_artifacts_complete.h"
#include "requirements_traceability_matrix.h"
#include "structural_coverage_analyzer.h"
#include "system_safety_assessment.h"

namespace ap {
namespace certification {

/**
 * @brief Evidence generation configuration
 */
struct EvidenceGenerationConfig {
    // Output configuration
    std::string output_directory;
    std::string project_name;
    std::string project_version;
    DevelopmentAssuranceLevel dal_level;
    
    // Evidence types to generate
    bool generate_verification_reports = true;
    bool generate_coverage_reports = true;
    bool generate_traceability_matrix = true;
    bool generate_property_specifications = true;
    bool generate_tool_qualification = true;
    bool generate_assumption_documentation = true;
    bool generate_limitation_analysis = true;
    
    // Format options
    enum class OutputFormat {
        PDF,
        HTML,
        XML,
        JSON,
        LATEX,
        DOCX
    };
    std::vector<OutputFormat> output_formats = {OutputFormat::PDF, OutputFormat::HTML};
    
    // DO-178C specific options
    bool include_do333_supplement = true;  // Formal methods supplement
    bool include_independence_evidence = true;
    bool include_configuration_data = true;
    bool include_review_records = true;
    
    // Automation options
    bool auto_link_requirements = true;
    bool auto_generate_summaries = true;
    bool auto_validate_completeness = true;
    bool auto_generate_metrics = true;
};

/**
 * @brief Formal verification evidence artifact
 */
struct FormalVerificationArtifact {
    std::string artifact_id;
    std::string artifact_name;
    std::string artifact_type;  // "report", "specification", "proof", "certificate"
    std::string file_path;
    std::chrono::system_clock::time_point generation_date;
    std::string generated_by;
    std::string tool_version;
    
    // Content metadata
    std::vector<std::string> included_properties;
    std::vector<std::string> covered_requirements;
    std::vector<std::string> referenced_source_files;
    std::map<std::string, std::string> metadata;
    
    // Validation status
    bool validated = false;
    std::string validator;
    std::chrono::system_clock::time_point validation_date;
    std::vector<std::string> validation_issues;
    
    // DO-178C compliance
    std::string do178c_objective;
    std::string do333_section;
    bool satisfies_independence = false;
};

/**
 * @brief Evidence generation result
 */
struct EvidenceGenerationResult {
    bool success;
    std::vector<FormalVerificationArtifact> generated_artifacts;
    std::vector<std::string> warnings;
    std::vector<std::string> errors;
    
    // Generation metrics
    std::chrono::duration<double> generation_time;
    size_t total_properties_documented;
    size_t total_requirements_traced;
    double coverage_achieved;
    
    // Compliance status
    std::map<std::string, bool> do178c_objectives_satisfied;
    std::map<std::string, bool> do333_objectives_satisfied;
    std::vector<std::string> compliance_gaps;
};

/**
 * @brief Property documentation template
 */
struct PropertyDocumentation {
    std::string property_id;
    std::string property_name;
    std::string category;  // "safety", "liveness", "timing", "invariant"
    
    // Formal specification
    std::string formal_notation;  // "LTL", "CTL", "TCTL", "TLA+", "Z"
    std::string property_formula;
    std::string natural_language_description;
    
    // Justification
    std::string rationale;
    std::vector<std::string> derived_from_requirements;
    std::vector<std::string> safety_objectives;
    
    // Assumptions and constraints
    std::vector<std::string> assumptions;
    std::vector<std::string> environmental_constraints;
    std::vector<std::string> system_constraints;
    
    // Verification details
    std::string verification_approach;
    std::string verification_tool;
    std::map<std::string, std::string> tool_settings;
    
    // Results summary
    bool verified = false;
    std::string verification_result;
    std::optional<std::string> counter_example;
};

/**
 * @brief Tool qualification evidence
 */
struct ToolQualificationEvidence {
    std::string tool_name;
    std::string tool_version;
    std::string tool_vendor;
    std::string qualification_level;  // "TQL-1" to "TQL-5"
    
    // Tool details
    std::string tool_purpose;
    std::string tool_category;  // "verification", "development", "analysis"
    std::vector<std::string> tool_capabilities;
    
    // Qualification data
    std::string qualification_method;
    std::vector<std::string> qualification_tests;
    std::map<std::string, bool> test_results;
    std::string qualification_report_path;
    
    // Configuration control
    std::string executable_hash;
    std::map<std::string, std::string> configuration_parameters;
    std::vector<std::string> known_limitations;
    
    // Usage constraints
    std::vector<std::string> approved_use_cases;
    std::vector<std::string> prohibited_use_cases;
    DevelopmentAssuranceLevel max_dal_level;
};

/**
 * @brief Formal Verification Evidence Generator
 * 
 * Automatically generates DO-178C compliance artifacts for formal verification
 * activities, including evidence packages, reports, and documentation required
 * for certification under DO-178C with DO-333 supplement.
 */
class FormalVerificationEvidenceGenerator {
public:
    FormalVerificationEvidenceGenerator();
    ~FormalVerificationEvidenceGenerator();
    
    // Configuration
    StatusCode configure(const EvidenceGenerationConfig& config);
    EvidenceGenerationConfig getConfiguration() const;
    
    // Integration with verification tools
    StatusCode integrateVerificationResults(
        const std::vector<verification::FormalVerificationResult>& results);
    
    StatusCode integrateModel(const verification::FormalModel& model);
    
    StatusCode integratePropertySpecifications(
        const std::vector<verification::FormalSpecification>& specs);
    
    // Evidence generation
    EvidenceGenerationResult generateCompleteEvidencePackage();
    
    EvidenceGenerationResult generateVerificationReport(
        const std::vector<std::string>& property_ids);
    
    EvidenceGenerationResult generateCoverageReport(
        const std::string& component_name = "");
    
    EvidenceGenerationResult generateTraceabilityReport();
    
    EvidenceGenerationResult generatePropertySpecificationDocument();
    
    EvidenceGenerationResult generateToolQualificationPackage();
    
    // DO-178C specific artifacts
    EvidenceGenerationResult generateDO333ComplianceMatrix();
    
    EvidenceGenerationResult generateIndependenceEvidence();
    
    EvidenceGenerationResult generateReviewRecords();
    
    EvidenceGenerationResult generateAssumptionDocument();
    
    EvidenceGenerationResult generateLimitationAnalysis();
    
    // Property documentation
    StatusCode addPropertyDocumentation(const PropertyDocumentation& doc);
    
    StatusCode linkPropertyToRequirement(
        const std::string& property_id,
        const std::string& requirement_id);
    
    std::vector<PropertyDocumentation> getPropertyDocumentation() const;
    
    // Tool qualification
    StatusCode addToolQualification(const ToolQualificationEvidence& qual);
    
    std::vector<ToolQualificationEvidence> getQualifiedTools() const;
    
    bool isToolQualifiedForDAL(
        const std::string& tool_name,
        DevelopmentAssuranceLevel dal) const;
    
    // Validation and compliance checking
    std::vector<std::string> validateEvidenceCompleteness() const;
    
    std::map<std::string, bool> checkDO178CObjectiveSatisfaction() const;
    
    std::map<std::string, bool> checkDO333ObjectiveSatisfaction() const;
    
    std::vector<std::string> identifyComplianceGaps() const;
    
    // Metrics and reporting
    struct EvidenceMetrics {
        size_t total_properties;
        size_t verified_properties;
        size_t failed_properties;
        double property_coverage;
        double requirement_coverage;
        size_t total_artifacts_generated;
        std::map<std::string, size_t> artifacts_by_type;
        std::map<std::string, double> coverage_by_component;
    };
    
    EvidenceMetrics calculateMetrics() const;
    
    // Export and archival
    StatusCode exportToArchive(const std::string& archive_path) const;
    
    StatusCode importFromArchive(const std::string& archive_path);
    
    // Integration with other certification tools
    StatusCode integrateWithRTM(
        std::shared_ptr<RequirementsTraceabilityMatrix> rtm);
    
    StatusCode integrateWithCoverageAnalyzer(
        std::shared_ptr<StructuralCoverageAnalyzer> analyzer);
    
    StatusCode integrateWithSSA(
        std::shared_ptr<SystemSafetyAssessment> ssa);
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Evidence document builder
 */
class EvidenceDocumentBuilder {
public:
    EvidenceDocumentBuilder();
    ~EvidenceDocumentBuilder();
    
    // Document structure
    void setTitle(const std::string& title);
    void setProjectInfo(const std::string& name, const std::string& version);
    void setDALLevel(DevelopmentAssuranceLevel dal);
    void addAuthor(const std::string& name, const std::string& role);
    void setDate(const std::chrono::system_clock::time_point& date);
    
    // Content sections
    void addExecutiveSummary(const std::string& summary);
    void addIntroduction(const std::string& intro);
    void addScope(const std::string& scope);
    void addReferences(const std::vector<std::string>& references);
    
    // Verification content
    void addPropertySection(const PropertyDocumentation& property);
    void addVerificationResult(const verification::FormalVerificationResult& result);
    void addCoverageData(const std::string& component, double coverage);
    void addTraceabilityData(const std::map<std::string, std::vector<std::string>>& trace);
    
    // Tool qualification
    void addToolQualificationSection(const ToolQualificationEvidence& qual);
    
    // Compliance sections
    void addComplianceMatrix(const std::map<std::string, bool>& objectives);
    void addAssumptions(const std::vector<std::string>& assumptions);
    void addLimitations(const std::vector<std::string>& limitations);
    
    // Build document
    std::string buildHTML() const;
    std::string buildLaTeX() const;
    std::string buildMarkdown() const;
    bool buildPDF(const std::string& output_path) const;
    bool buildDOCX(const std::string& output_path) const;
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Evidence validation utilities
 */
class EvidenceValidation {
public:
    // Completeness checks
    static bool isPropertyDocumentationComplete(const PropertyDocumentation& doc);
    static bool isToolQualificationComplete(const ToolQualificationEvidence& qual);
    static bool isVerificationResultComplete(const verification::FormalVerificationResult& result);
    
    // Consistency checks
    static std::vector<std::string> checkPropertyConsistency(
        const PropertyDocumentation& doc,
        const verification::FormalSpecification& spec);
    
    static std::vector<std::string> checkToolConsistency(
        const ToolQualificationEvidence& qual,
        const std::string& actual_tool_version);
    
    // DO-178C compliance checks
    static std::vector<std::string> checkDO178CCompliance(
        const FormalVerificationArtifact& artifact,
        DevelopmentAssuranceLevel dal);
    
    static std::vector<std::string> checkDO333Compliance(
        const std::vector<PropertyDocumentation>& properties);
    
    // Independence checks
    static bool verifyIndependence(
        const std::string& developer,
        const std::string& verifier,
        DevelopmentAssuranceLevel dal);
};

/**
 * @brief Evidence generation templates
 */
class EvidenceTemplates {
public:
    // Report templates
    static std::string getVerificationReportTemplate();
    static std::string getCoverageReportTemplate();
    static std::string getTraceabilityReportTemplate();
    
    // Property documentation templates
    static PropertyDocumentation createSafetyPropertyTemplate();
    static PropertyDocumentation createLivenessPropertyTemplate();
    static PropertyDocumentation createTimingPropertyTemplate();
    
    // Tool qualification templates
    static ToolQualificationEvidence createModelCheckerQualificationTemplate();
    static ToolQualificationEvidence createTheoremProverQualificationTemplate();
    static ToolQualificationEvidence createStaticAnalyzerQualificationTemplate();
    
    // DO-178C/DO-333 templates
    static std::string getDO333ComplianceMatrixTemplate();
    static std::string getIndependenceEvidenceTemplate();
    static std::string getAssumptionDocumentTemplate();
};

} // namespace certification
} // namespace ap

#endif // FORMAL_VERIFICATION_EVIDENCE_GENERATOR_H