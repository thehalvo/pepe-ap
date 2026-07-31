#ifndef SSA_DOCUMENTATION_GENERATOR_H
#define SSA_DOCUMENTATION_GENERATOR_H

#include <string>
#include <memory>
#include <chrono>
#include <map>
#include <vector>
#include "system_safety_assessment.h"
#include "hazard_analysis_mapper.h"
#include "catastrophic_defect_tracker.h"

namespace ap {
namespace safety {

/**
 * @brief Comprehensive SSA documentation generator for ARP4754A compliance
 * 
 * Generates complete System Safety Assessment documentation including:
 * - Executive summary with key safety metrics
 * - Functional Hazard Assessment (FHA) artifacts
 * - Failure condition analysis with DAL allocation
 * - Common Cause Analysis (CCA) documentation
 * - Particular Risk Analysis (PRA) reports
 * - Interface requirements validation
 * - Fault tolerance strategy documentation
 * - Compliance evidence and traceability
 */
class SSADocumentationGenerator {
public:
    /**
     * @brief Constructor
     * @param ssa System safety assessment to document
     * @param hazard_mapper Optional hazard analysis mapper for defect tracking
     * @param defect_tracker Optional catastrophic defect tracker
     */
    SSADocumentationGenerator(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper = nullptr,
        std::shared_ptr<autopilot::safety::CatastrophicDefectTracker> defect_tracker = nullptr);
    
    ~SSADocumentationGenerator();
    
    /**
     * @brief Generate complete SSA documentation package
     * @param output_dir Output directory for all artifacts
     * @return true if generation successful
     */
    bool generateCompleteSSAPackage(const std::string& output_dir);
    
    /**
     * @brief Generate executive summary report
     * @param output_file Output file path
     * @return true if generation successful
     */
    bool generateExecutiveSummary(const std::string& output_file);
    
    /**
     * @brief Generate detailed FHA documentation with ARP4754A format
     * @param output_file Output file path
     * @param include_crew_actions Include crew action analysis
     * @return true if generation successful
     */
    bool generateFHADocument(const std::string& output_file, bool include_crew_actions = true);
    
    /**
     * @brief Generate failure condition analysis report
     * @param output_file Output file path
     * @param category_filter Optional filter by failure category
     * @return true if generation successful
     */
    bool generateFailureConditionAnalysis(
        const std::string& output_file,
        FailureConditionCategory category_filter = FailureConditionCategory::NO_SAFETY_EFFECT);
    
    /**
     * @brief Generate Common Cause Analysis documentation
     * @param output_file Output file path
     * @param include_mitigation_effectiveness Include effectiveness metrics
     * @return true if generation successful
     */
    bool generateCCADocument(const std::string& output_file, bool include_mitigation_effectiveness = true);
    
    /**
     * @brief Generate Particular Risk Analysis report
     * @param output_file Output file path
     * @param risk_type_filter Optional filter by risk type
     * @return true if generation successful
     */
    bool generatePRADocument(const std::string& output_file, const std::string& risk_type_filter = "");
    
    /**
     * @brief Generate interface requirements validation report
     * @param output_file Output file path
     * @param include_verification_evidence Include detailed evidence
     * @return true if generation successful
     */
    bool generateInterfaceRequirementsReport(const std::string& output_file, bool include_verification_evidence = true);
    
    /**
     * @brief Generate fault tolerance documentation
     * @param output_file Output file path
     * @return true if generation successful
     */
    bool generateFaultToleranceReport(const std::string& output_file);
    
    /**
     * @brief Generate DAL allocation justification report
     * @param output_file Output file path
     * @return true if generation successful
     */
    bool generateDALJustificationReport(const std::string& output_file);
    
    /**
     * @brief Generate compliance evidence package
     * @param output_dir Output directory for evidence files
     * @return true if generation successful
     */
    bool generateComplianceEvidence(const std::string& output_dir);
    
    /**
     * @brief Generate certification deliverable checklist
     * @param output_file Output file path
     * @return true if generation successful
     */
    bool generateCertificationChecklist(const std::string& output_file);
    
    /**
     * @brief Generate traceability matrix from hazards to requirements
     * @param output_file Output file path
     * @return true if generation successful
     */
    bool generateHazardTraceabilityMatrix(const std::string& output_file);
    
    /**
     * @brief Generate safety metrics dashboard
     * @param output_file Output file path
     * @return true if generation successful
     */
    bool generateSafetyMetricsDashboard(const std::string& output_file);
    
    /**
     * @brief Set custom document header information
     * @param document_id Document identification number
     * @param version Document version
     * @param author Document author
     * @param organization Organization name
     */
    void setDocumentHeader(
        const std::string& document_id,
        const std::string& version,
        const std::string& author,
        const std::string& organization);
    
    /**
     * @brief Enable or disable detailed mode (includes all sub-analyses)
     * @param enable Enable detailed documentation
     */
    void setDetailedMode(bool enable) { detailed_mode_ = enable; }
    
    /**
     * @brief Set output format preferences
     * @param format Output format ("PDF", "HTML", "DOCX", "MARKDOWN")
     */
    void setOutputFormat(const std::string& format) { output_format_ = format; }
    
    /**
     * @brief Get generation statistics
     * @return Map of statistics (pages generated, warnings, etc.)
     */
    std::map<std::string, int> getGenerationStatistics() const { return generation_stats_; }

private:
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper_;
    std::shared_ptr<autopilot::safety::CatastrophicDefectTracker> defect_tracker_;
    
    // Document configuration
    std::string document_id_;
    std::string document_version_;
    std::string document_author_;
    std::string organization_;
    bool detailed_mode_;
    std::string output_format_;
    
    // Generation statistics
    std::map<std::string, int> generation_stats_;
    
    // Helper methods
    std::string generateDocumentHeader(const std::string& title) const;
    std::string generateDocumentFooter() const;
    std::string getCurrentDateTime() const;
    std::string formatFailureCategory(FailureConditionCategory category) const;
    std::string formatProbabilityRequirement(double probability) const;
    std::string generateTableOfContents(const std::vector<std::string>& sections) const;
    
    // Analysis helpers
    double calculateSystemReliability() const;
    double calculateCatastrophicRisk() const;
    int countUnmitigatedHazards() const;
    std::vector<std::string> identifyComplianceGaps() const;
    
    // Format converters
    bool convertToHTML(const std::string& markdown_file, const std::string& html_file);
    bool convertToPDF(const std::string& html_file, const std::string& pdf_file);
    bool convertToDOCX(const std::string& markdown_file, const std::string& docx_file);
};

/**
 * @brief Factory for creating standard SSA documentation sets
 */
class SSADocumentationFactory {
public:
    /**
     * @brief Create DO-178C/ARP4754A compliant documentation package
     * @param ssa System safety assessment
     * @param output_dir Output directory
     * @return true if successful
     */
    static bool createDO178CPackage(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        const std::string& output_dir);
    
    /**
     * @brief Create EASA/FAA certification submission package
     * @param ssa System safety assessment
     * @param output_dir Output directory
     * @param certification_basis Certification basis reference
     * @return true if successful
     */
    static bool createCertificationPackage(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        const std::string& output_dir,
        const std::string& certification_basis);
    
    /**
     * @brief Create internal review documentation set
     * @param ssa System safety assessment
     * @param output_dir Output directory
     * @return true if successful
     */
    static bool createInternalReviewPackage(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        const std::string& output_dir);
};

} // namespace safety
} // namespace ap

#endif // SSA_DOCUMENTATION_GENERATOR_H