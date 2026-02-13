#ifndef SSA_ARTIFACT_GENERATOR_COMPLETE_H
#define SSA_ARTIFACT_GENERATOR_COMPLETE_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <fstream>
#include "ssa_documentation_generator.h"
#include "fha_artifact_generator.h"
#include "common_mode_analysis.h"
#include "hazard_analysis_mapper.h"
#include "requirements_traceability_matrix.h"

namespace ap {
namespace safety {

/**
 * @brief Complete SSA artifact generator for ARP4754A compliance
 * 
 * Generates all required System Safety Assessment artifacts including:
 * - Functional Hazard Assessment (FHA)
 * - Preliminary System Safety Assessment (PSSA)
 * - System Safety Assessment (SSA)
 * - Common Cause Analysis (CCA)
 * - Failure Modes and Effects Analysis (FMEA)
 * - Fault Tree Analysis (FTA)
 * - Particular Risk Analysis (PRA)
 */
class SSAArtifactGeneratorComplete {
public:
    /**
     * @brief FMEA record structure
     */
    struct FMEARecord {
        std::string component_id;
        std::string component_name;
        std::string failure_mode;
        std::string failure_cause;
        std::string local_effect;
        std::string system_effect;
        std::string detection_method;
        std::string compensating_provisions;
        FailureConditionCategory severity;
        double failure_rate;
        double detection_probability;
        std::string mitigation_actions;
        bool is_single_point_failure;
    };
    
    /**
     * @brief Fault Tree Analysis event
     */
    struct FTAEvent {
        std::string event_id;
        std::string event_name;
        std::string event_type; // basic, intermediate, top
        std::string gate_type;  // AND, OR, XOR, PRIORITY_AND
        double probability;
        std::vector<std::string> input_events;
        std::string description;
        bool is_common_cause;
    };
    
    /**
     * @brief PSSA assessment result
     */
    struct PSSAResult {
        std::string system_function;
        std::vector<std::string> allocated_dal_components;
        std::map<std::string, DesignAssuranceLevel> component_dal_allocation;
        std::vector<std::string> architectural_assumptions;
        std::vector<std::string> independence_requirements;
        bool meets_safety_objectives;
        std::string rationale;
    };
    
    /**
     * @brief SSA compliance checklist
     */
    struct SSAComplianceItem {
        std::string item_id;
        std::string arp4754a_reference;
        std::string description;
        bool is_complete;
        std::string evidence_location;
        std::string responsible_party;
        std::chrono::system_clock::time_point due_date;
        std::string verification_method;
    };

    SSAArtifactGeneratorComplete();
    ~SSAArtifactGeneratorComplete();
    
    /**
     * @brief Initialize with project information
     * @param project_name Project name
     * @param aircraft_type Aircraft type/model
     * @param certification_basis Certification basis
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name,
                         const std::string& aircraft_type,
                         const std::string& certification_basis);
    
    /**
     * @brief Generate complete SSA package
     * @param output_directory Output directory for all artifacts
     * @return true if successful
     */
    bool generateCompleteSSAPackage(const std::string& output_directory);
    
    /**
     * @brief Generate Functional Hazard Assessment
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateFHA(const std::string& output_file);
    
    /**
     * @brief Generate Preliminary System Safety Assessment
     * @param output_file Output file path
     * @return true if successful
     */
    bool generatePSSA(const std::string& output_file);
    
    /**
     * @brief Generate System Safety Assessment
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateSSA(const std::string& output_file);
    
    /**
     * @brief Generate Failure Modes and Effects Analysis
     * @param output_file Output file path
     * @param component_filter Optional component filter
     * @return true if successful
     */
    bool generateFMEA(const std::string& output_file,
                     const std::string& component_filter = "");
    
    /**
     * @brief Generate Fault Tree Analysis
     * @param output_file Output file path
     * @param top_event Top event to analyze
     * @return true if successful
     */
    bool generateFTA(const std::string& output_file,
                    const std::string& top_event);
    
    /**
     * @brief Generate Common Cause Analysis report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateCCA(const std::string& output_file);
    
    /**
     * @brief Generate Particular Risk Analysis
     * @param output_file Output file path
     * @param risk_types Types of risks to analyze
     * @return true if successful
     */
    bool generatePRA(const std::string& output_file,
                    const std::vector<std::string>& risk_types);
    
    /**
     * @brief Add FMEA record
     * @param record FMEA record
     * @return Status code
     */
    StatusCode addFMEARecord(const FMEARecord& record);
    
    /**
     * @brief Add FTA event
     * @param event FTA event
     * @return Status code
     */
    StatusCode addFTAEvent(const FTAEvent& event);
    
    /**
     * @brief Add PSSA result
     * @param result PSSA assessment result
     * @return Status code
     */
    StatusCode addPSSAResult(const PSSAResult& result);
    
    /**
     * @brief Calculate system reliability
     * @return System reliability value
     */
    double calculateSystemReliability() const;
    
    /**
     * @brief Get ARP4754A compliance checklist
     * @return Compliance checklist items
     */
    std::vector<SSAComplianceItem> getComplianceChecklist() const;
    
    /**
     * @brief Check if all SSA artifacts are complete
     * @return true if complete
     */
    bool areAllArtifactsComplete() const;
    
    /**
     * @brief Generate executive summary
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateExecutiveSummary(const std::string& output_file);
    
    /**
     * @brief Integration with other certification tools
     */
    void integrateWithFHA(std::shared_ptr<FHAArtifactGenerator> fha_generator);
    void integrateWithCCA(std::shared_ptr<CommonModeAnalysis> cca_analyzer);
    void integrateWithRTM(std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm);
    void integrateWithHazardMapper(std::shared_ptr<autopilot::safety::HazardAnalysisMapper> mapper);
    
    /**
     * @brief Generate certification evidence matrix
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateCertificationEvidenceMatrix(const std::string& output_file);

    /**
     * @brief Generate ARP4754A compliance checklist
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateComplianceChecklist(const std::string& output_file);
    
    /**
     * @brief Validate SSA completeness
     * @return Vector of validation issues
     */
    std::vector<std::string> validateSSACompleteness() const;

private:
    // Configuration
    std::string project_name_;
    std::string aircraft_type_;
    std::string certification_basis_;
    std::chrono::system_clock::time_point generation_timestamp_;
    
    // SSA data
    std::vector<FMEARecord> fmea_records_;
    std::map<std::string, FTAEvent> fta_events_;
    std::vector<PSSAResult> pssa_results_;
    std::vector<SSAComplianceItem> compliance_checklist_;
    
    // External integrations
    std::shared_ptr<SSADocumentationGenerator> ssa_doc_generator_;
    std::shared_ptr<FHAArtifactGenerator> fha_generator_;
    std::shared_ptr<CommonModeAnalysis> cca_analyzer_;
    std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper_;
    
    // Helper methods
    std::string generateDocumentHeader(const std::string& title, 
                                     const std::string& doc_type) const;
    std::string generateTimestamp() const;
    std::string formatSeverity(FailureConditionCategory severity) const;
    
    // FMEA analysis helpers
    void analyzeSinglePointFailures();
    void calculateRiskPriorityNumbers();
    std::vector<FMEARecord> getHighRiskFailures() const;
    
    // FTA analysis helpers
    void buildFaultTree(const std::string& top_event);
    double calculateEventProbability(const std::string& event_id);
    std::vector<std::string> findMinimalCutSets(const std::string& top_event);
    
    // Report generation helpers
    std::string generateFMEATable(const std::vector<FMEARecord>& records) const;
    std::string generateFTADiagram(const std::string& top_event) const;
    std::string generatePSSASummary() const;
    void generateComplianceMatrix(std::ofstream& file) const;
    
    // Validation helpers
    bool validateFMEACompleteness() const;
    bool validateFTAConsistency() const;
    bool validatePSSAAllocation() const;
    bool checkDALAllocationConsistency() const;

    // Count helper
    size_t countBasicEvents() const;
};

/**
 * @brief SSA report templates factory
 */
class SSATemplateFactory {
public:
    /**
     * @brief Create standard FHA template
     * @return FHA template content
     */
    static std::string createFHATemplate();
    
    /**
     * @brief Create standard PSSA template
     * @return PSSA template content
     */
    static std::string createPSSATemplate();
    
    /**
     * @brief Create standard SSA template
     * @return SSA template content
     */
    static std::string createSSATemplate();
    
    /**
     * @brief Create FMEA worksheet template
     * @return FMEA template content
     */
    static std::string createFMEATemplate();
    
    /**
     * @brief Create FTA report template
     * @return FTA template content
     */
    static std::string createFTATemplate();
    
    /**
     * @brief Populate template with data
     * @param template_content Template content
     * @param data Data to populate
     * @return Populated template
     */
    static std::string populateTemplate(const std::string& template_content,
                                      const std::map<std::string, std::string>& data);
};

/**
 * @brief SSA validation utilities
 */
class SSAValidationUtils {
public:
    /**
     * @brief Validate FHA against ARP4761 guidelines
     * @param fha_content FHA document content
     * @return Validation issues
     */
    static std::vector<std::string> validateFHA(const std::string& fha_content);

    /**
     * @brief Validate FMEA completeness
     * @param fmea_records FMEA records
     * @return Validation issues
     */
    static std::vector<std::string> validateFMEA(
        const std::vector<SSAArtifactGeneratorComplete::FMEARecord>& fmea_records);

    /**
     * @brief Check DAL allocation consistency
     * @param pssa_results PSSA results
     * @param system_architecture System architecture
     * @return true if consistent
     */
    static bool checkDALConsistency(
        const std::vector<SSAArtifactGeneratorComplete::PSSAResult>& pssa_results,
        const std::string& system_architecture);

    /**
     * @brief Validate fault tree logic
     * @param fta_events FTA events
     * @param top_event Top event ID
     * @return Validation issues
     */
    static std::vector<std::string> validateFaultTree(
        const std::map<std::string, SSAArtifactGeneratorComplete::FTAEvent>& fta_events,
        const std::string& top_event);
};

} // namespace safety
} // namespace ap

#endif // SSA_ARTIFACT_GENERATOR_COMPLETE_H