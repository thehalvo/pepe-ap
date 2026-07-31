/**
 * @file arp4754a_ssa_template_generator.h
 * @brief ARP4754A System Safety Assessment Template Generator
 *
 * This module generates complete SSA documentation templates compliant
 * with ARP4754A guidelines for aircraft system certification.
 *
 * Key Features:
 * - Complete FHA, PSSA, SSA document templates
 * - FMEA/FMECA automation
 * - Common Cause Analysis (CCA) templates
 * - Fault Tree Analysis (FTA) integration
 * - Safety requirement derivation
 *
 * Requirements Addressed:
 * - System Safety Assessment completion
 * - SSA document automation
 * - ARP4754A compliance templates
 */

#ifndef ARP4754A_SSA_TEMPLATE_GENERATOR_H
#define ARP4754A_SSA_TEMPLATE_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include "certification_types.h"
#include "system_safety_assessment.h"

namespace autopilot {
namespace certification {

using ap::safety::FailureConditionCategory;

/**
 * @enum SSADocumentType
 * @brief Types of SSA documents per ARP4754A
 */
enum class SSADocumentType {
    FHA,            // Functional Hazard Assessment
    PSSA,           // Preliminary System Safety Assessment
    SSA,            // System Safety Assessment
    FMEA,           // Failure Modes and Effects Analysis
    FMECA,          // Failure Modes, Effects and Criticality Analysis
    FTA,            // Fault Tree Analysis
    CCA,            // Common Cause Analysis
    ZSA,            // Zonal Safety Analysis
    PRA             // Particular Risk Analysis
};

/**
 * @struct HazardClassification
 * @brief Hazard classification per ARP4754A
 */
struct HazardClassification {
    std::string id;
    std::string description;
    FailureConditionCategory category;
    std::string probability_requirement;
    float probability_value;
    std::vector<std::string> effects;
    std::vector<std::string> mitigations;
    DALLevel assigned_dal;
};

/**
 * @struct FailureMode
 * @brief Failure mode for FMEA/FMECA
 */
struct FailureMode {
    std::string component_id;
    std::string failure_mode;
    std::string failure_cause;
    std::string local_effect;
    std::string system_effect;
    std::string detection_method;
    FailureConditionCategory severity;
    float occurrence_rate;
    float detection_probability;
    float risk_priority_number;
    std::vector<std::string> corrective_actions;
};

/**
 * @struct CommonCauseEvent
 * @brief Common cause event for CCA
 */
struct CommonCauseEvent {
    std::string event_id;
    std::string description;
    std::string cause_type; // Zonal, Environmental, Design, etc.
    std::vector<std::string> affected_systems;
    std::string independence_analysis;
    std::vector<std::string> design_mitigations;
    bool independence_verified;
};

/**
 * @struct FaultTreeNode
 * @brief Node in fault tree analysis
 */
struct FaultTreeNode {
    std::string node_id;
    std::string description;
    std::string gate_type; // AND, OR, etc.
    float probability;
    std::vector<std::string> child_nodes;
    bool is_basic_event;
    std::string failure_rate_source;
};

/**
 * @struct SSAConfiguration
 * @brief Configuration for SSA document generation
 */
struct SSAConfiguration {
    std::string aircraft_type;
    std::string system_name;
    std::string system_description;
    std::string certification_basis;

    // Document options
    bool include_quantitative_analysis{true};
    bool include_fault_trees{true};
    bool include_fmeca_rpn{true};
    bool include_zonal_analysis{true};

    // Analysis parameters
    float flight_hours_per_year{3000.0f};
    float aircraft_life_years{30.0f};
    float dispatch_reliability_target{0.99f};

    // Compliance standards
    std::vector<std::string> applicable_regulations;
    std::vector<std::string> applicable_acs;
};

/**
 * @class ARP4754ASSATemplateGenerator
 * @brief Generates complete SSA documentation per ARP4754A
 */
class ARP4754ASSATemplateGenerator {
public:
    ARP4754ASSATemplateGenerator();
    ~ARP4754ASSATemplateGenerator();

    /**
     * @brief Configure SSA generation
     * @param config SSA configuration
     */
    void configure(const SSAConfiguration& config);

    /**
     * @brief Generate complete SSA document package
     * @param output_dir Output directory for documents
     * @return List of generated files
     */
    std::vector<std::string> generateCompleteSSAPackage(const std::string& output_dir);

    /**
     * @brief Generate Functional Hazard Assessment
     * @param output_path Output file path
     * @return Success status
     */
    bool generateFHA(const std::string& output_path);

    /**
     * @brief Generate Preliminary System Safety Assessment
     * @param output_path Output file path
     * @return Success status
     */
    bool generatePSSA(const std::string& output_path);

    /**
     * @brief Generate System Safety Assessment
     * @param output_path Output file path
     * @return Success status
     */
    bool generateSSA(const std::string& output_path);

    /**
     * @brief Generate FMEA/FMECA
     * @param output_path Output file path
     * @param include_criticality Include criticality analysis
     * @return Success status
     */
    bool generateFMEA(const std::string& output_path, bool include_criticality = true);

    /**
     * @brief Generate Common Cause Analysis
     * @param output_path Output file path
     * @return Success status
     */
    bool generateCCA(const std::string& output_path);

    /**
     * @brief Generate Fault Tree Analysis
     * @param hazard_id Hazard to analyze
     * @param output_path Output file path
     * @return Success status
     */
    bool generateFTA(const std::string& hazard_id, const std::string& output_path);

    /**
     * @brief Add hazard to FHA
     * @param hazard Hazard classification
     */
    void addHazard(const HazardClassification& hazard);

    /**
     * @brief Add failure mode to FMEA
     * @param failure_mode Failure mode data
     */
    void addFailureMode(const FailureMode& failure_mode);

    /**
     * @brief Add common cause event
     * @param event Common cause event
     */
    void addCommonCauseEvent(const CommonCauseEvent& event);

    /**
     * @brief Build fault tree
     * @param root_event Root event description
     * @return Root node of fault tree
     */
    FaultTreeNode buildFaultTree(const std::string& root_event);

    /**
     * @brief Calculate system reliability
     * @return System reliability metrics
     */
    std::map<std::string, float> calculateSystemReliability() const;

    /**
     * @brief Validate SSA completeness
     * @return Validation result with gaps
     */
    std::pair<bool, std::vector<std::string>> validateSSACompleteness() const;

    /**
     * @brief Generate safety requirements
     * @return List of derived safety requirements
     */
    std::vector<std::string> generateSafetyRequirements() const;

    /**
     * @brief Import hazards from external source
     * @param file_path Import file path
     * @return Number of hazards imported
     */
    size_t importHazards(const std::string& file_path);

    /**
     * @brief Generate compliance matrix
     * @param output_path Output file path
     * @return Success status
     */
    bool generateComplianceMatrix(const std::string& output_path);

    /**
     * @brief Set custom template
     * @param doc_type Document type
     * @param template_path Path to custom template
     */
    void setCustomTemplate(SSADocumentType doc_type, const std::string& template_path);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl;

    // Document generation helpers
    std::string generateFHAContent() const;
    std::string generatePSSAContent() const;
    std::string generateSSAContent() const;
    std::string generateFMEAContent(bool include_criticality) const;
    std::string generateCCAContent() const;
    std::string generateFTAContent(const std::string& hazard_id) const;

    // Analysis helpers
    void performHazardAnalysis();
    void deriveDALAllocations();
    void calculateFailureRates();
    void verifyIndependence();

    // Formatting helpers
    std::string formatHazardTable() const;
    std::string formatFMEATable() const;
    std::string formatComplianceMatrix() const;
};

/**
 * @class FHAGenerator
 * @brief Specialized generator for Functional Hazard Assessment
 */
class FHAGenerator {
public:
    FHAGenerator();

    /**
     * @brief Set aircraft function
     * @param function_id Function identifier
     * @param description Function description
     */
    void setAircraftFunction(const std::string& function_id,
                           const std::string& description);

    /**
     * @brief Add failure condition
     * @param condition Failure condition description
     * @param phase Flight phase
     * @param effects Effects on aircraft/crew/passengers
     * @return Failure condition ID
     */
    std::string addFailureCondition(const std::string& condition,
                                  const std::string& phase,
                                  const std::vector<std::string>& effects);

    /**
     * @brief Classify failure condition
     * @param condition_id Failure condition ID
     * @param category Failure category
     * @param rationale Classification rationale
     */
    void classifyFailureCondition(const std::string& condition_id,
                                FailureConditionCategory category,
                                const std::string& rationale);

    /**
     * @brief Generate FHA document
     * @param output_path Output file path
     * @return Success status
     */
    bool generateDocument(const std::string& output_path);

    /**
     * @brief Export to standardized format
     * @param format Export format (XML, JSON, CSV)
     * @param output_path Output file path
     * @return Success status
     */
    bool exportToFormat(const std::string& format, const std::string& output_path);

private:
    struct FHAData;
    std::unique_ptr<FHAData> data_;
};

/**
 * @class PSSAGenerator
 * @brief Specialized generator for Preliminary System Safety Assessment
 */
class PSSAGenerator {
public:
    PSSAGenerator();

    /**
     * @brief Set system architecture
     * @param architecture System architecture description
     */
    void setSystemArchitecture(const std::string& architecture);

    /**
     * @brief Add subsystem
     * @param subsystem_id Subsystem identifier
     * @param description Subsystem description
     * @param dal_level Assigned DAL level
     */
    void addSubsystem(const std::string& subsystem_id,
                     const std::string& description,
                     DALLevel dal_level);

    /**
     * @brief Define interface
     * @param interface_id Interface identifier
     * @param from_subsystem Source subsystem
     * @param to_subsystem Destination subsystem
     * @param criticality Interface criticality
     */
    void defineInterface(const std::string& interface_id,
                       const std::string& from_subsystem,
                       const std::string& to_subsystem,
                       const std::string& criticality);

    /**
     * @brief Allocate safety requirement
     * @param requirement Safety requirement text
     * @param subsystem Target subsystem
     * @param verification_method How to verify
     */
    void allocateSafetyRequirement(const std::string& requirement,
                                 const std::string& subsystem,
                                 const std::string& verification_method);

    /**
     * @brief Generate PSSA document
     * @param output_path Output file path
     * @return Success status
     */
    bool generateDocument(const std::string& output_path);

    /**
     * @brief Validate architecture independence
     * @return Validation result
     */
    std::pair<bool, std::vector<std::string>> validateIndependence() const;

private:
    struct PSSAData;
    std::unique_ptr<PSSAData> data_;
};

} // namespace certification
} // namespace autopilot

#endif // ARP4754A_SSA_TEMPLATE_GENERATOR_H