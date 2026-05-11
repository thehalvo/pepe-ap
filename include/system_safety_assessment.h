#ifndef SYSTEM_SAFETY_ASSESSMENT_H
#define SYSTEM_SAFETY_ASSESSMENT_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include "ap_types.h"
#include "certification.h"

/**
 * @file system_safety_assessment.h
 * @brief ARP4754A System Safety Assessment framework for autopilot systems
 *
 * This file provides comprehensive system safety assessment capabilities
 * in accordance with ARP4754A Guidelines for Development of Civil Aircraft
 * and Systems. It implements:
 * - Functional Hazard Assessment (FHA)
 * - Preliminary System Safety Assessment (PSSA)
 * - System Safety Assessment (SSA)
 * - Common Cause Analysis (CCA)
 * - Particular Risk Analysis (PRA)
 */

namespace ap {
namespace safety {

/**
 * @brief ARP4754A failure conditions classification
 */
enum class FailureConditionCategory {
    NO_SAFETY_EFFECT,      ///< No effect on safety or operational capability
    MINOR,                 ///< Slight reduction in safety margins, slight increase in crew workload
    MAJOR,                 ///< Significant reduction in safety margins, significant increase in crew workload
    HAZARDOUS,             ///< Large reduction in safety margins, physical distress to occupants
    CATASTROPHIC           ///< Multiple fatalities, usually with loss of aircraft
};

/**
 * @brief ARP4754A probability requirements for failure conditions
 */
enum class ProbabilityRequirement {
    QUANTITATIVE,          ///< Quantitative probability requirement
    QUALITATIVE,           ///< Qualitative requirement (extremely improbable)
    NOT_APPLICABLE         ///< No specific probability requirement
};

/**
 * @brief System failure condition as defined by ARP4754A
 */
struct FailureCondition {
    std::string id;                           ///< Unique failure condition identifier
    std::string description;                  ///< Description of the failure condition
    FailureConditionCategory category;        ///< ARP4754A failure condition category
    ProbabilityRequirement prob_requirement;  ///< Probability requirement type
    double probability_target;                ///< Target probability (per flight hour)
    std::string associated_function;          ///< Associated aircraft function
    std::vector<std::string> causes;          ///< Potential causes of the failure
    std::vector<std::string> effects;         ///< Effects of the failure condition
    std::vector<std::string> mitigations;     ///< Safety mitigations implemented
    certification::DesignAssuranceLevel dal; ///< Allocated Design Assurance Level
    std::string verification_method;          ///< Method for verification
    bool verified;                           ///< Verification status
    std::string verification_evidence;       ///< Evidence of verification
};

/**
 * @brief Functional Hazard Assessment item
 */
struct FunctionalHazard {
    std::string function_id;                  ///< Aircraft function identifier
    std::string function_description;         ///< Description of aircraft function
    std::string hazard_description;           ///< Description of hazardous condition
    FailureConditionCategory severity;        ///< Severity classification
    std::string operational_impact;           ///< Impact on aircraft operations
    std::string crew_actions;                ///< Required crew actions
    std::vector<std::string> assumptions;     ///< Assumptions made in analysis
};

/**
 * @brief Common Cause Analysis failure mode
 */
struct CommonCauseFailure {
    std::string id;                          ///< Common cause failure identifier
    std::string description;                 ///< Description of common cause
    std::vector<std::string> affected_items; ///< Items affected by common cause
    FailureConditionCategory severity;       ///< Severity if all items fail
    std::vector<std::string> mitigations;    ///< Mitigations against common cause
    bool adequately_mitigated;              ///< Whether mitigations are adequate
};

/**
 * @brief Particular Risk Analysis item
 */
struct ParticularRisk {
    std::string id;                          ///< Risk identifier
    std::string description;                 ///< Description of particular risk
    std::string risk_type;                   ///< Type of risk (e.g., software, hardware)
    FailureConditionCategory severity;       ///< Potential severity
    std::vector<std::string> conditions;     ///< Conditions that create the risk
    std::vector<std::string> mitigations;    ///< Risk mitigations
    bool acceptable_risk;                    ///< Whether risk is acceptable
    std::string justification;               ///< Justification for risk acceptance
};

/**
 * @brief Interface requirement between systems
 */
struct InterfaceRequirement {
    std::string id;                          ///< Interface requirement identifier
    std::string source_system;               ///< Source system name
    std::string target_system;               ///< Target system name
    std::string interface_type;              ///< Type of interface (data, power, etc.)
    std::string requirement_text;            ///< Requirement specification
    std::string verification_method;         ///< Method for verification
    bool verified;                          ///< Verification status
    std::string verification_evidence;       ///< Evidence of verification
    FailureConditionCategory impact_if_failed; ///< Impact if interface fails
};

/**
 * @brief Fault tolerance strategy for a system or component
 */
struct FaultToleranceStrategy {
    std::string component_id;                ///< Component or system identifier
    std::string strategy_type;               ///< Type of fault tolerance (redundancy, monitoring, etc.)
    std::string description;                 ///< Description of strategy
    std::vector<std::string> failure_modes;  ///< Failure modes addressed
    std::string detection_method;            ///< How failures are detected
    std::string isolation_method;            ///< How failures are isolated
    std::string recovery_method;             ///< How system recovers from failure
    double coverage_factor;                 ///< Fault coverage factor (0.0 to 1.0)
    bool single_fault_tolerant;             ///< Whether tolerant to single faults
    bool common_cause_tolerant;             ///< Whether tolerant to common cause failures
    std::string verification_evidence;       ///< Evidence that strategy works
};

/**
 * @brief Fault tree gate types per ARP4761
 */
enum class FaultTreeGateType {
    AND,            ///< All inputs must occur for output
    OR,             ///< Any input causes output
    XOR,            ///< Exactly one input causes output
    PRIORITY_AND,   ///< Inputs must occur in specific sequence
    INHIBIT,        ///< Output occurs if input and condition present
    VOTING          ///< M out of N inputs required
};

/**
 * @brief Fault tree event types
 */
enum class FaultTreeEventType {
    TOP,            ///< Top level undesired event
    INTERMEDIATE,   ///< Intermediate event with sub events
    BASIC,          ///< Basic failure event with probability
    UNDEVELOPED,    ///< Event not further developed
    HOUSE,          ///< House event (always true or false)
    TRANSFER        ///< Transfer to another tree
};

/**
 * @brief Fault tree event for FTA diagrams
 */
struct FaultTreeEvent {
    std::string event_id;                    ///< Unique event identifier
    std::string event_name;                  ///< Display name
    std::string description;                 ///< Detailed description
    FaultTreeEventType event_type;           ///< Type of event
    FaultTreeGateType gate_type;             ///< Gate type if intermediate
    double probability;                      ///< Failure probability per flight hour
    std::vector<std::string> input_events;   ///< Input event IDs
    bool is_common_cause;                    ///< Common cause failure indicator
    std::string failure_condition_id;        ///< Link to failure condition
    int voting_m;                            ///< M value for voting gate
    int voting_n;                            ///< N value for voting gate
};

/**
 * @brief Diagram output format enumeration
 */
enum class DiagramOutputFormat {
    SVG,            ///< Scalable Vector Graphics format
    DOT,            ///< Graphviz DOT format
    PNG,            ///< Portable Network Graphics (requires graphviz)
    PDF             ///< PDF format (requires graphviz)
};

/**
 * @brief Configuration options for diagram generation
 */
struct DiagramConfiguration {
    int width = 1200;                        ///< Canvas width in pixels
    int height = 900;                        ///< Canvas height in pixels
    bool show_probabilities = true;          ///< Show probability values
    bool show_legend = true;                 ///< Show diagram legend
    bool use_colors = true;                  ///< Use color coding by severity
    std::string font_family = "Arial";       ///< Font family for text
    int font_size = 10;                      ///< Base font size
    bool compact_mode = false;               ///< Use compact layout
    std::string background_color = "#ffffff"; ///< Background color
};

/**
 * @brief System Safety Assessment generator and manager
 */
class SystemSafetyAssessment {
public:
    /**
     * @brief Constructor
     * @param system_name Name of the system being assessed
     */
    SystemSafetyAssessment(const std::string& system_name);
    
    /**
     * @brief Destructor
     */
    ~SystemSafetyAssessment();
    
    // Functional Hazard Assessment
    void addFunctionalHazard(const FunctionalHazard& hazard);
    std::vector<FunctionalHazard> getFunctionalHazards() const;
    std::string generateFHA() const;
    
    // Failure Condition Analysis
    void addFailureCondition(const FailureCondition& condition);
    std::vector<FailureCondition> getFailureConditions() const;
    std::vector<FailureCondition> getFailureConditionsByCategory(FailureConditionCategory category) const;
    std::string generateFailureConditionSummary() const;
    
    // Common Cause Analysis
    void addCommonCauseFailure(const CommonCauseFailure& failure);
    std::vector<CommonCauseFailure> getCommonCauseFailures() const;
    std::string generateCCA() const;
    
    // Particular Risk Analysis
    void addParticularRisk(const ParticularRisk& risk);
    std::vector<ParticularRisk> getParticularRisks() const;
    std::string generatePRA() const;
    
    // Interface Requirements
    void addInterfaceRequirement(const InterfaceRequirement& requirement);
    std::vector<InterfaceRequirement> getInterfaceRequirements() const;
    std::vector<InterfaceRequirement> getUnverifiedInterfaceRequirements() const;
    std::string generateInterfaceRequirementsReport() const;
    
    // Fault Tolerance Strategies
    void addFaultToleranceStrategy(const FaultToleranceStrategy& strategy);
    std::vector<FaultToleranceStrategy> getFaultToleranceStrategies() const;
    std::string generateFaultToleranceDocumentation() const;
    
    // Comprehensive SSA
    std::string generateSystemSafetyAssessment() const;
    std::string generateARP4754AComplianceReport() const;
    
    // Verification and validation
    bool verifyAllFailureConditions() const;
    bool verifyAllInterfaceRequirements() const;
    std::vector<std::string> getVerificationGaps() const;
    
    // DAL allocation verification
    bool verifyDALAllocation() const;
    std::string generateDALAllocationReport() const;
    
    // Export functions
    bool exportToJSON(const std::string& filepath) const;
    bool exportToHTML(const std::string& filepath) const;
    bool importFromJSON(const std::string& filepath);

    // Fault Tree Analysis
    void addFaultTreeEvent(const FaultTreeEvent& event);
    std::map<std::string, FaultTreeEvent> getFaultTreeEvents() const;
    void clearFaultTree();
    void buildDefaultFaultTree();
    double calculateTopEventProbability() const;
    std::vector<std::vector<std::string>> findMinimalCutSets() const;

    // Graphical visualization for FHA diagrams
    std::string generateFHADiagramSVG(const DiagramConfiguration& config = DiagramConfiguration()) const;
    std::string generateFHADiagramDOT() const;
    bool exportFHADiagram(const std::string& filepath, DiagramOutputFormat format,
                          const DiagramConfiguration& config = DiagramConfiguration()) const;

    // Graphical visualization for Fault Tree diagrams
    std::string generateFaultTreeDiagramSVG(const std::string& top_event = "",
                                            const DiagramConfiguration& config = DiagramConfiguration()) const;
    std::string generateFaultTreeDiagramDOT(const std::string& top_event = "") const;
    bool exportFaultTreeDiagram(const std::string& filepath, DiagramOutputFormat format,
                                const std::string& top_event = "",
                                const DiagramConfiguration& config = DiagramConfiguration()) const;

    // Combined certification documentation package
    bool generateCertificationDiagramPackage(const std::string& output_directory) const;

private:
    std::string m_system_name;
    std::vector<FunctionalHazard> m_functional_hazards;
    std::vector<FailureCondition> m_failure_conditions;
    std::vector<CommonCauseFailure> m_common_cause_failures;
    std::vector<ParticularRisk> m_particular_risks;
    std::vector<InterfaceRequirement> m_interface_requirements;
    std::vector<FaultToleranceStrategy> m_fault_tolerance_strategies;
    std::map<std::string, FaultTreeEvent> m_fault_tree_events;

    // Helper functions
    std::string failureConditionCategoryToString(FailureConditionCategory category) const;
    std::string probabilityRequirementToString(ProbabilityRequirement requirement) const;
    std::string getCurrentDateTime() const;
    double getProbabilityThreshold(FailureConditionCategory category) const;

    // Diagram generation helpers
    std::string getSeverityColor(FailureConditionCategory category) const;
    std::string getSeverityGradientId(FailureConditionCategory category) const;
    std::string faultTreeGateTypeToString(FaultTreeGateType gate_type) const;
    std::string faultTreeEventTypeToString(FaultTreeEventType event_type) const;
    std::string escapeXML(const std::string& text) const;
    std::string escapeDOT(const std::string& text) const;
    double calculateEventProbability(const std::string& event_id) const;
    std::string findTopEvent() const;
    void collectMinimalCutSets(const std::string& event_id,
                               std::vector<std::string>& current_set,
                               std::vector<std::vector<std::string>>& cut_sets) const;
    bool executeGraphviz(const std::string& dot_content, const std::string& output_path,
                         DiagramOutputFormat format) const;
};

/**
 * @brief Factory class for creating standard autopilot safety assessments
 */
class AutopilotSafetyAssessmentFactory {
public:
    /**
     * @brief Create a comprehensive safety assessment for autopilot systems
     * @return Fully populated SystemSafetyAssessment with standard autopilot hazards
     */
    static std::unique_ptr<SystemSafetyAssessment> createAutopilotSSA();
    
    /**
     * @brief Create Flight Control Computer safety assessment
     * @return SSA focused on FCC hazards and mitigations
     */
    static std::unique_ptr<SystemSafetyAssessment> createFCCSSA();
    
    /**
     * @brief Create Flight Envelope Protection safety assessment
     * @return SSA focused on FEP hazards and mitigations
     */
    static std::unique_ptr<SystemSafetyAssessment> createFEPSSA();
    
    /**
     * @brief Create Stall Protection System safety assessment
     * @return SSA focused on SPS hazards and mitigations
     */
    static std::unique_ptr<SystemSafetyAssessment> createSPSSSA();

private:
    // Helper functions for populating standard assessments
    static void addFCCHazards(SystemSafetyAssessment& ssa);
    static void addFEPHazards(SystemSafetyAssessment& ssa);
    static void addSPSHazards(SystemSafetyAssessment& ssa);
    static void addCommonHazards(SystemSafetyAssessment& ssa);
    static void addInterfaceRequirements(SystemSafetyAssessment& ssa);
    static void addFaultToleranceStrategies(SystemSafetyAssessment& ssa);
};

} // namespace safety
} // namespace ap

#endif // SYSTEM_SAFETY_ASSESSMENT_H