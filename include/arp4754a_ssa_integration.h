#ifndef ARP4754A_SSA_INTEGRATION_H
#define ARP4754A_SSA_INTEGRATION_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <functional>
#include <chrono>
#include "system_safety_assessment.h"
#include "fha_artifact_generator.h"
#include "hazard_analysis_mapper.h"
#include "requirements_traceability_matrix.h"
#include "certification.h"
#include "ap_types.h"

namespace ap {
namespace safety {

/**
 * @brief ARP4754A SSA Integration Framework
 *
 * This component provides comprehensive integration between System Safety Assessment
 * and all other certification artifacts as required by ARP4754A. It ensures:
 * - Complete hazard traceability from aircraft functions to implementation
 * - Bidirectional requirement traceability
 * - Integration with FHA, PSSA, and CCA
 * - Automated consistency checking
 * - Gap analysis and compliance verification
 */

/**
 * @brief SSA Integration status for tracking assessment completeness
 */
enum class SSAIntegrationStatus {
    NOT_STARTED,
    IN_PROGRESS,
    REVIEW_PENDING,
    APPROVED,
    REQUIRES_UPDATE
};

/**
 * @brief Hazard traceability link between different assessment levels
 */
struct HazardTraceabilityLink {
    std::string link_id;                    ///< Unique identifier for the link
    std::string source_artifact_type;       ///< Type of source artifact (FHA, PSSA, SSA)
    std::string source_item_id;             ///< ID of source item
    std::string target_artifact_type;       ///< Type of target artifact
    std::string target_item_id;             ///< ID of target item
    std::string relationship_type;          ///< Type of relationship (derives_from, implements, validates)
    std::string justification;              ///< Justification for the link
    SSAIntegrationStatus status;            ///< Current status of the link
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point last_updated;
    std::string created_by;                 ///< Person who created the link
    std::string approved_by;                ///< Person who approved the link
};

/**
 * @brief System architecture element for SSA integration
 */
struct SystemArchitectureElement {
    std::string element_id;                 ///< Unique identifier
    std::string element_name;               ///< Name of the element
    std::string element_type;               ///< Type (hardware, software, procedure)
    certification::DesignAssuranceLevel allocated_dal; ///< Allocated DAL
    std::vector<std::string> implements_functions;     ///< Aircraft functions implemented
    std::vector<std::string> failure_modes;           ///< Associated failure modes
    std::vector<std::string> interfaces;              ///< Interface connections
    std::map<std::string, std::string> properties;    ///< Additional properties
    bool is_safety_critical;                          ///< Safety criticality flag
};

/**
 * @brief SSA consistency check result
 */
struct ConsistencyCheckResult {
    std::string check_id;
    std::string check_type;                 ///< Type of consistency check
    std::string description;                ///< Description of the check
    bool passed;                           ///< Whether the check passed
    std::string failure_reason;            ///< Reason for failure if not passed
    std::vector<std::string> affected_items; ///< Items affected by the inconsistency
    std::string recommended_action;         ///< Recommended corrective action
    FailureConditionCategory severity;      ///< Severity of the inconsistency
};

/**
 * @brief Integration gap analysis result
 */
struct IntegrationGap {
    std::string gap_id;
    std::string gap_type;                   ///< Type of gap (missing_link, incomplete_analysis, etc.)
    std::string description;
    std::string source_artifact;
    std::string target_artifact;
    std::string impact_description;
    FailureConditionCategory potential_impact;
    std::vector<std::string> recommended_actions;
    bool is_blocking;                      ///< Whether this blocks certification
};

/**
 * @brief ARP4754A SSA Integration Manager
 */
class ARP4754ASSAIntegration {
public:
    /**
     * @brief Constructor
     * @param ssa Shared pointer to System Safety Assessment
     * @param fha Shared pointer to FHA Artifact Generator
     */
    ARP4754ASSAIntegration(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        std::shared_ptr<FHAArtifactGenerator> fha);

    ~ARP4754ASSAIntegration();

    // System Architecture Management
    void defineSystemArchitectureElement(const SystemArchitectureElement& element);
    std::vector<SystemArchitectureElement> getSystemArchitecture() const;
    SystemArchitectureElement getArchitectureElement(const std::string& element_id) const;
    std::vector<SystemArchitectureElement> getElementsByFunction(const std::string& function_id) const;
    std::vector<SystemArchitectureElement> getElementsByDAL(certification::DesignAssuranceLevel dal) const;

    // Hazard Traceability Management
    void createHazardTraceabilityLink(const HazardTraceabilityLink& link);
    std::vector<HazardTraceabilityLink> getTraceabilityLinks() const;
    std::vector<HazardTraceabilityLink> getUpstreamLinks(const std::string& item_id) const;
    std::vector<HazardTraceabilityLink> getDownstreamLinks(const std::string& item_id) const;
    bool verifyCompleteTraceability(const std::string& hazard_id) const;

    // Integration with Other Assessments
    void integrateWithPSSA(const std::string& pssa_file_path);
    void integrateWithCCA(const std::string& cca_file_path);
    void integrateWithRTM(std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm);

    // Consistency Checking
    std::vector<ConsistencyCheckResult> performConsistencyChecks() const;
    ConsistencyCheckResult checkDALAllocationConsistency() const;
    ConsistencyCheckResult checkInterfaceConsistency() const;
    ConsistencyCheckResult checkFailureConditionCoverage() const;
    ConsistencyCheckResult checkFunctionAllocation() const;
    ConsistencyCheckResult checkRedundancyImplementation() const;

    // Gap Analysis
    std::vector<IntegrationGap> performGapAnalysis() const;
    std::vector<IntegrationGap> findMissingTraceabilityLinks() const;
    std::vector<IntegrationGap> findIncompleteAnalyses() const;
    std::vector<IntegrationGap> findUnallocatedFunctions() const;
    std::vector<IntegrationGap> findUnverifiedInterfaces() const;

    // Compliance Verification
    bool verifyARP4754ACompliance() const;
    std::map<std::string, bool> getComplianceChecklist() const;
    std::vector<std::string> getComplianceIssues() const;

    // Report Generation
    bool generateSSAIntegrationReport(const std::string& output_file);
    bool generateTraceabilityMatrix(const std::string& output_file);
    bool generateArchitectureAllocationReport(const std::string& output_file);
    bool generateConsistencyReport(const std::string& output_file);
    bool generateGapAnalysisReport(const std::string& output_file);

    // Data Import/Export
    bool exportIntegrationData(const std::string& file_path) const;
    bool importIntegrationData(const std::string& file_path);

    // Validation
    bool validateArchitecture() const;
    bool validateTraceability() const;
    bool validateCompleteness() const;

    // Metrics and Statistics
    struct IntegrationMetrics {
        int total_architecture_elements;
        int total_traceability_links;
        int verified_links;
        int consistency_checks_passed;
        int consistency_checks_failed;
        int identified_gaps;
        int blocking_gaps;
        double traceability_coverage_percent;
        double dal_allocation_coverage_percent;
        std::map<certification::DesignAssuranceLevel, int> elements_by_dal;
    };

    IntegrationMetrics calculateMetrics() const;

    // Configuration
    void setOrganizationName(const std::string& name) { organization_name_ = name; }
    void setProjectName(const std::string& name) { project_name_ = name; }
    void setStrictMode(bool strict) { strict_mode_ = strict; }

private:
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<FHAArtifactGenerator> fha_;
    std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm_;

    // Integration data
    std::vector<SystemArchitectureElement> architecture_elements_;
    std::vector<HazardTraceabilityLink> traceability_links_;
    std::map<std::string, std::vector<std::string>> function_to_elements_map_;
    std::map<std::string, std::vector<std::string>> element_dependencies_;

    // Configuration
    std::string organization_name_;
    std::string project_name_;
    bool strict_mode_;  // If true, all checks must pass for compliance

    // Helper methods
    bool isValidTraceabilityPath(const std::string& from_id, const std::string& to_id) const;
    std::vector<std::string> findTraceabilityPath(const std::string& from_id, const std::string& to_id) const;
    bool hasCircularDependency(const std::string& element_id) const;
    std::string generateTimestamp() const;

    // Consistency check implementations
    bool checkDALDowngrade(const SystemArchitectureElement& parent, const SystemArchitectureElement& child) const;
    bool checkInterfaceCompatibility(const std::string& source_id, const std::string& target_id) const;
    bool checkRedundancyRequirements(const SystemArchitectureElement& element) const;

    // Analysis helpers
    std::vector<std::string> getUnallocatedFunctions() const;
    std::vector<std::string> getUnlinkedHazards() const;
    std::vector<std::string> getIncompleteElements() const;
};

/**
 * @brief Factory for creating standard SSA integrations
 */
class SSAIntegrationFactory {
public:
    // Create autopilot system SSA integration
    static std::unique_ptr<ARP4754ASSAIntegration> createAutopilotIntegration(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        std::shared_ptr<FHAArtifactGenerator> fha);

    // Create FCC-specific integration
    static std::unique_ptr<ARP4754ASSAIntegration> createFCCIntegration(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        std::shared_ptr<FHAArtifactGenerator> fha);

    // Add standard architecture elements
    static void addStandardAutopilotArchitecture(ARP4754ASSAIntegration& integration);
    static void addStandardTraceabilityLinks(ARP4754ASSAIntegration& integration);
    static void addStandardInterfaceDefinitions(ARP4754ASSAIntegration& integration);
};

} // namespace safety
} // namespace ap

#endif // ARP4754A_SSA_INTEGRATION_H