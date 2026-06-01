#ifndef INTERFACE_REQUIREMENTS_SAFETY_LINKAGE_H
#define INTERFACE_REQUIREMENTS_SAFETY_LINKAGE_H

#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <chrono>
#include <optional>
#include <functional>
#include "system_safety_assessment.h"
#include "interface_requirement_documentation.h"
#include "certification.h"

namespace ap {
namespace safety {

/**
 * @file interface_requirements_safety_linkage.h
 * @brief Formal Interface Requirements Safety Linkage per ARP4754A CR-SYS-02
 *
 * This framework provides explicit bidirectional linkage between interface
 * specifications and system-level safety objectives as required by ARP4754A
 * Section 5.4. It ensures that:
 *
 * 1. Every interface requirement traces to specific safety objectives
 * 2. Safety objectives flow down to interface specifications
 * 3. DAL allocations in interface requirements match safety analysis
 * 4. Interface failure modes link to hazard mitigations
 *
 * Requirements Addressed:
 * - CR-SYS-02: Interface requirements reflecting system-level safety objectives
 * - ARP4754A Section 5.4: Interface requirements identification and allocation
 */

/**
 * @brief Safety objective classification per ARP4754A
 */
enum class SafetyObjectiveType {
    CATASTROPHIC_PREVENTION,    ///< Prevent catastrophic failure conditions
    HAZARDOUS_MITIGATION,       ///< Mitigate hazardous failure conditions
    MAJOR_REDUCTION,            ///< Reduce major failure condition probability
    MINOR_CONTROL,              ///< Control minor failure conditions
    NO_EFFECT                   ///< No safety effect (operational only)
};

/**
 * @brief Safety objective derivation source
 */
enum class SafetyObjectiveSource {
    FHA,                        ///< Derived from Functional Hazard Assessment
    PSSA,                       ///< Derived from Preliminary System Safety Assessment
    SSA,                        ///< Derived from System Safety Assessment
    CCA,                        ///< Derived from Common Cause Analysis
    FTA,                        ///< Derived from Fault Tree Analysis
    FMEA,                       ///< Derived from Failure Mode Effects Analysis
    REGULATORY,                 ///< Regulatory requirement (FAR/CS 25.1309)
    DERIVED                     ///< Derived during design process
};

/**
 * @brief Interface safety role classification
 */
enum class InterfaceSafetyRole {
    PRIMARY_PROTECTION,         ///< Primary means of hazard protection
    BACKUP_PROTECTION,          ///< Backup/redundant protection path
    MONITORING,                 ///< Safety monitoring function
    ALERTING,                   ///< Crew alerting function
    ISOLATION,                  ///< Fault isolation function
    DATA_INTEGRITY,             ///< Data integrity protection
    TIMING_INTEGRITY,           ///< Timing integrity assurance
    OPERATIONAL                 ///< No direct safety role
};

/**
 * @brief System level safety objective definition
 */
struct SystemSafetyObjective {
    std::string objective_id;
    std::string objective_title;
    std::string objective_description;
    SafetyObjectiveType type;
    SafetyObjectiveSource source;
    std::string source_document_ref;

    FailureConditionCategory associated_hazard_severity;
    double probability_target;              ///< Target probability per flight hour
    std::string hazard_condition_id;        ///< Link to FHA hazard condition

    std::vector<std::string> derived_requirements;
    std::vector<std::string> verification_methods;
    std::vector<std::string> assumptions;

    certification::DesignAssuranceLevel required_dal;
    bool requires_independence;
    bool requires_dissimilarity;

    bool verified;
    std::string verification_evidence;
    std::chrono::system_clock::time_point last_reviewed;
};

/**
 * @brief Interface to safety objective linkage record
 */
struct InterfaceSafetyLinkage {
    std::string linkage_id;
    std::string interface_requirement_id;   ///< IR-xxx requirement ID
    std::string safety_objective_id;        ///< Safety objective ID

    InterfaceSafetyRole interface_role;
    std::string role_justification;         ///< Why this interface has this role

    std::string contribution_description;   ///< How interface contributes to safety
    double contribution_factor;             ///< Quantitative contribution (0.0 to 1.0)

    std::vector<std::string> failure_modes_addressed;
    std::vector<std::string> mitigations_provided;

    certification::DesignAssuranceLevel allocated_dal;
    std::string dal_rationale;

    bool is_critical_path;                  ///< Part of critical safety path
    bool requires_monitoring;
    std::string monitoring_method;

    std::chrono::system_clock::time_point created;
    std::chrono::system_clock::time_point last_verified;
    std::string created_by;
    std::string verified_by;
};

/**
 * @brief Safety allocation to interface mapping
 */
struct SafetyAllocationMapping {
    std::string allocation_id;
    std::string safety_objective_id;

    struct InterfaceAllocation {
        std::string interface_id;
        double allocation_percentage;       ///< Percentage of safety function
        std::string allocation_rationale;
        bool is_redundant_path;
    };

    std::vector<InterfaceAllocation> interface_allocations;
    double total_allocation;                ///< Should sum to >= 1.0
    bool allocation_complete;
    std::string allocation_notes;
};

/**
 * @brief Interface failure impact on safety objectives
 */
struct InterfaceFailureSafetyImpact {
    std::string impact_id;
    std::string interface_id;
    std::string failure_mode_id;

    std::vector<std::string> affected_safety_objectives;
    FailureConditionCategory worst_case_severity;
    double failure_probability_contribution;

    std::vector<std::string> compensating_provisions;
    bool is_single_point_failure;
    bool is_latent_failure;
    double exposure_time_hours;

    std::string impact_analysis_reference;
    bool analysis_complete;
};

/**
 * @brief Linkage compliance status
 */
struct LinkageComplianceStatus {
    std::string interface_id;
    bool has_safety_linkage;
    bool dal_consistent;
    bool all_objectives_traced;
    bool failure_modes_analyzed;
    bool verification_complete;
    std::vector<std::string> compliance_gaps;
    std::vector<std::string> recommendations;
};

/**
 * @brief CR-SYS-02 compliance report structure
 */
struct CRSYS02ComplianceReport {
    std::string report_id;
    std::chrono::system_clock::time_point generation_time;
    std::string project_name;
    std::string document_version;

    int total_interface_requirements;
    int interfaces_with_safety_linkage;
    int interfaces_without_linkage;
    int safety_objectives_count;
    int fully_allocated_objectives;
    int partially_allocated_objectives;
    int unallocated_objectives;

    double linkage_coverage_percent;
    double dal_consistency_percent;
    double verification_coverage_percent;

    std::vector<LinkageComplianceStatus> interface_status;
    std::vector<std::string> critical_findings;
    std::vector<std::string> observations;
    std::vector<std::string> recommendations;

    bool meets_arp4754a_requirements;
    std::string compliance_summary;
    std::string authority_approval_status;  ///< FAA/EASA approval status
};

/**
 * @brief Interface Requirements Safety Linkage Manager
 *
 * Implements explicit bidirectional traceability between interface
 * requirements and system-level safety objectives per ARP4754A CR-SYS-02.
 */
class InterfaceRequirementsSafetyLinkage {
public:
    /**
     * @brief Constructor
     * @param ssa System Safety Assessment reference
     * @param interface_docs Interface Requirement Documentation reference
     */
    InterfaceRequirementsSafetyLinkage(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        std::shared_ptr<certification::InterfaceRequirementDocumentation> interface_docs);

    ~InterfaceRequirementsSafetyLinkage();

    /**
     * @brief Define a system-level safety objective
     * @param objective Safety objective definition
     */
    void defineSafetyObjective(const SystemSafetyObjective& objective);

    /**
     * @brief Get safety objective by ID
     * @param objective_id Safety objective identifier
     * @return Safety objective if found
     */
    std::optional<SystemSafetyObjective> getSafetyObjective(
        const std::string& objective_id) const;

    /**
     * @brief Get all safety objectives
     * @return Vector of all defined safety objectives
     */
    std::vector<SystemSafetyObjective> getAllSafetyObjectives() const;

    /**
     * @brief Get safety objectives by type
     * @param type Safety objective type filter
     * @return Matching safety objectives
     */
    std::vector<SystemSafetyObjective> getSafetyObjectivesByType(
        SafetyObjectiveType type) const;

    /**
     * @brief Get safety objectives by source
     * @param source Safety objective source filter
     * @return Matching safety objectives
     */
    std::vector<SystemSafetyObjective> getSafetyObjectivesBySource(
        SafetyObjectiveSource source) const;

    /**
     * @brief Create linkage between interface requirement and safety objective
     * @param linkage Interface safety linkage definition
     */
    void createInterfaceSafetyLinkage(const InterfaceSafetyLinkage& linkage);

    /**
     * @brief Update existing linkage
     * @param linkage_id Linkage identifier
     * @param updated Updated linkage data
     */
    void updateInterfaceSafetyLinkage(const std::string& linkage_id,
                                       const InterfaceSafetyLinkage& updated);

    /**
     * @brief Remove interface safety linkage
     * @param linkage_id Linkage identifier
     */
    void removeInterfaceSafetyLinkage(const std::string& linkage_id);

    /**
     * @brief Get all linkages for an interface requirement
     * @param interface_id Interface requirement ID (e.g., IR-FCC-01)
     * @return Vector of linkages for this interface
     */
    std::vector<InterfaceSafetyLinkage> getLinkagesForInterface(
        const std::string& interface_id) const;

    /**
     * @brief Get all linkages for a safety objective
     * @param objective_id Safety objective ID
     * @return Vector of linkages to this objective
     */
    std::vector<InterfaceSafetyLinkage> getLinkagesForObjective(
        const std::string& objective_id) const;

    /**
     * @brief Get all interface safety linkages
     * @return Vector of all defined linkages
     */
    std::vector<InterfaceSafetyLinkage> getAllLinkages() const;

    /**
     * @brief Define safety allocation mapping for an objective
     * @param mapping Safety allocation mapping
     */
    void defineSafetyAllocationMapping(const SafetyAllocationMapping& mapping);

    /**
     * @brief Get allocation mapping for a safety objective
     * @param objective_id Safety objective ID
     * @return Allocation mapping if defined
     */
    std::optional<SafetyAllocationMapping> getAllocationMapping(
        const std::string& objective_id) const;

    /**
     * @brief Validate allocation completeness for an objective
     * @param objective_id Safety objective ID
     * @return True if allocation is complete (>=100%)
     */
    bool validateAllocationCompleteness(const std::string& objective_id) const;

    /**
     * @brief Record interface failure safety impact
     * @param impact Failure safety impact record
     */
    void recordFailureSafetyImpact(const InterfaceFailureSafetyImpact& impact);

    /**
     * @brief Get failure impacts for an interface
     * @param interface_id Interface requirement ID
     * @return Vector of failure impacts
     */
    std::vector<InterfaceFailureSafetyImpact> getFailureImpacts(
        const std::string& interface_id) const;

    /**
     * @brief Get failure impacts affecting a safety objective
     * @param objective_id Safety objective ID
     * @return Vector of failure impacts affecting this objective
     */
    std::vector<InterfaceFailureSafetyImpact> getImpactsOnObjective(
        const std::string& objective_id) const;

    /**
     * @brief Validate linkage consistency for an interface
     * @param interface_id Interface requirement ID
     * @return Compliance status for the interface
     */
    LinkageComplianceStatus validateInterfaceLinkage(
        const std::string& interface_id) const;

    /**
     * @brief Validate all interface safety linkages
     * @return Vector of compliance status for all interfaces
     */
    std::vector<LinkageComplianceStatus> validateAllLinkages() const;

    /**
     * @brief Check DAL consistency between interface and linked objectives
     * @param interface_id Interface requirement ID
     * @return True if DAL allocation is consistent
     */
    bool checkDALConsistency(const std::string& interface_id) const;

    /**
     * @brief Identify interfaces without safety linkage
     * @return Vector of interface IDs without linkage
     */
    std::vector<std::string> findInterfacesWithoutLinkage() const;

    /**
     * @brief Identify safety objectives without interface allocation
     * @return Vector of objective IDs without allocation
     */
    std::vector<std::string> findUnallocatedObjectives() const;

    /**
     * @brief Identify single point failures in safety allocation
     * @return Vector of interface IDs that are single points of failure
     */
    std::vector<std::string> findSinglePointFailures() const;

    /**
     * @brief Generate CR-SYS-02 compliance report
     * @return Compliance report structure
     */
    CRSYS02ComplianceReport generateComplianceReport() const;

    /**
     * @brief Export compliance report to file
     * @param output_path Output file path
     * @param format Output format (HTML, PDF, JSON)
     * @return True if export successful
     */
    bool exportComplianceReport(const std::string& output_path,
                                 const std::string& format = "HTML") const;

    /**
     * @brief Generate interface safety traceability matrix
     * @param output_path Output file path
     * @return True if generation successful
     */
    bool generateSafetyTraceabilityMatrix(const std::string& output_path) const;

    /**
     * @brief Generate safety allocation diagram
     * @param output_path Output file path (SVG format)
     * @return True if generation successful
     */
    bool generateSafetyAllocationDiagram(const std::string& output_path) const;

    /**
     * @brief Import safety objectives from FHA
     * @param fha_data FHA data from SystemSafetyAssessment
     */
    void importSafetyObjectivesFromFHA();

    /**
     * @brief Import safety objectives from failure conditions
     */
    void importSafetyObjectivesFromFailureConditions();

    /**
     * @brief Auto-generate linkages based on interface and objective analysis
     * @return Number of linkages generated
     */
    int autoGenerateLinkages();

    /**
     * @brief Export linkage data to JSON
     * @param filepath Output file path
     * @return True if export successful
     */
    bool exportToJSON(const std::string& filepath) const;

    /**
     * @brief Import linkage data from JSON
     * @param filepath Input file path
     * @return True if import successful
     */
    bool importFromJSON(const std::string& filepath);

    /**
     * @brief Register callback for linkage changes
     * @param callback Function to call when linkages change
     */
    void registerLinkageChangeCallback(
        std::function<void(const InterfaceSafetyLinkage&)> callback);

    /**
     * @brief Set project name for reports
     * @param name Project name
     */
    void setProjectName(const std::string& name) { project_name_ = name; }

    /**
     * @brief Set document version for reports
     * @param version Document version string
     */
    void setDocumentVersion(const std::string& version) { document_version_ = version; }

private:
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<certification::InterfaceRequirementDocumentation> interface_docs_;

    std::map<std::string, SystemSafetyObjective> safety_objectives_;
    std::map<std::string, InterfaceSafetyLinkage> interface_linkages_;
    std::map<std::string, SafetyAllocationMapping> allocation_mappings_;
    std::map<std::string, std::vector<InterfaceFailureSafetyImpact>> failure_impacts_;

    std::string project_name_;
    std::string document_version_;

    std::vector<std::function<void(const InterfaceSafetyLinkage&)>> linkage_callbacks_;

    std::string generateLinkageId() const;
    std::string generateTimestamp() const;

    std::string safetyObjectiveTypeToString(SafetyObjectiveType type) const;
    std::string safetyObjectiveSourceToString(SafetyObjectiveSource source) const;
    std::string interfaceSafetyRoleToString(InterfaceSafetyRole role) const;

    certification::DesignAssuranceLevel determineRequiredDAL(
        FailureConditionCategory severity) const;

    bool isInterfaceOnCriticalPath(const std::string& interface_id) const;

    std::vector<std::string> traceInterfaceToHazards(
        const std::string& interface_id) const;

    void notifyLinkageChange(const InterfaceSafetyLinkage& linkage);

    std::string generateHTMLReport(const CRSYS02ComplianceReport& report) const;
    std::string generateJSONReport(const CRSYS02ComplianceReport& report) const;
};

/**
 * @brief Factory for creating standard safety linkages for autopilot interfaces
 */
class AutopilotSafetyLinkageFactory {
public:
    /**
     * @brief Create fully populated safety linkage for autopilot system
     * @param ssa System Safety Assessment
     * @param interface_docs Interface Documentation
     * @return Fully populated linkage manager
     */
    static std::unique_ptr<InterfaceRequirementsSafetyLinkage> createAutopilotLinkage(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        std::shared_ptr<certification::InterfaceRequirementDocumentation> interface_docs);

    /**
     * @brief Add FCC interface safety linkages
     * @param linkage Linkage manager to populate
     */
    static void addFCCInterfaceLinkages(InterfaceRequirementsSafetyLinkage& linkage);

    /**
     * @brief Add AFDM interface safety linkages
     * @param linkage Linkage manager to populate
     */
    static void addAFDMInterfaceLinkages(InterfaceRequirementsSafetyLinkage& linkage);

    /**
     * @brief Add SIF interface safety linkages
     * @param linkage Linkage manager to populate
     */
    static void addSensorInterfaceLinkages(InterfaceRequirementsSafetyLinkage& linkage);

    /**
     * @brief Add FEP interface safety linkages
     * @param linkage Linkage manager to populate
     */
    static void addFEPInterfaceLinkages(InterfaceRequirementsSafetyLinkage& linkage);

    /**
     * @brief Add Stall Protection interface safety linkages
     * @param linkage Linkage manager to populate
     */
    static void addStallProtectionLinkages(InterfaceRequirementsSafetyLinkage& linkage);

private:
    static void addCatastrophicSafetyObjectives(InterfaceRequirementsSafetyLinkage& linkage);
    static void addHazardousSafetyObjectives(InterfaceRequirementsSafetyLinkage& linkage);
    static void addMajorSafetyObjectives(InterfaceRequirementsSafetyLinkage& linkage);
};

/**
 * @brief Validator for CR-SYS-02 compliance
 */
class CRSYS02ComplianceValidator {
public:
    /**
     * @brief Validate full CR-SYS-02 compliance
     * @param linkage Linkage manager to validate
     * @return True if fully compliant
     */
    static bool validateCompliance(const InterfaceRequirementsSafetyLinkage& linkage);

    /**
     * @brief Get detailed compliance gaps
     * @param linkage Linkage manager to analyze
     * @return Vector of compliance gap descriptions
     */
    static std::vector<std::string> getComplianceGaps(
        const InterfaceRequirementsSafetyLinkage& linkage);

    /**
     * @brief Generate remediation recommendations
     * @param linkage Linkage manager to analyze
     * @return Vector of recommendations
     */
    static std::vector<std::string> getRemediationRecommendations(
        const InterfaceRequirementsSafetyLinkage& linkage);

    /**
     * @brief Check ARP4754A Section 5.4 compliance
     * @param linkage Linkage manager to validate
     * @return Map of section requirements to compliance status
     */
    static std::map<std::string, bool> checkARP4754ASection54Compliance(
        const InterfaceRequirementsSafetyLinkage& linkage);
};

} // namespace safety
} // namespace ap

#endif // INTERFACE_REQUIREMENTS_SAFETY_LINKAGE_H
