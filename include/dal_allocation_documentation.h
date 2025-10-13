#ifndef DAL_ALLOCATION_DOCUMENTATION_H
#define DAL_ALLOCATION_DOCUMENTATION_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include "certification.h"
#include "system_safety_assessment.h"
#include "arp4754a_ssa_integration.h"

namespace ap {
namespace certification {

/**
 * @brief Development Assurance Level (DAL) Allocation Documentation Framework
 *
 * This framework provides comprehensive DAL allocation documentation as required
 * by ARP4754A for civil aircraft systems. It ensures proper allocation of DAL
 * based on failure condition categories and maintains traceability throughout
 * the development process.
 */

/**
 * @brief DAL allocation justification record
 */
struct DALJustification {
    std::string justification_id;
    std::string element_id;                     ///< System element ID
    std::string element_name;
    DesignAssuranceLevel allocated_dal;         ///< Allocated DAL
    DesignAssuranceLevel derived_dal;           ///< DAL derived from failure analysis
    std::string allocation_rationale;           ///< Rationale for allocation
    std::vector<std::string> failure_conditions; ///< Associated failure condition IDs
    std::vector<std::string> mitigations;       ///< Mitigations that affect DAL
    bool is_conservative;                       ///< True if allocated DAL is more stringent
    std::string approved_by;
    std::chrono::system_clock::time_point approval_date;
};

/**
 * @brief DAL inheritance rule for composite systems
 */
struct DALInheritanceRule {
    std::string rule_id;
    std::string parent_element_id;
    std::string child_element_id;
    DesignAssuranceLevel parent_dal;
    DesignAssuranceLevel child_dal;
    std::string inheritance_type;               ///< "direct", "derived", "independent"
    std::string justification;
    bool is_compliant;                         ///< True if follows ARP4754A rules
};

/**
 * @brief DAL allocation change record for configuration management
 */
struct DALAllocationChange {
    std::string change_id;
    std::string element_id;
    DesignAssuranceLevel previous_dal;
    DesignAssuranceLevel new_dal;
    std::string change_reason;
    std::string impact_analysis;
    std::vector<std::string> affected_elements;
    std::string requested_by;
    std::string approved_by;
    std::chrono::system_clock::time_point change_date;
    bool is_approved;
};

/**
 * @brief DAL verification evidence
 */
struct DALVerificationEvidence {
    std::string evidence_id;
    std::string element_id;
    DesignAssuranceLevel dal_level;
    std::string verification_type;              ///< "analysis", "test", "inspection"
    std::string verification_description;
    std::string evidence_location;              ///< File path or document reference
    std::string performed_by;
    std::chrono::system_clock::time_point verification_date;
    bool passed;
    std::string findings;
};

/**
 * @brief DO-178C/DO-254 objective mapping for DAL
 */
struct DALObjectiveMapping {
    DesignAssuranceLevel dal_level;
    std::string standard;                       ///< "DO-178C" or "DO-254"
    std::string objective_id;
    std::string objective_description;
    bool is_required;                          ///< True if required for this DAL
    bool with_independence;                    ///< True if requires independence
    std::string applicable_data;               ///< Applicable data/artifacts
};

/**
 * @brief DAL allocation statistics
 */
struct DALAllocationStatistics {
    std::map<DesignAssuranceLevel, int> element_count_by_dal;
    std::map<DesignAssuranceLevel, int> software_components_by_dal;
    std::map<DesignAssuranceLevel, int> hardware_components_by_dal;
    std::map<std::string, DesignAssuranceLevel> function_to_dal_map;
    int total_elements;
    int elements_with_justification;
    int conservative_allocations;
    int inheritance_violations;
};

/**
 * @brief DAL Allocation Documentation Manager
 */
class DALAllocationDocumentation {
public:
    /**
     * @brief Constructor
     * @param ssa System Safety Assessment reference
     * @param integration SSA Integration reference
     */
    DALAllocationDocumentation(
        std::shared_ptr<safety::SystemSafetyAssessment> ssa,
        std::shared_ptr<safety::ARP4754ASSAIntegration> integration);

    ~DALAllocationDocumentation();

    // DAL Justification Management
    void addDALJustification(const DALJustification& justification);
    DALJustification getDALJustification(const std::string& element_id) const;
    std::vector<DALJustification> getAllJustifications() const;
    std::vector<DALJustification> getJustificationsByDAL(DesignAssuranceLevel dal) const;

    // DAL Derivation
    DesignAssuranceLevel deriveDALFromFailureConditions(const std::string& element_id) const;
    std::map<std::string, DesignAssuranceLevel> deriveAllDALs() const;
    bool validateDALAllocation(const std::string& element_id) const;

    // DAL Inheritance Management
    void defineInheritanceRule(const DALInheritanceRule& rule);
    std::vector<DALInheritanceRule> getInheritanceRules() const;
    bool checkInheritanceCompliance(const std::string& parent_id, const std::string& child_id) const;
    std::vector<DALInheritanceRule> findInheritanceViolations() const;

    // Change Management
    std::string requestDALChange(const DALAllocationChange& change);
    bool approveDALChange(const std::string& change_id, const std::string& approver);
    std::vector<DALAllocationChange> getPendingChanges() const;
    std::vector<DALAllocationChange> getChangeHistory(const std::string& element_id) const;

    // Verification Evidence
    void addVerificationEvidence(const DALVerificationEvidence& evidence);
    std::vector<DALVerificationEvidence> getVerificationEvidence(const std::string& element_id) const;
    bool isDALVerified(const std::string& element_id) const;
    std::vector<std::string> getUnverifiedElements() const;

    // DO-178C/DO-254 Objective Mapping
    void defineObjectiveMapping(const DALObjectiveMapping& mapping);
    std::vector<DALObjectiveMapping> getObjectivesForDAL(DesignAssuranceLevel dal, const std::string& standard) const;
    std::vector<DALObjectiveMapping> getApplicableObjectives(const std::string& element_id) const;

    // Analysis and Reporting
    DALAllocationStatistics calculateStatistics() const;
    std::vector<std::string> performDALConsistencyCheck() const;
    std::vector<std::pair<std::string, std::string>> findDALMismatches() const;

    // Report Generation
    bool generateDALAllocationReport(const std::string& output_file);
    bool generateDALJustificationMatrix(const std::string& output_file);
    bool generateDALInheritanceReport(const std::string& output_file);
    bool generateDALVerificationReport(const std::string& output_file);
    bool generateDO178CComplianceMatrix(const std::string& output_file);
    bool generateDALChangeReport(const std::string& output_file);

    // Comprehensive Documentation
    bool generateComprehensiveDALDocumentation(const std::string& output_dir);

    // Data Import/Export
    bool exportDALData(const std::string& file_path) const;
    bool importDALData(const std::string& file_path);

    // Validation
    bool validateAllDALAllocations() const;
    bool validateDALInheritance() const;
    bool validateDALCompleteness() const;

    // Configuration
    void setProjectName(const std::string& name) { project_name_ = name; }
    void setAllowDowngrade(bool allow) { allow_dal_downgrade_ = allow; }
    void setRequireJustification(bool require) { require_justification_ = require; }

private:
    std::shared_ptr<safety::SystemSafetyAssessment> ssa_;
    std::shared_ptr<safety::ARP4754ASSAIntegration> integration_;

    // DAL data
    std::map<std::string, DALJustification> justifications_;
    std::vector<DALInheritanceRule> inheritance_rules_;
    std::vector<DALAllocationChange> change_history_;
    std::map<std::string, std::vector<DALVerificationEvidence>> verification_evidence_;
    std::vector<DALObjectiveMapping> objective_mappings_;

    // Configuration
    std::string project_name_;
    bool allow_dal_downgrade_;
    bool require_justification_;

    // Helper methods
    std::string generateTimestamp() const;
    std::string dalToString(DesignAssuranceLevel dal) const;
    DesignAssuranceLevel getHighestDALFromFailureConditions(const std::vector<std::string>& fc_ids) const;
    bool isValidDALTransition(DesignAssuranceLevel from_dal, DesignAssuranceLevel to_dal) const;
    std::vector<std::string> getAffectedElements(const std::string& element_id) const;

    // Analysis helpers
    bool checkDALConsistencyWithFailureConditions(const std::string& element_id) const;
    bool checkDALConsistencyWithInterfaces(const std::string& element_id) const;
    bool checkDALConsistencyWithDependencies(const std::string& element_id) const;

    // Standard DO-178C/DO-254 objectives
    void initializeStandardObjectives();
};

/**
 * @brief Factory for creating standard DAL allocations
 */
class DALAllocationFactory {
public:
    // Create standard autopilot DAL allocations
    static std::unique_ptr<DALAllocationDocumentation> createAutopilotDALAllocation(
        std::shared_ptr<safety::SystemSafetyAssessment> ssa,
        std::shared_ptr<safety::ARP4754ASSAIntegration> integration);

    // Add standard DAL justifications
    static void addStandardJustifications(DALAllocationDocumentation& doc);

    // Add standard inheritance rules
    static void addStandardInheritanceRules(DALAllocationDocumentation& doc);

    // Add standard DO-178C objectives
    static void addDO178CObjectives(DALAllocationDocumentation& doc);

    // Add standard DO-254 objectives
    static void addDO254Objectives(DALAllocationDocumentation& doc);
};

/**
 * @brief DAL allocation analyzer for system-wide analysis
 */
class DALAllocationAnalyzer {
public:
    /**
     * @brief Analyze DAL allocation completeness
     * @param doc DAL documentation to analyze
     * @return Analysis results as key-value pairs
     */
    static std::map<std::string, std::string> analyzeCompleteness(
        const DALAllocationDocumentation& doc);

    /**
     * @brief Analyze DAL allocation consistency
     * @param doc DAL documentation to analyze
     * @return List of consistency issues
     */
    static std::vector<std::string> analyzeConsistency(
        const DALAllocationDocumentation& doc);

    /**
     * @brief Generate DAL allocation recommendations
     * @param doc DAL documentation
     * @param element_id Element to analyze
     * @return Recommended DAL with justification
     */
    static std::pair<DesignAssuranceLevel, std::string> recommendDAL(
        const DALAllocationDocumentation& doc,
        const std::string& element_id);

    /**
     * @brief Analyze cost impact of DAL allocations
     * @param doc DAL documentation
     * @return Cost impact analysis
     */
    static std::map<std::string, double> analyzeCostImpact(
        const DALAllocationDocumentation& doc);
};

} // namespace certification
} // namespace ap

#endif // DAL_ALLOCATION_DOCUMENTATION_H