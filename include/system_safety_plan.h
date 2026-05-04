#ifndef SYSTEM_SAFETY_PLAN_H
#define SYSTEM_SAFETY_PLAN_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include "ap_types.h"
#include "certification.h"
#include "system_safety_assessment.h"

/**
 * @file system_safety_plan.h
 * @brief ARP4754A System Safety Plan (SSP) Framework
 *
 * This file provides System Safety Plan capabilities as a distinct artifact
 * from the System Safety Assessment (SSA) per ARP4754A Section 5.2.1.
 * The SSP defines:
 * - Safety management organization and responsibilities
 * - Safety assessment processes and methods
 * - Safety requirements identification and management
 * - Safety activities schedule and milestones
 * - Independence requirements for safety activities
 * - Problem reporting and corrective action processes
 * - Certification liaison activities
 *
 * Requirements Addressed:
 * - CR-SYS-01: DAL allocation consistent with System Safety Assessment
 * - CR-SYS-02: Interface requirements reflecting safety objectives
 * - CR-SYS-03: System level hazard analyses per ARP4754A
 * - DR-FCC-03: System level safety analyses per ARP4754A
 * - SR-FEP-03: System level hazard analyses per ARP4754A
 * - CR-DEL-03: System Safety Assessment artifacts per ARP4754A
 */

namespace ap {
namespace safety {

/**
 * @brief Safety plan lifecycle phase per ARP4754A
 */
enum class SafetyPlanPhase {
    PLANNING,              ///< Initial planning phase
    PRELIMINARY_ASSESSMENT,///< PSSA phase
    DETAILED_ASSESSMENT,   ///< SSA development phase
    VERIFICATION,          ///< Verification activities phase
    CERTIFICATION,         ///< Certification submission phase
    IN_SERVICE             ///< In service monitoring phase
};

/**
 * @brief Safety activity status tracking
 */
enum class SafetyActivityStatus {
    NOT_STARTED,
    IN_PROGRESS,
    UNDER_REVIEW,
    APPROVED,
    DEFERRED,
    NOT_APPLICABLE
};

/**
 * @brief Safety organization role definition
 */
struct SafetyOrganizationRole {
    std::string role_id;
    std::string role_title;                 ///< Role title (e.g., Safety Engineer, DER)
    std::string responsibilities;           ///< Description of responsibilities
    std::string qualifications;             ///< Required qualifications
    std::string assigned_person;            ///< Currently assigned person
    bool requires_independence;             ///< Whether role requires independence from design
    std::vector<std::string> reporting_to;  ///< Roles this role reports to
    std::vector<std::string> authority;     ///< Decision authority areas
    std::chrono::system_clock::time_point assignment_date;
};

/**
 * @brief Safety activity definition for schedule tracking
 */
struct SafetyActivity {
    std::string activity_id;
    std::string activity_name;
    std::string description;
    SafetyPlanPhase phase;
    SafetyActivityStatus status;
    std::string responsible_role;           ///< Role responsible for activity
    std::string reviewer_role;              ///< Role that reviews/approves
    std::vector<std::string> inputs;        ///< Required input artifacts
    std::vector<std::string> outputs;       ///< Expected output artifacts
    std::vector<std::string> dependencies;  ///< Dependent activity IDs
    std::chrono::system_clock::time_point planned_start;
    std::chrono::system_clock::time_point planned_completion;
    std::chrono::system_clock::time_point actual_start;
    std::chrono::system_clock::time_point actual_completion;
    std::string completion_criteria;
    std::vector<std::string> deviations;    ///< Any deviations from plan
};

/**
 * @brief Safety assessment method definition
 */
struct SafetyAssessmentMethod {
    std::string method_id;
    std::string method_name;                ///< FHA, PSSA, SSA, FTA, FMEA, etc.
    std::string standard_reference;         ///< ARP4761, ARP4754A section reference
    std::string description;
    std::vector<std::string> applicable_phases;
    std::vector<std::string> required_inputs;
    std::vector<std::string> expected_outputs;
    std::string tool_support;               ///< Tools used for this method
    bool is_quantitative;                   ///< Quantitative vs qualitative method
    std::vector<FailureConditionCategory> applicable_severities;
};

/**
 * @brief Safety milestone definition
 */
struct SafetyMilestone {
    std::string milestone_id;
    std::string milestone_name;
    std::string description;
    SafetyPlanPhase phase;
    std::chrono::system_clock::time_point target_date;
    std::chrono::system_clock::time_point achieved_date;
    std::vector<std::string> required_deliverables;
    std::vector<std::string> entry_criteria;
    std::vector<std::string> exit_criteria;
    bool is_certification_milestone;        ///< Requires certification authority involvement
    SafetyActivityStatus status;
    std::string notes;
};

/**
 * @brief Safety review record
 */
struct SafetyReviewRecord {
    std::string review_id;
    std::string review_type;                ///< FHA Review, SSA Review, etc.
    std::string reviewed_artifact;
    std::chrono::system_clock::time_point review_date;
    std::vector<std::string> review_participants;
    std::string review_chair;
    std::vector<std::string> findings;
    std::vector<std::string> action_items;
    bool approved;
    std::string disposition;
    std::string minutes_location;           ///< Path to meeting minutes
};

/**
 * @brief Problem report for safety issues
 */
struct SafetyProblemReport {
    std::string problem_id;
    std::string title;
    std::string description;
    FailureConditionCategory potential_severity;
    std::chrono::system_clock::time_point date_reported;
    std::string reported_by;
    std::string assigned_to;
    std::string root_cause;
    std::string corrective_action;
    std::chrono::system_clock::time_point date_resolved;
    SafetyActivityStatus status;
    bool affects_certification;
    std::vector<std::string> affected_requirements;
    std::string verification_of_fix;
};

/**
 * @brief Independence requirement specification
 */
struct IndependenceRequirement {
    std::string requirement_id;
    std::string activity_type;              ///< Activity requiring independence
    certification::DesignAssuranceLevel applicable_dal;
    std::string independence_level;         ///< "separation", "oversight", "alternative"
    std::string justification;
    std::string verification_method;
    bool is_satisfied;
    std::string evidence_reference;
};

/**
 * @brief Certification liaison activity
 */
struct CertificationLiaisonActivity {
    std::string activity_id;
    std::string activity_type;              ///< SOI, Stage Review, Audit, etc.
    std::string description;
    std::chrono::system_clock::time_point planned_date;
    std::chrono::system_clock::time_point actual_date;
    std::string certification_authority;    ///< FAA, EASA, etc.
    std::vector<std::string> participants;
    std::vector<std::string> artifacts_presented;
    std::string outcome;
    std::vector<std::string> action_items;
    SafetyActivityStatus status;
};

/**
 * @brief Safety deliverable tracking
 */
struct SafetyDeliverable {
    std::string deliverable_id;
    std::string deliverable_name;
    std::string deliverable_type;           ///< FHA, PSSA, SSA, CCA, etc.
    std::string description;
    std::string document_number;
    std::string version;
    SafetyPlanPhase phase;
    std::string responsible_role;
    std::chrono::system_clock::time_point planned_date;
    std::chrono::system_clock::time_point actual_date;
    SafetyActivityStatus status;
    std::string file_path;
    bool requires_certification_approval;
    std::string certification_status;
};

/**
 * @brief Configuration management for safety artifacts
 */
struct SafetyConfigurationItem {
    std::string item_id;
    std::string item_name;
    std::string item_type;                  ///< Document, Model, Data, Tool
    std::string current_version;
    std::string baseline;
    std::chrono::system_clock::time_point last_modified;
    std::string modified_by;
    std::string storage_location;
    std::vector<std::string> change_history;
    bool under_configuration_control;
};

/**
 * @brief System Safety Plan statistics
 */
struct SystemSafetyPlanStatistics {
    int total_activities;
    int completed_activities;
    int in_progress_activities;
    int overdue_activities;
    int total_milestones;
    int achieved_milestones;
    int total_problem_reports;
    int open_problem_reports;
    int catastrophic_problems_open;
    int total_deliverables;
    int approved_deliverables;
    double schedule_variance_days;
    double plan_completion_percent;
    std::map<SafetyPlanPhase, int> activities_by_phase;
    std::map<SafetyActivityStatus, int> activities_by_status;
};

/**
 * @brief System Safety Plan Manager per ARP4754A Section 5.2.1
 */
class SystemSafetyPlan {
public:
    /**
     * @brief Constructor
     * @param project_name Name of the project/program
     * @param system_name Name of the system being developed
     */
    SystemSafetyPlan(const std::string& project_name, const std::string& system_name);

    ~SystemSafetyPlan();

    // Safety Organization Management
    void defineOrganizationRole(const SafetyOrganizationRole& role);
    void updateRoleAssignment(const std::string& role_id, const std::string& person);
    std::vector<SafetyOrganizationRole> getOrganizationRoles() const;
    SafetyOrganizationRole getRole(const std::string& role_id) const;
    std::string generateOrganizationChart() const;
    bool validateOrganizationCompleteness() const;

    // Safety Activity Management
    void defineActivity(const SafetyActivity& activity);
    void updateActivityStatus(const std::string& activity_id, SafetyActivityStatus status);
    void recordActivityCompletion(const std::string& activity_id,
                                  std::chrono::system_clock::time_point completion_date);
    std::vector<SafetyActivity> getActivities() const;
    std::vector<SafetyActivity> getActivitiesByPhase(SafetyPlanPhase phase) const;
    std::vector<SafetyActivity> getOverdueActivities() const;
    std::vector<SafetyActivity> getActivitiesForRole(const std::string& role_id) const;

    // Safety Assessment Methods
    void defineAssessmentMethod(const SafetyAssessmentMethod& method);
    std::vector<SafetyAssessmentMethod> getAssessmentMethods() const;
    SafetyAssessmentMethod getMethodForSeverity(FailureConditionCategory severity) const;
    std::string generateMethodsDescription() const;

    // Milestone Management
    void defineMilestone(const SafetyMilestone& milestone);
    void updateMilestoneStatus(const std::string& milestone_id, SafetyActivityStatus status);
    void recordMilestoneAchievement(const std::string& milestone_id,
                                     std::chrono::system_clock::time_point achieved_date);
    std::vector<SafetyMilestone> getMilestones() const;
    std::vector<SafetyMilestone> getUpcomingMilestones(int days_ahead) const;
    std::vector<SafetyMilestone> getCertificationMilestones() const;

    // Safety Review Management
    void recordReview(const SafetyReviewRecord& review);
    std::vector<SafetyReviewRecord> getReviewRecords() const;
    std::vector<SafetyReviewRecord> getReviewsForArtifact(const std::string& artifact_id) const;
    std::vector<std::string> getOpenActionItems() const;

    // Problem Reporting and Corrective Action
    std::string reportProblem(const SafetyProblemReport& problem);
    void updateProblemStatus(const std::string& problem_id, SafetyActivityStatus status);
    void resolveProblem(const std::string& problem_id,
                        const std::string& corrective_action,
                        const std::string& verification);
    std::vector<SafetyProblemReport> getProblemReports() const;
    std::vector<SafetyProblemReport> getOpenProblems() const;
    std::vector<SafetyProblemReport> getCatastrophicProblems() const;
    bool hasCertificationBlockingIssues() const;

    // Independence Requirements
    void defineIndependenceRequirement(const IndependenceRequirement& requirement);
    std::vector<IndependenceRequirement> getIndependenceRequirements() const;
    std::vector<IndependenceRequirement> getRequirementsForDAL(
        certification::DesignAssuranceLevel dal) const;
    bool validateIndependence() const;
    std::string generateIndependenceReport() const;

    // Certification Liaison
    void scheduleCertificationActivity(const CertificationLiaisonActivity& activity);
    void recordCertificationOutcome(const std::string& activity_id,
                                     const std::string& outcome,
                                     const std::vector<std::string>& action_items);
    std::vector<CertificationLiaisonActivity> getCertificationActivities() const;
    std::vector<CertificationLiaisonActivity> getUpcomingCertificationActivities() const;
    std::string generateCertificationLiaisonReport() const;

    // Deliverable Management
    void defineDeliverable(const SafetyDeliverable& deliverable);
    void updateDeliverableStatus(const std::string& deliverable_id, SafetyActivityStatus status);
    std::vector<SafetyDeliverable> getDeliverables() const;
    std::vector<SafetyDeliverable> getDeliverablesForPhase(SafetyPlanPhase phase) const;
    std::vector<SafetyDeliverable> getPendingDeliverables() const;
    bool areAllDeliverablesComplete(SafetyPlanPhase phase) const;

    // Configuration Management
    void registerConfigurationItem(const SafetyConfigurationItem& item);
    void updateConfigurationItem(const std::string& item_id, const std::string& new_version);
    std::vector<SafetyConfigurationItem> getConfigurationItems() const;
    std::string generateConfigurationIndex() const;

    // Plan Generation and Reporting
    std::string generateSystemSafetyPlan() const;
    std::string generateSSPSummary() const;
    std::string generateScheduleReport() const;
    std::string generateStatusReport() const;
    std::string generateProblemReportSummary() const;
    std::string generateARP4754AComplianceMatrix() const;
    SystemSafetyPlanStatistics calculateStatistics() const;

    // Plan Validation
    bool validatePlanCompleteness() const;
    bool validateOrganizationalIndependence() const;
    bool validateScheduleFeasibility() const;
    std::vector<std::string> identifyPlanGaps() const;
    std::vector<std::string> getComplianceIssues() const;

    // Integration with SSA
    void linkToSSA(std::shared_ptr<SystemSafetyAssessment> ssa);
    bool validateSSAAlignment() const;
    std::string generateIntegratedReport() const;

    // Export and Import
    bool exportToJSON(const std::string& filepath) const;
    bool importFromJSON(const std::string& filepath);
    bool exportToHTML(const std::string& filepath) const;

    // Configuration
    void setProjectName(const std::string& name) { project_name_ = name; }
    void setSystemName(const std::string& name) { system_name_ = name; }
    void setOrganization(const std::string& org) { organization_ = org; }
    void setCertificationBasis(const std::string& basis) { certification_basis_ = basis; }
    void setCertificationAuthority(const std::string& authority) { certification_authority_ = authority; }
    void setPlanVersion(const std::string& version) { plan_version_ = version; }
    void setPlanApprover(const std::string& approver) { plan_approver_ = approver; }
    void setApprovalDate(std::chrono::system_clock::time_point date) { approval_date_ = date; }

    std::string getProjectName() const { return project_name_; }
    std::string getSystemName() const { return system_name_; }
    std::string getPlanVersion() const { return plan_version_; }
    SafetyPlanPhase getCurrentPhase() const { return current_phase_; }
    void setCurrentPhase(SafetyPlanPhase phase) { current_phase_ = phase; }

private:
    std::string project_name_;
    std::string system_name_;
    std::string organization_;
    std::string certification_basis_;
    std::string certification_authority_;
    std::string plan_version_;
    std::string plan_approver_;
    std::chrono::system_clock::time_point approval_date_;
    SafetyPlanPhase current_phase_;

    // Safety organization
    std::vector<SafetyOrganizationRole> organization_roles_;

    // Safety activities and schedule
    std::vector<SafetyActivity> activities_;
    std::vector<SafetyMilestone> milestones_;

    // Assessment methods
    std::vector<SafetyAssessmentMethod> assessment_methods_;

    // Reviews and problems
    std::vector<SafetyReviewRecord> review_records_;
    std::vector<SafetyProblemReport> problem_reports_;
    uint32_t next_problem_id_;

    // Independence
    std::vector<IndependenceRequirement> independence_requirements_;

    // Certification liaison
    std::vector<CertificationLiaisonActivity> certification_activities_;

    // Deliverables and configuration
    std::vector<SafetyDeliverable> deliverables_;
    std::vector<SafetyConfigurationItem> configuration_items_;

    // SSA integration
    std::shared_ptr<SystemSafetyAssessment> linked_ssa_;

    // Helper methods
    std::string getCurrentDateTime() const;
    std::string phaseToString(SafetyPlanPhase phase) const;
    std::string statusToString(SafetyActivityStatus status) const;
    std::string severityToString(FailureConditionCategory category) const;
    bool isActivityOverdue(const SafetyActivity& activity) const;
    double calculateScheduleVariance() const;
    std::vector<std::string> validateActivityDependencies() const;
};

/**
 * @brief Factory for creating standard System Safety Plans
 */
class SystemSafetyPlanFactory {
public:
    /**
     * @brief Create a standard autopilot system safety plan
     * @param project_name Project name
     * @return Fully populated SSP with standard autopilot activities
     */
    static std::unique_ptr<SystemSafetyPlan> createAutopilotSSP(const std::string& project_name);

    /**
     * @brief Create a standard FCC safety plan
     * @param project_name Project name
     * @return SSP focused on FCC development
     */
    static std::unique_ptr<SystemSafetyPlan> createFCCSSP(const std::string& project_name);

    /**
     * @brief Create a standard FEP safety plan
     * @param project_name Project name
     * @return SSP focused on FEP development
     */
    static std::unique_ptr<SystemSafetyPlan> createFEPSSP(const std::string& project_name);

    /**
     * @brief Create a standard SPS safety plan
     * @param project_name Project name
     * @return SSP focused on SPS development
     */
    static std::unique_ptr<SystemSafetyPlan> createSPSSSP(const std::string& project_name);

private:
    static void addStandardOrganizationRoles(SystemSafetyPlan& ssp);
    static void addStandardAssessmentMethods(SystemSafetyPlan& ssp);
    static void addStandardActivities(SystemSafetyPlan& ssp);
    static void addStandardMilestones(SystemSafetyPlan& ssp);
    static void addStandardDeliverables(SystemSafetyPlan& ssp);
    static void addStandardIndependenceRequirements(SystemSafetyPlan& ssp);
    static void addCertificationActivities(SystemSafetyPlan& ssp);
};

/**
 * @brief SSP compliance checker for ARP4754A requirements
 */
class SSPComplianceChecker {
public:
    /**
     * @brief Check SSP compliance with ARP4754A Section 5.2.1
     * @param ssp System Safety Plan to check
     * @return Map of requirement ID to compliance status
     */
    static std::map<std::string, bool> checkARP4754ACompliance(const SystemSafetyPlan& ssp);

    /**
     * @brief Get detailed compliance report
     * @param ssp System Safety Plan to analyze
     * @return Detailed compliance report as string
     */
    static std::string generateComplianceReport(const SystemSafetyPlan& ssp);

    /**
     * @brief Identify missing SSP elements
     * @param ssp System Safety Plan to analyze
     * @return List of missing elements with recommendations
     */
    static std::vector<std::string> identifyMissingElements(const SystemSafetyPlan& ssp);
};

} // namespace safety
} // namespace ap

#endif // SYSTEM_SAFETY_PLAN_H
