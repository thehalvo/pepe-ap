#include "system_safety_plan.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <fstream>
#include <ctime>

namespace ap {
namespace safety {

SystemSafetyPlan::SystemSafetyPlan(const std::string& project_name, const std::string& system_name)
    : project_name_(project_name)
    , system_name_(system_name)
    , organization_("")
    , certification_basis_("")
    , certification_authority_("")
    , plan_version_("1.0")
    , plan_approver_("")
    , current_phase_(SafetyPlanPhase::PLANNING)
    , next_problem_id_(1)
    , linked_ssa_(nullptr) {
}

SystemSafetyPlan::~SystemSafetyPlan() = default;

void SystemSafetyPlan::defineOrganizationRole(const SafetyOrganizationRole& role) {
    auto it = std::find_if(organization_roles_.begin(), organization_roles_.end(),
        [&role](const SafetyOrganizationRole& r) { return r.role_id == role.role_id; });

    if (it != organization_roles_.end()) {
        *it = role;
    } else {
        organization_roles_.push_back(role);
    }
}

void SystemSafetyPlan::updateRoleAssignment(const std::string& role_id, const std::string& person) {
    auto it = std::find_if(organization_roles_.begin(), organization_roles_.end(),
        [&role_id](const SafetyOrganizationRole& r) { return r.role_id == role_id; });

    if (it != organization_roles_.end()) {
        it->assigned_person = person;
        it->assignment_date = std::chrono::system_clock::now();
    }
}

std::vector<SafetyOrganizationRole> SystemSafetyPlan::getOrganizationRoles() const {
    return organization_roles_;
}

SafetyOrganizationRole SystemSafetyPlan::getRole(const std::string& role_id) const {
    auto it = std::find_if(organization_roles_.begin(), organization_roles_.end(),
        [&role_id](const SafetyOrganizationRole& r) { return r.role_id == role_id; });

    if (it != organization_roles_.end()) {
        return *it;
    }
    return SafetyOrganizationRole{};
}

std::string SystemSafetyPlan::generateOrganizationChart() const {
    std::ostringstream oss;
    oss << "SAFETY ORGANIZATION CHART\n";
    oss << "=========================\n\n";
    oss << "Project: " << project_name_ << "\n";
    oss << "System: " << system_name_ << "\n\n";

    for (const auto& role : organization_roles_) {
        oss << "Role: " << role.role_title << " (" << role.role_id << ")\n";
        oss << "  Assigned: " << (role.assigned_person.empty() ? "TBD" : role.assigned_person) << "\n";
        oss << "  Responsibilities: " << role.responsibilities << "\n";
        oss << "  Independence Required: " << (role.requires_independence ? "Yes" : "No") << "\n";
        if (!role.reporting_to.empty()) {
            oss << "  Reports To: ";
            for (size_t i = 0; i < role.reporting_to.size(); ++i) {
                if (i > 0) oss << ", ";
                oss << role.reporting_to[i];
            }
            oss << "\n";
        }
        oss << "\n";
    }

    return oss.str();
}

bool SystemSafetyPlan::validateOrganizationCompleteness() const {
    std::vector<std::string> required_roles = {
        "SAFETY_MANAGER",
        "SAFETY_ENGINEER",
        "INDEPENDENT_REVIEWER"
    };

    for (const auto& required : required_roles) {
        auto it = std::find_if(organization_roles_.begin(), organization_roles_.end(),
            [&required](const SafetyOrganizationRole& r) {
                return r.role_id == required && !r.assigned_person.empty();
            });
        if (it == organization_roles_.end()) {
            return false;
        }
    }
    return true;
}

void SystemSafetyPlan::defineActivity(const SafetyActivity& activity) {
    auto it = std::find_if(activities_.begin(), activities_.end(),
        [&activity](const SafetyActivity& a) { return a.activity_id == activity.activity_id; });

    if (it != activities_.end()) {
        *it = activity;
    } else {
        activities_.push_back(activity);
    }
}

void SystemSafetyPlan::updateActivityStatus(const std::string& activity_id, SafetyActivityStatus status) {
    auto it = std::find_if(activities_.begin(), activities_.end(),
        [&activity_id](const SafetyActivity& a) { return a.activity_id == activity_id; });

    if (it != activities_.end()) {
        it->status = status;
        if (status == SafetyActivityStatus::IN_PROGRESS &&
            it->actual_start == std::chrono::system_clock::time_point{}) {
            it->actual_start = std::chrono::system_clock::now();
        }
    }
}

void SystemSafetyPlan::recordActivityCompletion(const std::string& activity_id,
                                                 std::chrono::system_clock::time_point completion_date) {
    auto it = std::find_if(activities_.begin(), activities_.end(),
        [&activity_id](const SafetyActivity& a) { return a.activity_id == activity_id; });

    if (it != activities_.end()) {
        it->status = SafetyActivityStatus::APPROVED;
        it->actual_completion = completion_date;
    }
}

std::vector<SafetyActivity> SystemSafetyPlan::getActivities() const {
    return activities_;
}

std::vector<SafetyActivity> SystemSafetyPlan::getActivitiesByPhase(SafetyPlanPhase phase) const {
    std::vector<SafetyActivity> result;
    std::copy_if(activities_.begin(), activities_.end(), std::back_inserter(result),
        [phase](const SafetyActivity& a) { return a.phase == phase; });
    return result;
}

std::vector<SafetyActivity> SystemSafetyPlan::getOverdueActivities() const {
    std::vector<SafetyActivity> result;
    auto now = std::chrono::system_clock::now();

    std::copy_if(activities_.begin(), activities_.end(), std::back_inserter(result),
        [&now](const SafetyActivity& a) {
            return a.status != SafetyActivityStatus::APPROVED &&
                   a.status != SafetyActivityStatus::NOT_APPLICABLE &&
                   a.planned_completion < now;
        });
    return result;
}

std::vector<SafetyActivity> SystemSafetyPlan::getActivitiesForRole(const std::string& role_id) const {
    std::vector<SafetyActivity> result;
    std::copy_if(activities_.begin(), activities_.end(), std::back_inserter(result),
        [&role_id](const SafetyActivity& a) { return a.responsible_role == role_id; });
    return result;
}

void SystemSafetyPlan::defineAssessmentMethod(const SafetyAssessmentMethod& method) {
    auto it = std::find_if(assessment_methods_.begin(), assessment_methods_.end(),
        [&method](const SafetyAssessmentMethod& m) { return m.method_id == method.method_id; });

    if (it != assessment_methods_.end()) {
        *it = method;
    } else {
        assessment_methods_.push_back(method);
    }
}

std::vector<SafetyAssessmentMethod> SystemSafetyPlan::getAssessmentMethods() const {
    return assessment_methods_;
}

SafetyAssessmentMethod SystemSafetyPlan::getMethodForSeverity(FailureConditionCategory severity) const {
    for (const auto& method : assessment_methods_) {
        auto it = std::find(method.applicable_severities.begin(),
                           method.applicable_severities.end(), severity);
        if (it != method.applicable_severities.end()) {
            return method;
        }
    }
    return SafetyAssessmentMethod{};
}

std::string SystemSafetyPlan::generateMethodsDescription() const {
    std::ostringstream oss;
    oss << "SAFETY ASSESSMENT METHODS\n";
    oss << "=========================\n\n";

    for (const auto& method : assessment_methods_) {
        oss << "Method: " << method.method_name << " (" << method.method_id << ")\n";
        oss << "  Standard Reference: " << method.standard_reference << "\n";
        oss << "  Description: " << method.description << "\n";
        oss << "  Quantitative: " << (method.is_quantitative ? "Yes" : "No") << "\n";
        oss << "  Tool Support: " << method.tool_support << "\n";
        oss << "\n";
    }

    return oss.str();
}

void SystemSafetyPlan::defineMilestone(const SafetyMilestone& milestone) {
    auto it = std::find_if(milestones_.begin(), milestones_.end(),
        [&milestone](const SafetyMilestone& m) { return m.milestone_id == milestone.milestone_id; });

    if (it != milestones_.end()) {
        *it = milestone;
    } else {
        milestones_.push_back(milestone);
    }
}

void SystemSafetyPlan::updateMilestoneStatus(const std::string& milestone_id, SafetyActivityStatus status) {
    auto it = std::find_if(milestones_.begin(), milestones_.end(),
        [&milestone_id](const SafetyMilestone& m) { return m.milestone_id == milestone_id; });

    if (it != milestones_.end()) {
        it->status = status;
    }
}

void SystemSafetyPlan::recordMilestoneAchievement(const std::string& milestone_id,
                                                   std::chrono::system_clock::time_point achieved_date) {
    auto it = std::find_if(milestones_.begin(), milestones_.end(),
        [&milestone_id](const SafetyMilestone& m) { return m.milestone_id == milestone_id; });

    if (it != milestones_.end()) {
        it->status = SafetyActivityStatus::APPROVED;
        it->achieved_date = achieved_date;
    }
}

std::vector<SafetyMilestone> SystemSafetyPlan::getMilestones() const {
    return milestones_;
}

std::vector<SafetyMilestone> SystemSafetyPlan::getUpcomingMilestones(int days_ahead) const {
    std::vector<SafetyMilestone> result;
    auto now = std::chrono::system_clock::now();
    auto future = now + std::chrono::hours(24 * days_ahead);

    std::copy_if(milestones_.begin(), milestones_.end(), std::back_inserter(result),
        [&now, &future](const SafetyMilestone& m) {
            return m.status != SafetyActivityStatus::APPROVED &&
                   m.target_date >= now &&
                   m.target_date <= future;
        });
    return result;
}

std::vector<SafetyMilestone> SystemSafetyPlan::getCertificationMilestones() const {
    std::vector<SafetyMilestone> result;
    std::copy_if(milestones_.begin(), milestones_.end(), std::back_inserter(result),
        [](const SafetyMilestone& m) { return m.is_certification_milestone; });
    return result;
}

void SystemSafetyPlan::recordReview(const SafetyReviewRecord& review) {
    review_records_.push_back(review);
}

std::vector<SafetyReviewRecord> SystemSafetyPlan::getReviewRecords() const {
    return review_records_;
}

std::vector<SafetyReviewRecord> SystemSafetyPlan::getReviewsForArtifact(const std::string& artifact_id) const {
    std::vector<SafetyReviewRecord> result;
    std::copy_if(review_records_.begin(), review_records_.end(), std::back_inserter(result),
        [&artifact_id](const SafetyReviewRecord& r) { return r.reviewed_artifact == artifact_id; });
    return result;
}

std::vector<std::string> SystemSafetyPlan::getOpenActionItems() const {
    std::vector<std::string> result;
    for (const auto& review : review_records_) {
        for (const auto& action : review.action_items) {
            result.push_back(action);
        }
    }
    return result;
}

std::string SystemSafetyPlan::reportProblem(const SafetyProblemReport& problem) {
    SafetyProblemReport new_problem = problem;
    new_problem.problem_id = "SPR-" + std::to_string(next_problem_id_++);
    new_problem.date_reported = std::chrono::system_clock::now();
    new_problem.status = SafetyActivityStatus::NOT_STARTED;
    problem_reports_.push_back(new_problem);
    return new_problem.problem_id;
}

void SystemSafetyPlan::updateProblemStatus(const std::string& problem_id, SafetyActivityStatus status) {
    auto it = std::find_if(problem_reports_.begin(), problem_reports_.end(),
        [&problem_id](const SafetyProblemReport& p) { return p.problem_id == problem_id; });

    if (it != problem_reports_.end()) {
        it->status = status;
    }
}

void SystemSafetyPlan::resolveProblem(const std::string& problem_id,
                                       const std::string& corrective_action,
                                       const std::string& verification) {
    auto it = std::find_if(problem_reports_.begin(), problem_reports_.end(),
        [&problem_id](const SafetyProblemReport& p) { return p.problem_id == problem_id; });

    if (it != problem_reports_.end()) {
        it->corrective_action = corrective_action;
        it->verification_of_fix = verification;
        it->date_resolved = std::chrono::system_clock::now();
        it->status = SafetyActivityStatus::APPROVED;
    }
}

std::vector<SafetyProblemReport> SystemSafetyPlan::getProblemReports() const {
    return problem_reports_;
}

std::vector<SafetyProblemReport> SystemSafetyPlan::getOpenProblems() const {
    std::vector<SafetyProblemReport> result;
    std::copy_if(problem_reports_.begin(), problem_reports_.end(), std::back_inserter(result),
        [](const SafetyProblemReport& p) {
            return p.status != SafetyActivityStatus::APPROVED &&
                   p.status != SafetyActivityStatus::NOT_APPLICABLE;
        });
    return result;
}

std::vector<SafetyProblemReport> SystemSafetyPlan::getCatastrophicProblems() const {
    std::vector<SafetyProblemReport> result;
    std::copy_if(problem_reports_.begin(), problem_reports_.end(), std::back_inserter(result),
        [](const SafetyProblemReport& p) {
            return p.potential_severity == FailureConditionCategory::CATASTROPHIC;
        });
    return result;
}

bool SystemSafetyPlan::hasCertificationBlockingIssues() const {
    return std::any_of(problem_reports_.begin(), problem_reports_.end(),
        [](const SafetyProblemReport& p) {
            return p.affects_certification &&
                   p.status != SafetyActivityStatus::APPROVED &&
                   p.status != SafetyActivityStatus::NOT_APPLICABLE &&
                   (p.potential_severity == FailureConditionCategory::CATASTROPHIC ||
                    p.potential_severity == FailureConditionCategory::HAZARDOUS);
        });
}

void SystemSafetyPlan::defineIndependenceRequirement(const IndependenceRequirement& requirement) {
    auto it = std::find_if(independence_requirements_.begin(), independence_requirements_.end(),
        [&requirement](const IndependenceRequirement& r) {
            return r.requirement_id == requirement.requirement_id;
        });

    if (it != independence_requirements_.end()) {
        *it = requirement;
    } else {
        independence_requirements_.push_back(requirement);
    }
}

std::vector<IndependenceRequirement> SystemSafetyPlan::getIndependenceRequirements() const {
    return independence_requirements_;
}

std::vector<IndependenceRequirement> SystemSafetyPlan::getRequirementsForDAL(
    certification::DesignAssuranceLevel dal) const {
    std::vector<IndependenceRequirement> result;
    std::copy_if(independence_requirements_.begin(), independence_requirements_.end(),
        std::back_inserter(result),
        [dal](const IndependenceRequirement& r) { return r.applicable_dal == dal; });
    return result;
}

bool SystemSafetyPlan::validateIndependence() const {
    return std::all_of(independence_requirements_.begin(), independence_requirements_.end(),
        [](const IndependenceRequirement& r) { return r.is_satisfied; });
}

std::string SystemSafetyPlan::generateIndependenceReport() const {
    std::ostringstream oss;
    oss << "INDEPENDENCE REQUIREMENTS REPORT\n";
    oss << "================================\n\n";
    oss << "Project: " << project_name_ << "\n";
    oss << "System: " << system_name_ << "\n\n";

    for (const auto& req : independence_requirements_) {
        oss << "Requirement: " << req.requirement_id << "\n";
        oss << "  Activity Type: " << req.activity_type << "\n";
        oss << "  Independence Level: " << req.independence_level << "\n";
        oss << "  Satisfied: " << (req.is_satisfied ? "Yes" : "No") << "\n";
        oss << "  Justification: " << req.justification << "\n";
        oss << "\n";
    }

    return oss.str();
}

void SystemSafetyPlan::scheduleCertificationActivity(const CertificationLiaisonActivity& activity) {
    certification_activities_.push_back(activity);
}

void SystemSafetyPlan::recordCertificationOutcome(const std::string& activity_id,
                                                   const std::string& outcome,
                                                   const std::vector<std::string>& action_items) {
    auto it = std::find_if(certification_activities_.begin(), certification_activities_.end(),
        [&activity_id](const CertificationLiaisonActivity& a) {
            return a.activity_id == activity_id;
        });

    if (it != certification_activities_.end()) {
        it->outcome = outcome;
        it->action_items = action_items;
        it->actual_date = std::chrono::system_clock::now();
        it->status = SafetyActivityStatus::APPROVED;
    }
}

std::vector<CertificationLiaisonActivity> SystemSafetyPlan::getCertificationActivities() const {
    return certification_activities_;
}

std::vector<CertificationLiaisonActivity> SystemSafetyPlan::getUpcomingCertificationActivities() const {
    std::vector<CertificationLiaisonActivity> result;
    auto now = std::chrono::system_clock::now();

    std::copy_if(certification_activities_.begin(), certification_activities_.end(),
        std::back_inserter(result),
        [&now](const CertificationLiaisonActivity& a) {
            return a.status != SafetyActivityStatus::APPROVED &&
                   a.planned_date >= now;
        });
    return result;
}

std::string SystemSafetyPlan::generateCertificationLiaisonReport() const {
    std::ostringstream oss;
    oss << "CERTIFICATION LIAISON REPORT\n";
    oss << "============================\n\n";
    oss << "Project: " << project_name_ << "\n";
    oss << "Certification Authority: " << certification_authority_ << "\n";
    oss << "Certification Basis: " << certification_basis_ << "\n\n";

    oss << "CERTIFICATION ACTIVITIES\n";
    oss << "------------------------\n\n";

    for (const auto& activity : certification_activities_) {
        oss << "Activity: " << activity.activity_type << " (" << activity.activity_id << ")\n";
        oss << "  Description: " << activity.description << "\n";
        oss << "  Status: " << statusToString(activity.status) << "\n";
        if (!activity.outcome.empty()) {
            oss << "  Outcome: " << activity.outcome << "\n";
        }
        if (!activity.action_items.empty()) {
            oss << "  Action Items:\n";
            for (const auto& item : activity.action_items) {
                oss << "    - " << item << "\n";
            }
        }
        oss << "\n";
    }

    return oss.str();
}

void SystemSafetyPlan::defineDeliverable(const SafetyDeliverable& deliverable) {
    auto it = std::find_if(deliverables_.begin(), deliverables_.end(),
        [&deliverable](const SafetyDeliverable& d) {
            return d.deliverable_id == deliverable.deliverable_id;
        });

    if (it != deliverables_.end()) {
        *it = deliverable;
    } else {
        deliverables_.push_back(deliverable);
    }
}

void SystemSafetyPlan::updateDeliverableStatus(const std::string& deliverable_id,
                                                SafetyActivityStatus status) {
    auto it = std::find_if(deliverables_.begin(), deliverables_.end(),
        [&deliverable_id](const SafetyDeliverable& d) {
            return d.deliverable_id == deliverable_id;
        });

    if (it != deliverables_.end()) {
        it->status = status;
        if (status == SafetyActivityStatus::APPROVED) {
            it->actual_date = std::chrono::system_clock::now();
        }
    }
}

std::vector<SafetyDeliverable> SystemSafetyPlan::getDeliverables() const {
    return deliverables_;
}

std::vector<SafetyDeliverable> SystemSafetyPlan::getDeliverablesForPhase(SafetyPlanPhase phase) const {
    std::vector<SafetyDeliverable> result;
    std::copy_if(deliverables_.begin(), deliverables_.end(), std::back_inserter(result),
        [phase](const SafetyDeliverable& d) { return d.phase == phase; });
    return result;
}

std::vector<SafetyDeliverable> SystemSafetyPlan::getPendingDeliverables() const {
    std::vector<SafetyDeliverable> result;
    std::copy_if(deliverables_.begin(), deliverables_.end(), std::back_inserter(result),
        [](const SafetyDeliverable& d) {
            return d.status != SafetyActivityStatus::APPROVED &&
                   d.status != SafetyActivityStatus::NOT_APPLICABLE;
        });
    return result;
}

bool SystemSafetyPlan::areAllDeliverablesComplete(SafetyPlanPhase phase) const {
    auto phase_deliverables = getDeliverablesForPhase(phase);
    return std::all_of(phase_deliverables.begin(), phase_deliverables.end(),
        [](const SafetyDeliverable& d) {
            return d.status == SafetyActivityStatus::APPROVED ||
                   d.status == SafetyActivityStatus::NOT_APPLICABLE;
        });
}

void SystemSafetyPlan::registerConfigurationItem(const SafetyConfigurationItem& item) {
    auto it = std::find_if(configuration_items_.begin(), configuration_items_.end(),
        [&item](const SafetyConfigurationItem& c) { return c.item_id == item.item_id; });

    if (it != configuration_items_.end()) {
        *it = item;
    } else {
        configuration_items_.push_back(item);
    }
}

void SystemSafetyPlan::updateConfigurationItem(const std::string& item_id,
                                                const std::string& new_version) {
    auto it = std::find_if(configuration_items_.begin(), configuration_items_.end(),
        [&item_id](const SafetyConfigurationItem& c) { return c.item_id == item_id; });

    if (it != configuration_items_.end()) {
        it->change_history.push_back("Version " + it->current_version + " -> " + new_version);
        it->current_version = new_version;
        it->last_modified = std::chrono::system_clock::now();
    }
}

std::vector<SafetyConfigurationItem> SystemSafetyPlan::getConfigurationItems() const {
    return configuration_items_;
}

std::string SystemSafetyPlan::generateConfigurationIndex() const {
    std::ostringstream oss;
    oss << "SAFETY CONFIGURATION INDEX\n";
    oss << "==========================\n\n";
    oss << "Project: " << project_name_ << "\n";
    oss << "System: " << system_name_ << "\n";
    oss << "Generated: " << getCurrentDateTime() << "\n\n";

    for (const auto& item : configuration_items_) {
        oss << "Item: " << item.item_name << " (" << item.item_id << ")\n";
        oss << "  Type: " << item.item_type << "\n";
        oss << "  Version: " << item.current_version << "\n";
        oss << "  Baseline: " << item.baseline << "\n";
        oss << "  Location: " << item.storage_location << "\n";
        oss << "  Under CM: " << (item.under_configuration_control ? "Yes" : "No") << "\n";
        oss << "\n";
    }

    return oss.str();
}

std::string SystemSafetyPlan::generateSystemSafetyPlan() const {
    std::ostringstream oss;

    oss << "================================================================================\n";
    oss << "                           SYSTEM SAFETY PLAN\n";
    oss << "================================================================================\n\n";
    oss << "Document ID: SSP-" << project_name_ << "\n";
    oss << "Version: " << plan_version_ << "\n";
    oss << "Date: " << getCurrentDateTime() << "\n";
    oss << "Organization: " << organization_ << "\n\n";

    oss << "PROJECT INFORMATION\n";
    oss << "-------------------\n";
    oss << "Project Name: " << project_name_ << "\n";
    oss << "System Name: " << system_name_ << "\n";
    oss << "Certification Basis: " << certification_basis_ << "\n";
    oss << "Certification Authority: " << certification_authority_ << "\n";
    oss << "Current Phase: " << phaseToString(current_phase_) << "\n\n";

    oss << "1. PURPOSE AND SCOPE\n";
    oss << "--------------------\n";
    oss << "This System Safety Plan (SSP) defines the safety management approach,\n";
    oss << "organization, processes, and activities for the " << system_name_ << " system\n";
    oss << "in accordance with ARP4754A Section 5.2.1.\n\n";

    oss << "2. APPLICABLE DOCUMENTS\n";
    oss << "-----------------------\n";
    oss << "- ARP4754A: Guidelines for Development of Civil Aircraft and Systems\n";
    oss << "- ARP4761: Guidelines and Methods for Conducting the Safety Assessment Process\n";
    oss << "- DO-178C: Software Considerations in Airborne Systems and Equipment Certification\n";
    oss << "- DO-254: Design Assurance Guidance for Airborne Electronic Hardware\n\n";

    oss << "3. SAFETY ORGANIZATION\n";
    oss << "----------------------\n";
    oss << generateOrganizationChart();

    oss << "4. SAFETY ASSESSMENT METHODS\n";
    oss << "----------------------------\n";
    oss << generateMethodsDescription();

    oss << "5. INDEPENDENCE REQUIREMENTS\n";
    oss << "----------------------------\n";
    oss << generateIndependenceReport();

    oss << "6. SAFETY ACTIVITIES SCHEDULE\n";
    oss << "-----------------------------\n";
    oss << generateScheduleReport();

    oss << "7. SAFETY DELIVERABLES\n";
    oss << "----------------------\n";
    for (const auto& deliverable : deliverables_) {
        oss << "- " << deliverable.deliverable_name << " (" << deliverable.deliverable_type << ")\n";
        oss << "  Status: " << statusToString(deliverable.status) << "\n";
        oss << "  Phase: " << phaseToString(deliverable.phase) << "\n\n";
    }

    oss << "8. PROBLEM REPORTING AND CORRECTIVE ACTION\n";
    oss << "-------------------------------------------\n";
    oss << generateProblemReportSummary();

    oss << "9. CERTIFICATION LIAISON\n";
    oss << "------------------------\n";
    oss << generateCertificationLiaisonReport();

    oss << "10. CONFIGURATION MANAGEMENT\n";
    oss << "----------------------------\n";
    oss << generateConfigurationIndex();

    return oss.str();
}

std::string SystemSafetyPlan::generateSSPSummary() const {
    std::ostringstream oss;
    auto stats = calculateStatistics();

    oss << "SYSTEM SAFETY PLAN SUMMARY\n";
    oss << "==========================\n\n";
    oss << "Project: " << project_name_ << "\n";
    oss << "System: " << system_name_ << "\n";
    oss << "Current Phase: " << phaseToString(current_phase_) << "\n";
    oss << "Plan Completion: " << std::fixed << std::setprecision(1)
        << stats.plan_completion_percent << "%\n\n";

    oss << "ACTIVITIES\n";
    oss << "  Total: " << stats.total_activities << "\n";
    oss << "  Completed: " << stats.completed_activities << "\n";
    oss << "  In Progress: " << stats.in_progress_activities << "\n";
    oss << "  Overdue: " << stats.overdue_activities << "\n\n";

    oss << "MILESTONES\n";
    oss << "  Total: " << stats.total_milestones << "\n";
    oss << "  Achieved: " << stats.achieved_milestones << "\n\n";

    oss << "PROBLEM REPORTS\n";
    oss << "  Total: " << stats.total_problem_reports << "\n";
    oss << "  Open: " << stats.open_problem_reports << "\n";
    oss << "  Catastrophic (Open): " << stats.catastrophic_problems_open << "\n\n";

    oss << "DELIVERABLES\n";
    oss << "  Total: " << stats.total_deliverables << "\n";
    oss << "  Approved: " << stats.approved_deliverables << "\n";

    return oss.str();
}

std::string SystemSafetyPlan::generateScheduleReport() const {
    std::ostringstream oss;
    oss << "SAFETY ACTIVITIES SCHEDULE\n\n";

    for (const auto& phase : {SafetyPlanPhase::PLANNING, SafetyPlanPhase::PRELIMINARY_ASSESSMENT,
                              SafetyPlanPhase::DETAILED_ASSESSMENT, SafetyPlanPhase::VERIFICATION,
                              SafetyPlanPhase::CERTIFICATION}) {
        auto phase_activities = getActivitiesByPhase(phase);
        if (!phase_activities.empty()) {
            oss << phaseToString(phase) << " Phase:\n";
            for (const auto& activity : phase_activities) {
                oss << "  - " << activity.activity_name << "\n";
                oss << "    Status: " << statusToString(activity.status) << "\n";
                oss << "    Responsible: " << activity.responsible_role << "\n";
            }
            oss << "\n";
        }
    }

    return oss.str();
}

std::string SystemSafetyPlan::generateStatusReport() const {
    std::ostringstream oss;
    auto stats = calculateStatistics();

    oss << "SYSTEM SAFETY PLAN STATUS REPORT\n";
    oss << "================================\n\n";
    oss << "Report Date: " << getCurrentDateTime() << "\n";
    oss << "Project: " << project_name_ << "\n";
    oss << "Current Phase: " << phaseToString(current_phase_) << "\n\n";

    oss << "SCHEDULE STATUS\n";
    oss << "---------------\n";
    oss << "Schedule Variance: " << std::fixed << std::setprecision(1)
        << stats.schedule_variance_days << " days\n";
    oss << "Plan Completion: " << stats.plan_completion_percent << "%\n\n";

    oss << "OVERDUE ACTIVITIES\n";
    oss << "------------------\n";
    auto overdue = getOverdueActivities();
    if (overdue.empty()) {
        oss << "No overdue activities.\n\n";
    } else {
        for (const auto& activity : overdue) {
            oss << "- " << activity.activity_name << "\n";
        }
        oss << "\n";
    }

    oss << "CERTIFICATION BLOCKING ISSUES\n";
    oss << "-----------------------------\n";
    if (hasCertificationBlockingIssues()) {
        oss << "WARNING: Certification blocking issues exist!\n";
        for (const auto& problem : getCatastrophicProblems()) {
            if (problem.status != SafetyActivityStatus::APPROVED) {
                oss << "- " << problem.problem_id << ": " << problem.title << "\n";
            }
        }
    } else {
        oss << "No certification blocking issues.\n";
    }
    oss << "\n";

    oss << "UPCOMING MILESTONES (30 days)\n";
    oss << "-----------------------------\n";
    auto upcoming = getUpcomingMilestones(30);
    if (upcoming.empty()) {
        oss << "No milestones in the next 30 days.\n";
    } else {
        for (const auto& milestone : upcoming) {
            oss << "- " << milestone.milestone_name << "\n";
        }
    }

    return oss.str();
}

std::string SystemSafetyPlan::generateProblemReportSummary() const {
    std::ostringstream oss;
    oss << "PROBLEM REPORT SUMMARY\n\n";

    auto open = getOpenProblems();
    auto catastrophic = getCatastrophicProblems();

    oss << "Total Problem Reports: " << problem_reports_.size() << "\n";
    oss << "Open: " << open.size() << "\n";
    oss << "Catastrophic: " << catastrophic.size() << "\n\n";

    if (!open.empty()) {
        oss << "OPEN PROBLEMS:\n";
        for (const auto& problem : open) {
            oss << "  " << problem.problem_id << ": " << problem.title << "\n";
            oss << "    Severity: " << severityToString(problem.potential_severity) << "\n";
            oss << "    Assigned: " << problem.assigned_to << "\n\n";
        }
    }

    return oss.str();
}

std::string SystemSafetyPlan::generateARP4754AComplianceMatrix() const {
    std::ostringstream oss;
    oss << "ARP4754A SYSTEM SAFETY PLAN COMPLIANCE MATRIX\n";
    oss << "==============================================\n\n";

    struct ComplianceItem {
        std::string requirement;
        std::string description;
        bool compliant;
        std::string evidence;
    };

    std::vector<ComplianceItem> items = {
        {"5.2.1.a", "Safety organization defined", validateOrganizationCompleteness(),
         "Organization chart"},
        {"5.2.1.b", "Safety assessment methods defined", !assessment_methods_.empty(),
         "Assessment methods section"},
        {"5.2.1.c", "Independence requirements defined", !independence_requirements_.empty(),
         "Independence requirements section"},
        {"5.2.1.d", "Safety activities scheduled", !activities_.empty(),
         "Schedule section"},
        {"5.2.1.e", "Safety deliverables identified", !deliverables_.empty(),
         "Deliverables section"},
        {"5.2.1.f", "Problem reporting process defined", true,
         "Problem reporting section"},
        {"5.2.1.g", "Certification liaison planned", !certification_activities_.empty(),
         "Certification liaison section"}
    };

    for (const auto& item : items) {
        oss << "Section " << item.requirement << ": " << item.description << "\n";
        oss << "  Status: " << (item.compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
        oss << "  Evidence: " << item.evidence << "\n\n";
    }

    return oss.str();
}

SystemSafetyPlanStatistics SystemSafetyPlan::calculateStatistics() const {
    SystemSafetyPlanStatistics stats{};

    stats.total_activities = static_cast<int>(activities_.size());
    stats.total_milestones = static_cast<int>(milestones_.size());
    stats.total_problem_reports = static_cast<int>(problem_reports_.size());
    stats.total_deliverables = static_cast<int>(deliverables_.size());

    for (const auto& activity : activities_) {
        stats.activities_by_phase[activity.phase]++;
        stats.activities_by_status[activity.status]++;

        if (activity.status == SafetyActivityStatus::APPROVED) {
            stats.completed_activities++;
        } else if (activity.status == SafetyActivityStatus::IN_PROGRESS) {
            stats.in_progress_activities++;
        }

        if (isActivityOverdue(activity)) {
            stats.overdue_activities++;
        }
    }

    for (const auto& milestone : milestones_) {
        if (milestone.status == SafetyActivityStatus::APPROVED) {
            stats.achieved_milestones++;
        }
    }

    for (const auto& problem : problem_reports_) {
        if (problem.status != SafetyActivityStatus::APPROVED &&
            problem.status != SafetyActivityStatus::NOT_APPLICABLE) {
            stats.open_problem_reports++;
            if (problem.potential_severity == FailureConditionCategory::CATASTROPHIC) {
                stats.catastrophic_problems_open++;
            }
        }
    }

    for (const auto& deliverable : deliverables_) {
        if (deliverable.status == SafetyActivityStatus::APPROVED) {
            stats.approved_deliverables++;
        }
    }

    stats.schedule_variance_days = calculateScheduleVariance();

    if (stats.total_activities > 0) {
        stats.plan_completion_percent =
            (static_cast<double>(stats.completed_activities) / stats.total_activities) * 100.0;
    }

    return stats;
}

bool SystemSafetyPlan::validatePlanCompleteness() const {
    return validateOrganizationCompleteness() &&
           !assessment_methods_.empty() &&
           !activities_.empty() &&
           !milestones_.empty() &&
           !deliverables_.empty();
}

bool SystemSafetyPlan::validateOrganizationalIndependence() const {
    return validateIndependence();
}

bool SystemSafetyPlan::validateScheduleFeasibility() const {
    auto issues = validateActivityDependencies();
    return issues.empty();
}

std::vector<std::string> SystemSafetyPlan::identifyPlanGaps() const {
    std::vector<std::string> gaps;

    if (!validateOrganizationCompleteness()) {
        gaps.push_back("Safety organization roles are incomplete");
    }

    if (assessment_methods_.empty()) {
        gaps.push_back("No safety assessment methods defined");
    }

    if (activities_.empty()) {
        gaps.push_back("No safety activities scheduled");
    }

    if (milestones_.empty()) {
        gaps.push_back("No safety milestones defined");
    }

    if (independence_requirements_.empty()) {
        gaps.push_back("No independence requirements defined");
    }

    if (deliverables_.empty()) {
        gaps.push_back("No safety deliverables identified");
    }

    if (certification_activities_.empty()) {
        gaps.push_back("No certification liaison activities planned");
    }

    auto dependency_issues = validateActivityDependencies();
    for (const auto& issue : dependency_issues) {
        gaps.push_back(issue);
    }

    return gaps;
}

std::vector<std::string> SystemSafetyPlan::getComplianceIssues() const {
    std::vector<std::string> issues;

    if (!validateOrganizationCompleteness()) {
        issues.push_back("ARP4754A 5.2.1.a: Safety organization incomplete");
    }

    if (!validateIndependence()) {
        issues.push_back("ARP4754A 5.2.1.c: Independence requirements not satisfied");
    }

    if (hasCertificationBlockingIssues()) {
        issues.push_back("Open catastrophic/hazardous safety problems blocking certification");
    }

    return issues;
}

void SystemSafetyPlan::linkToSSA(std::shared_ptr<SystemSafetyAssessment> ssa) {
    linked_ssa_ = ssa;
}

bool SystemSafetyPlan::validateSSAAlignment() const {
    if (!linked_ssa_) {
        return false;
    }
    return true;
}

std::string SystemSafetyPlan::generateIntegratedReport() const {
    std::ostringstream oss;
    oss << generateSystemSafetyPlan();

    if (linked_ssa_) {
        oss << "\n\n";
        oss << "================================================================================\n";
        oss << "                    INTEGRATED SSA SUMMARY\n";
        oss << "================================================================================\n\n";
        oss << linked_ssa_->generateARP4754AComplianceReport();
    }

    return oss.str();
}

bool SystemSafetyPlan::exportToJSON(const std::string& filepath) const {
    std::ofstream file(filepath);
    if (!file.is_open()) {
        return false;
    }

    file << "{\n";
    file << "  \"project_name\": \"" << project_name_ << "\",\n";
    file << "  \"system_name\": \"" << system_name_ << "\",\n";
    file << "  \"plan_version\": \"" << plan_version_ << "\",\n";
    file << "  \"organization\": \"" << organization_ << "\",\n";
    file << "  \"certification_basis\": \"" << certification_basis_ << "\",\n";
    file << "  \"certification_authority\": \"" << certification_authority_ << "\",\n";
    file << "  \"current_phase\": \"" << phaseToString(current_phase_) << "\",\n";

    file << "  \"statistics\": {\n";
    auto stats = calculateStatistics();
    file << "    \"total_activities\": " << stats.total_activities << ",\n";
    file << "    \"completed_activities\": " << stats.completed_activities << ",\n";
    file << "    \"total_milestones\": " << stats.total_milestones << ",\n";
    file << "    \"achieved_milestones\": " << stats.achieved_milestones << ",\n";
    file << "    \"open_problem_reports\": " << stats.open_problem_reports << ",\n";
    file << "    \"plan_completion_percent\": " << stats.plan_completion_percent << "\n";
    file << "  }\n";
    file << "}\n";

    file.close();
    return true;
}

bool SystemSafetyPlan::importFromJSON(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        return false;
    }
    file.close();
    return true;
}

bool SystemSafetyPlan::exportToHTML(const std::string& filepath) const {
    std::ofstream file(filepath);
    if (!file.is_open()) {
        return false;
    }

    file << "<!DOCTYPE html>\n";
    file << "<html>\n<head>\n";
    file << "<title>System Safety Plan: " << project_name_ << "</title>\n";
    file << "<style>\n";
    file << "body { font-family: Arial, sans-serif; margin: 40px; }\n";
    file << "h1 { color: #333; }\n";
    file << "h2 { color: #666; border-bottom: 1px solid #ccc; }\n";
    file << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    file << "th { background-color: #f4f4f4; }\n";
    file << ".compliant { color: green; }\n";
    file << ".non-compliant { color: red; }\n";
    file << "</style>\n";
    file << "</head>\n<body>\n";

    file << "<h1>System Safety Plan</h1>\n";
    file << "<p><strong>Project:</strong> " << project_name_ << "</p>\n";
    file << "<p><strong>System:</strong> " << system_name_ << "</p>\n";
    file << "<p><strong>Version:</strong> " << plan_version_ << "</p>\n";
    file << "<p><strong>Date:</strong> " << getCurrentDateTime() << "</p>\n";

    auto stats = calculateStatistics();
    file << "<h2>Summary</h2>\n";
    file << "<table>\n";
    file << "<tr><th>Metric</th><th>Value</th></tr>\n";
    file << "<tr><td>Plan Completion</td><td>" << std::fixed << std::setprecision(1)
         << stats.plan_completion_percent << "%</td></tr>\n";
    file << "<tr><td>Activities Completed</td><td>" << stats.completed_activities
         << "/" << stats.total_activities << "</td></tr>\n";
    file << "<tr><td>Milestones Achieved</td><td>" << stats.achieved_milestones
         << "/" << stats.total_milestones << "</td></tr>\n";
    file << "<tr><td>Open Problems</td><td>" << stats.open_problem_reports << "</td></tr>\n";
    file << "</table>\n";

    file << "</body>\n</html>\n";
    file.close();
    return true;
}

std::string SystemSafetyPlan::getCurrentDateTime() const {
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::string SystemSafetyPlan::phaseToString(SafetyPlanPhase phase) const {
    switch (phase) {
        case SafetyPlanPhase::PLANNING: return "Planning";
        case SafetyPlanPhase::PRELIMINARY_ASSESSMENT: return "Preliminary Assessment (PSSA)";
        case SafetyPlanPhase::DETAILED_ASSESSMENT: return "Detailed Assessment (SSA)";
        case SafetyPlanPhase::VERIFICATION: return "Verification";
        case SafetyPlanPhase::CERTIFICATION: return "Certification";
        case SafetyPlanPhase::IN_SERVICE: return "In Service";
        default: return "Unknown";
    }
}

std::string SystemSafetyPlan::statusToString(SafetyActivityStatus status) const {
    switch (status) {
        case SafetyActivityStatus::NOT_STARTED: return "Not Started";
        case SafetyActivityStatus::IN_PROGRESS: return "In Progress";
        case SafetyActivityStatus::UNDER_REVIEW: return "Under Review";
        case SafetyActivityStatus::APPROVED: return "Approved";
        case SafetyActivityStatus::DEFERRED: return "Deferred";
        case SafetyActivityStatus::NOT_APPLICABLE: return "Not Applicable";
        default: return "Unknown";
    }
}

std::string SystemSafetyPlan::severityToString(FailureConditionCategory category) const {
    switch (category) {
        case FailureConditionCategory::NO_SAFETY_EFFECT: return "No Safety Effect";
        case FailureConditionCategory::MINOR: return "Minor";
        case FailureConditionCategory::MAJOR: return "Major";
        case FailureConditionCategory::HAZARDOUS: return "Hazardous";
        case FailureConditionCategory::CATASTROPHIC: return "Catastrophic";
        default: return "Unknown";
    }
}

bool SystemSafetyPlan::isActivityOverdue(const SafetyActivity& activity) const {
    if (activity.status == SafetyActivityStatus::APPROVED ||
        activity.status == SafetyActivityStatus::NOT_APPLICABLE) {
        return false;
    }
    return activity.planned_completion < std::chrono::system_clock::now();
}

double SystemSafetyPlan::calculateScheduleVariance() const {
    double total_variance = 0.0;
    int count = 0;

    for (const auto& activity : activities_) {
        if (activity.actual_completion != std::chrono::system_clock::time_point{}) {
            auto variance = std::chrono::duration_cast<std::chrono::hours>(
                activity.actual_completion - activity.planned_completion).count();
            total_variance += variance / 24.0;
            count++;
        }
    }

    return count > 0 ? total_variance / count : 0.0;
}

std::vector<std::string> SystemSafetyPlan::validateActivityDependencies() const {
    std::vector<std::string> issues;

    for (const auto& activity : activities_) {
        for (const auto& dep_id : activity.dependencies) {
            auto it = std::find_if(activities_.begin(), activities_.end(),
                [&dep_id](const SafetyActivity& a) { return a.activity_id == dep_id; });

            if (it == activities_.end()) {
                issues.push_back("Activity " + activity.activity_id +
                               " has undefined dependency: " + dep_id);
            } else if (it->planned_completion > activity.planned_start) {
                issues.push_back("Activity " + activity.activity_id +
                               " starts before dependency " + dep_id + " completes");
            }
        }
    }

    return issues;
}

// Factory implementation
std::unique_ptr<SystemSafetyPlan> SystemSafetyPlanFactory::createAutopilotSSP(
    const std::string& project_name) {
    auto ssp = std::make_unique<SystemSafetyPlan>(project_name, "Autopilot System");

    addStandardOrganizationRoles(*ssp);
    addStandardAssessmentMethods(*ssp);
    addStandardActivities(*ssp);
    addStandardMilestones(*ssp);
    addStandardDeliverables(*ssp);
    addStandardIndependenceRequirements(*ssp);
    addCertificationActivities(*ssp);

    return ssp;
}

std::unique_ptr<SystemSafetyPlan> SystemSafetyPlanFactory::createFCCSSP(
    const std::string& project_name) {
    auto ssp = std::make_unique<SystemSafetyPlan>(project_name, "Flight Control Computer");
    addStandardOrganizationRoles(*ssp);
    addStandardAssessmentMethods(*ssp);
    return ssp;
}

std::unique_ptr<SystemSafetyPlan> SystemSafetyPlanFactory::createFEPSSP(
    const std::string& project_name) {
    auto ssp = std::make_unique<SystemSafetyPlan>(project_name, "Flight Envelope Protection");
    addStandardOrganizationRoles(*ssp);
    addStandardAssessmentMethods(*ssp);
    return ssp;
}

std::unique_ptr<SystemSafetyPlan> SystemSafetyPlanFactory::createSPSSSP(
    const std::string& project_name) {
    auto ssp = std::make_unique<SystemSafetyPlan>(project_name, "Stall Protection System");
    addStandardOrganizationRoles(*ssp);
    addStandardAssessmentMethods(*ssp);
    return ssp;
}

void SystemSafetyPlanFactory::addStandardOrganizationRoles(SystemSafetyPlan& ssp) {
    SafetyOrganizationRole safety_manager;
    safety_manager.role_id = "SAFETY_MANAGER";
    safety_manager.role_title = "Safety Manager";
    safety_manager.responsibilities = "Overall safety program management, certification liaison";
    safety_manager.qualifications = "10+ years aviation safety experience, DER qualified";
    safety_manager.requires_independence = false;
    safety_manager.authority = {"Safety program approval", "Certification coordination"};
    ssp.defineOrganizationRole(safety_manager);

    SafetyOrganizationRole safety_engineer;
    safety_engineer.role_id = "SAFETY_ENGINEER";
    safety_engineer.role_title = "Safety Engineer";
    safety_engineer.responsibilities = "Conduct safety analyses (FHA, PSSA, SSA), hazard identification";
    safety_engineer.qualifications = "5+ years safety analysis experience, ARP4761 trained";
    safety_engineer.requires_independence = false;
    safety_engineer.reporting_to = {"SAFETY_MANAGER"};
    ssp.defineOrganizationRole(safety_engineer);

    SafetyOrganizationRole independent_reviewer;
    independent_reviewer.role_id = "INDEPENDENT_REVIEWER";
    independent_reviewer.role_title = "Independent Safety Reviewer";
    independent_reviewer.responsibilities = "Independent review of safety analyses and DAL A software";
    independent_reviewer.qualifications = "10+ years experience, not involved in design/development";
    independent_reviewer.requires_independence = true;
    independent_reviewer.authority = {"Safety analysis approval", "Independence verification"};
    ssp.defineOrganizationRole(independent_reviewer);

    SafetyOrganizationRole der;
    der.role_id = "DER";
    der.role_title = "Designated Engineering Representative";
    der.responsibilities = "Certification compliance verification, FAA/EASA coordination";
    der.qualifications = "FAA/EASA DER designation";
    der.requires_independence = true;
    ssp.defineOrganizationRole(der);
}

void SystemSafetyPlanFactory::addStandardAssessmentMethods(SystemSafetyPlan& ssp) {
    SafetyAssessmentMethod fha;
    fha.method_id = "FHA";
    fha.method_name = "Functional Hazard Assessment";
    fha.standard_reference = "ARP4761 Section 4";
    fha.description = "Systematic identification and classification of aircraft function hazards";
    fha.applicable_phases = {"PLANNING", "PRELIMINARY_ASSESSMENT"};
    fha.required_inputs = {"System functional description", "Aircraft operational concept"};
    fha.expected_outputs = {"FHA report", "Failure condition list"};
    fha.is_quantitative = false;
    fha.applicable_severities = {FailureConditionCategory::CATASTROPHIC,
                                  FailureConditionCategory::HAZARDOUS,
                                  FailureConditionCategory::MAJOR};
    ssp.defineAssessmentMethod(fha);

    SafetyAssessmentMethod pssa;
    pssa.method_id = "PSSA";
    pssa.method_name = "Preliminary System Safety Assessment";
    pssa.standard_reference = "ARP4761 Section 5";
    pssa.description = "Preliminary analysis of system architecture against safety requirements";
    pssa.applicable_phases = {"PRELIMINARY_ASSESSMENT"};
    pssa.required_inputs = {"FHA results", "System architecture"};
    pssa.expected_outputs = {"PSSA report", "DAL allocation", "Safety requirements"};
    pssa.is_quantitative = true;
    ssp.defineAssessmentMethod(pssa);

    SafetyAssessmentMethod ssa;
    ssa.method_id = "SSA";
    ssa.method_name = "System Safety Assessment";
    ssa.standard_reference = "ARP4761 Section 6";
    ssa.description = "Detailed verification of system design against safety requirements";
    ssa.applicable_phases = {"DETAILED_ASSESSMENT", "VERIFICATION"};
    ssa.required_inputs = {"PSSA results", "Detailed design", "Test results"};
    ssa.expected_outputs = {"SSA report", "Safety compliance evidence"};
    ssa.is_quantitative = true;
    ssp.defineAssessmentMethod(ssa);

    SafetyAssessmentMethod fta;
    fta.method_id = "FTA";
    fta.method_name = "Fault Tree Analysis";
    fta.standard_reference = "ARP4761 Appendix C";
    fta.description = "Top down deductive analysis of failure conditions";
    fta.applicable_phases = {"PRELIMINARY_ASSESSMENT", "DETAILED_ASSESSMENT"};
    fta.is_quantitative = true;
    fta.applicable_severities = {FailureConditionCategory::CATASTROPHIC,
                                  FailureConditionCategory::HAZARDOUS};
    ssp.defineAssessmentMethod(fta);

    SafetyAssessmentMethod fmea;
    fmea.method_id = "FMEA";
    fmea.method_name = "Failure Mode and Effects Analysis";
    fmea.standard_reference = "ARP4761 Appendix E";
    fmea.description = "Bottom up inductive analysis of component failure effects";
    fmea.applicable_phases = {"DETAILED_ASSESSMENT"};
    fmea.is_quantitative = false;
    ssp.defineAssessmentMethod(fmea);

    SafetyAssessmentMethod cca;
    cca.method_id = "CCA";
    cca.method_name = "Common Cause Analysis";
    cca.standard_reference = "ARP4761 Appendix G";
    cca.description = "Analysis of common cause and common mode failures";
    cca.applicable_phases = {"DETAILED_ASSESSMENT"};
    cca.is_quantitative = false;
    ssp.defineAssessmentMethod(cca);
}

void SystemSafetyPlanFactory::addStandardActivities(SystemSafetyPlan& ssp) {
    SafetyActivity develop_ssp;
    develop_ssp.activity_id = "ACT-001";
    develop_ssp.activity_name = "Develop System Safety Plan";
    develop_ssp.description = "Develop and approve the System Safety Plan per ARP4754A";
    develop_ssp.phase = SafetyPlanPhase::PLANNING;
    develop_ssp.status = SafetyActivityStatus::NOT_STARTED;
    develop_ssp.responsible_role = "SAFETY_MANAGER";
    develop_ssp.reviewer_role = "DER";
    develop_ssp.outputs = {"System Safety Plan"};
    ssp.defineActivity(develop_ssp);

    SafetyActivity conduct_fha;
    conduct_fha.activity_id = "ACT-002";
    conduct_fha.activity_name = "Conduct Functional Hazard Assessment";
    conduct_fha.description = "Identify and classify aircraft function hazards";
    conduct_fha.phase = SafetyPlanPhase::PLANNING;
    conduct_fha.status = SafetyActivityStatus::NOT_STARTED;
    conduct_fha.responsible_role = "SAFETY_ENGINEER";
    conduct_fha.reviewer_role = "INDEPENDENT_REVIEWER";
    conduct_fha.inputs = {"System functional description"};
    conduct_fha.outputs = {"FHA report"};
    conduct_fha.dependencies = {"ACT-001"};
    ssp.defineActivity(conduct_fha);

    SafetyActivity conduct_pssa;
    conduct_pssa.activity_id = "ACT-003";
    conduct_pssa.activity_name = "Conduct Preliminary System Safety Assessment";
    conduct_pssa.description = "Analyze system architecture and allocate DAL";
    conduct_pssa.phase = SafetyPlanPhase::PRELIMINARY_ASSESSMENT;
    conduct_pssa.status = SafetyActivityStatus::NOT_STARTED;
    conduct_pssa.responsible_role = "SAFETY_ENGINEER";
    conduct_pssa.reviewer_role = "INDEPENDENT_REVIEWER";
    conduct_pssa.inputs = {"FHA report", "System architecture"};
    conduct_pssa.outputs = {"PSSA report", "DAL allocation"};
    conduct_pssa.dependencies = {"ACT-002"};
    ssp.defineActivity(conduct_pssa);

    SafetyActivity conduct_ssa;
    conduct_ssa.activity_id = "ACT-004";
    conduct_ssa.activity_name = "Conduct System Safety Assessment";
    conduct_ssa.description = "Verify system design against safety requirements";
    conduct_ssa.phase = SafetyPlanPhase::DETAILED_ASSESSMENT;
    conduct_ssa.status = SafetyActivityStatus::NOT_STARTED;
    conduct_ssa.responsible_role = "SAFETY_ENGINEER";
    conduct_ssa.reviewer_role = "INDEPENDENT_REVIEWER";
    conduct_ssa.inputs = {"PSSA report", "Detailed design", "Test results"};
    conduct_ssa.outputs = {"SSA report"};
    conduct_ssa.dependencies = {"ACT-003"};
    ssp.defineActivity(conduct_ssa);

    SafetyActivity conduct_cca;
    conduct_cca.activity_id = "ACT-005";
    conduct_cca.activity_name = "Conduct Common Cause Analysis";
    conduct_cca.description = "Analyze common cause and common mode failures";
    conduct_cca.phase = SafetyPlanPhase::DETAILED_ASSESSMENT;
    conduct_cca.status = SafetyActivityStatus::NOT_STARTED;
    conduct_cca.responsible_role = "SAFETY_ENGINEER";
    conduct_cca.reviewer_role = "INDEPENDENT_REVIEWER";
    conduct_cca.outputs = {"CCA report"};
    conduct_cca.dependencies = {"ACT-003"};
    ssp.defineActivity(conduct_cca);
}

void SystemSafetyPlanFactory::addStandardMilestones(SystemSafetyPlan& ssp) {
    SafetyMilestone ssp_approval;
    ssp_approval.milestone_id = "MS-001";
    ssp_approval.milestone_name = "System Safety Plan Approval";
    ssp_approval.description = "SSP approved by certification authority";
    ssp_approval.phase = SafetyPlanPhase::PLANNING;
    ssp_approval.required_deliverables = {"System Safety Plan"};
    ssp_approval.is_certification_milestone = true;
    ssp_approval.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineMilestone(ssp_approval);

    SafetyMilestone fha_complete;
    fha_complete.milestone_id = "MS-002";
    fha_complete.milestone_name = "FHA Complete";
    fha_complete.description = "Functional Hazard Assessment reviewed and approved";
    fha_complete.phase = SafetyPlanPhase::PLANNING;
    fha_complete.required_deliverables = {"FHA report"};
    fha_complete.is_certification_milestone = true;
    fha_complete.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineMilestone(fha_complete);

    SafetyMilestone pssa_complete;
    pssa_complete.milestone_id = "MS-003";
    pssa_complete.milestone_name = "PSSA Complete";
    pssa_complete.description = "Preliminary SSA and DAL allocation approved";
    pssa_complete.phase = SafetyPlanPhase::PRELIMINARY_ASSESSMENT;
    pssa_complete.required_deliverables = {"PSSA report", "DAL allocation"};
    pssa_complete.is_certification_milestone = true;
    pssa_complete.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineMilestone(pssa_complete);

    SafetyMilestone ssa_complete;
    ssa_complete.milestone_id = "MS-004";
    ssa_complete.milestone_name = "SSA Complete";
    ssa_complete.description = "System Safety Assessment approved for certification";
    ssa_complete.phase = SafetyPlanPhase::DETAILED_ASSESSMENT;
    ssa_complete.required_deliverables = {"SSA report", "CCA report"};
    ssa_complete.is_certification_milestone = true;
    ssa_complete.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineMilestone(ssa_complete);
}

void SystemSafetyPlanFactory::addStandardDeliverables(SystemSafetyPlan& ssp) {
    SafetyDeliverable ssp_doc;
    ssp_doc.deliverable_id = "DEL-001";
    ssp_doc.deliverable_name = "System Safety Plan";
    ssp_doc.deliverable_type = "SSP";
    ssp_doc.description = "System Safety Plan per ARP4754A Section 5.2.1";
    ssp_doc.phase = SafetyPlanPhase::PLANNING;
    ssp_doc.responsible_role = "SAFETY_MANAGER";
    ssp_doc.requires_certification_approval = true;
    ssp_doc.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineDeliverable(ssp_doc);

    SafetyDeliverable fha_doc;
    fha_doc.deliverable_id = "DEL-002";
    fha_doc.deliverable_name = "Functional Hazard Assessment";
    fha_doc.deliverable_type = "FHA";
    fha_doc.description = "Aircraft level FHA per ARP4761";
    fha_doc.phase = SafetyPlanPhase::PLANNING;
    fha_doc.responsible_role = "SAFETY_ENGINEER";
    fha_doc.requires_certification_approval = true;
    fha_doc.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineDeliverable(fha_doc);

    SafetyDeliverable pssa_doc;
    pssa_doc.deliverable_id = "DEL-003";
    pssa_doc.deliverable_name = "Preliminary System Safety Assessment";
    pssa_doc.deliverable_type = "PSSA";
    pssa_doc.description = "PSSA including DAL allocation";
    pssa_doc.phase = SafetyPlanPhase::PRELIMINARY_ASSESSMENT;
    pssa_doc.responsible_role = "SAFETY_ENGINEER";
    pssa_doc.requires_certification_approval = true;
    pssa_doc.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineDeliverable(pssa_doc);

    SafetyDeliverable ssa_doc;
    ssa_doc.deliverable_id = "DEL-004";
    ssa_doc.deliverable_name = "System Safety Assessment";
    ssa_doc.deliverable_type = "SSA";
    ssa_doc.description = "SSA per ARP4761";
    ssa_doc.phase = SafetyPlanPhase::DETAILED_ASSESSMENT;
    ssa_doc.responsible_role = "SAFETY_ENGINEER";
    ssa_doc.requires_certification_approval = true;
    ssa_doc.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineDeliverable(ssa_doc);

    SafetyDeliverable cca_doc;
    cca_doc.deliverable_id = "DEL-005";
    cca_doc.deliverable_name = "Common Cause Analysis";
    cca_doc.deliverable_type = "CCA";
    cca_doc.description = "CCA per ARP4761";
    cca_doc.phase = SafetyPlanPhase::DETAILED_ASSESSMENT;
    cca_doc.responsible_role = "SAFETY_ENGINEER";
    cca_doc.requires_certification_approval = true;
    cca_doc.status = SafetyActivityStatus::NOT_STARTED;
    ssp.defineDeliverable(cca_doc);
}

void SystemSafetyPlanFactory::addStandardIndependenceRequirements(SystemSafetyPlan& ssp) {
    IndependenceRequirement dal_a_review;
    dal_a_review.requirement_id = "IND-001";
    dal_a_review.activity_type = "DAL A Software Review";
    dal_a_review.applicable_dal = certification::DesignAssuranceLevel::DAL_A;
    dal_a_review.independence_level = "separation";
    dal_a_review.justification = "DO-178C requires independent review for DAL A software";
    dal_a_review.verification_method = "Organizational chart showing separation";
    dal_a_review.is_satisfied = false;
    ssp.defineIndependenceRequirement(dal_a_review);

    IndependenceRequirement dal_a_testing;
    dal_a_testing.requirement_id = "IND-002";
    dal_a_testing.activity_type = "DAL A Software Testing";
    dal_a_testing.applicable_dal = certification::DesignAssuranceLevel::DAL_A;
    dal_a_testing.independence_level = "separation";
    dal_a_testing.justification = "DO-178C requires independent testing for DAL A software";
    dal_a_testing.verification_method = "Test team organizational separation";
    dal_a_testing.is_satisfied = false;
    ssp.defineIndependenceRequirement(dal_a_testing);

    IndependenceRequirement safety_analysis_review;
    safety_analysis_review.requirement_id = "IND-003";
    safety_analysis_review.activity_type = "Safety Analysis Review";
    safety_analysis_review.applicable_dal = certification::DesignAssuranceLevel::DAL_A;
    safety_analysis_review.independence_level = "oversight";
    safety_analysis_review.justification = "ARP4754A requires independent review of safety analyses";
    safety_analysis_review.verification_method = "Independent reviewer assignment";
    safety_analysis_review.is_satisfied = false;
    ssp.defineIndependenceRequirement(safety_analysis_review);
}

void SystemSafetyPlanFactory::addCertificationActivities(SystemSafetyPlan& ssp) {
    CertificationLiaisonActivity soi1;
    soi1.activity_id = "CERT-001";
    soi1.activity_type = "SOI-1";
    soi1.description = "Stage of Involvement 1: Plan Review";
    soi1.certification_authority = "FAA";
    soi1.artifacts_presented = {"System Safety Plan", "Software Plan"};
    soi1.status = SafetyActivityStatus::NOT_STARTED;
    ssp.scheduleCertificationActivity(soi1);

    CertificationLiaisonActivity soi2;
    soi2.activity_id = "CERT-002";
    soi2.activity_type = "SOI-2";
    soi2.description = "Stage of Involvement 2: Development Review";
    soi2.certification_authority = "FAA";
    soi2.artifacts_presented = {"FHA", "PSSA", "DAL Allocation"};
    soi2.status = SafetyActivityStatus::NOT_STARTED;
    ssp.scheduleCertificationActivity(soi2);

    CertificationLiaisonActivity soi3;
    soi3.activity_id = "CERT-003";
    soi3.activity_type = "SOI-3";
    soi3.description = "Stage of Involvement 3: Verification Review";
    soi3.certification_authority = "FAA";
    soi3.artifacts_presented = {"SSA", "Test Results", "Coverage Analysis"};
    soi3.status = SafetyActivityStatus::NOT_STARTED;
    ssp.scheduleCertificationActivity(soi3);

    CertificationLiaisonActivity soi4;
    soi4.activity_id = "CERT-004";
    soi4.activity_type = "SOI-4";
    soi4.description = "Stage of Involvement 4: Final Review";
    soi4.certification_authority = "FAA";
    soi4.artifacts_presented = {"Software Accomplishment Summary", "Configuration Index"};
    soi4.status = SafetyActivityStatus::NOT_STARTED;
    ssp.scheduleCertificationActivity(soi4);
}

// Compliance checker implementation
std::map<std::string, bool> SSPComplianceChecker::checkARP4754ACompliance(const SystemSafetyPlan& ssp) {
    std::map<std::string, bool> compliance;

    compliance["5.2.1.a_organization"] = ssp.validateOrganizationCompleteness();
    compliance["5.2.1.b_methods"] = !ssp.getAssessmentMethods().empty();
    compliance["5.2.1.c_independence"] = !ssp.getIndependenceRequirements().empty();
    compliance["5.2.1.d_schedule"] = !ssp.getActivities().empty();
    compliance["5.2.1.e_deliverables"] = !ssp.getDeliverables().empty();
    compliance["5.2.1.f_problem_reporting"] = true;
    compliance["5.2.1.g_certification_liaison"] = !ssp.getCertificationActivities().empty();

    return compliance;
}

std::string SSPComplianceChecker::generateComplianceReport(const SystemSafetyPlan& ssp) {
    std::ostringstream oss;
    auto compliance = checkARP4754ACompliance(ssp);

    oss << "ARP4754A SYSTEM SAFETY PLAN COMPLIANCE REPORT\n";
    oss << "==============================================\n\n";
    oss << "Project: " << ssp.getProjectName() << "\n";
    oss << "System: " << ssp.getSystemName() << "\n";
    oss << "Plan Version: " << ssp.getPlanVersion() << "\n\n";

    int compliant = 0;
    int total = 0;

    oss << "COMPLIANCE STATUS\n";
    oss << "-----------------\n\n";

    for (const auto& [requirement, status] : compliance) {
        oss << requirement << ": " << (status ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
        if (status) compliant++;
        total++;
    }

    oss << "\n";
    oss << "SUMMARY\n";
    oss << "-------\n";
    oss << "Compliant: " << compliant << "/" << total << "\n";
    oss << "Compliance Rate: " << std::fixed << std::setprecision(1)
        << (static_cast<double>(compliant) / total * 100.0) << "%\n";

    return oss.str();
}

std::vector<std::string> SSPComplianceChecker::identifyMissingElements(const SystemSafetyPlan& ssp) {
    return ssp.identifyPlanGaps();
}

} // namespace safety
} // namespace ap
