#include "ivv_tracking_system.h"
#include <sstream>
#include <iomanip>
#include <fstream>
#include <algorithm>
#include <ctime>

namespace ap {
namespace certification {

// IVVTrackingSystem Implementation

IVVTrackingSystem::IVVTrackingSystem()
    : project_name_()
    , default_dal_(DAL::A)
    , initialized_(false)
    , next_activity_id_(1)
    , next_conflict_id_(1)
    , evidence_db_(nullptr) {
}

IVVTrackingSystem::~IVVTrackingSystem() = default;

StatusCode IVVTrackingSystem::initialize(const std::string& project_name, DAL dal_level) {
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    project_name_ = project_name;
    default_dal_ = dal_level;

    initializeDefaultConfigurations();

    initialized_ = true;

    recordAuditEntry("SYSTEM", "INITIALIZE",
                     "IV&V Tracking System initialized for project: " + project_name);

    return StatusCode::SUCCESS;
}

void IVVTrackingSystem::initializeDefaultConfigurations() {
    independence_config_[DAL::A] = IndependenceConfigurationFactory::createDALA();
    independence_config_[DAL::B] = IndependenceConfigurationFactory::createDALB();
    independence_config_[DAL::C] = IndependenceConfigurationFactory::createDALC();
    independence_config_[DAL::D] = IndependenceConfigurationFactory::createDALD();

    // DAL E has no independence requirements
    IndependenceConfiguration dal_e_config;
    dal_e_config.dal_level = DAL::E;
    dal_e_config.require_different_team = false;
    dal_e_config.require_different_organization = false;
    dal_e_config.require_oversight = false;
    independence_config_[DAL::E] = dal_e_config;
}

StatusCode IVVTrackingSystem::registerPersonnel(const PersonnelQualification& personnel) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (personnel.personnel_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (personnel_.find(personnel.personnel_id) != personnel_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }

    personnel_[personnel.personnel_id] = personnel;

    recordAuditEntry(personnel.personnel_id, "REGISTER_PERSONNEL",
                     "Registered personnel: " + personnel.name);

    return StatusCode::SUCCESS;
}

StatusCode IVVTrackingSystem::updatePersonnel(const std::string& personnel_id,
                                               const PersonnelQualification& personnel) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto it = personnel_.find(personnel_id);
    if (it == personnel_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second = personnel;

    recordAuditEntry(personnel_id, "UPDATE_PERSONNEL",
                     "Updated personnel record: " + personnel.name);

    return StatusCode::SUCCESS;
}

PersonnelQualification IVVTrackingSystem::getPersonnel(const std::string& personnel_id) const {
    auto it = personnel_.find(personnel_id);
    if (it != personnel_.end()) {
        return it->second;
    }
    return PersonnelQualification();
}

std::vector<PersonnelQualification> IVVTrackingSystem::getAllPersonnel() const {
    std::vector<PersonnelQualification> result;
    result.reserve(personnel_.size());
    for (const auto& pair : personnel_) {
        result.push_back(pair.second);
    }
    return result;
}

bool IVVTrackingSystem::isQualifiedForRole(const std::string& personnel_id,
                                            PersonnelRole role) const {
    auto it = personnel_.find(personnel_id);
    if (it == personnel_.end()) {
        return false;
    }

    const auto& roles = it->second.qualified_roles;
    return std::find(roles.begin(), roles.end(), role) != roles.end();
}

StatusCode IVVTrackingSystem::addIndependenceRestriction(
    const std::string& personnel_id,
    const std::string& restricted_personnel_id,
    const std::string& reason) {

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto it = personnel_.find(personnel_id);
    if (it == personnel_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second.independence_restrictions.insert(restricted_personnel_id);

    recordAuditEntry(personnel_id, "ADD_RESTRICTION",
                     "Added independence restriction for " + restricted_personnel_id +
                     ": " + reason);

    return StatusCode::SUCCESS;
}

std::string IVVTrackingSystem::registerActivity(const VVActivityRecord& activity) {
    if (!initialized_) {
        return "";
    }

    VVActivityRecord new_activity = activity;
    new_activity.activity_id = generateActivityId();
    new_activity.status = VVActivityStatus::PLANNED;

    // Determine required independence level based on activity type and DAL
    new_activity.required_independence = getRequiredIndependence(
        activity.activity_type, activity.dal_level);

    activities_[new_activity.activity_id] = new_activity;

    recordAuditEntry(new_activity.activity_id, "REGISTER_ACTIVITY",
                     "Registered V&V activity: " + new_activity.title);

    return new_activity.activity_id;
}

StatusCode IVVTrackingSystem::updateActivityStatus(const std::string& activity_id,
                                                    VVActivityStatus status,
                                                    const std::string& notes) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto it = activities_.find(activity_id);
    if (it == activities_.end()) {
        return StatusCode::NOT_FOUND;
    }

    VVActivityStatus old_status = it->second.status;
    it->second.status = status;

    if (status == VVActivityStatus::IN_PROGRESS) {
        it->second.start_date = std::chrono::system_clock::now();
    } else if (status == VVActivityStatus::COMPLETED) {
        it->second.completion_date = std::chrono::system_clock::now();
    } else if (status == VVActivityStatus::APPROVED) {
        it->second.approval_date = std::chrono::system_clock::now();
    }

    recordAuditEntry(activity_id, "STATUS_UPDATE",
                     "Status changed from " + formatStatus(old_status) +
                     " to " + formatStatus(status) + ". Notes: " + notes);

    return StatusCode::SUCCESS;
}

StatusCode IVVTrackingSystem::assignVerifier(const std::string& activity_id,
                                              const std::string& verifier_id) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto it = activities_.find(activity_id);
    if (it == activities_.end()) {
        return StatusCode::NOT_FOUND;
    }

    // Check if verifier exists
    if (personnel_.find(verifier_id) == personnel_.end()) {
        return StatusCode::NOT_FOUND;
    }

    // Check for independence conflicts
    auto conflicts = checkIndependenceConflicts(activity_id, verifier_id);
    if (!conflicts.empty()) {
        // Record the conflicts
        for (const auto& conflict : conflicts) {
            IndependenceConflict new_conflict = conflict;
            new_conflict.conflict_id = generateConflictId();
            new_conflict.detected_date = std::chrono::system_clock::now();
            new_conflict.resolved = false;
            conflicts_[new_conflict.conflict_id] = new_conflict;

            recordAuditEntry(activity_id, "INDEPENDENCE_CONFLICT",
                             "Conflict detected: " + conflict.conflict_description);
        }
        return StatusCode::ERROR_INTEGRITY_VIOLATION;
    }

    it->second.verifier_id = verifier_id;

    recordAuditEntry(activity_id, "ASSIGN_VERIFIER",
                     "Assigned verifier: " + verifier_id);

    return StatusCode::SUCCESS;
}

StatusCode IVVTrackingSystem::recordActivityCompletion(
    const std::string& activity_id,
    bool passed,
    const std::string& findings,
    const std::string& evidence_reference) {

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto it = activities_.find(activity_id);
    if (it == activities_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second.status = VVActivityStatus::COMPLETED;
    it->second.completion_date = std::chrono::system_clock::now();
    it->second.passed = passed;
    it->second.findings_summary = findings;
    it->second.evidence_reference = evidence_reference;

    recordAuditEntry(activity_id, "COMPLETE_ACTIVITY",
                     "Activity completed. Passed: " + std::string(passed ? "Yes" : "No") +
                     ". Findings: " + findings);

    return StatusCode::SUCCESS;
}

VVActivityRecord IVVTrackingSystem::getActivity(const std::string& activity_id) const {
    auto it = activities_.find(activity_id);
    if (it != activities_.end()) {
        return it->second;
    }
    return VVActivityRecord();
}

std::vector<VVActivityRecord> IVVTrackingSystem::getActivitiesByPhase(VVPhase phase) const {
    std::vector<VVActivityRecord> result;
    for (const auto& pair : activities_) {
        if (pair.second.phase == phase) {
            result.push_back(pair.second);
        }
    }
    return result;
}

std::vector<VVActivityRecord> IVVTrackingSystem::getActivitiesByType(VVActivityType type) const {
    std::vector<VVActivityRecord> result;
    for (const auto& pair : activities_) {
        if (pair.second.activity_type == type) {
            result.push_back(pair.second);
        }
    }
    return result;
}

std::vector<VVActivityRecord> IVVTrackingSystem::getActivitiesForRequirement(
    const std::string& requirement_id) const {
    std::vector<VVActivityRecord> result;
    for (const auto& pair : activities_) {
        const auto& reqs = pair.second.requirement_ids;
        if (std::find(reqs.begin(), reqs.end(), requirement_id) != reqs.end()) {
            result.push_back(pair.second);
        }
    }
    return result;
}

bool IVVTrackingSystem::verifyIndependence(const std::string& activity_id) const {
    auto it = activities_.find(activity_id);
    if (it == activities_.end()) {
        return false;
    }

    const auto& activity = it->second;

    if (activity.verifier_id.empty()) {
        return false;  // No verifier assigned
    }

    return checkRoleIndependence(activity.author_id, activity.verifier_id,
                                  activity.activity_type, activity.dal_level) &&
           checkOrganizationalIndependence(activity.author_id, activity.verifier_id,
                                            activity.dal_level);
}

std::vector<IndependenceConflict> IVVTrackingSystem::checkIndependenceConflicts(
    const std::string& activity_id,
    const std::string& verifier_id) const {

    std::vector<IndependenceConflict> conflicts;

    auto activity_it = activities_.find(activity_id);
    if (activity_it == activities_.end()) {
        return conflicts;
    }

    const auto& activity = activity_it->second;
    IndependenceLevel required = activity.required_independence;

    // Check if author and verifier are the same
    if (activity.author_id == verifier_id) {
        if (required != IndependenceLevel::NONE) {
            IndependenceConflict conflict;
            conflict.activity_id = activity_id;
            conflict.personnel_id = verifier_id;
            conflict.conflict_type = "author_verifier_same";
            conflict.conflict_description = "Author and verifier are the same person";
            conflict.required_level = required;
            conflict.actual_level = IndependenceLevel::NONE;
            conflicts.push_back(conflict);
        }
    }

    // Check direct independence restrictions
    if (hasDirectRestriction(verifier_id, activity.author_id)) {
        IndependenceConflict conflict;
        conflict.activity_id = activity_id;
        conflict.personnel_id = verifier_id;
        conflict.conflict_type = "direct_restriction";
        conflict.conflict_description = "Direct independence restriction exists between personnel";
        conflict.required_level = required;
        conflict.actual_level = IndependenceLevel::NONE;
        conflicts.push_back(conflict);
    }

    // Check role independence
    if (!checkRoleIndependence(activity.author_id, verifier_id,
                                activity.activity_type, activity.dal_level)) {
        IndependenceConflict conflict;
        conflict.activity_id = activity_id;
        conflict.personnel_id = verifier_id;
        conflict.conflict_type = "role_conflict";
        conflict.conflict_description = "Role independence requirements not met";
        conflict.required_level = required;
        conflict.actual_level = IndependenceLevel::SEPARATION;
        conflicts.push_back(conflict);
    }

    // Check organizational independence for DAL A
    if (required == IndependenceLevel::FULL_INDEPENDENCE) {
        if (!checkOrganizationalIndependence(activity.author_id, verifier_id,
                                              activity.dal_level)) {
            IndependenceConflict conflict;
            conflict.activity_id = activity_id;
            conflict.personnel_id = verifier_id;
            conflict.conflict_type = "organizational";
            conflict.conflict_description = "Organizational independence not sufficient for DAL A";
            conflict.required_level = required;
            conflict.actual_level = IndependenceLevel::INDEPENDENCE;
            conflicts.push_back(conflict);
        }
    }

    return conflicts;
}

std::vector<IndependenceConflict> IVVTrackingSystem::getAllConflicts() const {
    std::vector<IndependenceConflict> result;
    result.reserve(conflicts_.size());
    for (const auto& pair : conflicts_) {
        result.push_back(pair.second);
    }
    return result;
}

std::vector<IndependenceConflict> IVVTrackingSystem::getUnresolvedConflicts() const {
    std::vector<IndependenceConflict> result;
    for (const auto& pair : conflicts_) {
        if (!pair.second.resolved) {
            result.push_back(pair.second);
        }
    }
    return result;
}

StatusCode IVVTrackingSystem::resolveConflict(const std::string& conflict_id,
                                               const std::string& resolution_action) {
    auto it = conflicts_.find(conflict_id);
    if (it == conflicts_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second.resolved = true;
    it->second.resolution_action = resolution_action;
    it->second.resolution_date = std::chrono::system_clock::now();

    recordAuditEntry(conflict_id, "RESOLVE_CONFLICT",
                     "Conflict resolved: " + resolution_action);

    return StatusCode::SUCCESS;
}

StatusCode IVVTrackingSystem::setIndependenceConfiguration(
    const IndependenceConfiguration& config) {
    independence_config_[config.dal_level] = config;
    return StatusCode::SUCCESS;
}

IndependenceConfiguration IVVTrackingSystem::getIndependenceConfiguration(DAL dal) const {
    auto it = independence_config_.find(dal);
    if (it != independence_config_.end()) {
        return it->second;
    }
    return IndependenceConfiguration();
}

IndependenceLevel IVVTrackingSystem::getRequiredIndependence(
    VVActivityType activity_type, DAL dal) const {

    auto config_it = independence_config_.find(dal);
    if (config_it == independence_config_.end()) {
        return IndependenceLevel::NONE;
    }

    const auto& config = config_it->second;
    auto activity_it = config.activity_independence.find(activity_type);
    if (activity_it != config.activity_independence.end()) {
        return activity_it->second;
    }

    // Default based on DAL
    switch (dal) {
        case DAL::A: return IndependenceLevel::FULL_INDEPENDENCE;
        case DAL::B: return IndependenceLevel::INDEPENDENCE;
        case DAL::C: return IndependenceLevel::SEPARATION;
        case DAL::D:
        case DAL::E:
        default: return IndependenceLevel::NONE;
    }
}

VVMetrics IVVTrackingSystem::calculateMetrics(const std::string& component_name) const {
    VVMetrics metrics;
    metrics.component_name = component_name.empty() ? project_name_ : component_name;
    metrics.dal_level = default_dal_;
    metrics.metrics_timestamp = std::chrono::system_clock::now();

    std::set<std::string> verified_requirements;

    for (const auto& pair : activities_) {
        const auto& activity = pair.second;

        // Filter by component if specified
        if (!component_name.empty() &&
            activity.artifact_reference.find(component_name) == std::string::npos) {
            continue;
        }

        metrics.total_activities++;

        switch (activity.status) {
            case VVActivityStatus::COMPLETED:
            case VVActivityStatus::REVIEWED:
                metrics.completed_activities++;
                break;
            case VVActivityStatus::APPROVED:
                metrics.completed_activities++;
                metrics.approved_activities++;
                break;
            case VVActivityStatus::REJECTED:
                metrics.rejected_activities++;
                break;
            case VVActivityStatus::IN_PROGRESS:
                metrics.in_progress_activities++;
                break;
            default:
                break;
        }

        metrics.activities_by_type[activity.activity_type]++;
        metrics.activities_by_phase[activity.phase]++;

        // Track verified requirements
        if (activity.passed && activity.status == VVActivityStatus::APPROVED) {
            for (const auto& req : activity.requirement_ids) {
                verified_requirements.insert(req);
            }
        }
    }

    // Calculate independence metrics
    metrics.independence_conflicts_detected = static_cast<int>(conflicts_.size());
    for (const auto& pair : conflicts_) {
        if (pair.second.resolved) {
            metrics.independence_conflicts_resolved++;
        }
    }

    if (metrics.total_activities > 0) {
        // Count activities with proper independence
        int compliant_activities = 0;
        for (const auto& pair : activities_) {
            if (verifyIndependence(pair.first)) {
                compliant_activities++;
            }
        }
        metrics.independence_compliance_rate =
            static_cast<double>(compliant_activities) / metrics.total_activities * 100.0;
    }

    // Requirements coverage
    metrics.requirements_verified = static_cast<int>(verified_requirements.size());
    // Note: total_requirements would need to be set from external source

    return metrics;
}

bool IVVTrackingSystem::generateStatusReport(const std::string& output_file) const {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        return false;
    }

    auto metrics = calculateMetrics();
    auto now = std::chrono::system_clock::now();
    auto now_time = std::chrono::system_clock::to_time_t(now);

    file << "IV&V Status Report\n";
    file << "==================\n\n";
    file << "Project: " << project_name_ << "\n";
    file << "DAL Level: " << formatDAL(default_dal_) << "\n";
    file << "Generated: " << std::ctime(&now_time) << "\n\n";

    file << "Summary Metrics\n";
    file << "---------------\n";
    file << "Total Activities: " << metrics.total_activities << "\n";
    file << "Completed: " << metrics.completed_activities << "\n";
    file << "Approved: " << metrics.approved_activities << "\n";
    file << "Rejected: " << metrics.rejected_activities << "\n";
    file << "In Progress: " << metrics.in_progress_activities << "\n";
    file << "Independence Compliance Rate: " << std::fixed << std::setprecision(1)
         << metrics.independence_compliance_rate << "%\n\n";

    file << "Activities by Phase\n";
    file << "-------------------\n";
    for (const auto& pair : metrics.activities_by_phase) {
        file << formatPhase(pair.first) << ": " << pair.second << "\n";
    }
    file << "\n";

    file << "Activities by Type\n";
    file << "------------------\n";
    for (const auto& pair : metrics.activities_by_type) {
        file << formatActivityType(pair.first) << ": " << pair.second << "\n";
    }
    file << "\n";

    file << "Independence Conflicts\n";
    file << "----------------------\n";
    file << "Total Detected: " << metrics.independence_conflicts_detected << "\n";
    file << "Resolved: " << metrics.independence_conflicts_resolved << "\n";
    file << "Unresolved: " << (metrics.independence_conflicts_detected -
                                metrics.independence_conflicts_resolved) << "\n\n";

    // List unresolved conflicts
    auto unresolved = getUnresolvedConflicts();
    if (!unresolved.empty()) {
        file << "Unresolved Conflict Details\n";
        file << "---------------------------\n";
        for (const auto& conflict : unresolved) {
            file << "  " << conflict.conflict_id << ": "
                 << conflict.conflict_description << "\n";
            file << "    Activity: " << conflict.activity_id << "\n";
            file << "    Personnel: " << conflict.personnel_id << "\n\n";
        }
    }

    file.close();
    return true;
}

bool IVVTrackingSystem::generateIndependenceReport(const std::string& output_file) const {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        return false;
    }

    auto now = std::chrono::system_clock::now();
    auto now_time = std::chrono::system_clock::to_time_t(now);

    file << "IV&V Independence Verification Report\n";
    file << "=====================================\n\n";
    file << "Project: " << project_name_ << "\n";
    file << "DAL Level: " << formatDAL(default_dal_) << "\n";
    file << "Generated: " << std::ctime(&now_time) << "\n\n";

    file << "Independence Requirements by DAL\n";
    file << "--------------------------------\n";
    for (const auto& pair : independence_config_) {
        file << "\nDAL " << formatDAL(pair.first) << ":\n";
        file << "  Require Different Team: "
             << (pair.second.require_different_team ? "Yes" : "No") << "\n";
        file << "  Require Different Organization: "
             << (pair.second.require_different_organization ? "Yes" : "No") << "\n";
        file << "  Require Oversight: "
             << (pair.second.require_oversight ? "Yes" : "No") << "\n";
    }
    file << "\n";

    file << "Activity Independence Status\n";
    file << "----------------------------\n";
    for (const auto& pair : activities_) {
        const auto& activity = pair.second;
        bool independent = verifyIndependence(activity.activity_id);
        file << activity.activity_id << ": " << activity.title << "\n";
        file << "  Author: " << activity.author_id << "\n";
        file << "  Verifier: " << (activity.verifier_id.empty() ?
                                   "Not Assigned" : activity.verifier_id) << "\n";
        file << "  Required Level: " << formatIndependenceLevel(activity.required_independence) << "\n";
        file << "  Independence Met: " << (independent ? "Yes" : "No") << "\n\n";
    }

    file << "All Conflicts\n";
    file << "-------------\n";
    for (const auto& pair : conflicts_) {
        const auto& conflict = pair.second;
        file << conflict.conflict_id << ":\n";
        file << "  Activity: " << conflict.activity_id << "\n";
        file << "  Type: " << conflict.conflict_type << "\n";
        file << "  Description: " << conflict.conflict_description << "\n";
        file << "  Resolved: " << (conflict.resolved ? "Yes" : "No") << "\n";
        if (conflict.resolved) {
            file << "  Resolution: " << conflict.resolution_action << "\n";
        }
        file << "\n";
    }

    file.close();
    return true;
}

bool IVVTrackingSystem::generatePersonnelReport(const std::string& output_file) const {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        return false;
    }

    auto now = std::chrono::system_clock::now();
    auto now_time = std::chrono::system_clock::to_time_t(now);

    file << "IV&V Personnel Qualifications Report\n";
    file << "====================================\n\n";
    file << "Project: " << project_name_ << "\n";
    file << "Generated: " << std::ctime(&now_time) << "\n\n";

    file << "Registered Personnel: " << personnel_.size() << "\n\n";

    for (const auto& pair : personnel_) {
        const auto& person = pair.second;
        file << "Personnel ID: " << person.personnel_id << "\n";
        file << "Name: " << person.name << "\n";
        file << "Organization: " << person.organization << "\n";
        file << "Years Experience: " << person.years_experience << "\n";

        file << "Qualified Roles:\n";
        for (const auto& role : person.qualified_roles) {
            file << "  - " << formatRole(role) << "\n";
        }

        file << "Certifications:\n";
        for (const auto& cert : person.certifications) {
            file << "  - " << cert << "\n";
        }

        file << "Qualified Tools:\n";
        for (const auto& tool : person.qualified_tools) {
            file << "  - " << tool << "\n";
        }

        if (!person.independence_restrictions.empty()) {
            file << "Independence Restrictions:\n";
            for (const auto& restriction : person.independence_restrictions) {
                file << "  - Cannot verify work by: " << restriction << "\n";
            }
        }

        file << "\n";
    }

    file.close();
    return true;
}

bool IVVTrackingSystem::generateActivityMatrix(const std::string& output_file) const {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        return false;
    }

    auto now = std::chrono::system_clock::now();
    auto now_time = std::chrono::system_clock::to_time_t(now);

    file << "IV&V Activity Matrix\n";
    file << "====================\n\n";
    file << "Project: " << project_name_ << "\n";
    file << "Generated: " << std::ctime(&now_time) << "\n\n";

    // Header
    file << std::left << std::setw(12) << "Activity ID" << " | "
         << std::setw(30) << "Title" << " | "
         << std::setw(20) << "Type" << " | "
         << std::setw(15) << "Phase" << " | "
         << std::setw(12) << "Status" << " | "
         << std::setw(15) << "Author" << " | "
         << std::setw(15) << "Verifier" << " | "
         << "Requirements\n";
    file << std::string(140, '-') << "\n";

    for (const auto& pair : activities_) {
        const auto& activity = pair.second;

        std::string reqs;
        for (size_t i = 0; i < activity.requirement_ids.size(); ++i) {
            if (i > 0) reqs += ", ";
            reqs += activity.requirement_ids[i];
        }

        file << std::left << std::setw(12) << activity.activity_id << " | "
             << std::setw(30) << activity.title.substr(0, 30) << " | "
             << std::setw(20) << formatActivityType(activity.activity_type).substr(0, 20) << " | "
             << std::setw(15) << formatPhase(activity.phase).substr(0, 15) << " | "
             << std::setw(12) << formatStatus(activity.status).substr(0, 12) << " | "
             << std::setw(15) << activity.author_id.substr(0, 15) << " | "
             << std::setw(15) << (activity.verifier_id.empty() ? "N/A" :
                                  activity.verifier_id.substr(0, 15)) << " | "
             << reqs << "\n";
    }

    file.close();
    return true;
}

std::vector<std::string> IVVTrackingSystem::generateCertificationEvidence(
    const std::string& output_dir) const {

    std::vector<std::string> generated_files;

    std::string status_report = output_dir + "/ivv_status_report.txt";
    if (generateStatusReport(status_report)) {
        generated_files.push_back(status_report);
    }

    std::string independence_report = output_dir + "/ivv_independence_report.txt";
    if (generateIndependenceReport(independence_report)) {
        generated_files.push_back(independence_report);
    }

    std::string personnel_report = output_dir + "/ivv_personnel_qualifications.txt";
    if (generatePersonnelReport(personnel_report)) {
        generated_files.push_back(personnel_report);
    }

    std::string activity_matrix = output_dir + "/ivv_activity_matrix.txt";
    if (generateActivityMatrix(activity_matrix)) {
        generated_files.push_back(activity_matrix);
    }

    // Export audit trail
    std::string audit_trail_file = output_dir + "/ivv_audit_trail.txt";
    if (exportAuditTrail(audit_trail_file)) {
        generated_files.push_back(audit_trail_file);
    }

    return generated_files;
}

std::vector<std::tuple<std::chrono::system_clock::time_point,
                       std::string, std::string, std::string>>
IVVTrackingSystem::getActivityAuditTrail(const std::string& activity_id) const {
    std::vector<std::tuple<std::chrono::system_clock::time_point,
                           std::string, std::string, std::string>> result;

    for (const auto& entry : audit_trail_) {
        if (std::get<1>(entry) == activity_id) {
            result.push_back(entry);
        }
    }
    return result;
}

bool IVVTrackingSystem::exportAuditTrail(const std::string& output_file) const {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        return false;
    }

    file << "IV&V Audit Trail\n";
    file << "================\n\n";

    for (const auto& entry : audit_trail_) {
        auto timestamp = std::chrono::system_clock::to_time_t(std::get<0>(entry));
        file << std::ctime(&timestamp);
        file << "  Activity/Item: " << std::get<1>(entry) << "\n";
        file << "  Action: " << std::get<2>(entry) << "\n";
        file << "  Details: " << std::get<3>(entry) << "\n\n";
    }

    file.close();
    return true;
}

StatusCode IVVTrackingSystem::linkEvidenceDatabase(
    std::shared_ptr<CertificationEvidenceDatabase> db) {
    evidence_db_ = db;
    return StatusCode::SUCCESS;
}

int IVVTrackingSystem::syncToEvidenceDatabase() {
    if (!evidence_db_) {
        return 0;
    }

    int synced = 0;
    // Implementation would sync activities to evidence database
    // This is a placeholder for the integration

    return synced;
}

// Private helper methods

std::string IVVTrackingSystem::generateActivityId() {
    std::ostringstream oss;
    oss << "VV-" << std::setw(5) << std::setfill('0') << next_activity_id_++;
    return oss.str();
}

std::string IVVTrackingSystem::generateConflictId() {
    std::ostringstream oss;
    oss << "CONFLICT-" << std::setw(4) << std::setfill('0') << next_conflict_id_++;
    return oss.str();
}

void IVVTrackingSystem::recordAuditEntry(const std::string& activity_id,
                                          const std::string& action,
                                          const std::string& details) {
    audit_trail_.emplace_back(std::chrono::system_clock::now(),
                              activity_id, action, details);
}

bool IVVTrackingSystem::checkRoleIndependence(const std::string& author_id,
                                               const std::string& verifier_id,
                                               VVActivityType activity_type,
                                               DAL dal) const {
    // Same person cannot be author and verifier for DAL A/B/C
    if (author_id == verifier_id) {
        if (dal == DAL::A || dal == DAL::B || dal == DAL::C) {
            return false;
        }
    }

    auto config_it = independence_config_.find(dal);
    if (config_it == independence_config_.end()) {
        return true;
    }

    // Check role restrictions
    auto author_it = personnel_.find(author_id);
    auto verifier_it = personnel_.find(verifier_id);

    if (author_it == personnel_.end() || verifier_it == personnel_.end()) {
        return false;  // Unknown personnel
    }

    // For DAL A/B, ensure verifier has appropriate verification role
    if (dal == DAL::A || dal == DAL::B) {
        bool has_verification_role = false;
        for (const auto& role : verifier_it->second.qualified_roles) {
            if (role == PersonnelRole::VERIFICATION_ENGINEER ||
                role == PersonnelRole::TEST_DEVELOPER ||
                role == PersonnelRole::TEST_EXECUTOR ||
                role == PersonnelRole::CODE_REVIEWER ||
                role == PersonnelRole::REQUIREMENTS_REVIEWER) {
                has_verification_role = true;
                break;
            }
        }
        if (!has_verification_role) {
            return false;
        }
    }

    return true;
}

bool IVVTrackingSystem::checkOrganizationalIndependence(const std::string& author_id,
                                                         const std::string& verifier_id,
                                                         DAL dal) const {
    auto config_it = independence_config_.find(dal);
    if (config_it == independence_config_.end()) {
        return true;
    }

    const auto& config = config_it->second;

    auto author_it = personnel_.find(author_id);
    auto verifier_it = personnel_.find(verifier_id);

    if (author_it == personnel_.end() || verifier_it == personnel_.end()) {
        return false;
    }

    if (config.require_different_organization) {
        if (author_it->second.organization == verifier_it->second.organization) {
            return false;
        }
    }

    return true;
}

bool IVVTrackingSystem::hasDirectRestriction(const std::string& personnel_id,
                                              const std::string& restricted_id) const {
    auto it = personnel_.find(personnel_id);
    if (it == personnel_.end()) {
        return false;
    }

    return it->second.independence_restrictions.find(restricted_id) !=
           it->second.independence_restrictions.end();
}

std::string IVVTrackingSystem::formatActivityType(VVActivityType type) const {
    switch (type) {
        case VVActivityType::REQUIREMENTS_REVIEW: return "Requirements Review";
        case VVActivityType::LLR_REVIEW: return "LLR Review";
        case VVActivityType::TRACEABILITY_ANALYSIS: return "Traceability Analysis";
        case VVActivityType::ARCHITECTURE_REVIEW: return "Architecture Review";
        case VVActivityType::DESIGN_REVIEW: return "Design Review";
        case VVActivityType::INTERFACE_REVIEW: return "Interface Review";
        case VVActivityType::CODE_REVIEW: return "Code Review";
        case VVActivityType::CODE_WALKTHROUGH: return "Code Walkthrough";
        case VVActivityType::STATIC_ANALYSIS: return "Static Analysis";
        case VVActivityType::REQUIREMENTS_BASED_TEST: return "Requirements Based Test";
        case VVActivityType::ROBUSTNESS_TEST: return "Robustness Test";
        case VVActivityType::COMPATIBILITY_TEST: return "Compatibility Test";
        case VVActivityType::STRUCTURAL_COVERAGE_TEST: return "Structural Coverage Test";
        case VVActivityType::COVERAGE_ANALYSIS: return "Coverage Analysis";
        case VVActivityType::TIMING_ANALYSIS: return "Timing Analysis";
        case VVActivityType::MEMORY_ANALYSIS: return "Memory Analysis";
        case VVActivityType::DATA_COUPLING_ANALYSIS: return "Data Coupling Analysis";
        case VVActivityType::BASELINE_AUDIT: return "Baseline Audit";
        case VVActivityType::TRACEABILITY_VERIFICATION: return "Traceability Verification";
        case VVActivityType::FORMAL_PROOF: return "Formal Proof";
        case VVActivityType::MODEL_CHECKING: return "Model Checking";
        default: return "Unknown";
    }
}

std::string IVVTrackingSystem::formatPhase(VVPhase phase) const {
    switch (phase) {
        case VVPhase::PLANNING: return "Planning";
        case VVPhase::REQUIREMENTS: return "Requirements";
        case VVPhase::DESIGN: return "Design";
        case VVPhase::CODING: return "Coding";
        case VVPhase::INTEGRATION: return "Integration";
        case VVPhase::VERIFICATION: return "Verification";
        case VVPhase::CONFIGURATION_MANAGEMENT: return "Config Mgmt";
        case VVPhase::CERTIFICATION: return "Certification";
        default: return "Unknown";
    }
}

std::string IVVTrackingSystem::formatStatus(VVActivityStatus status) const {
    switch (status) {
        case VVActivityStatus::PLANNED: return "Planned";
        case VVActivityStatus::IN_PROGRESS: return "In Progress";
        case VVActivityStatus::COMPLETED: return "Completed";
        case VVActivityStatus::REVIEWED: return "Reviewed";
        case VVActivityStatus::APPROVED: return "Approved";
        case VVActivityStatus::REJECTED: return "Rejected";
        case VVActivityStatus::DEFERRED: return "Deferred";
        case VVActivityStatus::NOT_APPLICABLE: return "N/A";
        default: return "Unknown";
    }
}

std::string IVVTrackingSystem::formatIndependenceLevel(IndependenceLevel level) const {
    switch (level) {
        case IndependenceLevel::NONE: return "None";
        case IndependenceLevel::SEPARATION: return "Separation";
        case IndependenceLevel::INDEPENDENCE: return "Independence";
        case IndependenceLevel::FULL_INDEPENDENCE: return "Full Independence";
        default: return "Unknown";
    }
}

std::string IVVTrackingSystem::formatRole(PersonnelRole role) const {
    switch (role) {
        case PersonnelRole::SOFTWARE_DEVELOPER: return "Software Developer";
        case PersonnelRole::SOFTWARE_ARCHITECT: return "Software Architect";
        case PersonnelRole::REQUIREMENTS_AUTHOR: return "Requirements Author";
        case PersonnelRole::TEST_DEVELOPER: return "Test Developer";
        case PersonnelRole::TEST_EXECUTOR: return "Test Executor";
        case PersonnelRole::CODE_REVIEWER: return "Code Reviewer";
        case PersonnelRole::REQUIREMENTS_REVIEWER: return "Requirements Reviewer";
        case PersonnelRole::DESIGN_REVIEWER: return "Design Reviewer";
        case PersonnelRole::VERIFICATION_ENGINEER: return "Verification Engineer";
        case PersonnelRole::VALIDATION_ENGINEER: return "Validation Engineer";
        case PersonnelRole::QUALITY_ASSURANCE: return "Quality Assurance";
        case PersonnelRole::CONFIGURATION_MANAGER: return "Configuration Manager";
        case PersonnelRole::CERTIFICATION_LIAISON: return "Certification Liaison";
        case PersonnelRole::PROJECT_MANAGER: return "Project Manager";
        case PersonnelRole::SAFETY_ENGINEER: return "Safety Engineer";
        default: return "Unknown";
    }
}

std::string IVVTrackingSystem::formatDAL(DAL dal) const {
    switch (dal) {
        case DAL::A: return "A";
        case DAL::B: return "B";
        case DAL::C: return "C";
        case DAL::D: return "D";
        case DAL::E: return "E";
        default: return "Unknown";
    }
}


// IndependenceConfigurationFactory Implementation

IndependenceConfiguration IndependenceConfigurationFactory::createDALA() {
    IndependenceConfiguration config;
    config.dal_level = DAL::A;
    config.require_different_team = true;
    config.require_different_organization = false;  // Not required but recommended
    config.require_oversight = true;

    // All activities require full independence for DAL A
    config.activity_independence[VVActivityType::REQUIREMENTS_REVIEW] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::LLR_REVIEW] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::TRACEABILITY_ANALYSIS] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::ARCHITECTURE_REVIEW] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::DESIGN_REVIEW] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::INTERFACE_REVIEW] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::CODE_REVIEW] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::CODE_WALKTHROUGH] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::STATIC_ANALYSIS] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::REQUIREMENTS_BASED_TEST] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::ROBUSTNESS_TEST] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::COMPATIBILITY_TEST] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::STRUCTURAL_COVERAGE_TEST] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::COVERAGE_ANALYSIS] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::TIMING_ANALYSIS] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::MEMORY_ANALYSIS] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::DATA_COUPLING_ANALYSIS] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::BASELINE_AUDIT] = IndependenceLevel::FULL_INDEPENDENCE;
    config.activity_independence[VVActivityType::TRACEABILITY_VERIFICATION] = IndependenceLevel::FULL_INDEPENDENCE;

    // Role restrictions for DAL A
    config.role_restrictions[PersonnelRole::SOFTWARE_DEVELOPER] = {
        PersonnelRole::CODE_REVIEWER,
        PersonnelRole::TEST_DEVELOPER,
        PersonnelRole::VERIFICATION_ENGINEER
    };
    config.role_restrictions[PersonnelRole::REQUIREMENTS_AUTHOR] = {
        PersonnelRole::REQUIREMENTS_REVIEWER,
        PersonnelRole::VERIFICATION_ENGINEER
    };

    return config;
}

IndependenceConfiguration IndependenceConfigurationFactory::createDALB() {
    IndependenceConfiguration config;
    config.dal_level = DAL::B;
    config.require_different_team = false;
    config.require_different_organization = false;
    config.require_oversight = true;

    // Most activities require independence for DAL B
    config.activity_independence[VVActivityType::REQUIREMENTS_REVIEW] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::LLR_REVIEW] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::TRACEABILITY_ANALYSIS] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::ARCHITECTURE_REVIEW] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::DESIGN_REVIEW] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::INTERFACE_REVIEW] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::CODE_REVIEW] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::CODE_WALKTHROUGH] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::STATIC_ANALYSIS] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::REQUIREMENTS_BASED_TEST] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::ROBUSTNESS_TEST] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::COMPATIBILITY_TEST] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::STRUCTURAL_COVERAGE_TEST] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::COVERAGE_ANALYSIS] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::TIMING_ANALYSIS] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::MEMORY_ANALYSIS] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::DATA_COUPLING_ANALYSIS] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::BASELINE_AUDIT] = IndependenceLevel::INDEPENDENCE;
    config.activity_independence[VVActivityType::TRACEABILITY_VERIFICATION] = IndependenceLevel::INDEPENDENCE;

    // Role restrictions for DAL B
    config.role_restrictions[PersonnelRole::SOFTWARE_DEVELOPER] = {
        PersonnelRole::CODE_REVIEWER,
        PersonnelRole::TEST_DEVELOPER
    };

    return config;
}

IndependenceConfiguration IndependenceConfigurationFactory::createDALC() {
    IndependenceConfiguration config;
    config.dal_level = DAL::C;
    config.require_different_team = false;
    config.require_different_organization = false;
    config.require_oversight = false;

    // Separation level for most DAL C activities
    config.activity_independence[VVActivityType::REQUIREMENTS_REVIEW] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::LLR_REVIEW] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::TRACEABILITY_ANALYSIS] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::ARCHITECTURE_REVIEW] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::DESIGN_REVIEW] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::INTERFACE_REVIEW] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::CODE_REVIEW] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::CODE_WALKTHROUGH] = IndependenceLevel::NONE;
    config.activity_independence[VVActivityType::STATIC_ANALYSIS] = IndependenceLevel::NONE;
    config.activity_independence[VVActivityType::REQUIREMENTS_BASED_TEST] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::ROBUSTNESS_TEST] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::COMPATIBILITY_TEST] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::STRUCTURAL_COVERAGE_TEST] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::COVERAGE_ANALYSIS] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::TIMING_ANALYSIS] = IndependenceLevel::NONE;
    config.activity_independence[VVActivityType::MEMORY_ANALYSIS] = IndependenceLevel::NONE;
    config.activity_independence[VVActivityType::DATA_COUPLING_ANALYSIS] = IndependenceLevel::NONE;
    config.activity_independence[VVActivityType::BASELINE_AUDIT] = IndependenceLevel::SEPARATION;
    config.activity_independence[VVActivityType::TRACEABILITY_VERIFICATION] = IndependenceLevel::SEPARATION;

    return config;
}

IndependenceConfiguration IndependenceConfigurationFactory::createDALD() {
    IndependenceConfiguration config;
    config.dal_level = DAL::D;
    config.require_different_team = false;
    config.require_different_organization = false;
    config.require_oversight = false;

    // No independence requirements for DAL D activities
    for (int i = 0; i <= static_cast<int>(VVActivityType::MODEL_CHECKING); ++i) {
        config.activity_independence[static_cast<VVActivityType>(i)] = IndependenceLevel::NONE;
    }

    return config;
}


// VVActivityBuilder Implementation

VVActivityBuilder::VVActivityBuilder() {
    activity_.status = VVActivityStatus::PLANNED;
    activity_.passed = false;
    activity_.dal_level = DAL::A;
}

VVActivityBuilder& VVActivityBuilder::setType(VVActivityType type) {
    activity_.activity_type = type;
    return *this;
}

VVActivityBuilder& VVActivityBuilder::setPhase(VVPhase phase) {
    activity_.phase = phase;
    return *this;
}

VVActivityBuilder& VVActivityBuilder::setTitle(const std::string& title) {
    activity_.title = title;
    return *this;
}

VVActivityBuilder& VVActivityBuilder::setDescription(const std::string& description) {
    activity_.description = description;
    return *this;
}

VVActivityBuilder& VVActivityBuilder::setArtifact(const std::string& artifact_reference) {
    activity_.artifact_reference = artifact_reference;
    return *this;
}

VVActivityBuilder& VVActivityBuilder::setAuthor(const std::string& author_id) {
    activity_.author_id = author_id;
    return *this;
}

VVActivityBuilder& VVActivityBuilder::setDAL(DAL dal) {
    activity_.dal_level = dal;
    return *this;
}

VVActivityBuilder& VVActivityBuilder::addRequirement(const std::string& requirement_id) {
    activity_.requirement_ids.push_back(requirement_id);
    return *this;
}

VVActivityBuilder& VVActivityBuilder::addRequirements(
    const std::vector<std::string>& requirement_ids) {
    activity_.requirement_ids.insert(activity_.requirement_ids.end(),
                                     requirement_ids.begin(),
                                     requirement_ids.end());
    return *this;
}

VVActivityBuilder& VVActivityBuilder::setPlannedDate(
    std::chrono::system_clock::time_point date) {
    activity_.planned_date = date;
    return *this;
}

VVActivityRecord VVActivityBuilder::build() const {
    return activity_;
}


// IndependenceVerifier Implementation

IndependenceVerifier::IndependenceVerifier(const IVVTrackingSystem& tracking_system)
    : tracking_system_(tracking_system) {
}

std::vector<std::string> IndependenceVerifier::verifyAssignment(
    const VVActivityRecord& activity,
    const std::string& verifier_id) const {

    std::vector<std::string> violations;

    // Get conflicts from the tracking system
    auto conflicts = tracking_system_.checkIndependenceConflicts(
        activity.activity_id, verifier_id);

    for (const auto& conflict : conflicts) {
        violations.push_back(conflict.conflict_description);
    }

    // Additional verification checks
    auto personnel = tracking_system_.getPersonnel(verifier_id);
    if (personnel.personnel_id.empty()) {
        violations.push_back("Verifier not found in personnel database");
    }

    // Check qualification expiration
    if (personnel.expiration_date < std::chrono::system_clock::now()) {
        violations.push_back("Verifier qualifications have expired");
    }

    return violations;
}

std::vector<std::string> IndependenceVerifier::suggestVerifiers(
    const VVActivityRecord& activity) const {

    std::vector<std::string> suitable_verifiers;
    auto all_personnel = tracking_system_.getAllPersonnel();

    for (const auto& person : all_personnel) {
        // Skip the author
        if (person.personnel_id == activity.author_id) {
            continue;
        }

        // Check for conflicts
        auto conflicts = tracking_system_.checkIndependenceConflicts(
            activity.activity_id, person.personnel_id);

        if (conflicts.empty()) {
            // Check if qualified
            bool qualified = false;
            for (const auto& role : person.qualified_roles) {
                if (role == PersonnelRole::VERIFICATION_ENGINEER ||
                    role == PersonnelRole::TEST_DEVELOPER ||
                    role == PersonnelRole::TEST_EXECUTOR ||
                    role == PersonnelRole::CODE_REVIEWER) {
                    qualified = true;
                    break;
                }
            }

            if (qualified) {
                suitable_verifiers.push_back(person.personnel_id);
            }
        }
    }

    return suitable_verifiers;
}

std::map<std::string, std::vector<std::string>> IndependenceVerifier::verifyPhaseIndependence(
    VVPhase phase) const {

    std::map<std::string, std::vector<std::string>> violations_by_activity;

    auto activities = tracking_system_.getActivitiesByPhase(phase);

    for (const auto& activity : activities) {
        if (!activity.verifier_id.empty()) {
            auto violations = verifyAssignment(activity, activity.verifier_id);
            if (!violations.empty()) {
                violations_by_activity[activity.activity_id] = violations;
            }
        } else {
            violations_by_activity[activity.activity_id] = {"No verifier assigned"};
        }
    }

    return violations_by_activity;
}

} // namespace certification
} // namespace ap
