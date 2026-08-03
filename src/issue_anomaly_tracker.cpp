#include "issue_anomaly_tracker.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <regex>
#include <ctime>
#include <uuid/uuid.h>

namespace ap {
namespace certification {

// Helper functions
std::string IssueSeverityToString(IssueSeverity severity) {
    switch (severity) {
        case IssueSeverity::CATASTROPHIC: return "CATASTROPHIC";
        case IssueSeverity::HAZARDOUS: return "HAZARDOUS";
        case IssueSeverity::MAJOR: return "MAJOR";
        case IssueSeverity::MINOR: return "MINOR";
        case IssueSeverity::NO_EFFECT: return "NO_EFFECT";
        default: return "UNKNOWN";
    }
}

std::string IssueCategoryToString(IssueCategory category) {
    switch (category) {
        case IssueCategory::SOFTWARE_DEFECT: return "SOFTWARE_DEFECT";
        case IssueCategory::REQUIREMENT_DEFECT: return "REQUIREMENT_DEFECT";
        case IssueCategory::DESIGN_DEFECT: return "DESIGN_DEFECT";
        case IssueCategory::TEST_DEFECT: return "TEST_DEFECT";
        case IssueCategory::PROCESS_DEFECT: return "PROCESS_DEFECT";
        case IssueCategory::CONFIGURATION_DEFECT: return "CONFIGURATION_DEFECT";
        case IssueCategory::DOCUMENTATION_DEFECT: return "DOCUMENTATION_DEFECT";
        case IssueCategory::EXTERNAL_INTERFACE: return "EXTERNAL_INTERFACE";
        case IssueCategory::PERFORMANCE_ISSUE: return "PERFORMANCE_ISSUE";
        case IssueCategory::SAFETY_CONCERN: return "SAFETY_CONCERN";
        default: return "UNKNOWN";
    }
}

std::string IssueStatusToString(IssueStatus status) {
    switch (status) {
        case IssueStatus::OPEN: return "OPEN";
        case IssueStatus::IN_PROGRESS: return "IN_PROGRESS";
        case IssueStatus::RESOLVED: return "RESOLVED";
        case IssueStatus::VERIFIED: return "VERIFIED";
        case IssueStatus::CLOSED: return "CLOSED";
        case IssueStatus::DEFERRED: return "DEFERRED";
        case IssueStatus::REJECTED: return "REJECTED";
        case IssueStatus::DUPLICATE: return "DUPLICATE";
        default: return "UNKNOWN";
    }
}

// IssueAnomalyTracker Implementation
IssueAnomalyTracker::IssueAnomalyTracker() 
    : m_certification_verifier(nullptr)
    , m_traceability_matrix(nullptr) {
    
    // Initialize default workflow transitions
    m_workflow_transitions[IssueStatus::OPEN] = {
        IssueStatus::IN_PROGRESS, IssueStatus::REJECTED, IssueStatus::DUPLICATE
    };
    m_workflow_transitions[IssueStatus::IN_PROGRESS] = {
        IssueStatus::RESOLVED, IssueStatus::DEFERRED, IssueStatus::OPEN
    };
    m_workflow_transitions[IssueStatus::RESOLVED] = {
        IssueStatus::VERIFIED, IssueStatus::IN_PROGRESS
    };
    m_workflow_transitions[IssueStatus::VERIFIED] = {
        IssueStatus::CLOSED, IssueStatus::IN_PROGRESS
    };
    m_workflow_transitions[IssueStatus::DEFERRED] = {
        IssueStatus::OPEN, IssueStatus::REJECTED
    };
    
    // Initialize default compliance rules
    m_compliance_rules["no_open_catastrophic"] = "true";
    m_compliance_rules["no_open_hazardous"] = "true";
    m_compliance_rules["max_resolution_days"] = "30";
    m_compliance_rules["require_root_cause_analysis"] = "true";
    m_compliance_rules["require_verification_evidence"] = "true";
}

IssueAnomalyTracker::~IssueAnomalyTracker() = default;

std::string IssueAnomalyTracker::createIssue(const IssueRecord& issue) {
    if (!validateIssueRecord(issue)) {
        return "";
    }
    
    IssueRecord new_issue = issue;
    new_issue.issue_id = generateIssueId();
    new_issue.found_date = getCurrentTimestamp();
    new_issue.status = IssueStatus::OPEN;
    
    // Add initial action
    IssueAction created_action;
    created_action.action_id = generateIssueId();
    created_action.timestamp = getCurrentTimestamp();
    created_action.actor = new_issue.found_by;
    created_action.action_type = "CREATED";
    created_action.description = "Issue created: " + new_issue.title;
    new_issue.action_history.push_back(created_action);
    
    m_issues[new_issue.issue_id] = new_issue;
    
    // Update certification impact
    updateCertificationImpact(new_issue.issue_id);
    
    // Notify stakeholders if critical
    if (new_issue.severity == IssueSeverity::CATASTROPHIC || 
        new_issue.severity == IssueSeverity::HAZARDOUS) {
        notifyStakeholders(new_issue.issue_id, "CRITICAL_ISSUE_CREATED");
    }
    
    return new_issue.issue_id;
}

bool IssueAnomalyTracker::updateIssue(const std::string& issue_id, const IssueRecord& updated_issue) {
    auto it = m_issues.find(issue_id);
    if (it == m_issues.end()) {
        return false;
    }

    IssueRecord old_issue = it->second;
    IssueRecord new_issue = old_issue;
    new_issue.issue_id = issue_id;

    if (!updated_issue.title.empty()) new_issue.title = updated_issue.title;
    if (!updated_issue.description.empty()) new_issue.description = updated_issue.description;
    if (updated_issue.category != IssueCategory::SOFTWARE_DEFECT ||
        old_issue.category == IssueCategory::SOFTWARE_DEFECT) {
        new_issue.category = updated_issue.category;
    }
    new_issue.severity = updated_issue.severity;
    new_issue.status = updated_issue.status;
    if (!updated_issue.requirement_id.empty()) new_issue.requirement_id = updated_issue.requirement_id;
    if (!updated_issue.component.empty()) new_issue.component = updated_issue.component;
    if (!updated_issue.source_file.empty()) new_issue.source_file = updated_issue.source_file;
    if (updated_issue.source_line != 0) new_issue.source_line = updated_issue.source_line;
    if (!updated_issue.found_by.empty()) new_issue.found_by = updated_issue.found_by;
    if (!updated_issue.assigned_to.empty()) new_issue.assigned_to = updated_issue.assigned_to;
    if (!updated_issue.target_resolution_date.empty()) new_issue.target_resolution_date = updated_issue.target_resolution_date;
    if (!updated_issue.actual_resolution_date.empty()) new_issue.actual_resolution_date = updated_issue.actual_resolution_date;
    if (!updated_issue.root_cause_analysis.empty()) new_issue.root_cause_analysis = updated_issue.root_cause_analysis;
    if (!updated_issue.resolution_description.empty()) new_issue.resolution_description = updated_issue.resolution_description;
    if (!updated_issue.verification_method.empty()) new_issue.verification_method = updated_issue.verification_method;
    if (!updated_issue.verification_evidence.empty()) new_issue.verification_evidence = updated_issue.verification_evidence;
    if (!updated_issue.related_test_cases.empty()) new_issue.related_test_cases = updated_issue.related_test_cases;
    if (!updated_issue.certification_impact_assessment.empty()) {
        new_issue.certification_impact_assessment = updated_issue.certification_impact_assessment;
    }
    if (!updated_issue.custom_fields.empty()) new_issue.custom_fields = updated_issue.custom_fields;
    new_issue.dal_impact = updated_issue.dal_impact;
    new_issue.requires_regression_testing = updated_issue.requires_regression_testing;
    new_issue.affects_certification_artifacts = updated_issue.affects_certification_artifacts;
    new_issue.action_history = old_issue.action_history;
    
    // Validate status transition
    if (old_issue.status != new_issue.status) {
        // Add status change action
        IssueAction status_action;
        status_action.action_id = generateIssueId();
        status_action.timestamp = getCurrentTimestamp();
        status_action.actor = "SYSTEM"; // TODO: Get from context
        status_action.action_type = "STATUS_CHANGED";
        status_action.description = "Status changed from " + IssueStatusToString(old_issue.status) +
                                  " to " + IssueStatusToString(new_issue.status);
        new_issue.action_history.push_back(status_action);
    }
    
    m_issues[issue_id] = new_issue;
    updateCertificationImpact(issue_id);
    
    return true;
}

bool IssueAnomalyTracker::deleteIssue(const std::string& issue_id) {
    auto it = m_issues.find(issue_id);
    if (it == m_issues.end()) {
        return false;
    }
    
    // Don't allow deletion of critical unresolved issues
    if ((it->second.severity == IssueSeverity::CATASTROPHIC || 
         it->second.severity == IssueSeverity::HAZARDOUS) &&
        it->second.status != IssueStatus::CLOSED &&
        it->second.status != IssueStatus::REJECTED) {
        return false;
    }
    
    m_issues.erase(it);
    return true;
}

IssueRecord IssueAnomalyTracker::getIssue(const std::string& issue_id) const {
    auto it = m_issues.find(issue_id);
    if (it != m_issues.end()) {
        return it->second;
    }
    return IssueRecord{}; // Return empty record if not found
}

std::vector<IssueRecord> IssueAnomalyTracker::getAllIssues() const {
    std::vector<IssueRecord> issues;
    for (const auto& pair : m_issues) {
        issues.push_back(pair.second);
    }
    return issues;
}

std::vector<IssueRecord> IssueAnomalyTracker::getIssuesBySeverity(IssueSeverity severity) const {
    std::vector<IssueRecord> issues;
    for (const auto& pair : m_issues) {
        if (pair.second.severity == severity) {
            issues.push_back(pair.second);
        }
    }
    return issues;
}

std::vector<IssueRecord> IssueAnomalyTracker::getIssuesByStatus(IssueStatus status) const {
    std::vector<IssueRecord> issues;
    for (const auto& pair : m_issues) {
        if (pair.second.status == status) {
            issues.push_back(pair.second);
        }
    }
    return issues;
}

std::vector<IssueRecord> IssueAnomalyTracker::getIssuesByCategory(IssueCategory category) const {
    std::vector<IssueRecord> issues;
    for (const auto& pair : m_issues) {
        if (pair.second.category == category) {
            issues.push_back(pair.second);
        }
    }
    return issues;
}

std::vector<IssueRecord> IssueAnomalyTracker::getIssuesByComponent(const std::string& component) const {
    std::vector<IssueRecord> issues;
    for (const auto& pair : m_issues) {
        if (pair.second.component == component) {
            issues.push_back(pair.second);
        }
    }
    return issues;
}

std::vector<IssueRecord> IssueAnomalyTracker::getIssuesByRequirement(const std::string& requirement_id) const {
    std::vector<IssueRecord> issues;
    for (const auto& pair : m_issues) {
        if (pair.second.requirement_id == requirement_id) {
            issues.push_back(pair.second);
        }
    }
    return issues;
}

std::vector<IssueRecord> IssueAnomalyTracker::getOpenCriticalIssues() const {
    std::vector<IssueRecord> critical_issues;
    for (const auto& pair : m_issues) {
        const auto& issue = pair.second;
        if ((issue.severity == IssueSeverity::CATASTROPHIC || 
             issue.severity == IssueSeverity::HAZARDOUS) &&
            issue.status != IssueStatus::CLOSED &&
            issue.status != IssueStatus::REJECTED) {
            critical_issues.push_back(issue);
        }
    }
    return critical_issues;
}

void IssueAnomalyTracker::addAction(const std::string& issue_id, const IssueAction& action) {
    auto it = m_issues.find(issue_id);
    if (it != m_issues.end()) {
        IssueAction new_action = action;
        new_action.action_id = generateIssueId();
        new_action.timestamp = getCurrentTimestamp();
        it->second.action_history.push_back(new_action);
    }
}

void IssueAnomalyTracker::assignIssue(const std::string& issue_id, const std::string& assignee) {
    auto it = m_issues.find(issue_id);
    if (it != m_issues.end()) {
        it->second.assigned_to = assignee;
        it->second.status = IssueStatus::IN_PROGRESS;
        
        IssueAction assign_action;
        assign_action.actor = "SYSTEM";
        assign_action.action_type = "ASSIGNED";
        assign_action.description = "Issue assigned to " + assignee;
        addAction(issue_id, assign_action);
    }
}

void IssueAnomalyTracker::resolveIssue(const std::string& issue_id, 
                                      const std::string& resolution, 
                                      const std::string& evidence) {
    auto it = m_issues.find(issue_id);
    if (it != m_issues.end()) {
        it->second.resolution_description = resolution;
        it->second.verification_evidence = evidence;
        it->second.actual_resolution_date = getCurrentTimestamp();
        it->second.status = IssueStatus::RESOLVED;
        
        IssueAction resolve_action;
        resolve_action.actor = it->second.assigned_to;
        resolve_action.action_type = "RESOLVED";
        resolve_action.description = "Issue resolved: " + resolution;
        resolve_action.evidence_reference = evidence;
        addAction(issue_id, resolve_action);
        
        updateCertificationImpact(issue_id);
    }
}

void IssueAnomalyTracker::verifyResolution(const std::string& issue_id, 
                                          const std::string& verification_evidence) {
    auto it = m_issues.find(issue_id);
    if (it != m_issues.end() && it->second.status == IssueStatus::RESOLVED) {
        it->second.verification_evidence = verification_evidence;
        it->second.status = IssueStatus::VERIFIED;
        
        IssueAction verify_action;
        verify_action.actor = "VERIFIER"; // TODO: Get from context
        verify_action.action_type = "VERIFIED";
        verify_action.description = "Resolution verified";
        verify_action.evidence_reference = verification_evidence;
        addAction(issue_id, verify_action);
        
        updateCertificationImpact(issue_id);
    }
}

void IssueAnomalyTracker::closeIssue(const std::string& issue_id, const std::string& closure_notes) {
    auto it = m_issues.find(issue_id);
    if (it != m_issues.end() && it->second.status == IssueStatus::VERIFIED) {
        it->second.status = IssueStatus::CLOSED;
        
        IssueAction close_action;
        close_action.actor = "SYSTEM";
        close_action.action_type = "CLOSED";
        close_action.description = "Issue closed: " + closure_notes;
        addAction(issue_id, close_action);
        
        updateCertificationImpact(issue_id);
    }
}

bool IssueAnomalyTracker::validateCertificationReadiness() const {
    // Check for open critical issues
    auto critical_issues = getOpenCriticalIssues();
    if (!critical_issues.empty()) {
        return false;
    }
    
    // Check compliance rules
    if (m_compliance_rules.at("no_open_catastrophic") == "true") {
        auto catastrophic = getIssuesBySeverity(IssueSeverity::CATASTROPHIC);
        for (const auto& issue : catastrophic) {
            if (issue.status != IssueStatus::CLOSED && issue.status != IssueStatus::REJECTED) {
                return false;
            }
        }
    }
    
    if (m_compliance_rules.at("no_open_hazardous") == "true") {
        auto hazardous = getIssuesBySeverity(IssueSeverity::HAZARDOUS);
        for (const auto& issue : hazardous) {
            if (issue.status != IssueStatus::CLOSED && issue.status != IssueStatus::REJECTED) {
                return false;
            }
        }
    }
    
    return true;
}

std::vector<std::string> IssueAnomalyTracker::getCertificationBlockingIssues() const {
    std::vector<std::string> blocking_issues;
    
    for (const auto& pair : m_issues) {
        const auto& issue = pair.second;
        
        // Critical severity issues that are not closed/rejected
        if ((issue.severity == IssueSeverity::CATASTROPHIC || 
             issue.severity == IssueSeverity::HAZARDOUS) &&
            issue.status != IssueStatus::CLOSED &&
            issue.status != IssueStatus::REJECTED) {
            blocking_issues.push_back(issue.issue_id + ": " + issue.title + 
                                    " (Severity: " + IssueSeverityToString(issue.severity) + ")");
        }
        
        // Issues affecting certification artifacts
        if (issue.affects_certification_artifacts && 
            issue.status != IssueStatus::CLOSED &&
            issue.status != IssueStatus::REJECTED) {
            blocking_issues.push_back(issue.issue_id + ": " + issue.title + 
                                    " (Affects certification artifacts)");
        }
    }
    
    return blocking_issues;
}

std::string IssueAnomalyTracker::generateComplianceReport() const {
    std::stringstream report;
    
    report << "DO-178C Issue/Anomaly Compliance Report\n";
    report << "Generated: " << getCurrentTimestamp() << "\n";
    report << "========================================\n\n";
    
    auto metrics = calculateMetrics();
    
    report << "CERTIFICATION READINESS STATUS: ";
    report << (validateCertificationReadiness() ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";
    
    report << "ISSUE SUMMARY:\n";
    report << "- Total Issues: " << metrics.total_issues << "\n";
    report << "- Open Issues: " << metrics.open_issues << "\n";
    report << "- Closed Issues: " << metrics.closed_issues << "\n\n";
    
    report << "SEVERITY BREAKDOWN:\n";
    report << "- Catastrophic: " << metrics.catastrophic_issues << "\n";
    report << "- Hazardous: " << metrics.hazardous_issues << "\n";
    report << "- Major: " << metrics.major_issues << "\n";
    report << "- Minor: " << metrics.minor_issues << "\n";
    report << "- No Effect: " << metrics.no_effect_issues << "\n\n";
    
    auto blocking = getCertificationBlockingIssues();
    if (!blocking.empty()) {
        report << "CERTIFICATION BLOCKING ISSUES:\n";
        for (const auto& issue : blocking) {
            report << "- " << issue << "\n";
        }
        report << "\n";
    }
    
    report << "COMPLIANCE ASSESSMENT:\n";
    report << "- No open catastrophic issues: " << 
        (getIssuesBySeverity(IssueSeverity::CATASTROPHIC).empty() ? "PASS" : "FAIL") << "\n";
    report << "- No open hazardous issues: " << 
        (getIssuesBySeverity(IssueSeverity::HAZARDOUS).empty() ? "PASS" : "FAIL") << "\n";
    
    return report.str();
}

bool IssueAnomalyTracker::hasOpenCriticalIssues() const {
    return !getOpenCriticalIssues().empty();
}

IssueMetrics IssueAnomalyTracker::calculateMetrics() const {
    IssueMetrics metrics = {};
    
    metrics.total_issues = m_issues.size();
    
    for (const auto& pair : m_issues) {
        const auto& issue = pair.second;
        
        // Status counts
        if (issue.status == IssueStatus::CLOSED) {
            metrics.closed_issues++;
        } else {
            metrics.open_issues++;
        }
        
        // Severity counts
        switch (issue.severity) {
            case IssueSeverity::CATASTROPHIC: metrics.catastrophic_issues++; break;
            case IssueSeverity::HAZARDOUS: metrics.hazardous_issues++; break;
            case IssueSeverity::MAJOR: metrics.major_issues++; break;
            case IssueSeverity::MINOR: metrics.minor_issues++; break;
            case IssueSeverity::NO_EFFECT: metrics.no_effect_issues++; break;
        }
        
        // Category breakdown
        metrics.issues_by_category[issue.category]++;
        
        // Component breakdown
        metrics.issues_by_component[issue.component]++;
        
        // Assignee breakdown
        if (!issue.assigned_to.empty()) {
            metrics.issues_by_assignee[issue.assigned_to]++;
        }
    }
    
    // Calculate compliance rate
    metrics.certification_compliance_rate = 
        (metrics.total_issues > 0) ? 
        (static_cast<double>(metrics.closed_issues) / metrics.total_issues * 100.0) : 100.0;
    
    return metrics;
}

std::string IssueAnomalyTracker::generateIssueId() const {
    uuid_t uuid;
    uuid_generate(uuid);
    
    char uuid_str[37];
    uuid_unparse(uuid, uuid_str);
    
    std::string id = "ISS-" + std::string(uuid_str).substr(0, 8);
    std::transform(id.begin(), id.end(), id.begin(), ::toupper);
    
    return id;
}

std::string IssueAnomalyTracker::getCurrentTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    
    std::stringstream ss;
    ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%dT%H:%M:%SZ");
    return ss.str();
}

bool IssueAnomalyTracker::validateIssueRecord(const IssueRecord& issue) const {
    if (issue.title.empty() || issue.description.empty()) {
        return false;
    }
    
    if (issue.component.empty()) {
        return false;
    }
    
    return true;
}

bool IssueAnomalyTracker::validateStatusTransition(IssueStatus from, IssueStatus to) const {
    auto it = m_workflow_transitions.find(from);
    if (it == m_workflow_transitions.end()) {
        return false;
    }
    
    const auto& allowed_transitions = it->second;
    return std::find(allowed_transitions.begin(), allowed_transitions.end(), to) != 
           allowed_transitions.end();
}

void IssueAnomalyTracker::updateCertificationImpact(const std::string& issue_id) {
    auto it = m_issues.find(issue_id);
    if (it == m_issues.end()) {
        return;
    }
    
    const auto& issue = it->second;
    
    // Update certification verifier if integrated
    if (m_certification_verifier && !issue.requirement_id.empty()) {
        VerificationStatus status = VerificationStatus::NON_COMPLIANT;
        
        if (issue.status == IssueStatus::CLOSED || issue.status == IssueStatus::REJECTED) {
            status = VerificationStatus::VERIFIED;
        } else if (issue.status == IssueStatus::RESOLVED || issue.status == IssueStatus::VERIFIED) {
            status = VerificationStatus::PARTIAL;
        }
        
        m_certification_verifier->setVerificationStatus(
            issue.requirement_id, status, "Issue tracking: " + issue.issue_id);
    }
}

void IssueAnomalyTracker::notifyStakeholders(const std::string& issue_id, const std::string& action) {
    // TODO: Implement notification system
    // This could send emails, create tickets in external systems, etc.
}

void IssueAnomalyTracker::integrateCertificationFramework(CertificationVerifier* verifier) {
    m_certification_verifier = verifier;
}

void IssueAnomalyTracker::synchronizeWithTraceabilityMatrix(certification::BasicRequirementsTraceabilityMatrix* matrix) {
    m_traceability_matrix = matrix;
}

void IssueAnomalyTracker::setComplianceRules(const std::map<std::string, std::string>& rules) {
    m_compliance_rules = rules;
}

void IssueAnomalyTracker::configureWorkflow(const std::map<IssueStatus, std::vector<IssueStatus>>& transitions) {
    m_workflow_transitions = transitions;
}

bool IssueAnomalyTracker::exportToCertificationFormat(const std::string& output_dir) const {
    std::string filepath = output_dir + "/issue_tracker_export.json";
    std::ofstream file(filepath);
    if (!file.is_open()) {
        return false;
    }

    file << "{\n";
    file << "  \"issues\": [\n";
    bool first = true;
    for (const auto& [id, issue] : m_issues) {
        if (!first) file << ",\n";
        first = false;
        file << "    {\n";
        file << "      \"id\": \"" << issue.issue_id << "\",\n";
        file << "      \"title\": \"" << issue.title << "\",\n";
        file << "      \"description\": \"" << issue.description << "\",\n";
        file << "      \"component\": \"" << issue.component << "\",\n";
        file << "      \"severity\": " << static_cast<int>(issue.severity) << ",\n";
        file << "      \"status\": " << static_cast<int>(issue.status) << "\n";
        file << "    }";
    }
    file << "\n  ]\n";
    file << "}\n";
    file.close();
    return true;
}

// IssueTrackingManager Implementation
IssueTrackingManager& IssueTrackingManager::getInstance() {
    static IssueTrackingManager instance;
    return instance;
}

IssueTrackingManager::IssueTrackingManager() 
    : m_tracker(std::make_unique<IssueAnomalyTracker>())
    , m_notification_system(std::make_unique<IssueNotificationSystem>()) {
}

IssueTrackingManager::~IssueTrackingManager() = default;

IssueAnomalyTracker& IssueTrackingManager::getTracker() {
    return *m_tracker;
}

IssueNotificationSystem& IssueTrackingManager::getNotificationSystem() {
    return *m_notification_system;
}

void IssueTrackingManager::initialize() {
    // Initialize default configuration
    std::map<std::string, std::string> default_rules;
    default_rules["no_open_catastrophic"] = "true";
    default_rules["no_open_hazardous"] = "true";
    default_rules["max_resolution_days"] = "30";
    
    m_tracker->setComplianceRules(default_rules);
}

void IssueTrackingManager::shutdown() {
    // Cleanup resources
}

void IssueTrackingManager::integrateWithCertificationManager(CertificationManager* cert_manager) {
    if (cert_manager) {
        m_tracker->integrateCertificationFramework(&cert_manager->getVerifier());
        m_tracker->synchronizeWithTraceabilityMatrix(&cert_manager->getTraceabilityMatrix());
    }
}

// IssueNotificationSystem Implementation
void IssueNotificationSystem::registerCallback(const std::string& event_type, NotificationCallback callback) {
    m_callbacks[event_type].push_back(callback);
}

void IssueNotificationSystem::notifyIssueCreated(const IssueRecord& issue) {
    auto it = m_callbacks.find("ISSUE_CREATED");
    if (it != m_callbacks.end()) {
        for (const auto& callback : it->second) {
            callback("ISSUE_CREATED", issue);
        }
    }
}

void IssueNotificationSystem::notifyIssueUpdated(const IssueRecord& issue) {
    auto it = m_callbacks.find("ISSUE_UPDATED");
    if (it != m_callbacks.end()) {
        for (const auto& callback : it->second) {
            callback("ISSUE_UPDATED", issue);
        }
    }
}

void IssueNotificationSystem::notifyIssueCritical(const IssueRecord& issue) {
    auto it = m_callbacks.find("ISSUE_CRITICAL");
    if (it != m_callbacks.end()) {
        for (const auto& callback : it->second) {
            callback("ISSUE_CRITICAL", issue);
        }
    }
}

void IssueNotificationSystem::notifyComplianceViolation(const std::string& violation_details) {
    // TODO: Implement compliance violation notifications
}

} // namespace certification
} // namespace ap
