#ifndef ISSUE_ANOMALY_TRACKER_H
#define ISSUE_ANOMALY_TRACKER_H

#include <string>
#include <vector>
#include <map>
#include <chrono>
#include <memory>
#include <functional>
#include "ap_types.h"
#include "certification.h"
#include "requirements_traceability_matrix.h"

/**
 * @file issue_anomaly_tracker.h
 * @brief DO-178C Issue/Anomaly tracking system for certification compliance
 *
 * This system provides comprehensive tracking of issues and anomalies throughout
 * the development lifecycle, ensuring compliance with DO-178C requirements for
 * issue resolution and certification evidence.
 *
 * Key Features:
 * - Severity-based classification (Catastrophic, Hazardous, Major, Minor, No Effect)
 * - Integration with certification framework
 * - Automated compliance validation
 * - Resolution tracking and verification
 * - Report generation for certification submission
 */

namespace ap {
namespace certification {

/**
 * @brief Issue severity classification aligned with ARP4754A/DO-178C
 */
enum class IssueSeverity {
    CATASTROPHIC,    ///< May cause multiple fatalities, loss of aircraft
    HAZARDOUS,       ///< Reduces aircraft/crew ability to cope with adverse conditions
    MAJOR,           ///< Significantly reduces aircraft safety margins
    MINOR,           ///< Slightly reduces aircraft safety margins
    NO_EFFECT        ///< No effect on safety
};

/**
 * @brief Issue category classification
 */
enum class IssueCategory {
    SOFTWARE_DEFECT,       ///< Software bug or implementation error
    REQUIREMENT_DEFECT,    ///< Requirement ambiguity or error
    DESIGN_DEFECT,         ///< Design specification error
    TEST_DEFECT,           ///< Test case or procedure error
    PROCESS_DEFECT,        ///< Development process deviation
    CONFIGURATION_DEFECT,  ///< Configuration management issue
    DOCUMENTATION_DEFECT,  ///< Documentation error or omission
    EXTERNAL_INTERFACE,    ///< External system interface issue
    PERFORMANCE_ISSUE,     ///< Performance or timing constraint violation
    SAFETY_CONCERN         ///< Safety-related concern or observation
};

/**
 * @brief Issue status throughout lifecycle
 */
enum class IssueStatus {
    OPEN,           ///< Issue identified but not yet resolved
    IN_PROGRESS,    ///< Issue being actively worked on
    RESOLVED,       ///< Issue fixed but not yet verified
    VERIFIED,       ///< Issue fix verified through testing
    CLOSED,         ///< Issue completely closed with evidence
    DEFERRED,       ///< Issue deferred to future release
    REJECTED,       ///< Issue rejected as not valid
    DUPLICATE       ///< Issue is duplicate of another
};

/**
 * @brief Issue priority classification
 */
enum class IssuePriority {
    CRITICAL,       ///< Must be fixed immediately
    HIGH,           ///< Must be fixed before next milestone
    MEDIUM,         ///< Should be fixed in current release
    LOW,            ///< Can be deferred to future release
    NONE            ///< No priority assigned
};

/**
 * @brief Issue lifecycle action tracking
 */
struct IssueAction {
    std::string action_id;
    std::string timestamp;
    std::string actor;
    std::string action_type;  // OPENED, ASSIGNED, RESOLVED, VERIFIED, CLOSED
    std::string description;
    std::string evidence_reference;
};

/**
 * @brief Core issue/anomaly record
 */
struct IssueRecord {
    std::string issue_id;
    std::string title;
    std::string description;
    IssueCategory category = IssueCategory::SOFTWARE_DEFECT;
    IssueSeverity severity = IssueSeverity::NO_EFFECT;
    IssueStatus status = IssueStatus::OPEN;
    
    // Traceability
    std::string requirement_id;     ///< Related requirement (if applicable)
    std::string component;          ///< Affected system component
    std::string source_file;        ///< Source file where issue found
    int source_line = 0;            ///< Line number in source file
    
    // Lifecycle tracking
    std::string found_date;
    std::string found_by;
    std::string assigned_to;
    std::string target_resolution_date;
    std::string actual_resolution_date;
    
    // Resolution details
    std::string root_cause_analysis;
    std::string resolution_description;
    std::string verification_method;
    std::string verification_evidence;
    std::vector<std::string> related_test_cases;
    
    // Certification impact
    DesignAssuranceLevel dal_impact = DesignAssuranceLevel::DAL_D;
    bool requires_regression_testing = false;
    bool affects_certification_artifacts = false;
    std::string certification_impact_assessment;
    
    // Action history
    std::vector<IssueAction> action_history;
    
    // Additional metadata
    std::map<std::string, std::string> custom_fields;
};

/**
 * @brief Issue metrics and statistics
 */
struct IssueMetrics {
    int total_issues;
    int open_issues;
    int closed_issues;
    int catastrophic_issues;
    int hazardous_issues;
    int major_issues;
    int minor_issues;
    int no_effect_issues;
    
    double average_resolution_time_days;
    double certification_compliance_rate;
    
    std::map<IssueCategory, int> issues_by_category;
    std::map<std::string, int> issues_by_component;
    std::map<std::string, int> issues_by_assignee;
};

/**
 * @brief Issue/Anomaly Tracker - Main tracking system
 */
class IssueAnomalyTracker {
public:
    IssueAnomalyTracker();
    ~IssueAnomalyTracker();
    
    // Issue Management
    std::string createIssue(const IssueRecord& issue);
    bool updateIssue(const std::string& issue_id, const IssueRecord& updated_issue);
    bool deleteIssue(const std::string& issue_id);
    IssueRecord getIssue(const std::string& issue_id) const;
    std::vector<IssueRecord> getAllIssues() const;
    
    // Issue Queries
    std::vector<IssueRecord> getIssuesBySeverity(IssueSeverity severity) const;
    std::vector<IssueRecord> getIssuesByStatus(IssueStatus status) const;
    std::vector<IssueRecord> getIssuesByCategory(IssueCategory category) const;
    std::vector<IssueRecord> getIssuesByComponent(const std::string& component) const;
    std::vector<IssueRecord> getIssuesByRequirement(const std::string& requirement_id) const;
    std::vector<IssueRecord> getOpenCriticalIssues() const;
    
    // Issue Actions
    void addAction(const std::string& issue_id, const IssueAction& action);
    void assignIssue(const std::string& issue_id, const std::string& assignee);
    void resolveIssue(const std::string& issue_id, const std::string& resolution, 
                     const std::string& evidence);
    void verifyResolution(const std::string& issue_id, const std::string& verification_evidence);
    void closeIssue(const std::string& issue_id, const std::string& closure_notes);
    
    // Certification Compliance
    bool validateCertificationReadiness() const;
    std::vector<std::string> getCertificationBlockingIssues() const;
    std::string generateComplianceReport() const;
    bool hasOpenCriticalIssues() const;
    
    // Reporting
    std::string generateIssueReport() const;
    std::string generateMetricsReport() const;
    std::string generateCertificationSummary() const;
    IssueMetrics calculateMetrics() const;
    
    // Data Management
    bool exportToJSON(const std::string& filename) const;
    bool importFromJSON(const std::string& filename);
    bool exportToCertificationFormat(const std::string& output_dir) const;
    
    // Integration with certification framework
    void integrateCertificationFramework(CertificationVerifier* verifier);
    void synchronizeWithTraceabilityMatrix(certification::BasicRequirementsTraceabilityMatrix* matrix);

    // Configuration
    void setComplianceRules(const std::map<std::string, std::string>& rules);
    void configureWorkflow(const std::map<IssueStatus, std::vector<IssueStatus>>& transitions);

private:
    std::map<std::string, IssueRecord> m_issues;
    std::map<std::string, std::string> m_compliance_rules;
    std::map<IssueStatus, std::vector<IssueStatus>> m_workflow_transitions;
    CertificationVerifier* m_certification_verifier;
    certification::BasicRequirementsTraceabilityMatrix* m_traceability_matrix;
    
    std::string generateIssueId() const;
    std::string getCurrentTimestamp() const;
    bool validateIssueRecord(const IssueRecord& issue) const;
    bool validateStatusTransition(IssueStatus from, IssueStatus to) const;
    void updateCertificationImpact(const std::string& issue_id);
    void notifyStakeholders(const std::string& issue_id, const std::string& action);
};

/**
 * @brief Issue import/export utilities
 */
class IssueDataManager {
public:
    static bool exportIssuesCSV(const std::vector<IssueRecord>& issues, 
                               const std::string& filename);
    static std::vector<IssueRecord> importIssuesCSV(const std::string& filename);
    
    static bool exportIssuesXML(const std::vector<IssueRecord>& issues, 
                               const std::string& filename);
    static std::vector<IssueRecord> importIssuesXML(const std::string& filename);
    
    static std::string generateCertificationPackage(const std::vector<IssueRecord>& issues,
                                                   const std::string& project_name);
};

/**
 * @brief Issue notification system
 */
class IssueNotificationSystem {
public:
    using NotificationCallback = std::function<void(const std::string&, const IssueRecord&)>;
    
    void registerCallback(const std::string& event_type, NotificationCallback callback);
    void notifyIssueCreated(const IssueRecord& issue);
    void notifyIssueUpdated(const IssueRecord& issue);
    void notifyIssueCritical(const IssueRecord& issue);
    void notifyComplianceViolation(const std::string& violation_details);

private:
    std::map<std::string, std::vector<NotificationCallback>> m_callbacks;
};

/**
 * @brief Singleton manager for issue/anomaly tracking
 */
class IssueTrackingManager {
public:
    static IssueTrackingManager& getInstance();
    
    IssueAnomalyTracker& getTracker();
    IssueNotificationSystem& getNotificationSystem();
    
    void initialize();
    void shutdown();
    
    // Integration points
    void integrateWithCertificationManager(CertificationManager* cert_manager);

private:
    IssueTrackingManager();
    ~IssueTrackingManager();
    IssueTrackingManager(const IssueTrackingManager&) = delete;
    IssueTrackingManager& operator=(const IssueTrackingManager&) = delete;
    
    std::unique_ptr<IssueAnomalyTracker> m_tracker;
    std::unique_ptr<IssueNotificationSystem> m_notification_system;
};

/**
 * @brief Utility macros for issue tracking integration
 */

/**
 * @brief Create an issue record from code location
 */
#define AP_CREATE_ISSUE(title, description, category, severity) \
    do { \
        ap::certification::IssueRecord issue; \
        issue.title = title; \
        issue.description = description; \
        issue.category = category; \
        issue.severity = severity; \
        issue.source_file = __FILE__; \
        issue.source_line = __LINE__; \
        issue.component = "UNKNOWN"; \
        issue.found_by = "AUTOMATED"; \
        issue.found_date = ap::certification::IssueTrackingManager::getInstance() \
            .getTracker().getCurrentTimestamp(); \
        ap::certification::IssueTrackingManager::getInstance() \
            .getTracker().createIssue(issue); \
    } while(0)

/**
 * @brief Assert with automatic issue creation on failure
 */
#define AP_ASSERT_OR_ISSUE(condition, title, description, severity) \
    do { \
        if (!(condition)) { \
            AP_CREATE_ISSUE(title, description, \
                ap::certification::IssueCategory::SOFTWARE_DEFECT, severity); \
        } \
    } while(0)

/**
 * @brief Performance check with issue creation on violation
 */
#define AP_PERFORMANCE_CHECK(elapsed_ms, max_ms, component, operation) \
    do { \
        if (elapsed_ms > max_ms) { \
            std::string title = "Performance violation in " + std::string(component); \
            std::string desc = "Operation '" + std::string(operation) + \
                "' took " + std::to_string(elapsed_ms) + "ms, exceeding limit of " + \
                std::to_string(max_ms) + "ms"; \
            AP_CREATE_ISSUE(title, desc, \
                ap::certification::IssueCategory::PERFORMANCE_ISSUE, \
                ap::certification::IssueSeverity::MAJOR); \
        } \
    } while(0)

} // namespace certification
} // namespace ap

#endif // ISSUE_ANOMALY_TRACKER_H
