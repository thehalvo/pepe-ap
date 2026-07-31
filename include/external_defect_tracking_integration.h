/**
 * @file external_defect_tracking_integration.h
 * @brief External Defect Tracking System Integration for DO-178C Compliance
 *
 * This module provides integration with external defect tracking systems
 * (JIRA, GitHub Issues, Bugzilla) to ensure formal issue/anomaly tracking
 * throughout the certification process.
 *
 * Key Features:
 * - Bidirectional synchronization with external systems
 * - Automated issue categorization per DO-178C
 * - Certification blocking issue identification
 * - Real-time status synchronization
 * - Audit trail maintenance
 *
 * Requirements Addressed:
 * - Issue/Anomaly tracking integration
 * - No open catastrophic/hazardous defects at release
 * - Formal defect tracking system integration
 */

#ifndef EXTERNAL_DEFECT_TRACKING_INTEGRATION_H
#define EXTERNAL_DEFECT_TRACKING_INTEGRATION_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <optional>
#include "issue_anomaly_tracker.h"
#include "certification_types.h"

namespace autopilot {
namespace certification {

using ap::certification::IssueSeverity;
using ap::certification::IssueStatus;
using ap::certification::IssueRecord;
using ap::certification::IssueAnomalyTracker;
using Issue = ap::certification::IssueRecord;

/**
 * @enum ExternalSystemType
 * @brief Supported external defect tracking systems
 */
enum class ExternalSystemType {
    JIRA,
    GITHUB_ISSUES,
    BUGZILLA,
    AZURE_DEVOPS,
    CUSTOM_REST_API
};

/**
 * @struct ExternalIssueMapping
 * @brief Maps external issue fields to internal DO-178C structure
 */
struct ExternalIssueMapping {
    std::string external_id;
    std::string internal_id;
    std::string external_project;
    std::string external_status;
    std::map<std::string, std::string> field_mappings;
    std::chrono::system_clock::time_point last_sync;
    bool sync_enabled;
};

/**
 * @struct SyncConfiguration
 * @brief Configuration for external system synchronization
 */
struct SyncConfiguration {
    ExternalSystemType system_type;
    std::string base_url;
    std::string api_token;
    std::string project_key;
    std::chrono::seconds sync_interval{300}; // 5 minutes default
    bool auto_sync_enabled{true};
    bool bidirectional_sync{true};
    std::map<std::string, std::string> custom_field_mappings;
    std::vector<std::string> certification_blocking_labels;
};

/**
 * @struct SyncStatus
 * @brief Status of synchronization with external system
 */
struct SyncStatus {
    bool is_connected;
    std::chrono::system_clock::time_point last_successful_sync;
    size_t issues_synced;
    size_t sync_errors;
    std::vector<std::string> error_messages;
    std::map<IssueSeverity, size_t> open_issues_by_severity;
};

/**
 * @class ExternalDefectTrackingIntegration
 * @brief Integrates with external defect tracking systems for certification compliance
 */
class ExternalDefectTrackingIntegration {
public:
    ExternalDefectTrackingIntegration();
    ~ExternalDefectTrackingIntegration();

    /**
     * @brief Configure connection to external system
     * @param config Synchronization configuration
     * @return Success status
     */
    bool configure(const SyncConfiguration& config);

    /**
     * @brief Test connection to external system
     * @return Connection test result with details
     */
    std::pair<bool, std::string> testConnection();

    /**
     * @brief Synchronize issues with external system
     * @param force Force synchronization even if within sync interval
     * @return Number of issues synchronized
     */
    size_t synchronizeIssues(bool force = false);

    /**
     * @brief Create issue in external system
     * @param issue Issue to create
     * @return External issue ID if successful
     */
    std::optional<std::string> createExternalIssue(const Issue& issue);

    /**
     * @brief Update issue in external system
     * @param internal_id Internal issue ID
     * @param updates Field updates
     * @return Success status
     */
    bool updateExternalIssue(const std::string& internal_id,
                           const std::map<std::string, std::string>& updates);

    /**
     * @brief Import issues from external system
     * @param filter Optional filter query
     * @return List of imported issues
     */
    std::vector<Issue> importExternalIssues(const std::string& filter = "");

    /**
     * @brief Get certification blocking issues from external system
     * @return List of issues blocking certification
     */
    std::vector<Issue> getCertificationBlockingIssues();

    /**
     * @brief Check if any catastrophic/hazardous issues are open
     * @return Pair of (has_blocking_issues, details)
     */
    std::pair<bool, std::string> checkCertificationReadiness();

    /**
     * @brief Get synchronization status
     * @return Current sync status
     */
    SyncStatus getSyncStatus() const;

    /**
     * @brief Map external severity to DO-178C severity
     * @param external_severity External system severity
     * @return DO-178C severity classification
     */
    IssueSeverity mapExternalSeverity(const std::string& external_severity) const;

    /**
     * @brief Generate synchronization report
     * @param output_path Path for report file
     * @return Success status
     */
    bool generateSyncReport(const std::string& output_path);

    /**
     * @brief Set callback for sync events
     * @param callback Function to call on sync events
     */
    void setSyncCallback(std::function<void(const std::string&)> callback);

    /**
     * @brief Enable/disable automatic synchronization
     * @param enabled Enable flag
     */
    void setAutoSyncEnabled(bool enabled);

    /**
     * @brief Get issue mapping between systems
     * @param internal_id Internal issue ID
     * @return External mapping if exists
     */
    std::optional<ExternalIssueMapping> getIssueMapping(const std::string& internal_id) const;

    /**
     * @brief Validate external system configuration
     * @return Validation result with details
     */
    std::pair<bool, std::vector<std::string>> validateConfiguration() const;

    /**
     * @brief Export certification evidence for external issues
     * @param output_dir Output directory for evidence
     * @return Success status
     */
    bool exportCertificationEvidence(const std::string& output_dir);

protected:
    class Impl;
    std::unique_ptr<Impl> pImpl;

private:

    // REST API handlers for different systems
    bool connectToJira();
    bool connectToGithub();
    bool connectToBugzilla();
    bool connectToAzureDevOps();

    // Issue transformation methods
    std::map<std::string, std::string> transformToExternalFormat(const Issue& issue);
    Issue transformFromExternalFormat(const std::map<std::string, std::string>& external_data);

    // Synchronization helpers
    void startSyncThread();
    void stopSyncThread();
    void performSync();

    // Certification compliance checks
    bool validateIssueForCertification(const Issue& issue);
    std::vector<std::string> identifyCertificationGaps();
};

/**
 * @class JiraIntegration
 * @brief Specialized integration for Atlassian JIRA
 */
class JiraIntegration : public ExternalDefectTrackingIntegration {
public:
    JiraIntegration();

    /**
     * @brief Configure JIRA-specific settings
     * @param jira_url JIRA instance URL
     * @param api_token API token for authentication
     * @param project_key JIRA project key
     * @return Success status
     */
    bool configureJira(const std::string& jira_url,
                      const std::string& api_token,
                      const std::string& project_key);

    /**
     * @brief Set JIRA custom field mappings for DO-178C
     * @param mappings Field name to custom field ID mappings
     */
    void setCustomFieldMappings(const std::map<std::string, std::string>& mappings);

    /**
     * @brief Create JIRA query for certification issues
     * @return JQL query string
     */
    std::string createCertificationJQL() const;
};

/**
 * @class GithubIssuesIntegration
 * @brief Specialized integration for GitHub Issues
 */
class GithubIssuesIntegration : public ExternalDefectTrackingIntegration {
public:
    GithubIssuesIntegration();

    /**
     * @brief Configure GitHub-specific settings
     * @param repo_owner Repository owner
     * @param repo_name Repository name
     * @param access_token GitHub access token
     * @return Success status
     */
    bool configureGithub(const std::string& repo_owner,
                        const std::string& repo_name,
                        const std::string& access_token);

    /**
     * @brief Set GitHub labels for certification tracking
     * @param labels Label mappings for DO-178C categories
     */
    void setCertificationLabels(const std::map<std::string, std::string>& labels);
};

} // namespace certification
} // namespace autopilot

#endif // EXTERNAL_DEFECT_TRACKING_INTEGRATION_H