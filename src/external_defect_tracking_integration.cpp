/**
 * @file external_defect_tracking_integration.cpp
 * @brief Implementation of External Defect Tracking System Integration
 *
 * Provides integration with JIRA, GitHub Issues, and other external
 * defect tracking systems for DO-178C certification compliance.
 */

#include "external_defect_tracking_integration.h"
#include <iostream>
#include <fstream>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <curl/curl.h>
#include <json/json.h>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <algorithm>

namespace autopilot {
namespace certification {

namespace {

std::string issueStatusToString(IssueStatus status) {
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

IssueStatus stringToIssueStatus(const std::string& status_str) {
    std::string upper = status_str;
    std::transform(upper.begin(), upper.end(), upper.begin(), ::toupper);

    if (upper == "OPEN") return IssueStatus::OPEN;
    if (upper == "IN_PROGRESS" || upper == "IN PROGRESS") return IssueStatus::IN_PROGRESS;
    if (upper == "RESOLVED") return IssueStatus::RESOLVED;
    if (upper == "VERIFIED") return IssueStatus::VERIFIED;
    if (upper == "CLOSED") return IssueStatus::CLOSED;
    if (upper == "DEFERRED") return IssueStatus::DEFERRED;
    if (upper == "REJECTED") return IssueStatus::REJECTED;
    if (upper == "DUPLICATE") return IssueStatus::DUPLICATE;
    return IssueStatus::OPEN;
}

std::string issueSeverityToString(IssueSeverity severity) {
    switch (severity) {
        case IssueSeverity::CATASTROPHIC: return "CATASTROPHIC";
        case IssueSeverity::HAZARDOUS: return "HAZARDOUS";
        case IssueSeverity::MAJOR: return "MAJOR";
        case IssueSeverity::MINOR: return "MINOR";
        case IssueSeverity::NO_EFFECT: return "NO_EFFECT";
        default: return "UNKNOWN";
    }
}

std::string issueCategoryToString(ap::certification::IssueCategory category) {
    switch (category) {
        case ap::certification::IssueCategory::SOFTWARE_DEFECT: return "SOFTWARE_DEFECT";
        case ap::certification::IssueCategory::REQUIREMENT_DEFECT: return "REQUIREMENT_DEFECT";
        case ap::certification::IssueCategory::DESIGN_DEFECT: return "DESIGN_DEFECT";
        case ap::certification::IssueCategory::TEST_DEFECT: return "TEST_DEFECT";
        case ap::certification::IssueCategory::PROCESS_DEFECT: return "PROCESS_DEFECT";
        case ap::certification::IssueCategory::CONFIGURATION_DEFECT: return "CONFIGURATION_DEFECT";
        case ap::certification::IssueCategory::DOCUMENTATION_DEFECT: return "DOCUMENTATION_DEFECT";
        case ap::certification::IssueCategory::EXTERNAL_INTERFACE: return "EXTERNAL_INTERFACE";
        case ap::certification::IssueCategory::PERFORMANCE_ISSUE: return "PERFORMANCE_ISSUE";
        case ap::certification::IssueCategory::SAFETY_CONCERN: return "SAFETY_CONCERN";
        default: return "UNKNOWN";
    }
}

ap::certification::IssueCategory stringToIssueCategory(const std::string& cat_str) {
    std::string upper = cat_str;
    std::transform(upper.begin(), upper.end(), upper.begin(), ::toupper);

    if (upper == "SOFTWARE_DEFECT" || upper == "BUG") return ap::certification::IssueCategory::SOFTWARE_DEFECT;
    if (upper == "REQUIREMENT_DEFECT") return ap::certification::IssueCategory::REQUIREMENT_DEFECT;
    if (upper == "DESIGN_DEFECT") return ap::certification::IssueCategory::DESIGN_DEFECT;
    if (upper == "TEST_DEFECT") return ap::certification::IssueCategory::TEST_DEFECT;
    if (upper == "PROCESS_DEFECT") return ap::certification::IssueCategory::PROCESS_DEFECT;
    if (upper == "CONFIGURATION_DEFECT") return ap::certification::IssueCategory::CONFIGURATION_DEFECT;
    if (upper == "DOCUMENTATION_DEFECT") return ap::certification::IssueCategory::DOCUMENTATION_DEFECT;
    if (upper == "EXTERNAL_INTERFACE") return ap::certification::IssueCategory::EXTERNAL_INTERFACE;
    if (upper == "PERFORMANCE_ISSUE") return ap::certification::IssueCategory::PERFORMANCE_ISSUE;
    if (upper == "SAFETY_CONCERN") return ap::certification::IssueCategory::SAFETY_CONCERN;
    return ap::certification::IssueCategory::SOFTWARE_DEFECT;
}

std::string dalToString(ap::DesignAssuranceLevel dal) {
    switch (dal) {
        case ap::DesignAssuranceLevel::DAL_A: return "DAL_A";
        case ap::DesignAssuranceLevel::DAL_B: return "DAL_B";
        case ap::DesignAssuranceLevel::DAL_C: return "DAL_C";
        case ap::DesignAssuranceLevel::DAL_D: return "DAL_D";
        case ap::DesignAssuranceLevel::DAL_E: return "DAL_E";
        default: return "UNKNOWN";
    }
}

bool isOpenIssue(IssueStatus status) {
    return status != IssueStatus::CLOSED && status != IssueStatus::VERIFIED;
}

}

/**
 * @class ExternalDefectTrackingIntegration::Impl
 * @brief Private implementation class
 */
class ExternalDefectTrackingIntegration::Impl {
public:
    SyncConfiguration config;
    SyncStatus status;
    std::map<std::string, ExternalIssueMapping> issue_mappings;
    std::unique_ptr<IssueAnomalyTracker> internal_tracker;

    std::thread sync_thread;
    mutable std::mutex sync_mutex;
    std::condition_variable sync_cv;
    bool sync_running{false};
    bool sync_stop_requested{false};

    std::function<void(const std::string&)> sync_callback;

    CURL* curl_handle{nullptr};

    Impl() : internal_tracker(std::make_unique<IssueAnomalyTracker>()) {
        curl_global_init(CURL_GLOBAL_DEFAULT);
        curl_handle = curl_easy_init();

        status.is_connected = false;
        status.issues_synced = 0;
        status.sync_errors = 0;
    }

    ~Impl() {
        if (curl_handle) {
            curl_easy_cleanup(curl_handle);
        }
        curl_global_cleanup();
    }

    static size_t WriteCallback(void* contents, size_t size, size_t nmemb, void* userp) {
        ((std::string*)userp)->append((char*)contents, size * nmemb);
        return size * nmemb;
    }

    std::pair<bool, std::string> performHttpRequest(const std::string& url,
                                                    const std::string& method,
                                                    const std::string& data = "",
                                                    const std::map<std::string, std::string>& headers = {}) {
        std::string response_string;

        curl_easy_setopt(curl_handle, CURLOPT_URL, url.c_str());
        curl_easy_setopt(curl_handle, CURLOPT_WRITEFUNCTION, WriteCallback);
        curl_easy_setopt(curl_handle, CURLOPT_WRITEDATA, &response_string);

        if (method == "POST") {
            curl_easy_setopt(curl_handle, CURLOPT_POST, 1L);
            curl_easy_setopt(curl_handle, CURLOPT_POSTFIELDS, data.c_str());
        } else if (method == "PUT") {
            curl_easy_setopt(curl_handle, CURLOPT_CUSTOMREQUEST, "PUT");
            curl_easy_setopt(curl_handle, CURLOPT_POSTFIELDS, data.c_str());
        } else if (method == "DELETE") {
            curl_easy_setopt(curl_handle, CURLOPT_CUSTOMREQUEST, "DELETE");
        }

        struct curl_slist* header_list = nullptr;
        for (const auto& [key, value] : headers) {
            std::string header = key + ": " + value;
            header_list = curl_slist_append(header_list, header.c_str());
        }

        std::string auth_header = "Authorization: " + config.api_token;
        header_list = curl_slist_append(header_list, auth_header.c_str());
        header_list = curl_slist_append(header_list, "Content-Type: application/json");

        if (header_list) {
            curl_easy_setopt(curl_handle, CURLOPT_HTTPHEADER, header_list);
        }

        CURLcode res = curl_easy_perform(curl_handle);

        if (header_list) {
            curl_slist_free_all(header_list);
        }

        if (res != CURLE_OK) {
            return {false, "CURL error: " + std::string(curl_easy_strerror(res))};
        }

        long http_code = 0;
        curl_easy_getinfo(curl_handle, CURLINFO_RESPONSE_CODE, &http_code);

        if (http_code >= 200 && http_code < 300) {
            return {true, response_string};
        } else {
            return {false, "HTTP error " + std::to_string(http_code) + ": " + response_string};
        }
    }

    bool issueExistsInTracker(const std::string& issue_id) const {
        auto all_issues = internal_tracker->getAllIssues();
        for (const auto& existing : all_issues) {
            if (existing.issue_id == issue_id) {
                return true;
            }
        }
        return false;
    }

    bool updateIssueStatusInTracker(const std::string& issue_id, IssueStatus new_status) {
        auto issue = internal_tracker->getIssue(issue_id);
        if (issue.issue_id.empty()) {
            return false;
        }
        issue.status = new_status;
        return internal_tracker->updateIssue(issue_id, issue);
    }
};

ExternalDefectTrackingIntegration::ExternalDefectTrackingIntegration()
    : pImpl(std::make_unique<Impl>()) {
}

ExternalDefectTrackingIntegration::~ExternalDefectTrackingIntegration() {
    stopSyncThread();
}

bool ExternalDefectTrackingIntegration::configure(const SyncConfiguration& config) {
    std::lock_guard<std::mutex> lock(pImpl->sync_mutex);

    pImpl->config = config;

    auto [valid, errors] = validateConfiguration();
    if (!valid) {
        std::cerr << "Configuration validation failed:\n";
        for (const auto& error : errors) {
            std::cerr << "  " << error << "\n";
        }
        return false;
    }

    bool connected = false;
    switch (config.system_type) {
        case ExternalSystemType::JIRA:
            connected = connectToJira();
            break;
        case ExternalSystemType::GITHUB_ISSUES:
            connected = connectToGithub();
            break;
        case ExternalSystemType::BUGZILLA:
            connected = connectToBugzilla();
            break;
        case ExternalSystemType::AZURE_DEVOPS:
            connected = connectToAzureDevOps();
            break;
        default:
            std::cerr << "Unsupported external system type\n";
            return false;
    }

    if (connected && config.auto_sync_enabled) {
        startSyncThread();
    }

    return connected;
}

std::pair<bool, std::string> ExternalDefectTrackingIntegration::testConnection() {
    std::string test_url;

    switch (pImpl->config.system_type) {
        case ExternalSystemType::JIRA:
            test_url = pImpl->config.base_url + "/rest/api/2/myself";
            break;
        case ExternalSystemType::GITHUB_ISSUES:
            test_url = "https://api.github.com/user";
            break;
        default:
            return {false, "Test connection not implemented for this system type"};
    }

    auto [success, response] = pImpl->performHttpRequest(test_url, "GET");

    if (success) {
        pImpl->status.is_connected = true;
        pImpl->status.last_successful_sync = std::chrono::system_clock::now();
        return {true, "Connection successful"};
    } else {
        pImpl->status.is_connected = false;
        return {false, response};
    }
}

size_t ExternalDefectTrackingIntegration::synchronizeIssues(bool force) {
    std::lock_guard<std::mutex> lock(pImpl->sync_mutex);

    auto now = std::chrono::system_clock::now();
    auto time_since_last_sync = now - pImpl->status.last_successful_sync;

    if (!force && time_since_last_sync < pImpl->config.sync_interval) {
        return 0;
    }

    size_t synced_count = 0;

    try {
        auto external_issues = importExternalIssues();

        for (const auto& issue : external_issues) {
            if (!pImpl->issueExistsInTracker(issue.issue_id)) {
                pImpl->internal_tracker->createIssue(issue);
            } else {
                pImpl->updateIssueStatusInTracker(issue.issue_id, issue.status);
            }
            synced_count++;
        }

        if (pImpl->config.bidirectional_sync) {
            auto internal_issues = pImpl->internal_tracker->getAllIssues();
            for (const auto& issue : internal_issues) {
                auto mapping_it = pImpl->issue_mappings.find(issue.issue_id);
                if (mapping_it == pImpl->issue_mappings.end()) {
                    auto external_id = createExternalIssue(issue);
                    if (external_id) {
                        ExternalIssueMapping mapping;
                        mapping.internal_id = issue.issue_id;
                        mapping.external_id = *external_id;
                        mapping.external_project = pImpl->config.project_key;
                        mapping.last_sync = now;
                        mapping.sync_enabled = true;
                        pImpl->issue_mappings[issue.issue_id] = mapping;
                        synced_count++;
                    }
                } else if (mapping_it->second.sync_enabled) {
                    std::map<std::string, std::string> updates;
                    updates["status"] = issueStatusToString(issue.status);
                    updates["resolution"] = issue.resolution_description;
                    if (updateExternalIssue(issue.issue_id, updates)) {
                        mapping_it->second.last_sync = now;
                        synced_count++;
                    }
                }
            }
        }

        pImpl->status.issues_synced += synced_count;
        pImpl->status.last_successful_sync = now;

        pImpl->status.open_issues_by_severity.clear();
        auto issues = pImpl->internal_tracker->getIssuesBySeverity(IssueSeverity::CATASTROPHIC);
        pImpl->status.open_issues_by_severity[IssueSeverity::CATASTROPHIC] =
            std::count_if(issues.begin(), issues.end(),
                         [](const Issue& i) { return isOpenIssue(i.status); });

        issues = pImpl->internal_tracker->getIssuesBySeverity(IssueSeverity::HAZARDOUS);
        pImpl->status.open_issues_by_severity[IssueSeverity::HAZARDOUS] =
            std::count_if(issues.begin(), issues.end(),
                         [](const Issue& i) { return isOpenIssue(i.status); });

        if (pImpl->sync_callback) {
            pImpl->sync_callback("Synchronized " + std::to_string(synced_count) + " issues");
        }

    } catch (const std::exception& e) {
        pImpl->status.sync_errors++;
        pImpl->status.error_messages.push_back("Sync error: " + std::string(e.what()));
        if (pImpl->sync_callback) {
            pImpl->sync_callback("Sync error: " + std::string(e.what()));
        }
    }

    return synced_count;
}

std::optional<std::string> ExternalDefectTrackingIntegration::createExternalIssue(const Issue& issue) {
    auto external_data = transformToExternalFormat(issue);
    Json::Value json_data;

    for (const auto& [key, value] : external_data) {
        json_data[key] = value;
    }

    Json::StreamWriterBuilder writer;
    std::string json_string = Json::writeString(writer, json_data);

    std::string create_url;
    switch (pImpl->config.system_type) {
        case ExternalSystemType::JIRA:
            create_url = pImpl->config.base_url + "/rest/api/2/issue";
            break;
        case ExternalSystemType::GITHUB_ISSUES:
            create_url = "https://api.github.com/repos/" + pImpl->config.project_key + "/issues";
            break;
        default:
            return std::nullopt;
    }

    auto [success, response] = pImpl->performHttpRequest(create_url, "POST", json_string);

    if (success) {
        Json::Value response_json;
        Json::Reader reader;
        if (reader.parse(response, response_json, true)) {
            if (pImpl->config.system_type == ExternalSystemType::JIRA) {
                return response_json["key"].asString();
            } else if (pImpl->config.system_type == ExternalSystemType::GITHUB_ISSUES) {
                return std::to_string(response_json["number"].asInt());
            }
        }
    }

    return std::nullopt;
}

bool ExternalDefectTrackingIntegration::updateExternalIssue(const std::string& internal_id,
                                                            const std::map<std::string, std::string>& updates) {
    auto mapping_it = pImpl->issue_mappings.find(internal_id);
    if (mapping_it == pImpl->issue_mappings.end()) {
        return false;
    }

    Json::Value json_data;
    for (const auto& [key, value] : updates) {
        json_data[key] = value;
    }

    Json::StreamWriterBuilder writer;
    std::string json_string = Json::writeString(writer, json_data);

    std::string update_url;
    switch (pImpl->config.system_type) {
        case ExternalSystemType::JIRA:
            update_url = pImpl->config.base_url + "/rest/api/2/issue/" + mapping_it->second.external_id;
            break;
        case ExternalSystemType::GITHUB_ISSUES:
            update_url = "https://api.github.com/repos/" + pImpl->config.project_key +
                        "/issues/" + mapping_it->second.external_id;
            break;
        default:
            return false;
    }

    auto [success, response] = pImpl->performHttpRequest(update_url, "PUT", json_string);
    return success;
}

std::vector<Issue> ExternalDefectTrackingIntegration::importExternalIssues(const std::string& filter) {
    std::vector<Issue> imported_issues;
    std::string query_url;

    switch (pImpl->config.system_type) {
        case ExternalSystemType::JIRA: {
            query_url = pImpl->config.base_url + "/rest/api/2/search?jql=project=" +
                       pImpl->config.project_key;
            if (!filter.empty()) {
                query_url += " AND " + filter;
            }
            break;
        }
        case ExternalSystemType::GITHUB_ISSUES: {
            query_url = "https://api.github.com/repos/" + pImpl->config.project_key +
                       "/issues?state=all";
            if (!filter.empty()) {
                query_url += "&labels=" + filter;
            }
            break;
        }
        default:
            return imported_issues;
    }

    auto [success, response] = pImpl->performHttpRequest(query_url, "GET");

    if (success) {
        Json::Value response_json;
        Json::Reader reader;
        if (reader.parse(response, response_json, true)) {
            if (pImpl->config.system_type == ExternalSystemType::JIRA) {
                const Json::Value& issues_array = response_json["issues"];
                for (size_t i = 0; i < issues_array.size(); ++i) {
                    const Json::Value& issue_json = issues_array[static_cast<int>(i)];
                    std::map<std::string, std::string> external_data;
                    external_data["key"] = issue_json["key"].asString();
                    external_data["summary"] = issue_json["fields"]["summary"].asString();
                    external_data["description"] = issue_json["fields"]["description"].asString();
                    external_data["status"] = issue_json["fields"]["status"]["name"].asString();
                    external_data["priority"] = issue_json["fields"]["priority"]["name"].asString();
                    external_data["issuetype"] = issue_json["fields"]["issuetype"]["name"].asString();

                    imported_issues.push_back(transformFromExternalFormat(external_data));
                }
            } else if (pImpl->config.system_type == ExternalSystemType::GITHUB_ISSUES) {
                for (size_t i = 0; i < response_json.size(); ++i) {
                    const Json::Value& issue_json = response_json[static_cast<int>(i)];
                    std::map<std::string, std::string> external_data;
                    external_data["number"] = std::to_string(issue_json["number"].asInt());
                    external_data["title"] = issue_json["title"].asString();
                    external_data["body"] = issue_json["body"].asString();
                    external_data["state"] = issue_json["state"].asString();

                    std::string labels;
                    const Json::Value& labels_array = issue_json["labels"];
                    for (size_t j = 0; j < labels_array.size(); ++j) {
                        if (!labels.empty()) labels += ",";
                        labels += labels_array[static_cast<int>(j)]["name"].asString();
                    }
                    external_data["labels"] = labels;

                    imported_issues.push_back(transformFromExternalFormat(external_data));
                }
            }
        }
    }

    return imported_issues;
}

std::vector<Issue> ExternalDefectTrackingIntegration::getCertificationBlockingIssues() {
    std::vector<Issue> blocking_issues;

    auto catastrophic = pImpl->internal_tracker->getIssuesBySeverity(IssueSeverity::CATASTROPHIC);
    auto hazardous = pImpl->internal_tracker->getIssuesBySeverity(IssueSeverity::HAZARDOUS);

    for (const auto& issue : catastrophic) {
        if (isOpenIssue(issue.status)) {
            blocking_issues.push_back(issue);
        }
    }

    for (const auto& issue : hazardous) {
        if (isOpenIssue(issue.status)) {
            blocking_issues.push_back(issue);
        }
    }

    if (!pImpl->config.certification_blocking_labels.empty()) {
        auto all_issues = pImpl->internal_tracker->getAllIssues();
        for (const auto& issue : all_issues) {
            auto mapping_it = pImpl->issue_mappings.find(issue.issue_id);
            if (mapping_it != pImpl->issue_mappings.end()) {
                std::string category_str = issueCategoryToString(issue.category);
                for (const auto& label : pImpl->config.certification_blocking_labels) {
                    if (category_str.find(label) != std::string::npos) {
                        blocking_issues.push_back(issue);
                        break;
                    }
                }
            }
        }
    }

    return blocking_issues;
}

std::pair<bool, std::string> ExternalDefectTrackingIntegration::checkCertificationReadiness() {
    synchronizeIssues();

    auto blocking_issues = getCertificationBlockingIssues();

    if (blocking_issues.empty()) {
        return {true, "No certification blocking issues found. System is ready for certification."};
    }

    std::stringstream details;
    details << "Found " << blocking_issues.size() << " certification blocking issues:\n";

    size_t catastrophic_count = 0;
    size_t hazardous_count = 0;

    for (const auto& issue : blocking_issues) {
        if (issue.severity == IssueSeverity::CATASTROPHIC) catastrophic_count++;
        if (issue.severity == IssueSeverity::HAZARDOUS) hazardous_count++;

        details << "  [" << issue.issue_id << "] " << issue.title
                << " (Severity: " << issueSeverityToString(issue.severity)
                << ", Status: " << issueStatusToString(issue.status) << ")\n";
    }

    details << "\nSummary:\n";
    details << "  Catastrophic issues: " << catastrophic_count << "\n";
    details << "  Hazardous issues: " << hazardous_count << "\n";
    details << "\nCertification cannot proceed until all catastrophic and hazardous issues are resolved.";

    return {false, details.str()};
}

bool ExternalDefectTrackingIntegration::generateSyncReport(const std::string& output_path) {
    std::ofstream report(output_path);
    if (!report.is_open()) {
        return false;
    }

    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);

    report << "External Defect Tracking Synchronization Report\n";
    report << "==============================================\n\n";
    report << "Generated: " << std::put_time(std::localtime(&time_t_now), "%Y-%m-%d %H:%M:%S") << "\n";
    report << "System Type: ";

    switch (pImpl->config.system_type) {
        case ExternalSystemType::JIRA:
            report << "Atlassian JIRA\n";
            break;
        case ExternalSystemType::GITHUB_ISSUES:
            report << "GitHub Issues\n";
            break;
        case ExternalSystemType::BUGZILLA:
            report << "Bugzilla\n";
            break;
        case ExternalSystemType::AZURE_DEVOPS:
            report << "Azure DevOps\n";
            break;
        default:
            report << "Unknown\n";
    }

    report << "Project: " << pImpl->config.project_key << "\n";
    report << "Base URL: " << pImpl->config.base_url << "\n\n";

    report << "Synchronization Status\n";
    report << "----------------------\n";
    report << "Connected: " << (pImpl->status.is_connected ? "Yes" : "No") << "\n";

    if (pImpl->status.last_successful_sync.time_since_epoch().count() > 0) {
        auto last_sync_time = std::chrono::system_clock::to_time_t(pImpl->status.last_successful_sync);
        report << "Last Successful Sync: " << std::put_time(std::localtime(&last_sync_time), "%Y-%m-%d %H:%M:%S") << "\n";
    }

    report << "Total Issues Synced: " << pImpl->status.issues_synced << "\n";
    report << "Sync Errors: " << pImpl->status.sync_errors << "\n\n";

    report << "Open Issues by Severity\n";
    report << "-----------------------\n";
    for (const auto& [severity, count] : pImpl->status.open_issues_by_severity) {
        report << issueSeverityToString(severity) << ": " << count << "\n";
    }

    report << "\nIssue Mappings\n";
    report << "--------------\n";
    report << "Total Mapped Issues: " << pImpl->issue_mappings.size() << "\n\n";

    if (!pImpl->status.error_messages.empty()) {
        report << "Recent Errors\n";
        report << "-------------\n";
        for (const auto& error : pImpl->status.error_messages) {
            report << "  " << error << "\n";
        }
    }

    auto [ready, details] = checkCertificationReadiness();
    report << "\nCertification Readiness\n";
    report << "-----------------------\n";
    report << "Status: " << (ready ? "READY" : "NOT READY") << "\n";
    report << details << "\n";

    report.close();
    return true;
}

bool ExternalDefectTrackingIntegration::connectToJira() {
    auto [success, message] = testConnection();
    if (success) {
        std::cout << "Successfully connected to JIRA at " << pImpl->config.base_url << "\n";

        pImpl->config.custom_field_mappings["dal_level"] = "customfield_10001";
        pImpl->config.custom_field_mappings["certification_status"] = "customfield_10002";
        pImpl->config.custom_field_mappings["safety_impact"] = "customfield_10003";
        pImpl->config.custom_field_mappings["verification_evidence"] = "customfield_10004";

        return true;
    }
    return false;
}

bool ExternalDefectTrackingIntegration::connectToGithub() {
    pImpl->config.api_token = "Bearer " + pImpl->config.api_token;

    auto [success, message] = testConnection();
    if (success) {
        std::cout << "Successfully connected to GitHub repository " << pImpl->config.project_key << "\n";

        pImpl->config.certification_blocking_labels = {
            "catastrophic",
            "hazardous",
            "safety-critical",
            "certification-blocker"
        };

        return true;
    }
    return false;
}

bool ExternalDefectTrackingIntegration::connectToBugzilla() {
    return false;
}

bool ExternalDefectTrackingIntegration::connectToAzureDevOps() {
    return false;
}

std::map<std::string, std::string> ExternalDefectTrackingIntegration::transformToExternalFormat(const Issue& issue) {
    std::map<std::string, std::string> external_data;

    std::string severity_str = issueSeverityToString(issue.severity);
    std::string category_str = issueCategoryToString(issue.category);

    switch (pImpl->config.system_type) {
        case ExternalSystemType::JIRA: {
            Json::Value project_val;
            project_val["key"] = pImpl->config.project_key;
            Json::StreamWriterBuilder writer;
            external_data["project"] = Json::writeString(writer, project_val);
            external_data["summary"] = issue.title;
            external_data["description"] = issue.description;

            Json::Value issuetype_val;
            issuetype_val["name"] = category_str;
            external_data["issuetype"] = Json::writeString(writer, issuetype_val);

            Json::Value priority_val;
            if (issue.severity == IssueSeverity::CATASTROPHIC || issue.severity == IssueSeverity::HAZARDOUS) {
                priority_val["name"] = "Critical";
            } else if (issue.severity == IssueSeverity::MAJOR) {
                priority_val["name"] = "Major";
            } else {
                priority_val["name"] = "Minor";
            }
            external_data["priority"] = Json::writeString(writer, priority_val);

            if (!pImpl->config.custom_field_mappings.empty()) {
                if (pImpl->config.custom_field_mappings.count("dal_level")) {
                    external_data[pImpl->config.custom_field_mappings["dal_level"]] = dalToString(issue.dal_impact);
                }
                if (pImpl->config.custom_field_mappings.count("certification_status")) {
                    external_data[pImpl->config.custom_field_mappings["certification_status"]] =
                        issue.affects_certification_artifacts ? "Affects Certification" : "No Impact";
                }
            }
            break;
        }

        case ExternalSystemType::GITHUB_ISSUES: {
            external_data["title"] = issue.title;
            external_data["body"] = issue.description + "\n\n**Severity:** " + severity_str +
                                   "\n**Category:** " + category_str +
                                   "\n**Component:** " + issue.component;

            std::vector<std::string> labels;
            if (issue.severity == IssueSeverity::CATASTROPHIC) labels.push_back("catastrophic");
            if (issue.severity == IssueSeverity::HAZARDOUS) labels.push_back("hazardous");
            if (issue.affects_certification_artifacts) labels.push_back("certification-blocker");
            labels.push_back(category_str);

            Json::Value labels_array(Json::arrayValue);
            for (const auto& label : labels) {
                labels_array.append(label);
            }
            Json::StreamWriterBuilder writer;
            external_data["labels"] = Json::writeString(writer, labels_array);
            break;
        }

        default:
            break;
    }

    return external_data;
}

Issue ExternalDefectTrackingIntegration::transformFromExternalFormat(const std::map<std::string, std::string>& external_data) {
    Issue issue;

    if (pImpl->config.system_type == ExternalSystemType::JIRA) {
        auto key_it = external_data.find("key");
        if (key_it != external_data.end()) {
            issue.issue_id = key_it->second;
        }

        auto summary_it = external_data.find("summary");
        if (summary_it != external_data.end()) {
            issue.title = summary_it->second;
        }

        auto desc_it = external_data.find("description");
        if (desc_it != external_data.end()) {
            issue.description = desc_it->second;
        }

        auto status_it = external_data.find("status");
        if (status_it != external_data.end()) {
            issue.status = stringToIssueStatus(status_it->second);
        }

        auto priority_it = external_data.find("priority");
        if (priority_it != external_data.end()) {
            issue.severity = mapExternalSeverity(priority_it->second);
        }

        auto type_it = external_data.find("issuetype");
        if (type_it != external_data.end()) {
            issue.category = stringToIssueCategory(type_it->second);
        }
    } else if (pImpl->config.system_type == ExternalSystemType::GITHUB_ISSUES) {
        auto number_it = external_data.find("number");
        if (number_it != external_data.end()) {
            issue.issue_id = "GH-" + number_it->second;
        }

        auto title_it = external_data.find("title");
        if (title_it != external_data.end()) {
            issue.title = title_it->second;
        }

        auto body_it = external_data.find("body");
        if (body_it != external_data.end()) {
            issue.description = body_it->second;
        }

        auto state_it = external_data.find("state");
        if (state_it != external_data.end()) {
            if (state_it->second == "open") {
                issue.status = IssueStatus::OPEN;
            } else {
                issue.status = IssueStatus::CLOSED;
            }
        }

        auto labels_it = external_data.find("labels");
        if (labels_it != external_data.end()) {
            issue.severity = mapExternalSeverity(labels_it->second);
        }

        issue.category = ap::certification::IssueCategory::SOFTWARE_DEFECT;
    }

    return issue;
}

IssueSeverity ExternalDefectTrackingIntegration::mapExternalSeverity(const std::string& external_severity) const {
    std::string severity_lower = external_severity;
    std::transform(severity_lower.begin(), severity_lower.end(), severity_lower.begin(), ::tolower);

    if (pImpl->config.system_type == ExternalSystemType::JIRA) {
        if (severity_lower == "critical" || severity_lower == "blocker") {
            return IssueSeverity::CATASTROPHIC;
        } else if (severity_lower == "major" || severity_lower == "high") {
            return IssueSeverity::HAZARDOUS;
        } else if (severity_lower == "minor" || severity_lower == "medium") {
            return IssueSeverity::MAJOR;
        } else if (severity_lower == "trivial" || severity_lower == "low") {
            return IssueSeverity::MINOR;
        }
    } else if (pImpl->config.system_type == ExternalSystemType::GITHUB_ISSUES) {
        if (severity_lower.find("catastrophic") != std::string::npos) {
            return IssueSeverity::CATASTROPHIC;
        } else if (severity_lower.find("hazardous") != std::string::npos ||
                   severity_lower.find("critical") != std::string::npos) {
            return IssueSeverity::HAZARDOUS;
        } else if (severity_lower.find("major") != std::string::npos) {
            return IssueSeverity::MAJOR;
        } else if (severity_lower.find("minor") != std::string::npos) {
            return IssueSeverity::MINOR;
        }
    }

    return IssueSeverity::MINOR;
}

void ExternalDefectTrackingIntegration::startSyncThread() {
    if (pImpl->sync_running) return;

    pImpl->sync_running = true;
    pImpl->sync_stop_requested = false;

    pImpl->sync_thread = std::thread([this]() {
        while (!pImpl->sync_stop_requested) {
            {
                std::unique_lock<std::mutex> lock(pImpl->sync_mutex);
                pImpl->sync_cv.wait_for(lock, pImpl->config.sync_interval,
                                       [this]() { return pImpl->sync_stop_requested; });
            }

            if (!pImpl->sync_stop_requested) {
                synchronizeIssues();
            }
        }
    });
}

void ExternalDefectTrackingIntegration::stopSyncThread() {
    if (!pImpl->sync_running) return;

    {
        std::lock_guard<std::mutex> lock(pImpl->sync_mutex);
        pImpl->sync_stop_requested = true;
    }

    pImpl->sync_cv.notify_all();

    if (pImpl->sync_thread.joinable()) {
        pImpl->sync_thread.join();
    }

    pImpl->sync_running = false;
}

std::pair<bool, std::vector<std::string>> ExternalDefectTrackingIntegration::validateConfiguration() const {
    std::vector<std::string> errors;

    if (pImpl->config.base_url.empty()) {
        errors.push_back("Base URL is required");
    }

    if (pImpl->config.api_token.empty()) {
        errors.push_back("API token is required");
    }

    if (pImpl->config.project_key.empty()) {
        errors.push_back("Project key is required");
    }

    if (pImpl->config.sync_interval.count() < 60) {
        errors.push_back("Sync interval must be at least 60 seconds");
    }

    return {errors.empty(), errors};
}

SyncStatus ExternalDefectTrackingIntegration::getSyncStatus() const {
    std::lock_guard<std::mutex> lock(pImpl->sync_mutex);
    return pImpl->status;
}

void ExternalDefectTrackingIntegration::setSyncCallback(std::function<void(const std::string&)> callback) {
    pImpl->sync_callback = callback;
}

void ExternalDefectTrackingIntegration::setAutoSyncEnabled(bool enabled) {
    if (enabled && !pImpl->sync_running) {
        startSyncThread();
    } else if (!enabled && pImpl->sync_running) {
        stopSyncThread();
    }
}

std::optional<ExternalIssueMapping> ExternalDefectTrackingIntegration::getIssueMapping(const std::string& internal_id) const {
    auto it = pImpl->issue_mappings.find(internal_id);
    if (it != pImpl->issue_mappings.end()) {
        return it->second;
    }
    return std::nullopt;
}

bool ExternalDefectTrackingIntegration::exportCertificationEvidence(const std::string& output_dir) {
    return generateSyncReport(output_dir + "/sync_report.txt");
}

bool ExternalDefectTrackingIntegration::validateIssueForCertification(const Issue& issue) {
    if (issue.severity == IssueSeverity::CATASTROPHIC || issue.severity == IssueSeverity::HAZARDOUS) {
        return issue.status == IssueStatus::CLOSED || issue.status == IssueStatus::VERIFIED;
    }
    return true;
}

std::vector<std::string> ExternalDefectTrackingIntegration::identifyCertificationGaps() {
    std::vector<std::string> gaps;
    auto blocking = getCertificationBlockingIssues();
    for (const auto& issue : blocking) {
        gaps.push_back(issue.issue_id + ": " + issue.title);
    }
    return gaps;
}

JiraIntegration::JiraIntegration() : ExternalDefectTrackingIntegration() {
}

bool JiraIntegration::configureJira(const std::string& jira_url,
                                   const std::string& api_token,
                                   const std::string& project_key) {
    SyncConfiguration config;
    config.system_type = ExternalSystemType::JIRA;
    config.base_url = jira_url;
    config.api_token = "Basic " + api_token;
    config.project_key = project_key;

    return configure(config);
}

void JiraIntegration::setCustomFieldMappings(const std::map<std::string, std::string>& mappings) {
    for (const auto& [key, value] : mappings) {
        pImpl->config.custom_field_mappings[key] = value;
    }
}

std::string JiraIntegration::createCertificationJQL() const {
    return "project = " + pImpl->config.project_key +
           " AND (priority = Critical OR priority = Blocker OR " +
           "labels in (catastrophic, hazardous, certification-blocker)) " +
           "AND status not in (Closed, Resolved, Verified)";
}

GithubIssuesIntegration::GithubIssuesIntegration() : ExternalDefectTrackingIntegration() {
}

bool GithubIssuesIntegration::configureGithub(const std::string& repo_owner,
                                             const std::string& repo_name,
                                             const std::string& access_token) {
    SyncConfiguration config;
    config.system_type = ExternalSystemType::GITHUB_ISSUES;
    config.base_url = "https://api.github.com";
    config.api_token = access_token;
    config.project_key = repo_owner + "/" + repo_name;

    return configure(config);
}

void GithubIssuesIntegration::setCertificationLabels(const std::map<std::string, std::string>& labels) {
    pImpl->config.certification_blocking_labels.clear();
    for (const auto& [key, value] : labels) {
        pImpl->config.certification_blocking_labels.push_back(value);
    }
}

} // namespace certification
} // namespace autopilot
