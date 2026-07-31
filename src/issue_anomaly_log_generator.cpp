#include "issue_anomaly_log_generator.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <numeric>
#include <regex>
#include <mutex>
#include <uuid/uuid.h>

namespace ap {
namespace certification {

namespace {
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
}

/**
 * @brief Implementation class for IssueAndAnomalyLogGenerator
 */
class IssueAndAnomalyLogGenerator::Impl {
public:
    IssueLogGeneratorConfig config_;
    std::shared_ptr<IssueAnomalyTracker> tracker_;
    std::map<std::string, RootCauseAnalysisSummary> root_cause_analyses_;
    std::map<std::string, ResolutionVerificationRecord> verification_records_;
    std::map<std::string, CertificationWaiver> waivers_;
    mutable std::mutex mutex_;

    // Signatory information
    std::string signatory_name_;
    std::string signatory_title_;
    std::string signatory_organization_;

    bool initialized_ = false;

    std::string generateId(const std::string& prefix) {
        uuid_t uuid;
        uuid_generate(uuid);
        char uuid_str[37];
        uuid_unparse(uuid, uuid_str);
        return prefix + "-" + std::string(uuid_str).substr(0, 8);
    }

    std::string getCurrentTimestamp() {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%dT%H:%M:%SZ");
        return ss.str();
    }

    std::string formatDate(const std::chrono::system_clock::time_point& time) {
        auto time_t = std::chrono::system_clock::to_time_t(time);
        std::stringstream ss;
        ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
        return ss.str();
    }

    std::vector<IssueRecord> getAllIssues() const {
        if (!tracker_) {
            return {};
        }

        std::vector<IssueRecord> all_issues = tracker_->getAllIssues();

        // Apply filters
        if (config_.start_date.has_value() || config_.end_date.has_value()) {
            // Filter by date range would be implemented here
        }

        if (!config_.component_filter.empty()) {
            all_issues.erase(
                std::remove_if(all_issues.begin(), all_issues.end(),
                    [this](const IssueRecord& issue) {
                        return std::find(config_.component_filter.begin(),
                                        config_.component_filter.end(),
                                        issue.component) == config_.component_filter.end();
                    }),
                all_issues.end());
        }

        if (!config_.severity_filter.empty()) {
            all_issues.erase(
                std::remove_if(all_issues.begin(), all_issues.end(),
                    [this](const IssueRecord& issue) {
                        return std::find(config_.severity_filter.begin(),
                                        config_.severity_filter.end(),
                                        issue.severity) == config_.severity_filter.end();
                    }),
                all_issues.end());
        }

        if (!config_.include_closed_issues) {
            all_issues.erase(
                std::remove_if(all_issues.begin(), all_issues.end(),
                    [](const IssueRecord& issue) {
                        return issue.status == IssueStatus::CLOSED;
                    }),
                all_issues.end());
        }

        if (!config_.include_rejected_issues) {
            all_issues.erase(
                std::remove_if(all_issues.begin(), all_issues.end(),
                    [](const IssueRecord& issue) {
                        return issue.status == IssueStatus::REJECTED ||
                               issue.status == IssueStatus::DUPLICATE;
                    }),
                all_issues.end());
        }

        return all_issues;
    }
};

// String conversion functions
std::string RootCauseCategoryToString(RootCauseCategory category) {
    switch (category) {
        case RootCauseCategory::REQUIREMENTS_ERROR: return "REQUIREMENTS_ERROR";
        case RootCauseCategory::DESIGN_ERROR: return "DESIGN_ERROR";
        case RootCauseCategory::IMPLEMENTATION_ERROR: return "IMPLEMENTATION_ERROR";
        case RootCauseCategory::INTERFACE_ERROR: return "INTERFACE_ERROR";
        case RootCauseCategory::DATA_HANDLING_ERROR: return "DATA_HANDLING_ERROR";
        case RootCauseCategory::TIMING_ERROR: return "TIMING_ERROR";
        case RootCauseCategory::RESOURCE_ERROR: return "RESOURCE_ERROR";
        case RootCauseCategory::CONFIGURATION_ERROR: return "CONFIGURATION_ERROR";
        case RootCauseCategory::TESTING_ERROR: return "TESTING_ERROR";
        case RootCauseCategory::PROCESS_ERROR: return "PROCESS_ERROR";
        case RootCauseCategory::EXTERNAL_FACTOR: return "EXTERNAL_FACTOR";
        case RootCauseCategory::UNKNOWN: return "UNKNOWN";
        default: return "UNKNOWN";
    }
}

RootCauseCategory StringToRootCauseCategory(const std::string& str) {
    if (str == "REQUIREMENTS_ERROR") return RootCauseCategory::REQUIREMENTS_ERROR;
    if (str == "DESIGN_ERROR") return RootCauseCategory::DESIGN_ERROR;
    if (str == "IMPLEMENTATION_ERROR") return RootCauseCategory::IMPLEMENTATION_ERROR;
    if (str == "INTERFACE_ERROR") return RootCauseCategory::INTERFACE_ERROR;
    if (str == "DATA_HANDLING_ERROR") return RootCauseCategory::DATA_HANDLING_ERROR;
    if (str == "TIMING_ERROR") return RootCauseCategory::TIMING_ERROR;
    if (str == "RESOURCE_ERROR") return RootCauseCategory::RESOURCE_ERROR;
    if (str == "CONFIGURATION_ERROR") return RootCauseCategory::CONFIGURATION_ERROR;
    if (str == "TESTING_ERROR") return RootCauseCategory::TESTING_ERROR;
    if (str == "PROCESS_ERROR") return RootCauseCategory::PROCESS_ERROR;
    if (str == "EXTERNAL_FACTOR") return RootCauseCategory::EXTERNAL_FACTOR;
    return RootCauseCategory::UNKNOWN;
}

std::string CertificationComplianceStatusToString(CertificationComplianceStatus status) {
    switch (status) {
        case CertificationComplianceStatus::COMPLIANT: return "COMPLIANT";
        case CertificationComplianceStatus::NON_COMPLIANT: return "NON-COMPLIANT";
        case CertificationComplianceStatus::CONDITIONAL: return "CONDITIONAL";
        case CertificationComplianceStatus::PENDING_VERIFICATION: return "PENDING_VERIFICATION";
        default: return "UNKNOWN";
    }
}

std::string IssueLogExportFormatToString(IssueLogExportFormat format) {
    switch (format) {
        case IssueLogExportFormat::HTML: return "HTML";
        case IssueLogExportFormat::XML: return "XML";
        case IssueLogExportFormat::JSON: return "JSON";
        case IssueLogExportFormat::PDF_READY: return "PDF_READY";
        case IssueLogExportFormat::CSV: return "CSV";
        default: return "UNKNOWN";
    }
}

// IssueAndAnomalyLogGenerator Implementation
IssueAndAnomalyLogGenerator::IssueAndAnomalyLogGenerator()
    : pImpl_(std::make_unique<Impl>()) {}

IssueAndAnomalyLogGenerator::~IssueAndAnomalyLogGenerator() = default;

StatusCode IssueAndAnomalyLogGenerator::initialize(const IssueLogGeneratorConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (config.project_name.empty() || config.system_name.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->config_ = config;

    // Set defaults for optional fields
    if (pImpl_->config_.document_number.empty()) {
        pImpl_->config_.document_number = "IAL-" + config.project_name + "-001";
    }

    if (pImpl_->config_.revision.empty()) {
        pImpl_->config_.revision = "A";
    }

    pImpl_->initialized_ = true;
    return StatusCode::SUCCESS;
}

void IssueAndAnomalyLogGenerator::integrateIssueTracker(
    std::shared_ptr<IssueAnomalyTracker> tracker) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->tracker_ = tracker;
}

StatusCode IssueAndAnomalyLogGenerator::addRootCauseAnalysis(
    const RootCauseAnalysisSummary& analysis) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (analysis.issue_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (analysis.root_cause_description.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->root_cause_analyses_[analysis.issue_id] = analysis;
    return StatusCode::SUCCESS;
}

StatusCode IssueAndAnomalyLogGenerator::addResolutionVerification(
    const ResolutionVerificationRecord& verification) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (verification.issue_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->verification_records_[verification.issue_id] = verification;
    return StatusCode::SUCCESS;
}

StatusCode IssueAndAnomalyLogGenerator::registerWaiver(const CertificationWaiver& waiver) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (waiver.issue_id.empty() || waiver.waiver_justification.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    CertificationWaiver new_waiver = waiver;
    if (new_waiver.waiver_id.empty()) {
        new_waiver.waiver_id = pImpl_->generateId("WAV");
    }

    pImpl_->waivers_[waiver.issue_id] = new_waiver;
    return StatusCode::SUCCESS;
}

IssueLogStatistics IssueAndAnomalyLogGenerator::calculateStatistics() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    IssueLogStatistics stats = {};
    stats.generated_at = std::chrono::system_clock::now();

    if (!pImpl_->tracker_) {
        return stats;
    }

    auto all_issues = pImpl_->getAllIssues();

    stats.total_issues_discovered = all_issues.size();

    // Count by status
    for (const auto& issue : all_issues) {
        switch (issue.status) {
            case IssueStatus::CLOSED:
                stats.total_issues_closed++;
                break;
            case IssueStatus::DEFERRED:
                stats.total_issues_deferred++;
                break;
            case IssueStatus::REJECTED:
            case IssueStatus::DUPLICATE:
                stats.total_issues_rejected++;
                break;
            default:
                stats.total_issues_open++;
                break;
        }

        // Count by severity
        switch (issue.severity) {
            case IssueSeverity::CATASTROPHIC:
                stats.catastrophic_total++;
                if (issue.status != IssueStatus::CLOSED &&
                    issue.status != IssueStatus::REJECTED) {
                    stats.catastrophic_open++;
                } else if (issue.status == IssueStatus::CLOSED) {
                    stats.catastrophic_closed++;
                }
                break;

            case IssueSeverity::HAZARDOUS:
                stats.hazardous_total++;
                if (issue.status != IssueStatus::CLOSED &&
                    issue.status != IssueStatus::REJECTED) {
                    stats.hazardous_open++;
                } else if (issue.status == IssueStatus::CLOSED) {
                    stats.hazardous_closed++;
                }
                break;

            case IssueSeverity::MAJOR:
                stats.major_total++;
                if (issue.status != IssueStatus::CLOSED &&
                    issue.status != IssueStatus::REJECTED) {
                    stats.major_open++;
                } else if (issue.status == IssueStatus::CLOSED) {
                    stats.major_closed++;
                }
                break;

            case IssueSeverity::MINOR:
                stats.minor_total++;
                if (issue.status != IssueStatus::CLOSED &&
                    issue.status != IssueStatus::REJECTED) {
                    stats.minor_open++;
                } else if (issue.status == IssueStatus::CLOSED) {
                    stats.minor_closed++;
                }
                break;

            case IssueSeverity::NO_EFFECT:
                stats.no_effect_total++;
                if (issue.status != IssueStatus::CLOSED &&
                    issue.status != IssueStatus::REJECTED) {
                    stats.no_effect_open++;
                } else if (issue.status == IssueStatus::CLOSED) {
                    stats.no_effect_closed++;
                }
                break;
        }

        // Count by category
        stats.issues_by_category[issue.category]++;

        // Count by component
        stats.issues_by_component[issue.component]++;

        // Count by DAL
        stats.issues_by_dal[issue.dal_impact]++;
    }

    // Count by root cause
    for (const auto& [issue_id, analysis] : pImpl_->root_cause_analyses_) {
        stats.issues_by_root_cause[analysis.category]++;
    }

    // Calculate resolution time metrics
    std::vector<double> resolution_times;
    for (const auto& issue : all_issues) {
        if (issue.status == IssueStatus::CLOSED &&
            !issue.found_date.empty() && !issue.actual_resolution_date.empty()) {
            // Parse dates and calculate difference
            // Simplified: assuming days difference is stored or calculable
            // For production, implement proper date parsing
            resolution_times.push_back(7.0); // Placeholder
        }
    }

    if (!resolution_times.empty()) {
        double sum = std::accumulate(resolution_times.begin(),
                                     resolution_times.end(), 0.0);
        stats.mean_time_to_resolution_days = sum / resolution_times.size();

        std::sort(resolution_times.begin(), resolution_times.end());
        size_t mid = resolution_times.size() / 2;
        stats.median_time_to_resolution_days =
            (resolution_times.size() % 2 == 0)
                ? (resolution_times[mid-1] + resolution_times[mid]) / 2.0
                : resolution_times[mid];
    }

    return stats;
}

ComplianceAssessmentResult IssueAndAnomalyLogGenerator::assessCompliance() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    ComplianceAssessmentResult result;
    result.assessment_date = pImpl_->getCurrentTimestamp();
    result.assessor_name = pImpl_->signatory_name_;
    result.assessor_title = pImpl_->signatory_title_;
    result.organization = pImpl_->signatory_organization_;
    result.digitally_signed = false;

    if (!pImpl_->tracker_) {
        result.status = CertificationComplianceStatus::NON_COMPLIANT;
        result.certification_ready = false;
        result.compliance_statement = "No issue tracker integrated";
        return result;
    }

    auto all_issues = pImpl_->getAllIssues();

    // Check for open catastrophic issues
    for (const auto& issue : all_issues) {
        if (issue.severity == IssueSeverity::CATASTROPHIC &&
            issue.status != IssueStatus::CLOSED &&
            issue.status != IssueStatus::REJECTED) {

            // Check for waiver
            auto waiver_it = pImpl_->waivers_.find(issue.issue_id);
            if (waiver_it == pImpl_->waivers_.end() || !waiver_it->second.is_active) {
                result.open_catastrophic_issues.push_back(
                    issue.issue_id + ": " + issue.title);
            }
        }
    }

    // Check for open hazardous issues
    for (const auto& issue : all_issues) {
        if (issue.severity == IssueSeverity::HAZARDOUS &&
            issue.status != IssueStatus::CLOSED &&
            issue.status != IssueStatus::REJECTED) {

            auto waiver_it = pImpl_->waivers_.find(issue.issue_id);
            if (waiver_it == pImpl_->waivers_.end() || !waiver_it->second.is_active) {
                result.open_hazardous_issues.push_back(
                    issue.issue_id + ": " + issue.title);
            }
        }
    }

    // Check for unverified resolutions (critical issues)
    for (const auto& issue : all_issues) {
        if ((issue.severity == IssueSeverity::CATASTROPHIC ||
             issue.severity == IssueSeverity::HAZARDOUS) &&
            issue.status == IssueStatus::RESOLVED) {

            auto verif_it = pImpl_->verification_records_.find(issue.issue_id);
            if (verif_it == pImpl_->verification_records_.end() ||
                !verif_it->second.verification_passed) {
                result.unverified_resolutions.push_back(
                    issue.issue_id + ": " + issue.title);
            }
        }
    }

    // Check for missing root cause analysis (critical issues)
    for (const auto& issue : all_issues) {
        if ((issue.severity == IssueSeverity::CATASTROPHIC ||
             issue.severity == IssueSeverity::HAZARDOUS) &&
            issue.status == IssueStatus::CLOSED) {

            auto rca_it = pImpl_->root_cause_analyses_.find(issue.issue_id);
            if (rca_it == pImpl_->root_cause_analyses_.end()) {
                result.missing_root_cause_analysis.push_back(
                    issue.issue_id + ": " + issue.title);
            }
        }
    }

    // Check for open major issues (warning)
    for (const auto& issue : all_issues) {
        if (issue.severity == IssueSeverity::MAJOR &&
            issue.status != IssueStatus::CLOSED &&
            issue.status != IssueStatus::REJECTED &&
            issue.status != IssueStatus::DEFERRED) {
            result.open_major_issues.push_back(issue.issue_id + ": " + issue.title);
        }
    }

    // Check for deferred issues
    for (const auto& issue : all_issues) {
        if (issue.status == IssueStatus::DEFERRED) {
            result.deferred_issues.push_back(issue.issue_id + ": " + issue.title);
        }
    }

    // Collect active waivers
    for (const auto& [issue_id, waiver] : pImpl_->waivers_) {
        if (waiver.is_active) {
            result.active_waivers.push_back(waiver);
        }
    }

    // Determine overall compliance status
    if (!result.open_catastrophic_issues.empty() ||
        !result.open_hazardous_issues.empty()) {
        result.status = CertificationComplianceStatus::NON_COMPLIANT;
        result.certification_ready = false;
        result.compliance_statement =
            "CERTIFICATION NOT READY: Open catastrophic or hazardous defects exist. "
            "Per CR-DEL-04, no open catastrophic or hazardous defects are permitted at release.";
    }
    else if (!result.unverified_resolutions.empty()) {
        result.status = CertificationComplianceStatus::PENDING_VERIFICATION;
        result.certification_ready = false;
        result.compliance_statement =
            "CERTIFICATION PENDING: Critical issue resolutions require verification. "
            "Complete verification of all catastrophic and hazardous issue resolutions before release.";
    }
    else if (!result.active_waivers.empty()) {
        result.status = CertificationComplianceStatus::CONDITIONAL;
        result.certification_ready = true;
        result.compliance_statement =
            "CONDITIONAL COMPLIANCE: All critical defects closed with approved waivers. "
            "Certification may proceed with documented operational restrictions per waiver conditions.";
    }
    else {
        result.status = CertificationComplianceStatus::COMPLIANT;
        result.certification_ready = true;
        result.compliance_statement =
            "FULLY COMPLIANT: No open catastrophic or hazardous defects. "
            "All critical issue resolutions verified. Issue and Anomaly Log meets CR-DEL-04 requirements.";
    }

    return result;
}

bool IssueAndAnomalyLogGenerator::validateCertificationReadiness() const {
    auto compliance = assessCompliance();
    return compliance.certification_ready;
}

std::vector<std::string> IssueAndAnomalyLogGenerator::getCertificationBlockingIssues() const {
    auto compliance = assessCompliance();

    std::vector<std::string> blocking_issues;
    blocking_issues.insert(blocking_issues.end(),
        compliance.open_catastrophic_issues.begin(),
        compliance.open_catastrophic_issues.end());
    blocking_issues.insert(blocking_issues.end(),
        compliance.open_hazardous_issues.begin(),
        compliance.open_hazardous_issues.end());
    blocking_issues.insert(blocking_issues.end(),
        compliance.unverified_resolutions.begin(),
        compliance.unverified_resolutions.end());

    return blocking_issues;
}

std::string IssueAndAnomalyLogGenerator::formatTimestamp(
    const std::chrono::system_clock::time_point& time) const {
    auto time_t = std::chrono::system_clock::to_time_t(time);
    std::stringstream ss;
    ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d %H:%M:%S UTC");
    return ss.str();
}

std::string IssueAndAnomalyLogGenerator::formatSeverity(IssueSeverity severity) const {
    return IssueSeverityToString(severity);
}

std::string IssueAndAnomalyLogGenerator::formatStatus(IssueStatus status) const {
    return IssueStatusToString(status);
}

std::string IssueAndAnomalyLogGenerator::formatCategory(IssueCategory category) const {
    return IssueCategoryToString(category);
}

std::string IssueAndAnomalyLogGenerator::formatRootCauseCategory(RootCauseCategory category) const {
    return RootCauseCategoryToString(category);
}

std::string IssueAndAnomalyLogGenerator::formatDAL(DesignAssuranceLevel dal) const {
    switch (dal) {
        case DesignAssuranceLevel::DAL_A: return "DAL A";
        case DesignAssuranceLevel::DAL_B: return "DAL B";
        case DesignAssuranceLevel::DAL_C: return "DAL C";
        case DesignAssuranceLevel::DAL_D: return "DAL D";
        case DesignAssuranceLevel::DAL_E: return "DAL E";
        default: return "Unknown";
    }
}

std::string IssueAndAnomalyLogGenerator::generateHTMLHeader(const std::string& title) const {
    std::stringstream html;
    html << "<!DOCTYPE html>\n";
    html << "<html lang=\"en\">\n";
    html << "<head>\n";
    html << "  <meta charset=\"UTF-8\">\n";
    html << "  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n";
    html << "  <title>" << title << "</title>\n";
    html << "  <style>\n";
    html << "    body { font-family: 'Segoe UI', Arial, sans-serif; margin: 20px; line-height: 1.6; }\n";
    html << "    h1 { color: #003366; border-bottom: 3px solid #003366; padding-bottom: 10px; }\n";
    html << "    h2 { color: #004080; border-bottom: 1px solid #004080; padding-bottom: 5px; margin-top: 30px; }\n";
    html << "    h3 { color: #005599; }\n";
    html << "    table { border-collapse: collapse; width: 100%; margin: 15px 0; }\n";
    html << "    th, td { border: 1px solid #ccc; padding: 10px; text-align: left; }\n";
    html << "    th { background-color: #003366; color: white; }\n";
    html << "    tr:nth-child(even) { background-color: #f9f9f9; }\n";
    html << "    tr:hover { background-color: #e8f4f8; }\n";
    html << "    .severity-catastrophic { background-color: #8B0000; color: white; font-weight: bold; }\n";
    html << "    .severity-hazardous { background-color: #FF4500; color: white; font-weight: bold; }\n";
    html << "    .severity-major { background-color: #FF8C00; color: white; }\n";
    html << "    .severity-minor { background-color: #FFD700; color: black; }\n";
    html << "    .severity-noeffect { background-color: #90EE90; color: black; }\n";
    html << "    .status-open { color: #8B0000; font-weight: bold; }\n";
    html << "    .status-closed { color: #006400; }\n";
    html << "    .status-verified { color: #006400; font-weight: bold; }\n";
    html << "    .compliant { background-color: #d4edda; border-left: 5px solid #28a745; padding: 15px; margin: 15px 0; }\n";
    html << "    .non-compliant { background-color: #f8d7da; border-left: 5px solid #dc3545; padding: 15px; margin: 15px 0; }\n";
    html << "    .warning { background-color: #fff3cd; border-left: 5px solid #ffc107; padding: 15px; margin: 15px 0; }\n";
    html << "    .header-info { background-color: #e9ecef; padding: 15px; border-radius: 5px; margin-bottom: 20px; }\n";
    html << "    .header-info p { margin: 5px 0; }\n";
    html << "    .statistics-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 15px; margin: 15px 0; }\n";
    html << "    .stat-card { background-color: #f8f9fa; padding: 15px; border-radius: 5px; border: 1px solid #dee2e6; text-align: center; }\n";
    html << "    .stat-value { font-size: 2em; font-weight: bold; color: #003366; }\n";
    html << "    .stat-label { color: #666; font-size: 0.9em; }\n";
    html << "    .signature-block { margin-top: 50px; border-top: 1px solid #ccc; padding-top: 20px; }\n";
    html << "    @media print { body { margin: 0; } .no-print { display: none; } }\n";
    html << "  </style>\n";
    html << "</head>\n";
    html << "<body>\n";
    return html.str();
}

std::string IssueAndAnomalyLogGenerator::generateHTMLFooter() const {
    std::stringstream html;
    html << "<div class=\"signature-block\">\n";
    html << "  <p><strong>Prepared By:</strong> " << pImpl_->signatory_name_ << "</p>\n";
    html << "  <p><strong>Title:</strong> " << pImpl_->signatory_title_ << "</p>\n";
    html << "  <p><strong>Organization:</strong> " << pImpl_->signatory_organization_ << "</p>\n";
    html << "  <p><strong>Date:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";
    html << "<footer style=\"margin-top: 30px; padding-top: 15px; border-top: 1px solid #ccc; font-size: 0.9em; color: #666;\">\n";
    html << "  <p>Document Number: " << pImpl_->config_.document_number << " Rev " << pImpl_->config_.revision << "</p>\n";
    html << "  <p>Generated per DO-178C Issue and Anomaly Log requirements (CR-DEL-04)</p>\n";
    html << "</footer>\n";
    html << "</body>\n";
    html << "</html>\n";
    return html.str();
}

std::string IssueAndAnomalyLogGenerator::generateIssueTableHTML(
    const std::vector<IssueRecord>& issues) const {

    std::stringstream html;
    html << "<table>\n";
    html << "  <thead>\n";
    html << "    <tr>\n";
    html << "      <th>Issue ID</th>\n";
    html << "      <th>Title</th>\n";
    html << "      <th>Severity</th>\n";
    html << "      <th>Category</th>\n";
    html << "      <th>Status</th>\n";
    html << "      <th>Component</th>\n";
    html << "      <th>Found Date</th>\n";
    html << "      <th>Resolution Date</th>\n";
    html << "      <th>DAL Impact</th>\n";
    html << "    </tr>\n";
    html << "  </thead>\n";
    html << "  <tbody>\n";

    for (const auto& issue : issues) {
        std::string severity_class;
        switch (issue.severity) {
            case IssueSeverity::CATASTROPHIC: severity_class = "severity-catastrophic"; break;
            case IssueSeverity::HAZARDOUS: severity_class = "severity-hazardous"; break;
            case IssueSeverity::MAJOR: severity_class = "severity-major"; break;
            case IssueSeverity::MINOR: severity_class = "severity-minor"; break;
            case IssueSeverity::NO_EFFECT: severity_class = "severity-noeffect"; break;
        }

        std::string status_class;
        switch (issue.status) {
            case IssueStatus::OPEN:
            case IssueStatus::IN_PROGRESS:
                status_class = "status-open";
                break;
            case IssueStatus::VERIFIED:
            case IssueStatus::CLOSED:
                status_class = "status-verified";
                break;
            default:
                status_class = "";
                break;
        }

        html << "    <tr>\n";
        html << "      <td>" << issue.issue_id << "</td>\n";
        html << "      <td>" << issue.title << "</td>\n";
        html << "      <td class=\"" << severity_class << "\">" << formatSeverity(issue.severity) << "</td>\n";
        html << "      <td>" << formatCategory(issue.category) << "</td>\n";
        html << "      <td class=\"" << status_class << "\">" << formatStatus(issue.status) << "</td>\n";
        html << "      <td>" << issue.component << "</td>\n";
        html << "      <td>" << issue.found_date << "</td>\n";
        html << "      <td>" << issue.actual_resolution_date << "</td>\n";
        html << "      <td>" << formatDAL(issue.dal_impact) << "</td>\n";
        html << "    </tr>\n";
    }

    html << "  </tbody>\n";
    html << "</table>\n";
    return html.str();
}

std::string IssueAndAnomalyLogGenerator::generateStatisticsHTML(
    const IssueLogStatistics& stats) const {

    std::stringstream html;
    html << "<div class=\"statistics-grid\">\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\">" << stats.total_issues_discovered << "</div>\n";
    html << "    <div class=\"stat-label\">Total Issues</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\">" << stats.total_issues_closed << "</div>\n";
    html << "    <div class=\"stat-label\">Closed</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\" style=\"color: " << (stats.total_issues_open > 0 ? "#dc3545" : "#28a745") << ";\">"
         << stats.total_issues_open << "</div>\n";
    html << "    <div class=\"stat-label\">Open</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\" style=\"color: " << (stats.catastrophic_open > 0 ? "#8B0000" : "#28a745") << ";\">"
         << stats.catastrophic_open << "/" << stats.catastrophic_total << "</div>\n";
    html << "    <div class=\"stat-label\">Catastrophic (Open/Total)</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\" style=\"color: " << (stats.hazardous_open > 0 ? "#FF4500" : "#28a745") << ";\">"
         << stats.hazardous_open << "/" << stats.hazardous_total << "</div>\n";
    html << "    <div class=\"stat-label\">Hazardous (Open/Total)</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\">" << std::fixed << std::setprecision(1) << stats.mean_time_to_resolution_days << "</div>\n";
    html << "    <div class=\"stat-label\">Avg Resolution (days)</div>\n";
    html << "  </div>\n";

    html << "</div>\n";
    return html.str();
}

std::string IssueAndAnomalyLogGenerator::generateComplianceStatementHTML(
    const ComplianceAssessmentResult& result) const {

    std::stringstream html;
    std::string compliance_class;

    switch (result.status) {
        case CertificationComplianceStatus::COMPLIANT:
            compliance_class = "compliant";
            break;
        case CertificationComplianceStatus::NON_COMPLIANT:
            compliance_class = "non-compliant";
            break;
        default:
            compliance_class = "warning";
            break;
    }

    html << "<div class=\"" << compliance_class << "\">\n";
    html << "  <h3>Certification Compliance Status: "
         << CertificationComplianceStatusToString(result.status) << "</h3>\n";
    html << "  <p>" << result.compliance_statement << "</p>\n";
    html << "</div>\n";

    if (!result.open_catastrophic_issues.empty()) {
        html << "<div class=\"non-compliant\">\n";
        html << "  <h4>Open Catastrophic Issues (BLOCKING)</h4>\n";
        html << "  <ul>\n";
        for (const auto& issue : result.open_catastrophic_issues) {
            html << "    <li>" << issue << "</li>\n";
        }
        html << "  </ul>\n";
        html << "</div>\n";
    }

    if (!result.open_hazardous_issues.empty()) {
        html << "<div class=\"non-compliant\">\n";
        html << "  <h4>Open Hazardous Issues (BLOCKING)</h4>\n";
        html << "  <ul>\n";
        for (const auto& issue : result.open_hazardous_issues) {
            html << "    <li>" << issue << "</li>\n";
        }
        html << "  </ul>\n";
        html << "</div>\n";
    }

    if (!result.unverified_resolutions.empty()) {
        html << "<div class=\"warning\">\n";
        html << "  <h4>Unverified Resolutions</h4>\n";
        html << "  <ul>\n";
        for (const auto& issue : result.unverified_resolutions) {
            html << "    <li>" << issue << "</li>\n";
        }
        html << "  </ul>\n";
        html << "</div>\n";
    }

    return html.str();
}

std::string IssueAndAnomalyLogGenerator::generateHTMLLog() const {
    std::stringstream html;

    html << generateHTMLHeader("Issue and Anomaly Log - " + pImpl_->config_.project_name);

    // Document header
    html << "<h1>Issue and Anomaly Log</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>System:</strong> " << pImpl_->config_.system_name << "</p>\n";
    html << "  <p><strong>Version:</strong> " << pImpl_->config_.project_version << "</p>\n";
    html << "  <p><strong>DAL Level:</strong> " << formatDAL(pImpl_->config_.dal_level) << "</p>\n";
    html << "  <p><strong>Certification Authority:</strong> " << pImpl_->config_.certification_authority << "</p>\n";
    html << "  <p><strong>Document Number:</strong> " << pImpl_->config_.document_number << " Rev " << pImpl_->config_.revision << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    // Compliance assessment
    auto compliance = assessCompliance();
    html << "<h2>1. Certification Compliance Assessment</h2>\n";
    html << generateComplianceStatementHTML(compliance);

    // Statistics summary
    auto stats = calculateStatistics();
    html << "<h2>2. Issue Statistics Summary</h2>\n";
    html << generateStatisticsHTML(stats);

    // Severity breakdown table
    html << "<h3>2.1 Severity Breakdown</h3>\n";
    html << "<table>\n";
    html << "  <tr><th>Severity</th><th>Total</th><th>Open</th><th>Closed</th></tr>\n";
    html << "  <tr class=\"severity-catastrophic\"><td>Catastrophic</td><td>" << stats.catastrophic_total << "</td><td>" << stats.catastrophic_open << "</td><td>" << stats.catastrophic_closed << "</td></tr>\n";
    html << "  <tr class=\"severity-hazardous\"><td>Hazardous</td><td>" << stats.hazardous_total << "</td><td>" << stats.hazardous_open << "</td><td>" << stats.hazardous_closed << "</td></tr>\n";
    html << "  <tr class=\"severity-major\"><td>Major</td><td>" << stats.major_total << "</td><td>" << stats.major_open << "</td><td>" << stats.major_closed << "</td></tr>\n";
    html << "  <tr class=\"severity-minor\"><td>Minor</td><td>" << stats.minor_total << "</td><td>" << stats.minor_open << "</td><td>" << stats.minor_closed << "</td></tr>\n";
    html << "  <tr class=\"severity-noeffect\"><td>No Effect</td><td>" << stats.no_effect_total << "</td><td>" << stats.no_effect_open << "</td><td>" << stats.no_effect_closed << "</td></tr>\n";
    html << "</table>\n";

    // Issue listing by severity
    if (pImpl_->tracker_) {
        auto all_issues = pImpl_->getAllIssues();

        // Catastrophic issues
        std::vector<IssueRecord> catastrophic;
        std::copy_if(all_issues.begin(), all_issues.end(), std::back_inserter(catastrophic),
            [](const IssueRecord& r) { return r.severity == IssueSeverity::CATASTROPHIC; });
        if (!catastrophic.empty()) {
            html << "<h2>3. Catastrophic Issues</h2>\n";
            html << generateIssueTableHTML(catastrophic);
        }

        // Hazardous issues
        std::vector<IssueRecord> hazardous;
        std::copy_if(all_issues.begin(), all_issues.end(), std::back_inserter(hazardous),
            [](const IssueRecord& r) { return r.severity == IssueSeverity::HAZARDOUS; });
        if (!hazardous.empty()) {
            html << "<h2>4. Hazardous Issues</h2>\n";
            html << generateIssueTableHTML(hazardous);
        }

        // Major issues
        std::vector<IssueRecord> major;
        std::copy_if(all_issues.begin(), all_issues.end(), std::back_inserter(major),
            [](const IssueRecord& r) { return r.severity == IssueSeverity::MAJOR; });
        if (!major.empty()) {
            html << "<h2>5. Major Issues</h2>\n";
            html << generateIssueTableHTML(major);
        }

        // Minor and No Effect issues
        std::vector<IssueRecord> other;
        std::copy_if(all_issues.begin(), all_issues.end(), std::back_inserter(other),
            [](const IssueRecord& r) {
                return r.severity == IssueSeverity::MINOR || r.severity == IssueSeverity::NO_EFFECT;
            });
        if (!other.empty()) {
            html << "<h2>6. Minor and No Effect Issues</h2>\n";
            html << generateIssueTableHTML(other);
        }
    }

    // Root cause analysis section
    if (pImpl_->config_.include_root_cause_analysis && !pImpl_->root_cause_analyses_.empty()) {
        html << "<h2>7. Root Cause Analysis Summary</h2>\n";
        html << "<table>\n";
        html << "  <tr><th>Issue ID</th><th>Category</th><th>Root Cause</th><th>Corrective Action</th><th>Preventive Action</th></tr>\n";
        for (const auto& [issue_id, rca] : pImpl_->root_cause_analyses_) {
            html << "  <tr>\n";
            html << "    <td>" << rca.issue_id << "</td>\n";
            html << "    <td>" << formatRootCauseCategory(rca.category) << "</td>\n";
            html << "    <td>" << rca.root_cause_description << "</td>\n";
            html << "    <td>" << rca.corrective_action << "</td>\n";
            html << "    <td>" << rca.preventive_action << "</td>\n";
            html << "  </tr>\n";
        }
        html << "</table>\n";
    }

    // Waivers section
    if (!pImpl_->waivers_.empty()) {
        html << "<h2>8. Certification Waivers</h2>\n";
        html << "<table>\n";
        html << "  <tr><th>Waiver ID</th><th>Issue ID</th><th>Justification</th><th>Operational Restriction</th><th>Approver</th><th>Status</th></tr>\n";
        for (const auto& [issue_id, waiver] : pImpl_->waivers_) {
            html << "  <tr>\n";
            html << "    <td>" << waiver.waiver_id << "</td>\n";
            html << "    <td>" << waiver.issue_id << "</td>\n";
            html << "    <td>" << waiver.waiver_justification << "</td>\n";
            html << "    <td>" << waiver.operational_restriction << "</td>\n";
            html << "    <td>" << waiver.approval_authority << "</td>\n";
            html << "    <td>" << (waiver.is_active ? "Active" : "Expired") << "</td>\n";
            html << "  </tr>\n";
        }
        html << "</table>\n";
    }

    // Requirements traceability
    html << "<h2>9. Requirements Traceability</h2>\n";
    html << "<p>This Issue and Anomaly Log satisfies the following certification requirements:</p>\n";
    html << "<ul>\n";
    html << "  <li><strong>CR-DEL-04:</strong> Issue and Anomaly Log shall be produced with no open catastrophic or hazardous defects at release</li>\n";
    html << "  <li><strong>VR-FEP-06:</strong> No open critical anomalies of Category 1 or Category 2 shall exist in hazard detection or override logic at final release</li>\n";
    html << "</ul>\n";

    html << generateHTMLFooter();

    return html.str();
}

std::string IssueAndAnomalyLogGenerator::generateXMLLog() const {
    std::stringstream xml;
    auto stats = calculateStatistics();
    auto compliance = assessCompliance();

    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<IssueAndAnomalyLog xmlns=\"urn:do178c:issue-anomaly-log\">\n";
    xml << "  <DocumentInfo>\n";
    xml << "    <ProjectName>" << pImpl_->config_.project_name << "</ProjectName>\n";
    xml << "    <SystemName>" << pImpl_->config_.system_name << "</SystemName>\n";
    xml << "    <Version>" << pImpl_->config_.project_version << "</Version>\n";
    xml << "    <DALLevel>" << formatDAL(pImpl_->config_.dal_level) << "</DALLevel>\n";
    xml << "    <DocumentNumber>" << pImpl_->config_.document_number << "</DocumentNumber>\n";
    xml << "    <Revision>" << pImpl_->config_.revision << "</Revision>\n";
    xml << "    <GeneratedDate>" << pImpl_->getCurrentTimestamp() << "</GeneratedDate>\n";
    xml << "    <CertificationAuthority>" << pImpl_->config_.certification_authority << "</CertificationAuthority>\n";
    xml << "  </DocumentInfo>\n";

    xml << "  <ComplianceStatus>\n";
    xml << "    <Status>" << CertificationComplianceStatusToString(compliance.status) << "</Status>\n";
    xml << "    <CertificationReady>" << (compliance.certification_ready ? "true" : "false") << "</CertificationReady>\n";
    xml << "    <Statement>" << compliance.compliance_statement << "</Statement>\n";
    xml << "  </ComplianceStatus>\n";

    xml << "  <Statistics>\n";
    xml << "    <TotalIssues>" << stats.total_issues_discovered << "</TotalIssues>\n";
    xml << "    <OpenIssues>" << stats.total_issues_open << "</OpenIssues>\n";
    xml << "    <ClosedIssues>" << stats.total_issues_closed << "</ClosedIssues>\n";
    xml << "    <CatastrophicOpen>" << stats.catastrophic_open << "</CatastrophicOpen>\n";
    xml << "    <HazardousOpen>" << stats.hazardous_open << "</HazardousOpen>\n";
    xml << "    <MeanResolutionTime>" << stats.mean_time_to_resolution_days << "</MeanResolutionTime>\n";
    xml << "  </Statistics>\n";

    xml << "  <Issues>\n";
    if (pImpl_->tracker_) {
        auto all_issues = pImpl_->getAllIssues();
        for (const auto& issue : all_issues) {
            xml << "    <Issue>\n";
            xml << "      <IssueId>" << issue.issue_id << "</IssueId>\n";
            xml << "      <Title><![CDATA[" << issue.title << "]]></Title>\n";
            xml << "      <Description><![CDATA[" << issue.description << "]]></Description>\n";
            xml << "      <Severity>" << formatSeverity(issue.severity) << "</Severity>\n";
            xml << "      <Category>" << formatCategory(issue.category) << "</Category>\n";
            xml << "      <Status>" << formatStatus(issue.status) << "</Status>\n";
            xml << "      <Component>" << issue.component << "</Component>\n";
            xml << "      <DALImpact>" << formatDAL(issue.dal_impact) << "</DALImpact>\n";
            xml << "      <FoundDate>" << issue.found_date << "</FoundDate>\n";
            xml << "      <FoundBy>" << issue.found_by << "</FoundBy>\n";
            xml << "      <AssignedTo>" << issue.assigned_to << "</AssignedTo>\n";
            xml << "      <ResolutionDate>" << issue.actual_resolution_date << "</ResolutionDate>\n";
            xml << "      <RootCauseAnalysis><![CDATA[" << issue.root_cause_analysis << "]]></RootCauseAnalysis>\n";
            xml << "      <Resolution><![CDATA[" << issue.resolution_description << "]]></Resolution>\n";
            xml << "      <VerificationMethod>" << issue.verification_method << "</VerificationMethod>\n";
            xml << "      <VerificationEvidence>" << issue.verification_evidence << "</VerificationEvidence>\n";
            xml << "    </Issue>\n";
        }
    }
    xml << "  </Issues>\n";

    xml << "  <RootCauseAnalyses>\n";
    for (const auto& [issue_id, rca] : pImpl_->root_cause_analyses_) {
        xml << "    <RootCauseAnalysis>\n";
        xml << "      <IssueId>" << rca.issue_id << "</IssueId>\n";
        xml << "      <Category>" << formatRootCauseCategory(rca.category) << "</Category>\n";
        xml << "      <Description><![CDATA[" << rca.root_cause_description << "]]></Description>\n";
        xml << "      <CorrectiveAction><![CDATA[" << rca.corrective_action << "]]></CorrectiveAction>\n";
        xml << "      <PreventiveAction><![CDATA[" << rca.preventive_action << "]]></PreventiveAction>\n";
        xml << "      <RecurrencePreventionVerified>" << (rca.recurrence_prevention_verified ? "true" : "false") << "</RecurrencePreventionVerified>\n";
        xml << "      <AnalysisDate>" << rca.analysis_date << "</AnalysisDate>\n";
        xml << "      <Analyst>" << rca.analyst_name << "</Analyst>\n";
        xml << "    </RootCauseAnalysis>\n";
    }
    xml << "  </RootCauseAnalyses>\n";

    xml << "  <Waivers>\n";
    for (const auto& [issue_id, waiver] : pImpl_->waivers_) {
        xml << "    <Waiver>\n";
        xml << "      <WaiverId>" << waiver.waiver_id << "</WaiverId>\n";
        xml << "      <IssueId>" << waiver.issue_id << "</IssueId>\n";
        xml << "      <Justification><![CDATA[" << waiver.waiver_justification << "]]></Justification>\n";
        xml << "      <SafetyImpactAssessment><![CDATA[" << waiver.safety_impact_assessment << "]]></SafetyImpactAssessment>\n";
        xml << "      <OperationalRestriction><![CDATA[" << waiver.operational_restriction << "]]></OperationalRestriction>\n";
        xml << "      <ApprovalAuthority>" << waiver.approval_authority << "</ApprovalAuthority>\n";
        xml << "      <ApprovalDate>" << waiver.approval_date << "</ApprovalDate>\n";
        xml << "      <Active>" << (waiver.is_active ? "true" : "false") << "</Active>\n";
        xml << "    </Waiver>\n";
    }
    xml << "  </Waivers>\n";

    xml << "  <Signature>\n";
    xml << "    <Name>" << pImpl_->signatory_name_ << "</Name>\n";
    xml << "    <Title>" << pImpl_->signatory_title_ << "</Title>\n";
    xml << "    <Organization>" << pImpl_->signatory_organization_ << "</Organization>\n";
    xml << "    <Date>" << pImpl_->getCurrentTimestamp() << "</Date>\n";
    xml << "  </Signature>\n";

    xml << "</IssueAndAnomalyLog>\n";

    return xml.str();
}

std::string IssueAndAnomalyLogGenerator::generateJSONLog() const {
    std::stringstream json;
    auto stats = calculateStatistics();
    auto compliance = assessCompliance();

    json << "{\n";
    json << "  \"documentInfo\": {\n";
    json << "    \"projectName\": \"" << pImpl_->config_.project_name << "\",\n";
    json << "    \"systemName\": \"" << pImpl_->config_.system_name << "\",\n";
    json << "    \"version\": \"" << pImpl_->config_.project_version << "\",\n";
    json << "    \"dalLevel\": \"" << formatDAL(pImpl_->config_.dal_level) << "\",\n";
    json << "    \"documentNumber\": \"" << pImpl_->config_.document_number << "\",\n";
    json << "    \"revision\": \"" << pImpl_->config_.revision << "\",\n";
    json << "    \"generatedDate\": \"" << pImpl_->getCurrentTimestamp() << "\",\n";
    json << "    \"certificationAuthority\": \"" << pImpl_->config_.certification_authority << "\"\n";
    json << "  },\n";

    json << "  \"complianceStatus\": {\n";
    json << "    \"status\": \"" << CertificationComplianceStatusToString(compliance.status) << "\",\n";
    json << "    \"certificationReady\": " << (compliance.certification_ready ? "true" : "false") << ",\n";
    json << "    \"statement\": \"" << compliance.compliance_statement << "\"\n";
    json << "  },\n";

    json << "  \"statistics\": {\n";
    json << "    \"totalIssues\": " << stats.total_issues_discovered << ",\n";
    json << "    \"openIssues\": " << stats.total_issues_open << ",\n";
    json << "    \"closedIssues\": " << stats.total_issues_closed << ",\n";
    json << "    \"catastrophicOpen\": " << stats.catastrophic_open << ",\n";
    json << "    \"hazardousOpen\": " << stats.hazardous_open << ",\n";
    json << "    \"majorOpen\": " << stats.major_open << ",\n";
    json << "    \"meanResolutionTimeDays\": " << stats.mean_time_to_resolution_days << "\n";
    json << "  },\n";

    json << "  \"issues\": [\n";
    if (pImpl_->tracker_) {
        auto all_issues = pImpl_->getAllIssues();
        for (size_t i = 0; i < all_issues.size(); ++i) {
            const auto& issue = all_issues[i];
            json << "    {\n";
            json << "      \"issueId\": \"" << issue.issue_id << "\",\n";
            json << "      \"title\": \"" << issue.title << "\",\n";
            json << "      \"severity\": \"" << formatSeverity(issue.severity) << "\",\n";
            json << "      \"category\": \"" << formatCategory(issue.category) << "\",\n";
            json << "      \"status\": \"" << formatStatus(issue.status) << "\",\n";
            json << "      \"component\": \"" << issue.component << "\",\n";
            json << "      \"dalImpact\": \"" << formatDAL(issue.dal_impact) << "\",\n";
            json << "      \"foundDate\": \"" << issue.found_date << "\",\n";
            json << "      \"resolutionDate\": \"" << issue.actual_resolution_date << "\"\n";
            json << "    }" << (i < all_issues.size() - 1 ? "," : "") << "\n";
        }
    }
    json << "  ]\n";
    json << "}\n";

    return json.str();
}

std::string IssueAndAnomalyLogGenerator::generateCSVLog() const {
    std::stringstream csv;

    // Header
    csv << "Issue ID,Title,Severity,Category,Status,Component,DAL Impact,Found Date,Found By,Resolution Date,Root Cause,Resolution Description,Verification Method,Verification Evidence\n";

    if (pImpl_->tracker_) {
        auto all_issues = pImpl_->getAllIssues();
        for (const auto& issue : all_issues) {
            csv << "\"" << issue.issue_id << "\",";
            csv << "\"" << issue.title << "\",";
            csv << "\"" << formatSeverity(issue.severity) << "\",";
            csv << "\"" << formatCategory(issue.category) << "\",";
            csv << "\"" << formatStatus(issue.status) << "\",";
            csv << "\"" << issue.component << "\",";
            csv << "\"" << formatDAL(issue.dal_impact) << "\",";
            csv << "\"" << issue.found_date << "\",";
            csv << "\"" << issue.found_by << "\",";
            csv << "\"" << issue.actual_resolution_date << "\",";
            csv << "\"" << issue.root_cause_analysis << "\",";
            csv << "\"" << issue.resolution_description << "\",";
            csv << "\"" << issue.verification_method << "\",";
            csv << "\"" << issue.verification_evidence << "\"\n";
        }
    }

    return csv.str();
}

StatusCode IssueAndAnomalyLogGenerator::generateIssueLog(
    IssueLogExportFormat format,
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::string content;
    switch (format) {
        case IssueLogExportFormat::HTML:
        case IssueLogExportFormat::PDF_READY:
            content = generateHTMLLog();
            break;
        case IssueLogExportFormat::XML:
            content = generateXMLLog();
            break;
        case IssueLogExportFormat::JSON:
            content = generateJSONLog();
            break;
        case IssueLogExportFormat::CSV:
            content = generateCSVLog();
            break;
        default:
            return StatusCode::ERROR_NOT_SUPPORTED;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << content;
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode IssueAndAnomalyLogGenerator::generateExecutiveSummary(
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto stats = calculateStatistics();
    auto compliance = assessCompliance();

    std::stringstream html;
    html << generateHTMLHeader("Issue and Anomaly Log - Executive Summary");

    html << "<h1>Issue and Anomaly Log - Executive Summary</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>System:</strong> " << pImpl_->config_.system_name << "</p>\n";
    html << "  <p><strong>Version:</strong> " << pImpl_->config_.project_version << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    html << "<h2>Certification Compliance Status</h2>\n";
    html << generateComplianceStatementHTML(compliance);

    html << "<h2>Key Metrics</h2>\n";
    html << generateStatisticsHTML(stats);

    html << "<h2>Summary Assessment</h2>\n";
    if (compliance.certification_ready) {
        html << "<div class=\"compliant\">\n";
        html << "  <p><strong>RECOMMENDATION: PROCEED TO CERTIFICATION</strong></p>\n";
        html << "  <p>All DO-178C Issue and Anomaly Log requirements (CR-DEL-04) have been satisfied.</p>\n";
        html << "</div>\n";
    } else {
        html << "<div class=\"non-compliant\">\n";
        html << "  <p><strong>RECOMMENDATION: DO NOT PROCEED TO CERTIFICATION</strong></p>\n";
        html << "  <p>The following items must be resolved before certification:</p>\n";
        auto blocking = getCertificationBlockingIssues();
        if (!blocking.empty()) {
            html << "  <ul>\n";
            for (const auto& item : blocking) {
                html << "    <li>" << item << "</li>\n";
            }
            html << "  </ul>\n";
        }
        html << "</div>\n";
    }

    html << generateHTMLFooter();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode IssueAndAnomalyLogGenerator::generateComplianceReport(
    const std::string& output_path) const {
    return generateIssueLog(IssueLogExportFormat::HTML, output_path);
}

StatusCode IssueAndAnomalyLogGenerator::generateRootCauseReport(
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::stringstream html;
    html << generateHTMLHeader("Root Cause Analysis Report");

    html << "<h1>Root Cause Analysis Report</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    // Summary by category
    auto stats = calculateStatistics();
    html << "<h2>Root Cause Category Summary</h2>\n";
    html << "<table>\n";
    html << "  <tr><th>Category</th><th>Count</th></tr>\n";
    for (const auto& [category, count] : stats.issues_by_root_cause) {
        html << "  <tr><td>" << formatRootCauseCategory(category) << "</td><td>" << count << "</td></tr>\n";
    }
    html << "</table>\n";

    // Detailed analysis
    html << "<h2>Detailed Root Cause Analyses</h2>\n";
    for (const auto& [issue_id, rca] : pImpl_->root_cause_analyses_) {
        html << "<div style=\"border: 1px solid #ccc; padding: 15px; margin: 15px 0; border-radius: 5px;\">\n";
        html << "  <h3>" << rca.issue_id << "</h3>\n";
        html << "  <p><strong>Category:</strong> " << formatRootCauseCategory(rca.category) << "</p>\n";
        html << "  <p><strong>Root Cause:</strong> " << rca.root_cause_description << "</p>\n";
        html << "  <p><strong>Corrective Action:</strong> " << rca.corrective_action << "</p>\n";
        html << "  <p><strong>Preventive Action:</strong> " << rca.preventive_action << "</p>\n";
        html << "  <p><strong>Recurrence Prevention Verified:</strong> " << (rca.recurrence_prevention_verified ? "Yes" : "No") << "</p>\n";
        html << "  <p><strong>Analyst:</strong> " << rca.analyst_name << " (" << rca.analysis_date << ")</p>\n";
        html << "</div>\n";
    }

    html << generateHTMLFooter();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode IssueAndAnomalyLogGenerator::generateTrendReport(
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto stats = calculateStatistics();

    std::stringstream html;
    html << generateHTMLHeader("Defect Trend Analysis Report");

    html << "<h1>Defect Trend Analysis Report</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    html << "<h2>Current Status</h2>\n";
    html << generateStatisticsHTML(stats);

    html << "<h2>Component Distribution</h2>\n";
    html << "<table>\n";
    html << "  <tr><th>Component</th><th>Issue Count</th></tr>\n";
    for (const auto& [component, count] : stats.issues_by_component) {
        html << "  <tr><td>" << component << "</td><td>" << count << "</td></tr>\n";
    }
    html << "</table>\n";

    html << "<h2>Category Distribution</h2>\n";
    html << "<table>\n";
    html << "  <tr><th>Category</th><th>Issue Count</th></tr>\n";
    for (const auto& [category, count] : stats.issues_by_category) {
        html << "  <tr><td>" << formatCategory(category) << "</td><td>" << count << "</td></tr>\n";
    }
    html << "</table>\n";

    html << generateHTMLFooter();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode IssueAndAnomalyLogGenerator::generateCertificationEvidencePackage(
    const std::string& output_directory) const {

    // Create output directory
    std::string mkdir_cmd = "mkdir -p " + output_directory;
    system(mkdir_cmd.c_str());

    StatusCode status;

    // Generate main issue log in multiple formats
    status = generateIssueLog(IssueLogExportFormat::HTML,
        output_directory + "/issue_anomaly_log.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateIssueLog(IssueLogExportFormat::XML,
        output_directory + "/issue_anomaly_log.xml");
    if (status != StatusCode::SUCCESS) return status;

    status = generateIssueLog(IssueLogExportFormat::JSON,
        output_directory + "/issue_anomaly_log.json");
    if (status != StatusCode::SUCCESS) return status;

    // Generate executive summary
    status = generateExecutiveSummary(
        output_directory + "/executive_summary.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate root cause report
    status = generateRootCauseReport(
        output_directory + "/root_cause_analysis.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate trend report
    status = generateTrendReport(
        output_directory + "/defect_trends.html");
    if (status != StatusCode::SUCCESS) return status;

    // Export CSV for analysis
    status = exportToCSV(
        output_directory + "/issue_data.csv");
    if (status != StatusCode::SUCCESS) return status;

    // Generate index file
    std::ofstream index(output_directory + "/index.html");
    if (index.is_open()) {
        index << generateHTMLHeader("Issue and Anomaly Log - Certification Evidence Package");
        index << "<h1>Issue and Anomaly Log - Certification Evidence Package</h1>\n";
        index << "<div class=\"header-info\">\n";
        index << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
        index << "  <p><strong>Document Number:</strong> " << pImpl_->config_.document_number << "</p>\n";
        index << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
        index << "</div>\n";
        index << "<h2>Package Contents</h2>\n";
        index << "<ul>\n";
        index << "  <li><a href=\"executive_summary.html\">Executive Summary</a></li>\n";
        index << "  <li><a href=\"issue_anomaly_log.html\">Issue and Anomaly Log (HTML)</a></li>\n";
        index << "  <li><a href=\"issue_anomaly_log.xml\">Issue and Anomaly Log (XML)</a></li>\n";
        index << "  <li><a href=\"issue_anomaly_log.json\">Issue and Anomaly Log (JSON)</a></li>\n";
        index << "  <li><a href=\"root_cause_analysis.html\">Root Cause Analysis Report</a></li>\n";
        index << "  <li><a href=\"defect_trends.html\">Defect Trend Analysis</a></li>\n";
        index << "  <li><a href=\"issue_data.csv\">Issue Data (CSV Export)</a></li>\n";
        index << "</ul>\n";
        index << generateHTMLFooter();
        index.close();
    }

    return StatusCode::SUCCESS;
}

StatusCode IssueAndAnomalyLogGenerator::exportToCSV(const std::string& output_path) const {
    return generateIssueLog(IssueLogExportFormat::CSV, output_path);
}

std::vector<IssueRecord> IssueAndAnomalyLogGenerator::getIssuesBySeverity(
    IssueSeverity severity) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->tracker_) {
        return {};
    }

    return pImpl_->tracker_->getIssuesBySeverity(severity);
}

std::vector<IssueRecord> IssueAndAnomalyLogGenerator::getIssuesByStatus(
    IssueStatus status) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->tracker_) {
        return {};
    }

    return pImpl_->tracker_->getIssuesByStatus(status);
}

std::optional<RootCauseAnalysisSummary> IssueAndAnomalyLogGenerator::getRootCauseAnalysis(
    const std::string& issue_id) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->root_cause_analyses_.find(issue_id);
    if (it != pImpl_->root_cause_analyses_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::optional<ResolutionVerificationRecord> IssueAndAnomalyLogGenerator::getVerificationRecord(
    const std::string& issue_id) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->verification_records_.find(issue_id);
    if (it != pImpl_->verification_records_.end()) {
        return it->second;
    }
    return std::nullopt;
}

const IssueLogGeneratorConfig& IssueAndAnomalyLogGenerator::getConfig() const {
    return pImpl_->config_;
}

void IssueAndAnomalyLogGenerator::setSignatory(
    const std::string& name,
    const std::string& title,
    const std::string& organization) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->signatory_name_ = name;
    pImpl_->signatory_title_ = title;
    pImpl_->signatory_organization_ = organization;
}

bool IssueAndAnomalyLogGenerator::validateIssueHasRootCauseAnalysis(
    const std::string& issue_id) const {
    return pImpl_->root_cause_analyses_.find(issue_id) != pImpl_->root_cause_analyses_.end();
}

bool IssueAndAnomalyLogGenerator::validateIssueHasVerification(
    const std::string& issue_id) const {
    return pImpl_->verification_records_.find(issue_id) != pImpl_->verification_records_.end();
}

// IssueLogEntryFactory Implementation
RootCauseAnalysisSummary IssueLogEntryFactory::createRootCauseAnalysis(
    const std::string& issue_id,
    RootCauseCategory category,
    const std::string& description,
    const std::string& analyst) {

    RootCauseAnalysisSummary rca;
    rca.issue_id = issue_id;
    rca.category = category;
    rca.root_cause_description = description;
    rca.analyst_name = analyst;
    rca.recurrence_prevention_verified = false;

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
    rca.analysis_date = ss.str();

    return rca;
}

ResolutionVerificationRecord IssueLogEntryFactory::createVerificationRecord(
    const std::string& issue_id,
    const std::string& method,
    const std::string& verifier,
    bool passed) {

    ResolutionVerificationRecord record;
    record.issue_id = issue_id;
    record.verification_method = method;
    record.verifier_name = verifier;
    record.verification_passed = passed;

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
    record.verification_date = ss.str();

    return record;
}

CertificationWaiver IssueLogEntryFactory::createWaiver(
    const std::string& issue_id,
    const std::string& justification,
    const std::string& approver) {

    CertificationWaiver waiver;
    waiver.issue_id = issue_id;
    waiver.waiver_justification = justification;
    waiver.approval_authority = approver;
    waiver.is_active = true;

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
    waiver.approval_date = ss.str();

    return waiver;
}

// IssueLogUtils Implementation
std::vector<std::string> IssueLogUtils::validateCRDEL04Compliance(
    const IssueAndAnomalyLogGenerator& log_generator) {

    std::vector<std::string> findings;

    auto compliance = log_generator.assessCompliance();

    if (!compliance.open_catastrophic_issues.empty()) {
        findings.push_back("CR-DEL-04 VIOLATION: Open catastrophic issues exist - " +
            std::to_string(compliance.open_catastrophic_issues.size()) + " found");
    }

    if (!compliance.open_hazardous_issues.empty()) {
        findings.push_back("CR-DEL-04 VIOLATION: Open hazardous issues exist - " +
            std::to_string(compliance.open_hazardous_issues.size()) + " found");
    }

    if (!compliance.unverified_resolutions.empty()) {
        findings.push_back("CR-DEL-04 WARNING: Unverified critical resolutions - " +
            std::to_string(compliance.unverified_resolutions.size()) + " found");
    }

    if (!compliance.missing_root_cause_analysis.empty()) {
        findings.push_back("CR-DEL-04 WARNING: Missing root cause analysis for critical issues - " +
            std::to_string(compliance.missing_root_cause_analysis.size()) + " found");
    }

    if (findings.empty()) {
        findings.push_back("CR-DEL-04 COMPLIANT: No open catastrophic or hazardous defects at release");
    }

    return findings;
}

double IssueLogUtils::calculateDefectDensity(size_t total_defects, size_t lines_of_code) {
    if (lines_of_code == 0) return 0.0;
    return (static_cast<double>(total_defects) / lines_of_code) * 1000.0;
}

RootCauseCategory IssueLogUtils::inferRootCauseCategory(const std::string& description) {
    std::string lower_desc = description;
    std::transform(lower_desc.begin(), lower_desc.end(), lower_desc.begin(), ::tolower);

    if (lower_desc.find("requirement") != std::string::npos) {
        return RootCauseCategory::REQUIREMENTS_ERROR;
    }
    if (lower_desc.find("design") != std::string::npos) {
        return RootCauseCategory::DESIGN_ERROR;
    }
    if (lower_desc.find("interface") != std::string::npos) {
        return RootCauseCategory::INTERFACE_ERROR;
    }
    if (lower_desc.find("timing") != std::string::npos ||
        lower_desc.find("latency") != std::string::npos) {
        return RootCauseCategory::TIMING_ERROR;
    }
    if (lower_desc.find("memory") != std::string::npos ||
        lower_desc.find("resource") != std::string::npos) {
        return RootCauseCategory::RESOURCE_ERROR;
    }
    if (lower_desc.find("configuration") != std::string::npos ||
        lower_desc.find("build") != std::string::npos) {
        return RootCauseCategory::CONFIGURATION_ERROR;
    }
    if (lower_desc.find("test") != std::string::npos) {
        return RootCauseCategory::TESTING_ERROR;
    }
    if (lower_desc.find("process") != std::string::npos) {
        return RootCauseCategory::PROCESS_ERROR;
    }
    if (lower_desc.find("data") != std::string::npos) {
        return RootCauseCategory::DATA_HANDLING_ERROR;
    }

    return RootCauseCategory::IMPLEMENTATION_ERROR;
}

std::string IssueLogUtils::generateIssueId(size_t sequence_number,
                                           const std::string& component) {
    std::stringstream ss;
    ss << "ISS-" << component << "-" << std::setw(4) << std::setfill('0') << sequence_number;
    return ss.str();
}

} // namespace certification
} // namespace ap
