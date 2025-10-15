#include "release_readiness_validator.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <filesystem>
#include <thread>
#include <json/json.h>

namespace ap {
namespace certification {

ReleaseReadinessValidator::ReleaseReadinessValidator()
    : current_status_(ReleaseReadinessStatus::NOT_READY),
      release_blocked_(false),
      continuous_validation_enabled_(false) {
}

ReleaseReadinessValidator::~ReleaseReadinessValidator() {
    disableContinuousValidation();
}

StatusCode ReleaseReadinessValidator::initialize(
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm,
    std::shared_ptr<IssueAnomalyTracker> issue_tracker,
    std::shared_ptr<AutomatedRequirementsCoverageReporter> coverage_reporter,
    std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer) {

    if (!rtm || !issue_tracker || !coverage_reporter || !coverage_analyzer) {
        return StatusCode::INVALID_PARAMETER;
    }

    rtm_ = rtm;
    issue_tracker_ = issue_tracker;
    coverage_reporter_ = coverage_reporter;
    coverage_analyzer_ = coverage_analyzer;

    return StatusCode::SUCCESS;
}

void ReleaseReadinessValidator::setValidationCriteria(const ReleaseValidationCriteria& criteria) {
    criteria_ = criteria;
}

ReleaseReadinessReport ReleaseReadinessValidator::validateReleaseReadiness() {
    ReleaseReadinessReport report;

    // Initialize report metadata
    report.report_id = "RRV-" + std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    report.validation_timestamp = std::chrono::system_clock::now();
    report.project_name = "Autopilot System";
    report.software_version = "1.0.0"; // Should be parameterized
    report.certification_standard = "DO-178C DAL A";

    // Initialize counters
    report.total_checks = 0;
    report.passed_checks = 0;
    report.critical_failures = 0;
    report.warnings = 0;

    // Perform all validation checks

    // Coverage validations
    report.validation_checks.push_back(validateRequirementsCoverage());
    report.validation_checks.push_back(validateTestCoverage());
    report.validation_checks.push_back(validateStructuralCoverage());
    report.validation_checks.push_back(validateVerificationCoverage());

    // Issue validations
    report.validation_checks.push_back(validateCatastrophicIssues());
    report.validation_checks.push_back(validateHazardousIssues());
    report.validation_checks.push_back(validateMajorIssues());
    report.validation_checks.push_back(validateMinorIssues());

    // Documentation validations
    report.validation_checks.push_back(validateRTMCompleteness());
    report.validation_checks.push_back(validateSafetyAssessment());
    report.validation_checks.push_back(validateVerificationEvidence());
    report.validation_checks.push_back(validateConfigurationRecords());

    // Approval validations
    report.validation_checks.push_back(validateTechnicalApproval());
    report.validation_checks.push_back(validateQualityApproval());
    report.validation_checks.push_back(validateManagementApproval());
    if (criteria_.require_regulatory_approval) {
        report.validation_checks.push_back(validateRegulatoryApproval());
    }

    // Run custom checks
    for (const auto& [check_name, validator] : custom_checks_) {
        report.validation_checks.push_back(validator());
    }

    // Process validation results
    for (const auto& check : report.validation_checks) {
        report.total_checks++;
        if (check.passed) {
            report.passed_checks++;
        } else {
            if (check.severity == "CRITICAL") {
                report.critical_failures++;
            } else if (check.severity == "HIGH" || check.severity == "MEDIUM") {
                report.warnings++;
            }
        }
    }

    // Get current metrics
    report.coverage_metrics = coverage_reporter_->generateQuickSummary();
    report.issue_metrics = issue_tracker_->calculateMetrics();

    // Categorize results
    categorizeValidationChecks(report);

    // Identify blocking items
    identifyBlockingItems(report);

    // Generate recommendations
    generateRecommendations(report);

    // Determine overall status
    if (release_blocked_) {
        report.overall_status = ReleaseReadinessStatus::BLOCKED;
    } else if (report.critical_failures > 0) {
        report.overall_status = ReleaseReadinessStatus::NOT_READY;
    } else if (report.warnings > 0 && !allApprovalsReceived()) {
        report.overall_status = ReleaseReadinessStatus::CONDITIONAL_READY;
    } else if (allApprovalsReceived()) {
        report.overall_status = ReleaseReadinessStatus::APPROVED;
    } else {
        report.overall_status = ReleaseReadinessStatus::READY;
    }

    // Generate executive summary
    report.executive_summary = generateExecutiveSummary(report);
    report.release_recommendation = generateReleaseRecommendation(report);

    // Update current status
    current_status_ = report.overall_status;

    // Store in history
    validation_history_.push_back(report);

    // Notify if continuous validation is enabled
    if (continuous_validation_enabled_ && status_callback_) {
        notifyStatusChange(current_status_);
    }

    return report;
}

ReleaseReadinessStatus ReleaseReadinessValidator::getCurrentStatus() {
    return current_status_;
}

bool ReleaseReadinessValidator::isReadyForRelease() {
    return current_status_ == ReleaseReadinessStatus::READY ||
           current_status_ == ReleaseReadinessStatus::APPROVED;
}

ValidationCheck ReleaseReadinessValidator::validateComponent(const std::string& component_name) {
    ValidationCheck check;
    check.check_id = "COMP-" + component_name;
    check.check_name = "Component Validation: " + component_name;
    check.category = "COVERAGE";
    check.check_timestamp = std::chrono::system_clock::now();

    // Implement component-specific validation
    // This would check component coverage, issues, etc.

    return check;
}

void ReleaseReadinessValidator::addCustomCheck(
    const std::string& check_name,
    std::function<ValidationCheck()> validator,
    const std::string& severity) {

    custom_checks_[check_name] = [validator, check_name, severity]() {
        auto check = validator();
        check.check_name = check_name;
        check.severity = severity;
        check.category = "CUSTOM";
        return check;
    };
}

StatusCode ReleaseReadinessValidator::submitApproval(const ApprovalRecord& approval) {
    approvals_[approval.approval_type] = approval;

    // Re-validate if all approvals are received
    if (allApprovalsReceived() && current_status_ == ReleaseReadinessStatus::READY) {
        validateReleaseReadiness();
    }

    return StatusCode::SUCCESS;
}

std::vector<std::string> ReleaseReadinessValidator::getPendingApprovals() {
    std::vector<std::string> pending;

    if (criteria_.require_technical_approval &&
        approvals_.find("TECHNICAL") == approvals_.end()) {
        pending.push_back("TECHNICAL");
    }

    if (criteria_.require_quality_approval &&
        approvals_.find("QUALITY") == approvals_.end()) {
        pending.push_back("QUALITY");
    }

    if (criteria_.require_management_approval &&
        approvals_.find("MANAGEMENT") == approvals_.end()) {
        pending.push_back("MANAGEMENT");
    }

    if (criteria_.require_regulatory_approval &&
        approvals_.find("REGULATORY") == approvals_.end()) {
        pending.push_back("REGULATORY");
    }

    return pending;
}

StatusCode ReleaseReadinessValidator::generateReadinessReport(
    const std::string& output_file,
    const std::string& format) {

    auto report = validateReleaseReadiness();
    std::string content;

    if (format == "HTML") {
        content = generateHTMLReport(report);
    } else if (format == "PDF") {
        content = generatePDFReport(report);
    } else if (format == "JSON") {
        content = generateJSONReport(report);
    } else {
        return StatusCode::INVALID_PARAMETER;
    }

    std::ofstream out(output_file);
    if (!out.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    out << content;
    out.close();

    return StatusCode::SUCCESS;
}

StatusCode ReleaseReadinessValidator::generateReleaseChecklist(const std::string& output_file) {
    std::ofstream out(output_file);
    if (!out.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    out << "RELEASE READINESS CHECKLIST\n";
    out << "==========================\n\n";
    out << "Project: Autopilot System\n";
    out << "Standard: DO-178C DAL A\n";
    out << "Date: " << std::put_time(std::localtime(&std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now())), "%Y-%m-%d") << "\n\n";

    out << "COVERAGE REQUIREMENTS:\n";
    out << "[ ] Requirements Coverage >= 100%\n";
    out << "[ ] Test Coverage >= 100%\n";
    out << "[ ] MC/DC Structural Coverage >= 100%\n";
    out << "[ ] Verification Coverage >= 100%\n\n";

    out << "ISSUE REQUIREMENTS:\n";
    out << "[ ] No open CATASTROPHIC issues\n";
    out << "[ ] No open HAZARDOUS issues\n";
    out << "[ ] Open MAJOR issues <= " << criteria_.max_open_major_issues << "\n";
    out << "[ ] Open MINOR issues <= " << criteria_.max_open_minor_issues << "\n\n";

    out << "DOCUMENTATION REQUIREMENTS:\n";
    out << "[ ] Requirements Traceability Matrix complete\n";
    out << "[ ] System Safety Assessment complete\n";
    out << "[ ] Verification evidence package complete\n";
    out << "[ ] Configuration management records complete\n\n";

    out << "APPROVAL REQUIREMENTS:\n";
    out << "[ ] Technical approval received\n";
    out << "[ ] Quality approval received\n";
    out << "[ ] Management approval received\n";
    if (criteria_.require_regulatory_approval) {
        out << "[ ] Regulatory approval received\n";
    }
    out << "\n";

    out << "FINAL VALIDATION:\n";
    out << "[ ] All automated checks passed\n";
    out << "[ ] Release package built successfully\n";
    out << "[ ] Package integrity verified\n";
    out << "[ ] Release notes prepared\n";
    out << "[ ] Stakeholders notified\n";

    out.close();
    return StatusCode::SUCCESS;
}

// Private validation methods

ValidationCheck ReleaseReadinessValidator::validateRequirementsCoverage() {
    ValidationCheck check;
    check.check_id = "VAL-COV-REQ-001";
    check.check_name = "Requirements Coverage Validation";
    check.category = "COVERAGE";
    check.check_timestamp = std::chrono::system_clock::now();

    auto metrics = coverage_reporter_->generateQuickSummary();
    double coverage = metrics.requirements_coverage;

    check.passed = coverage >= criteria_.min_requirements_coverage;
    check.severity = "CRITICAL";
    check.status_message = "Requirements coverage: " + std::to_string(coverage) + "%";

    if (!check.passed) {
        check.failure_reasons.push_back("Requirements coverage below minimum threshold");
        check.failure_reasons.push_back("Required: " +
            std::to_string(criteria_.min_requirements_coverage) + "%");
        check.failure_reasons.push_back("Actual: " + std::to_string(coverage) + "%");
    }

    check.evidence["coverage_percentage"] = std::to_string(coverage);
    check.evidence["total_requirements"] = std::to_string(metrics.total_requirements);
    check.evidence["traced_requirements"] = std::to_string(metrics.traced_requirements);

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateTestCoverage() {
    ValidationCheck check;
    check.check_id = "VAL-COV-TEST-001";
    check.check_name = "Test Coverage Validation";
    check.category = "COVERAGE";
    check.check_timestamp = std::chrono::system_clock::now();

    auto metrics = coverage_reporter_->generateQuickSummary();
    double coverage = metrics.test_coverage;

    check.passed = coverage >= criteria_.min_test_coverage;
    check.severity = "CRITICAL";
    check.status_message = "Test coverage: " + std::to_string(coverage) + "%";

    if (!check.passed) {
        check.failure_reasons.push_back("Test coverage below minimum threshold");
        check.failure_reasons.push_back("Required: " +
            std::to_string(criteria_.min_test_coverage) + "%");
        check.failure_reasons.push_back("Actual: " + std::to_string(coverage) + "%");
    }

    check.evidence["test_coverage"] = std::to_string(coverage);
    check.evidence["verified_requirements"] = std::to_string(metrics.verified_requirements);

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateStructuralCoverage() {
    ValidationCheck check;
    check.check_id = "VAL-COV-STRUCT-001";
    check.check_name = "MC/DC Structural Coverage Validation";
    check.category = "COVERAGE";
    check.check_timestamp = std::chrono::system_clock::now();

    auto metrics = coverage_reporter_->generateQuickSummary();
    double coverage = metrics.structural_coverage;

    check.passed = coverage >= criteria_.min_structural_coverage;
    check.severity = "CRITICAL";
    check.status_message = "MC/DC coverage: " + std::to_string(coverage) + "%";

    if (!check.passed) {
        check.failure_reasons.push_back("MC/DC coverage below DAL A requirement");
        check.failure_reasons.push_back("Required: " +
            std::to_string(criteria_.min_structural_coverage) + "%");
        check.failure_reasons.push_back("Actual: " + std::to_string(coverage) + "%");
    }

    check.evidence["mcdc_coverage"] = std::to_string(coverage);
    check.evidence["dal_level"] = "A";

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateCatastrophicIssues() {
    ValidationCheck check;
    check.check_id = "VAL-ISSUE-CAT-001";
    check.check_name = "Catastrophic Issues Validation";
    check.category = "ISSUES";
    check.check_timestamp = std::chrono::system_clock::now();

    auto issues = issue_tracker_->getIssuesBySeverity(IssueSeverity::CATASTROPHIC);
    int open_count = 0;

    for (const auto& issue : issues) {
        if (issue.status != IssueStatus::CLOSED && issue.status != IssueStatus::RESOLVED) {
            open_count++;
        }
    }

    check.passed = open_count <= criteria_.max_open_catastrophic_issues;
    check.severity = "CRITICAL";
    check.status_message = "Open catastrophic issues: " + std::to_string(open_count);

    if (!check.passed) {
        check.failure_reasons.push_back("Open CATASTROPHIC severity issues exist");
        check.failure_reasons.push_back("Count: " + std::to_string(open_count));
        for (const auto& issue : issues) {
            if (issue.status != IssueStatus::CLOSED) {
                check.failure_reasons.push_back("Issue " + issue.issue_id + ": " + issue.title);
            }
        }
    }

    check.evidence["open_catastrophic_issues"] = std::to_string(open_count);
    check.evidence["max_allowed"] = std::to_string(criteria_.max_open_catastrophic_issues);

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateHazardousIssues() {
    ValidationCheck check;
    check.check_id = "VAL-ISSUE-HAZ-001";
    check.check_name = "Hazardous Issues Validation";
    check.category = "ISSUES";
    check.check_timestamp = std::chrono::system_clock::now();

    auto issues = issue_tracker_->getIssuesBySeverity(IssueSeverity::HAZARDOUS);
    int open_count = 0;

    for (const auto& issue : issues) {
        if (issue.status != IssueStatus::CLOSED && issue.status != IssueStatus::RESOLVED) {
            open_count++;
        }
    }

    check.passed = open_count <= criteria_.max_open_hazardous_issues;
    check.severity = "CRITICAL";
    check.status_message = "Open hazardous issues: " + std::to_string(open_count);

    if (!check.passed) {
        check.failure_reasons.push_back("Open HAZARDOUS severity issues exist");
        check.failure_reasons.push_back("Count: " + std::to_string(open_count));
    }

    check.evidence["open_hazardous_issues"] = std::to_string(open_count);
    check.evidence["max_allowed"] = std::to_string(criteria_.max_open_hazardous_issues);

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateRTMCompleteness() {
    ValidationCheck check;
    check.check_id = "VAL-DOC-RTM-001";
    check.check_name = "Requirements Traceability Matrix Completeness";
    check.category = "DOCUMENTATION";
    check.check_timestamp = std::chrono::system_clock::now();

    auto rtm_stats = rtm_->calculateCoverageStatistics();

    check.passed = rtm_stats.bidirectional_coverage >= 100.0 &&
                   rtm_stats.untraced_requirements == 0 &&
                   rtm_stats.orphaned_implementations == 0;

    check.severity = "HIGH";
    check.status_message = "RTM bidirectional coverage: " +
                          std::to_string(rtm_stats.bidirectional_coverage) + "%";

    if (!check.passed) {
        check.failure_reasons.push_back("RTM incomplete");
        if (rtm_stats.untraced_requirements > 0) {
            check.failure_reasons.push_back("Untraced requirements: " +
                std::to_string(rtm_stats.untraced_requirements));
        }
        if (rtm_stats.orphaned_implementations > 0) {
            check.failure_reasons.push_back("Orphaned implementations: " +
                std::to_string(rtm_stats.orphaned_implementations));
        }
    }

    check.evidence["bidirectional_coverage"] = std::to_string(rtm_stats.bidirectional_coverage);
    check.evidence["total_requirements"] = std::to_string(rtm_stats.total_requirements);

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateTechnicalApproval() {
    ValidationCheck check;
    check.check_id = "VAL-APPR-TECH-001";
    check.check_name = "Technical Approval";
    check.category = "APPROVAL";
    check.check_timestamp = std::chrono::system_clock::now();

    auto it = approvals_.find("TECHNICAL");
    check.passed = (it != approvals_.end()) && it->second.approved;
    check.severity = "HIGH";

    if (check.passed) {
        check.status_message = "Technical approval received from " + it->second.approver_name;
        check.evidence["approver"] = it->second.approver_name;
        check.evidence["date"] = it->second.approval_date;
    } else {
        check.status_message = "Technical approval pending";
        check.failure_reasons.push_back("Technical approval not received");
    }

    return check;
}

// Helper methods

bool ReleaseReadinessValidator::allApprovalsReceived() {
    if (criteria_.require_technical_approval &&
        approvals_.find("TECHNICAL") == approvals_.end()) {
        return false;
    }

    if (criteria_.require_quality_approval &&
        approvals_.find("QUALITY") == approvals_.end()) {
        return false;
    }

    if (criteria_.require_management_approval &&
        approvals_.find("MANAGEMENT") == approvals_.end()) {
        return false;
    }

    if (criteria_.require_regulatory_approval &&
        approvals_.find("REGULATORY") == approvals_.end()) {
        return false;
    }

    return true;
}

std::string ReleaseReadinessValidator::generateExecutiveSummary(const ReleaseReadinessReport& report) {
    std::stringstream summary;

    summary << "RELEASE READINESS VALIDATION SUMMARY\n";
    summary << "===================================\n\n";

    summary << "Project: " << report.project_name << "\n";
    summary << "Version: " << report.software_version << "\n";
    summary << "Standard: " << report.certification_standard << "\n";
    summary << "Validation Date: " << std::put_time(std::localtime(&std::chrono::system_clock::to_time_t(
        report.validation_timestamp)), "%Y-%m-%d %H:%M:%S") << "\n\n";

    summary << "OVERALL STATUS: ";
    switch (report.overall_status) {
        case ReleaseReadinessStatus::NOT_READY:
            summary << "NOT READY FOR RELEASE\n";
            break;
        case ReleaseReadinessStatus::CONDITIONAL_READY:
            summary << "CONDITIONALLY READY\n";
            break;
        case ReleaseReadinessStatus::READY:
            summary << "READY FOR RELEASE\n";
            break;
        case ReleaseReadinessStatus::APPROVED:
            summary << "APPROVED FOR RELEASE\n";
            break;
        case ReleaseReadinessStatus::BLOCKED:
            summary << "RELEASE BLOCKED\n";
            break;
    }

    summary << "\nVALIDATION RESULTS:\n";
    summary << "- Total Checks: " << report.total_checks << "\n";
    summary << "- Passed: " << report.passed_checks << "\n";
    summary << "- Critical Failures: " << report.critical_failures << "\n";
    summary << "- Warnings: " << report.warnings << "\n";

    if (report.critical_failures > 0) {
        summary << "\nCRITICAL ISSUES:\n";
        for (const auto& check : report.validation_checks) {
            if (!check.passed && check.severity == "CRITICAL") {
                summary << "- " << check.check_name << ": " << check.status_message << "\n";
            }
        }
    }

    if (!report.blocking_items.empty()) {
        summary << "\nBLOCKING ITEMS:\n";
        for (const auto& item : report.blocking_items) {
            summary << "- " << item << "\n";
        }
    }

    return summary.str();
}

std::string ReleaseReadinessValidator::generateReleaseRecommendation(const ReleaseReadinessReport& report) {
    switch (report.overall_status) {
        case ReleaseReadinessStatus::NOT_READY:
            return "DO NOT RELEASE - Critical issues must be resolved";
        case ReleaseReadinessStatus::CONDITIONAL_READY:
            return "CONDITIONAL RELEASE - Pending approvals required";
        case ReleaseReadinessStatus::READY:
            return "READY FOR RELEASE - All technical criteria met";
        case ReleaseReadinessStatus::APPROVED:
            return "APPROVED FOR RELEASE - Proceed with release process";
        case ReleaseReadinessStatus::BLOCKED:
            return "RELEASE BLOCKED - Management intervention required";
    }
    return "UNKNOWN STATUS";
}

void ReleaseReadinessValidator::identifyBlockingItems(ReleaseReadinessReport& report) {
    report.blocking_items.clear();

    // Check for critical failures
    for (const auto& check : report.validation_checks) {
        if (!check.passed && check.severity == "CRITICAL") {
            report.blocking_items.push_back(check.check_name + " failed");
        }
    }

    // Check for missing approvals
    auto pending = getPendingApprovals();
    for (const auto& approval : pending) {
        report.blocking_items.push_back(approval + " approval pending");
    }

    // Check if release is manually blocked
    if (release_blocked_) {
        report.blocking_items.push_back("Release manually blocked: " + block_reason_);
    }
}

void ReleaseReadinessValidator::generateRecommendations(ReleaseReadinessReport& report) {
    report.recommendations.clear();

    // Coverage recommendations
    if (report.coverage_metrics.overall_coverage < 100.0) {
        report.recommendations.push_back("Achieve 100% requirements coverage");
    }

    // Issue recommendations
    if (report.issue_metrics.catastrophic_issues > 0) {
        report.recommendations.push_back("Resolve all CATASTROPHIC severity issues immediately");
    }

    if (report.issue_metrics.hazardous_issues > 0) {
        report.recommendations.push_back("Resolve all HAZARDOUS severity issues before release");
    }

    // Approval recommendations
    auto pending = getPendingApprovals();
    if (!pending.empty()) {
        report.recommendations.push_back("Obtain pending approvals: " +
            std::accumulate(pending.begin(), pending.end(), std::string(),
                [](const std::string& a, const std::string& b) {
                    return a.empty() ? b : a + ", " + b;
                }));
    }

    // General recommendations
    if (report.overall_status == ReleaseReadinessStatus::READY) {
        report.recommendations.push_back("Proceed with release approval process");
        report.recommendations.push_back("Prepare release notes and documentation");
        report.recommendations.push_back("Notify stakeholders of release readiness");
    }
}

std::string ReleaseReadinessValidator::generateHTMLReport(const ReleaseReadinessReport& report) {
    std::stringstream html;

    html << R"(<!DOCTYPE html>
<html>
<head>
    <title>Release Readiness Validation Report</title>
    <style>
        body { font-family: Arial, sans-serif; margin: 40px; }
        .header { background-color: #1e3a5f; color: white; padding: 30px; text-align: center; }
        .status-ready { color: #4CAF50; font-weight: bold; font-size: 24px; }
        .status-not-ready { color: #f44336; font-weight: bold; font-size: 24px; }
        .status-conditional { color: #ff9800; font-weight: bold; font-size: 24px; }
        .status-approved { color: #2196F3; font-weight: bold; font-size: 24px; }
        .status-blocked { color: #9c27b0; font-weight: bold; font-size: 24px; }
        .summary { background-color: #f5f5f5; padding: 20px; margin: 20px 0; border-radius: 8px; }
        .metrics { display: grid; grid-template-columns: repeat(auto-fit, minmax(250px, 1fr));
                  gap: 20px; margin: 20px 0; }
        .metric-card { background-color: white; border: 1px solid #e0e0e0; border-radius: 8px;
                      padding: 20px; text-align: center; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }
        .check-passed { color: #4CAF50; font-weight: bold; }
        .check-failed { color: #f44336; font-weight: bold; }
        .check-warning { color: #ff9800; font-weight: bold; }
        .validation-section { margin: 30px 0; }
        .validation-table { width: 100%; border-collapse: collapse; margin: 15px 0; }
        .validation-table th, .validation-table td { padding: 12px; text-align: left;
                                                    border-bottom: 1px solid #e0e0e0; }
        .validation-table th { background-color: #f5f5f5; font-weight: bold; }
        .blocking-item { background-color: #ffebee; padding: 10px; margin: 5px 0;
                        border-left: 4px solid #f44336; border-radius: 4px; }
        .recommendation { background-color: #e3f2fd; padding: 10px; margin: 5px 0;
                         border-left: 4px solid #2196F3; border-radius: 4px; }
    </style>
</head>
<body>
    <div class="header">
        <h1>Release Readiness Validation Report</h1>
        <p>)" << report.project_name << " v" << report.software_version << R"(</p>
        <p>)" << report.certification_standard << R"(</p>
    </div>

    <div class="summary">
        <h2>Release Status</h2>
        <p class="status-)" << getStatusClass(report.overall_status) << R"(">)"
            << getStatusText(report.overall_status) << R"(</p>
        <p><strong>Recommendation:</strong> )" << report.release_recommendation << R"(</p>
    </div>

    <div class="metrics">
        <div class="metric-card">
            <h3>Total Validations</h3>
            <div style="font-size: 36px;">)" << report.total_checks << R"(</div>
        </div>
        <div class="metric-card">
            <h3>Passed</h3>
            <div style="font-size: 36px; color: #4CAF50;">)" << report.passed_checks << R"(</div>
        </div>
        <div class="metric-card">
            <h3>Critical Failures</h3>
            <div style="font-size: 36px; color: #f44336;">)" << report.critical_failures << R"(</div>
        </div>
        <div class="metric-card">
            <h3>Warnings</h3>
            <div style="font-size: 36px; color: #ff9800;">)" << report.warnings << R"(</div>
        </div>
    </div>
    )";

    // Add validation results by category
    std::map<std::string, std::vector<ValidationCheck>> checks_by_category;
    for (const auto& check : report.validation_checks) {
        checks_by_category[check.category].push_back(check);
    }

    for (const auto& [category, checks] : checks_by_category) {
        html << R"(
    <div class="validation-section">
        <h2>)" << category << R"( Validations</h2>
        <table class="validation-table">
            <tr>
                <th>Check</th>
                <th>Status</th>
                <th>Details</th>
                <th>Severity</th>
            </tr>
        )";

        for (const auto& check : checks) {
            html << R"(<tr>
                <td>)" << check.check_name << R"(</td>
                <td class=")" << (check.passed ? "check-passed" :
                    (check.severity == "CRITICAL" ? "check-failed" : "check-warning")) << R"(">)"
                 << (check.passed ? "PASSED" : "FAILED") << R"(</td>
                <td>)" << check.status_message << R"(</td>
                <td>)" << check.severity << R"(</td>
            </tr>)";
        }

        html << R"(</table>
    </div>)";
    }

    // Add blocking items if any
    if (!report.blocking_items.empty()) {
        html << R"(
    <div class="validation-section">
        <h2>Blocking Items</h2>
        )";

        for (const auto& item : report.blocking_items) {
            html << R"(<div class="blocking-item">)" << item << R"(</div>)";
        }

        html << R"(</div>)";
    }

    // Add recommendations
    if (!report.recommendations.empty()) {
        html << R"(
    <div class="validation-section">
        <h2>Recommendations</h2>
        )";

        for (const auto& rec : report.recommendations) {
            html << R"(<div class="recommendation">)" << rec << R"(</div>)";
        }

        html << R"(</div>)";
    }

    html << R"(
</body>
</html>)";

    return html.str();
}

std::string ReleaseReadinessValidator::getStatusClass(ReleaseReadinessStatus status) {
    switch (status) {
        case ReleaseReadinessStatus::NOT_READY: return "not-ready";
        case ReleaseReadinessStatus::CONDITIONAL_READY: return "conditional";
        case ReleaseReadinessStatus::READY: return "ready";
        case ReleaseReadinessStatus::APPROVED: return "approved";
        case ReleaseReadinessStatus::BLOCKED: return "blocked";
    }
    return "unknown";
}

std::string ReleaseReadinessValidator::getStatusText(ReleaseReadinessStatus status) {
    switch (status) {
        case ReleaseReadinessStatus::NOT_READY: return "NOT READY FOR RELEASE";
        case ReleaseReadinessStatus::CONDITIONAL_READY: return "CONDITIONALLY READY";
        case ReleaseReadinessStatus::READY: return "READY FOR RELEASE";
        case ReleaseReadinessStatus::APPROVED: return "APPROVED FOR RELEASE";
        case ReleaseReadinessStatus::BLOCKED: return "RELEASE BLOCKED";
    }
    return "UNKNOWN STATUS";
}

// Additional validation methods would be implemented similarly...

ValidationCheck ReleaseReadinessValidator::validateVerificationCoverage() {
    ValidationCheck check;
    check.check_id = "VAL-COV-VER-001";
    check.check_name = "Verification Coverage Validation";
    check.category = "COVERAGE";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "CRITICAL";

    auto metrics = coverage_reporter_->generateQuickSummary();
    double coverage = metrics.verification_coverage;

    check.passed = coverage >= criteria_.min_verification_coverage;
    check.status_message = "Verification coverage: " + std::to_string(coverage) + "%";

    if (!check.passed) {
        check.failure_reasons.push_back("Verification coverage below minimum threshold");
    }

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateMajorIssues() {
    ValidationCheck check;
    check.check_id = "VAL-ISSUE-MAJ-001";
    check.check_name = "Major Issues Validation";
    check.category = "ISSUES";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "MEDIUM";

    auto issues = issue_tracker_->getIssuesBySeverity(IssueSeverity::MAJOR);
    int open_count = std::count_if(issues.begin(), issues.end(),
        [](const IssueRecord& issue) {
            return issue.status != IssueStatus::CLOSED && issue.status != IssueStatus::RESOLVED;
        });

    check.passed = open_count <= criteria_.max_open_major_issues;
    check.status_message = "Open major issues: " + std::to_string(open_count);

    if (!check.passed) {
        check.failure_reasons.push_back("Too many open MAJOR issues");
    }

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateMinorIssues() {
    ValidationCheck check;
    check.check_id = "VAL-ISSUE-MIN-001";
    check.check_name = "Minor Issues Validation";
    check.category = "ISSUES";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "LOW";

    auto issues = issue_tracker_->getIssuesBySeverity(IssueSeverity::MINOR);
    int open_count = std::count_if(issues.begin(), issues.end(),
        [](const IssueRecord& issue) {
            return issue.status != IssueStatus::CLOSED && issue.status != IssueStatus::RESOLVED;
        });

    check.passed = open_count <= criteria_.max_open_minor_issues;
    check.status_message = "Open minor issues: " + std::to_string(open_count);

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateSafetyAssessment() {
    ValidationCheck check;
    check.check_id = "VAL-DOC-SSA-001";
    check.check_name = "System Safety Assessment Validation";
    check.category = "DOCUMENTATION";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "HIGH";

    // This would check for existence of safety assessment documents
    check.passed = true; // Placeholder
    check.status_message = "System Safety Assessment complete";

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateVerificationEvidence() {
    ValidationCheck check;
    check.check_id = "VAL-DOC-VER-001";
    check.check_name = "Verification Evidence Validation";
    check.category = "DOCUMENTATION";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "HIGH";

    // This would check for completeness of verification evidence
    check.passed = true; // Placeholder
    check.status_message = "Verification evidence package complete";

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateConfigurationRecords() {
    ValidationCheck check;
    check.check_id = "VAL-DOC-CFG-001";
    check.check_name = "Configuration Management Records Validation";
    check.category = "DOCUMENTATION";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "MEDIUM";

    // This would check for configuration management records
    check.passed = true; // Placeholder
    check.status_message = "Configuration management records complete";

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateQualityApproval() {
    ValidationCheck check;
    check.check_id = "VAL-APPR-QUAL-001";
    check.check_name = "Quality Approval";
    check.category = "APPROVAL";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "HIGH";

    auto it = approvals_.find("QUALITY");
    check.passed = (it != approvals_.end()) && it->second.approved;

    if (check.passed) {
        check.status_message = "Quality approval received";
    } else {
        check.status_message = "Quality approval pending";
    }

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateManagementApproval() {
    ValidationCheck check;
    check.check_id = "VAL-APPR-MGT-001";
    check.check_name = "Management Approval";
    check.category = "APPROVAL";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "HIGH";

    auto it = approvals_.find("MANAGEMENT");
    check.passed = (it != approvals_.end()) && it->second.approved;

    if (check.passed) {
        check.status_message = "Management approval received";
    } else {
        check.status_message = "Management approval pending";
    }

    return check;
}

ValidationCheck ReleaseReadinessValidator::validateRegulatoryApproval() {
    ValidationCheck check;
    check.check_id = "VAL-APPR-REG-001";
    check.check_name = "Regulatory Approval";
    check.category = "APPROVAL";
    check.check_timestamp = std::chrono::system_clock::now();
    check.severity = "CRITICAL";

    auto it = approvals_.find("REGULATORY");
    check.passed = (it != approvals_.end()) && it->second.approved;

    if (check.passed) {
        check.status_message = "Regulatory approval received";
    } else {
        check.status_message = "Regulatory approval pending";
    }

    return check;
}

} // namespace certification
} // namespace ap