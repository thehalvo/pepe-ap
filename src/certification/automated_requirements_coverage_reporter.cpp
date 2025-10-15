#include "automated_requirements_coverage_reporter.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <thread>
#include <json/json.h>

namespace ap {
namespace certification {

AutomatedRequirementsCoverageReporter::AutomatedRequirementsCoverageReporter()
    : monitoring_enabled_(false) {
    // Set default alert thresholds
    alert_thresholds_ = {
        {"overall_coverage", 100.0},
        {"requirements_coverage", 100.0},
        {"test_coverage", 100.0},
        {"structural_coverage", 100.0},
        {"verification_coverage", 100.0}
    };
}

AutomatedRequirementsCoverageReporter::~AutomatedRequirementsCoverageReporter() {
    disableContinuousMonitoring();
}

StatusCode AutomatedRequirementsCoverageReporter::initialize(
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_instance,
    std::shared_ptr<IssueAnomalyTracker> issue_tracker,
    std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer) {

    if (!rtm_instance || !issue_tracker || !coverage_analyzer) {
        return StatusCode::INVALID_PARAMETER;
    }

    rtm_ = rtm_instance;
    issue_tracker_ = issue_tracker;
    coverage_analyzer_ = coverage_analyzer;

    // Load historical metrics if available
    loadHistoricalMetrics();

    return StatusCode::SUCCESS;
}

StatusCode AutomatedRequirementsCoverageReporter::configure(const CoverageReportConfig& config) {
    config_ = config;
    return StatusCode::SUCCESS;
}

AutomatedCoverageReport AutomatedRequirementsCoverageReporter::generateReport(const std::string& output_file) {
    AutomatedCoverageReport report;

    // Generate unique report ID
    report.report_id = "COV-RPT-" + std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    report.generation_timestamp = std::chrono::system_clock::now();
    report.project_name = "Autopilot System";
    report.certification_standard = "DO-178C DAL A";

    // Calculate current metrics
    report.current_metrics = calculateCurrentMetrics();

    // Analyze trends if requested
    if (config_.include_trend_analysis) {
        report.trend_data = analyzeTrends(config_.trend_window_days);
    }

    // Identify gaps if requested
    if (config_.include_gap_analysis) {
        report.identified_gaps = identifyGaps();
    }

    // Get active alerts
    report.active_alerts = active_alerts_;

    // Get requirement details from RTM
    if (config_.include_detailed_traces) {
        for (const auto& req : rtm_->getRequirementsByStatus(RequirementStatus::NOT_IMPLEMENTED)) {
            report.requirement_details[req.id] = req;
        }
        for (const auto& req : rtm_->getRequirementsByStatus(RequirementStatus::IMPLEMENTED)) {
            report.requirement_details[req.id] = req;
        }
        for (const auto& req : rtm_->getRequirementsByStatus(RequirementStatus::VERIFIED)) {
            report.requirement_details[req.id] = req;
        }
    }

    // Calculate component scores
    for (const auto& [component, coverage] : report.current_metrics.component_coverage) {
        report.component_scores[component] = coverage;
    }

    // Generate recommendations
    if (config_.include_recommendations) {
        report.recommendations = generateRecommendations();
    }

    // Generate executive summary
    report.executive_summary = generateExecutiveSummary();

    // Check certification readiness
    report.certification_ready = checkCertificationReadiness();

    // Correlate with issues if requested
    if (config_.include_issue_correlation) {
        correlateWithIssues(report);
    }

    // Generate report file based on format
    std::string report_content;
    if (config_.report_format == "HTML") {
        report_content = generateHTMLReport(report);
    } else if (config_.report_format == "JSON") {
        report_content = generateJSONReport(report);
    } else if (config_.report_format == "XML") {
        report_content = generateXMLReport(report);
    }

    // Write report to file
    std::ofstream out(output_file);
    if (out.is_open()) {
        out << report_content;
        out.close();
    }

    // Persist current metrics
    persistMetrics(report.current_metrics);

    return report;
}

CoverageMetrics AutomatedRequirementsCoverageReporter::generateQuickSummary() {
    return calculateCurrentMetrics();
}

StatusCode AutomatedRequirementsCoverageReporter::enableContinuousMonitoring(
    int interval_minutes,
    std::function<void(const CoverageAlert&)> alert_callback) {

    if (monitoring_enabled_) {
        return StatusCode::ALREADY_EXISTS;
    }

    alert_callback_ = alert_callback;
    monitoring_enabled_ = true;

    // Start monitoring thread
    monitoring_thread_ = std::thread(&AutomatedRequirementsCoverageReporter::monitoringLoop, this, interval_minutes);

    return StatusCode::SUCCESS;
}

void AutomatedRequirementsCoverageReporter::disableContinuousMonitoring() {
    monitoring_enabled_ = false;

    if (monitoring_thread_.joinable()) {
        monitoring_thread_.join();
    }
}

std::vector<CoverageTrendPoint> AutomatedRequirementsCoverageReporter::analyzeTrends(int days) {
    std::vector<CoverageTrendPoint> trends;

    auto now = std::chrono::system_clock::now();
    auto start_time = now - std::chrono::hours(24 * days);

    // Get historical metrics within the window
    for (const auto& metric : metrics_history_) {
        if (metric.timestamp >= start_time) {
            CoverageTrendPoint point;
            point.timestamp = metric.timestamp;
            point.coverage_percentage = metric.overall_coverage;

            // Add milestone markers if any significant changes
            if (!trends.empty()) {
                double change = std::abs(point.coverage_percentage - trends.back().coverage_percentage);
                if (change > 5.0) {
                    point.milestone = "Significant change detected";
                }
            }

            trends.push_back(point);
        }
    }

    return trends;
}

std::vector<CoverageGap> AutomatedRequirementsCoverageReporter::identifyGaps() {
    return analyzeGaps();
}

std::vector<std::string> AutomatedRequirementsCoverageReporter::generateRecommendations() {
    std::vector<std::string> recommendations;

    auto metrics = calculateCurrentMetrics();
    auto gaps = analyzeGaps();

    // Coverage-based recommendations
    if (metrics.overall_coverage < 100.0) {
        recommendations.push_back("Achieve 100% requirements coverage for DO-178C DAL A compliance");
    }

    if (metrics.structural_coverage < 100.0) {
        recommendations.push_back("Improve MC/DC structural coverage to meet DAL A requirements");
    }

    if (metrics.test_coverage < 100.0) {
        recommendations.push_back("Develop additional test cases for untested requirements");
    }

    // Gap-based recommendations
    int critical_gaps = 0;
    for (const auto& gap : gaps) {
        if (gap.severity == "CRITICAL") {
            critical_gaps++;
        }
    }

    if (critical_gaps > 0) {
        recommendations.push_back("Address " + std::to_string(critical_gaps) + " critical coverage gaps immediately");
    }

    // Component-specific recommendations
    for (const auto& [component, coverage] : metrics.component_coverage) {
        if (coverage < 100.0) {
            recommendations.push_back("Improve coverage for component: " + component +
                                    " (current: " + std::to_string(coverage) + "%)");
        }
    }

    // Issue correlation recommendations
    auto critical_issues = issue_tracker_->getOpenCriticalIssues();
    if (!critical_issues.empty()) {
        recommendations.push_back("Resolve " + std::to_string(critical_issues.size()) +
                                " open critical issues before certification");
    }

    return recommendations;
}

bool AutomatedRequirementsCoverageReporter::checkCertificationReadiness() {
    auto metrics = calculateCurrentMetrics();
    auto gaps = analyzeGaps();
    auto critical_issues = issue_tracker_->getOpenCriticalIssues();

    // Check all certification criteria
    bool coverage_ready = metrics.overall_coverage >= 100.0;
    bool structural_ready = metrics.structural_coverage >= 100.0;
    bool verification_ready = metrics.verification_coverage >= 100.0;
    bool no_critical_gaps = std::none_of(gaps.begin(), gaps.end(),
        [](const CoverageGap& gap) { return gap.severity == "CRITICAL"; });
    bool no_critical_issues = critical_issues.empty();

    return coverage_ready && structural_ready && verification_ready &&
           no_critical_gaps && no_critical_issues;
}

std::string AutomatedRequirementsCoverageReporter::generateExecutiveSummary() {
    auto metrics = calculateCurrentMetrics();
    auto gaps = analyzeGaps();
    bool cert_ready = checkCertificationReadiness();

    std::stringstream summary;

    summary << "EXECUTIVE SUMMARY - Requirements Coverage Report\n";
    summary << "==============================================\n\n";

    summary << "Project: Autopilot System\n";
    summary << "Standard: DO-178C Design Assurance Level A\n";
    summary << "Report Date: " << std::put_time(std::localtime(&std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now())), "%Y-%m-%d %H:%M:%S") << "\n\n";

    summary << "OVERALL STATUS: " << (cert_ready ? "CERTIFICATION READY" : "NOT READY") << "\n\n";

    summary << "KEY METRICS:\n";
    summary << "- Overall Coverage: " << std::fixed << std::setprecision(1)
            << metrics.overall_coverage << "%\n";
    summary << "- Requirements Coverage: " << metrics.requirements_coverage << "%\n";
    summary << "- Test Coverage: " << metrics.test_coverage << "%\n";
    summary << "- Structural Coverage: " << metrics.structural_coverage << "%\n";
    summary << "- Verification Coverage: " << metrics.verification_coverage << "%\n\n";

    summary << "REQUIREMENTS SUMMARY:\n";
    summary << "- Total Requirements: " << metrics.total_requirements << "\n";
    summary << "- Traced Requirements: " << metrics.traced_requirements << "\n";
    summary << "- Verified Requirements: " << metrics.verified_requirements << "\n";
    summary << "- Untested Requirements: " << metrics.untested_requirements << "\n\n";

    if (!gaps.empty()) {
        summary << "COVERAGE GAPS: " << gaps.size() << " gaps identified\n";
        int critical_count = std::count_if(gaps.begin(), gaps.end(),
            [](const CoverageGap& gap) { return gap.severity == "CRITICAL"; });
        if (critical_count > 0) {
            summary << "- Critical Gaps: " << critical_count << "\n";
        }
    } else {
        summary << "COVERAGE GAPS: None identified\n";
    }

    if (!cert_ready) {
        summary << "\nCERTIFICATION BLOCKERS:\n";
        if (metrics.overall_coverage < 100.0) {
            summary << "- Incomplete requirements coverage\n";
        }
        if (metrics.structural_coverage < 100.0) {
            summary << "- Insufficient MC/DC structural coverage\n";
        }
        if (!issue_tracker_->getOpenCriticalIssues().empty()) {
            summary << "- Open critical issues exist\n";
        }
    }

    return summary.str();
}

StatusCode AutomatedRequirementsCoverageReporter::exportCoverageData(
    const std::string& format, const std::string& output_file) {

    if (format == "CSV") {
        return exportCoverageDataCSV(output_file);
    } else if (format == "JSON") {
        return exportCoverageDataJSON(output_file);
    } else if (format == "XML") {
        return exportCoverageDataXML(output_file);
    }

    return StatusCode::INVALID_PARAMETER;
}

StatusCode AutomatedRequirementsCoverageReporter::generateCertificationEvidence(const std::string& output_dir) {
    try {
        // Create output directory
        std::filesystem::create_directories(output_dir);

        // Generate comprehensive coverage report
        std::string coverage_report = output_dir + "/requirements_coverage_report.html";
        generateReport(coverage_report);

        // Export raw coverage data
        std::string coverage_data = output_dir + "/coverage_data.json";
        exportCoverageData("JSON", coverage_data);

        // Generate trend analysis report
        std::string trend_report = output_dir + "/coverage_trend_analysis.html";
        generateTrendReport(trend_report);

        // Generate gap analysis report
        std::string gap_report = output_dir + "/coverage_gap_analysis.html";
        generateGapAnalysisReport(gap_report);

        // Generate certification checklist
        std::string checklist = output_dir + "/certification_readiness_checklist.txt";
        generateCertificationChecklist(checklist);

        return StatusCode::SUCCESS;

    } catch (const std::exception& e) {
        return StatusCode::INTERNAL_ERROR;
    }
}

// Private helper methods

CoverageMetrics AutomatedRequirementsCoverageReporter::calculateCurrentMetrics() {
    CoverageMetrics metrics;
    metrics.timestamp = std::chrono::system_clock::now();

    // Get RTM statistics
    auto rtm_stats = rtm_->calculateCoverageStatistics();

    metrics.total_requirements = rtm_stats.total_requirements;
    metrics.traced_requirements = rtm_stats.total_requirements - rtm_stats.untraced_requirements;
    metrics.verified_requirements = rtm_stats.verified_requirements;
    metrics.untested_requirements = rtm_stats.total_requirements - rtm_stats.verified_requirements;

    // Calculate coverage percentages
    if (metrics.total_requirements > 0) {
        metrics.requirements_coverage = (static_cast<double>(metrics.traced_requirements) /
                                       metrics.total_requirements) * 100.0;
        metrics.verification_coverage = (static_cast<double>(metrics.verified_requirements) /
                                       metrics.total_requirements) * 100.0;
        metrics.test_coverage = rtm_stats.verification_coverage;
    }

    // Get structural coverage
    if (coverage_analyzer_) {
        auto structural_stats = coverage_analyzer_->getOverallCoverage();
        metrics.structural_coverage = structural_stats.mcdc_coverage; // For DAL A
    }

    // Calculate overall coverage (weighted average)
    metrics.overall_coverage = (
        metrics.requirements_coverage * 0.25 +
        metrics.test_coverage * 0.25 +
        metrics.structural_coverage * 0.25 +
        metrics.verification_coverage * 0.25
    );

    // Component-level coverage
    for (const auto& [type, count] : rtm_stats.requirements_by_type) {
        std::string type_name = formatRequirementType(type);
        double type_coverage = calculateTypeCoverage(type);
        metrics.component_coverage[type_name] = type_coverage;
    }

    // DAL level coverage
    for (const auto& [dal, count] : rtm_stats.requirements_by_dal) {
        std::string dal_name = formatDALLevel(dal);
        double dal_coverage = calculateDALCoverage(dal_name);
        metrics.dal_level_coverage[dal_name] = dal_coverage;
    }

    return metrics;
}

std::vector<CoverageGap> AutomatedRequirementsCoverageReporter::analyzeGaps() {
    std::vector<CoverageGap> gaps;

    // Get untraced requirements
    auto untraced = rtm_->findUntracedRequirements();
    for (const auto& req_id : untraced) {
        CoverageGap gap;
        gap.gap_id = "GAP-TRACE-" + req_id;
        gap.gap_type = "MISSING_TRACE";
        gap.requirement_id = req_id;
        gap.description = "Requirement has no traceability to implementation";
        gap.severity = "CRITICAL";
        gap.recommendations.push_back("Add requirement trace in implementation files");
        gap.recommendations.push_back("Update RTM with implementation references");
        gap.estimated_effort = "2-4 hours";
        gaps.push_back(gap);
    }

    // Get requirements without tests
    auto missing_tests = rtm_->findMissingTests();
    for (const auto& req_id : missing_tests) {
        CoverageGap gap;
        gap.gap_id = "GAP-TEST-" + req_id;
        gap.gap_type = "MISSING_TEST";
        gap.requirement_id = req_id;
        gap.description = "Requirement has no test coverage";
        gap.severity = "HIGH";
        gap.recommendations.push_back("Create test cases for this requirement");
        gap.recommendations.push_back("Add test references to RTM");
        gap.estimated_effort = "4-8 hours";
        gaps.push_back(gap);
    }

    // Get orphaned code
    auto orphaned = rtm_->findOrphanedCode();
    for (const auto& code_ref : orphaned) {
        CoverageGap gap;
        gap.gap_id = "GAP-ORPHAN-" + std::to_string(std::hash<std::string>{}(code_ref));
        gap.gap_type = "ORPHANED_CODE";
        gap.component = code_ref;
        gap.description = "Code implementation without requirement trace";
        gap.severity = "MEDIUM";
        gap.recommendations.push_back("Identify corresponding requirement");
        gap.recommendations.push_back("Add requirement trace to code");
        gap.estimated_effort = "1-2 hours";
        gaps.push_back(gap);
    }

    return gaps;
}

void AutomatedRequirementsCoverageReporter::checkAlertConditions(const CoverageMetrics& metrics) {
    // Check overall coverage threshold
    if (metrics.overall_coverage < alert_thresholds_["overall_coverage"]) {
        CoverageAlert alert;
        alert.alert_id = "ALERT-" + std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
        alert.timestamp = std::chrono::system_clock::now();
        alert.alert_type = "THRESHOLD_BREACH";
        alert.severity = "HIGH";
        alert.description = "Overall coverage below threshold";
        alert.current_coverage = metrics.overall_coverage;
        alert.threshold = alert_thresholds_["overall_coverage"];
        alert.actions_required.push_back("Review and address coverage gaps");

        active_alerts_.push_back(alert);

        if (alert_callback_) {
            alert_callback_(alert);
        }
    }

    // Check for coverage drops
    if (!metrics_history_.empty()) {
        auto last_metrics = metrics_history_.back();
        double coverage_change = metrics.overall_coverage - last_metrics.overall_coverage;

        if (coverage_change < -5.0) { // 5% drop
            CoverageAlert alert;
            alert.alert_id = "ALERT-DROP-" + std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
            alert.timestamp = std::chrono::system_clock::now();
            alert.alert_type = "COVERAGE_DROP";
            alert.severity = "MEDIUM";
            alert.description = "Significant coverage drop detected";
            alert.current_coverage = metrics.overall_coverage;
            alert.threshold = last_metrics.overall_coverage;
            alert.actions_required.push_back("Investigate cause of coverage drop");
            alert.actions_required.push_back("Restore coverage to previous level");

            active_alerts_.push_back(alert);

            if (alert_callback_) {
                alert_callback_(alert);
            }
        }
    }
}

void AutomatedRequirementsCoverageReporter::monitoringLoop(int interval_minutes) {
    while (monitoring_enabled_) {
        {
            std::lock_guard<std::mutex> lock(monitoring_mutex_);

            // Calculate current metrics
            auto metrics = calculateCurrentMetrics();

            // Check for alert conditions
            checkAlertConditions(metrics);

            // Store metrics
            metrics_history_.push_back(metrics);
            persistMetrics(metrics);
        }

        // Wait for next interval
        std::this_thread::sleep_for(std::chrono::minutes(interval_minutes));
    }
}

std::string AutomatedRequirementsCoverageReporter::generateHTMLReport(const AutomatedCoverageReport& report) {
    std::stringstream html;

    html << R"(<!DOCTYPE html>
<html>
<head>
    <title>Automated Requirements Coverage Report</title>
    <style>
        body { font-family: Arial, sans-serif; margin: 40px; }
        .header { background-color: #003366; color: white; padding: 20px; text-align: center; }
        .summary { background-color: #f0f0f0; padding: 15px; margin: 20px 0; border-radius: 5px; }
        .metrics { display: flex; flex-wrap: wrap; gap: 20px; margin: 20px 0; }
        .metric-card { background-color: #fff; border: 1px solid #ddd; border-radius: 5px;
                      padding: 15px; flex: 1 1 200px; min-width: 200px; }
        .metric-value { font-size: 36px; font-weight: bold; color: #003366; }
        .metric-label { color: #666; margin-top: 5px; }
        .progress-bar { width: 100%; background-color: #f0f0f0; border-radius: 10px;
                       overflow: hidden; margin: 10px 0; }
        .progress-fill { height: 20px; background-color: #4CAF50; text-align: center;
                        line-height: 20px; color: white; font-size: 12px; }
        .alert { padding: 10px; margin: 10px 0; border-radius: 5px; }
        .alert-high { background-color: #ffcccc; border: 1px solid #ff0000; }
        .alert-medium { background-color: #ffe6cc; border: 1px solid #ff9900; }
        .alert-low { background-color: #ffffcc; border: 1px solid #ffcc00; }
        .gap { background-color: #f9f9f9; border-left: 4px solid #ff9900; padding: 10px;
              margin: 10px 0; }
        .ready { color: #4CAF50; font-weight: bold; }
        .not-ready { color: #f44336; font-weight: bold; }
        table { width: 100%; border-collapse: collapse; margin: 20px 0; }
        th, td { padding: 10px; text-align: left; border-bottom: 1px solid #ddd; }
        th { background-color: #f0f0f0; font-weight: bold; }
        .trend-chart { margin: 20px 0; }
    </style>
</head>
<body>
    <div class="header">
        <h1>Automated Requirements Coverage Report</h1>
        <p>)" << report.project_name << " - " << report.certification_standard << R"(</p>
        <p>Generated: )" << formatTimestamp(report.generation_timestamp) << R"(</p>
    </div>

    <div class="summary">
        <h2>Executive Summary</h2>
        <p>)" << report.executive_summary << R"(</p>
        <p>Certification Status: <span class=")"
         << (report.certification_ready ? "ready" : "not-ready") << R"(">)"
         << (report.certification_ready ? "READY FOR CERTIFICATION" : "NOT READY")
         << R"(</span></p>
    </div>

    <div class="metrics">
        <div class="metric-card">
            <div class="metric-value">)" << std::fixed << std::setprecision(1)
                                         << report.current_metrics.overall_coverage << R"(%</div>
            <div class="metric-label">Overall Coverage</div>
            <div class="progress-bar">
                <div class="progress-fill" style="width: )"
                 << report.current_metrics.overall_coverage << R"(%">
                    )" << report.current_metrics.overall_coverage << R"(%
                </div>
            </div>
        </div>

        <div class="metric-card">
            <div class="metric-value">)" << report.current_metrics.traced_requirements
                                         << "/" << report.current_metrics.total_requirements << R"(</div>
            <div class="metric-label">Requirements Traced</div>
        </div>

        <div class="metric-card">
            <div class="metric-value">)" << report.current_metrics.verified_requirements << R"(</div>
            <div class="metric-label">Verified Requirements</div>
        </div>

        <div class="metric-card">
            <div class="metric-value">)" << report.identified_gaps.size() << R"(</div>
            <div class="metric-label">Coverage Gaps</div>
        </div>
    </div>
    )";

    // Add alerts section if any
    if (!report.active_alerts.empty()) {
        html << R"(
    <h2>Active Alerts</h2>
    <div class="alerts">
        )";

        for (const auto& alert : report.active_alerts) {
            html << R"(<div class="alert alert-)" << toLower(alert.severity) << R"(">
            <strong>)" << alert.alert_type << R"(:</strong> )" << alert.description << R"(
            <br>Current: )" << alert.current_coverage << R"(%, Threshold: )"
                 << alert.threshold << R"(%
        </div>)";
        }

        html << R"(</div>)";
    }

    // Add gaps section if any
    if (!report.identified_gaps.empty()) {
        html << R"(
    <h2>Coverage Gaps</h2>
    <div class="gaps">
        )";

        for (const auto& gap : report.identified_gaps) {
            html << R"(<div class="gap">
            <strong>)" << gap.gap_type << R"(:</strong> )" << gap.description << R"(
            <br>Requirement: )" << gap.requirement_id << R"(
            <br>Severity: )" << gap.severity << R"(
            <br>Recommendations:
            <ul>)";

            for (const auto& rec : gap.recommendations) {
                html << R"(<li>)" << rec << R"(</li>)";
            }

            html << R"(</ul>
            <br>Estimated Effort: )" << gap.estimated_effort << R"(
        </div>)";
        }

        html << R"(</div>)";
    }

    // Add component coverage table
    html << R"(
    <h2>Component Coverage</h2>
    <table>
        <tr>
            <th>Component</th>
            <th>Coverage</th>
            <th>Status</th>
        </tr>
        )";

    for (const auto& [component, coverage] : report.component_scores) {
        html << R"(<tr>
            <td>)" << component << R"(</td>
            <td>)" << std::fixed << std::setprecision(1) << coverage << R"(%</td>
            <td>)" << (coverage >= 100.0 ? "Complete" : "Incomplete") << R"(</td>
        </tr>)";
    }

    html << R"(</table>)";

    // Add recommendations if any
    if (!report.recommendations.empty()) {
        html << R"(
    <h2>Recommendations</h2>
    <ol>
        )";

        for (const auto& rec : report.recommendations) {
            html << R"(<li>)" << rec << R"(</li>)";
        }

        html << R"(</ol>)";
    }

    html << R"(
</body>
</html>)";

    return html.str();
}

std::string AutomatedRequirementsCoverageReporter::generateJSONReport(const AutomatedCoverageReport& report) {
    Json::Value root;
    Json::StreamWriterBuilder builder;

    root["report_id"] = report.report_id;
    root["generation_timestamp"] = formatTimestamp(report.generation_timestamp);
    root["project_name"] = report.project_name;
    root["certification_standard"] = report.certification_standard;
    root["certification_ready"] = report.certification_ready;
    root["executive_summary"] = report.executive_summary;

    // Current metrics
    Json::Value metrics;
    metrics["overall_coverage"] = report.current_metrics.overall_coverage;
    metrics["requirements_coverage"] = report.current_metrics.requirements_coverage;
    metrics["test_coverage"] = report.current_metrics.test_coverage;
    metrics["structural_coverage"] = report.current_metrics.structural_coverage;
    metrics["verification_coverage"] = report.current_metrics.verification_coverage;
    metrics["total_requirements"] = report.current_metrics.total_requirements;
    metrics["traced_requirements"] = report.current_metrics.traced_requirements;
    metrics["verified_requirements"] = report.current_metrics.verified_requirements;
    metrics["untested_requirements"] = report.current_metrics.untested_requirements;
    root["current_metrics"] = metrics;

    // Component coverage
    Json::Value components;
    for (const auto& [comp, coverage] : report.component_scores) {
        components[comp] = coverage;
    }
    root["component_coverage"] = components;

    // Gaps
    Json::Value gaps(Json::arrayValue);
    for (const auto& gap : report.identified_gaps) {
        Json::Value gap_obj;
        gap_obj["gap_id"] = gap.gap_id;
        gap_obj["gap_type"] = gap.gap_type;
        gap_obj["requirement_id"] = gap.requirement_id;
        gap_obj["description"] = gap.description;
        gap_obj["severity"] = gap.severity;
        gap_obj["estimated_effort"] = gap.estimated_effort;

        Json::Value recs(Json::arrayValue);
        for (const auto& rec : gap.recommendations) {
            recs.append(rec);
        }
        gap_obj["recommendations"] = recs;

        gaps.append(gap_obj);
    }
    root["identified_gaps"] = gaps;

    // Alerts
    Json::Value alerts(Json::arrayValue);
    for (const auto& alert : report.active_alerts) {
        Json::Value alert_obj;
        alert_obj["alert_id"] = alert.alert_id;
        alert_obj["timestamp"] = formatTimestamp(alert.timestamp);
        alert_obj["alert_type"] = alert.alert_type;
        alert_obj["severity"] = alert.severity;
        alert_obj["description"] = alert.description;
        alert_obj["current_coverage"] = alert.current_coverage;
        alert_obj["threshold"] = alert.threshold;

        Json::Value actions(Json::arrayValue);
        for (const auto& action : alert.actions_required) {
            actions.append(action);
        }
        alert_obj["actions_required"] = actions;

        alerts.append(alert_obj);
    }
    root["active_alerts"] = alerts;

    // Recommendations
    Json::Value recommendations(Json::arrayValue);
    for (const auto& rec : report.recommendations) {
        recommendations.append(rec);
    }
    root["recommendations"] = recommendations;

    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    std::stringstream ss;
    writer->write(root, &ss);

    return ss.str();
}

void AutomatedRequirementsCoverageReporter::persistMetrics(const CoverageMetrics& metrics) {
    // Save metrics to persistent storage (implementation depends on storage backend)
    // For now, keep in memory

    // Limit history size
    if (metrics_history_.size() > 10000) {
        metrics_history_.erase(metrics_history_.begin());
    }
}

void AutomatedRequirementsCoverageReporter::loadHistoricalMetrics() {
    // Load metrics from persistent storage (implementation depends on storage backend)
    // For now, start with empty history
}

// Helper functions

std::string AutomatedRequirementsCoverageReporter::formatTimestamp(
    const std::chrono::system_clock::time_point& tp) {
    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::string AutomatedRequirementsCoverageReporter::toLower(const std::string& str) {
    std::string result = str;
    std::transform(result.begin(), result.end(), result.begin(), ::tolower);
    return result;
}

} // namespace certification
} // namespace ap