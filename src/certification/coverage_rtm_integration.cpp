/**
 * @file coverage_rtm_integration.cpp
 * @brief Implementation of coverage and requirements traceability integration
 */

#include "coverage_rtm_integration.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <iomanip>
#include <json/json.h>

namespace ap {
namespace certification {

CoverageRTMIntegration::CoverageRTMIntegration()
    : last_sync_time_(std::chrono::system_clock::now()) {
}

CoverageRTMIntegration::~CoverageRTMIntegration() {
}

StatusCode CoverageRTMIntegration::initialize(
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm,
    std::shared_ptr<StructuralCoverageAnalyzer> structural_analyzer,
    std::shared_ptr<MCDCCoverageToolAdapter> mcdc_adapter,
    std::shared_ptr<DO178CDecisionCoverageTool> decision_tool) {

    if (!rtm || !structural_analyzer) {
        return StatusCode::INVALID_PARAMETER;
    }

    rtm_ = rtm;
    structural_analyzer_ = structural_analyzer;
    mcdc_adapter_ = mcdc_adapter;
    decision_tool_ = decision_tool;

    // Clear caches
    requirement_coverage_cache_.clear();
    test_case_mappings_.clear();
    file_to_requirements_.clear();

    return StatusCode::OK;
}

size_t CoverageRTMIntegration::synchronizeCoverageData() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    size_t updated_count = 0;

    // Get all requirements from RTM
    auto system_reqs = rtm_->getRequirementsByType(RequirementType::SYSTEM_LEVEL);
    auto sw_high_reqs = rtm_->getRequirementsByType(RequirementType::SOFTWARE_HIGH_LEVEL);
    auto sw_low_reqs = rtm_->getRequirementsByType(RequirementType::SOFTWARE_LOW_LEVEL);

    std::vector<RequirementRecord> all_requirements;
    all_requirements.insert(all_requirements.end(), system_reqs.begin(), system_reqs.end());
    all_requirements.insert(all_requirements.end(), sw_high_reqs.begin(), sw_high_reqs.end());
    all_requirements.insert(all_requirements.end(), sw_low_reqs.begin(), sw_low_reqs.end());

    // Update coverage for each requirement
    for (const auto& req : all_requirements) {
        updateRequirementCoverage(req.id);
        updated_count++;
    }

    // Map code coverage to requirements
    mapCodeCoverageToRequirements();

    last_sync_time_ = std::chrono::system_clock::now();

    return updated_count;
}

void CoverageRTMIntegration::updateRequirementCoverage(const std::string& requirement_id) {
    auto req_opt = rtm_->getRequirement(requirement_id);
    if (!req_opt) {
        return;
    }

    RequirementCoverageStatus status;
    status.requirement_id = requirement_id;
    status.requirement_title = req_opt->title;
    status.type = req_opt->type;
    status.dal_level = req_opt->dal;

    // Get implementing files for this requirement
    status.implementing_files = std::set<std::string>(
        req_opt->implementing_components.begin(),
        req_opt->implementing_components.end());

    // Get test cases for this requirement
    auto test_cases = rtm_->getVerifyingTests(requirement_id);
    status.covering_test_cases = std::set<std::string>(
        test_cases.begin(), test_cases.end());

    // Calculate coverage from implementing files
    if (structural_analyzer_) {
        double total_statement = 0.0;
        double total_decision = 0.0;
        double total_function = 0.0;
        size_t file_count = 0;

        for (const auto& file : status.implementing_files) {
            auto file_coverage = structural_analyzer_->getFileCoverage(file);
            total_statement += file_coverage.statement_coverage_percent;
            total_decision += file_coverage.decision_coverage_percent;
            total_function += file_coverage.function_coverage_percent;
            file_count++;

            // Track line coverage
            std::vector<size_t> covered_lines;
            // In production, would get actual covered lines from analyzer
            status.file_line_coverage[file] = covered_lines;
        }

        if (file_count > 0) {
            status.statement_coverage = total_statement / file_count;
            status.decision_coverage = total_decision / file_count;
            status.function_coverage = total_function / file_count;
        }
    }

    // Get MC/DC coverage if available
    if (mcdc_adapter_ && decision_tool_) {
        // Aggregate MC/DC coverage for requirement's code
        double total_mcdc = 0.0;
        size_t decision_count = 0;

        for (const auto& file : status.implementing_files) {
            auto component_metrics = decision_tool_->getComponentMetrics(file);
            if (component_metrics.total_decisions > 0) {
                total_mcdc += (component_metrics.fully_covered_compound_decisions * 100.0) /
                             component_metrics.compound_decisions;
                decision_count++;
            }
        }

        if (decision_count > 0) {
            status.mcdc_coverage = total_mcdc / decision_count;
        }
    }

    // Check if meets DAL requirements
    status.meets_dal_requirements = meetsDALCoverageRequirements(status, status.dal_level);

    // Identify coverage gaps
    if (!status.meets_dal_requirements) {
        if (status.statement_coverage < 100.0) {
            status.coverage_gaps.push_back("Statement coverage below 100%");
        }
        if (status.dal_level <= DesignAssuranceLevel::DAL_B && status.decision_coverage < 100.0) {
            status.coverage_gaps.push_back("Decision coverage below 100% (required for DAL A/B)");
        }
        if (status.dal_level == DesignAssuranceLevel::DAL_A && status.mcdc_coverage < 100.0) {
            status.coverage_gaps.push_back("MC/DC coverage below 100% (required for DAL A)");
        }
    }

    // Update cache
    requirement_coverage_cache_[requirement_id] = status;
}

bool CoverageRTMIntegration::meetsDALCoverageRequirements(
    const RequirementCoverageStatus& status,
    DesignAssuranceLevel dal) const {

    switch (dal) {
        case DesignAssuranceLevel::DAL_A:
            return status.statement_coverage >= 100.0 &&
                   status.decision_coverage >= 100.0 &&
                   status.mcdc_coverage >= 100.0;

        case DesignAssuranceLevel::DAL_B:
            return status.statement_coverage >= 100.0 &&
                   status.decision_coverage >= 100.0;

        case DesignAssuranceLevel::DAL_C:
            return status.statement_coverage >= 100.0;

        case DesignAssuranceLevel::DAL_D:
            return true;  // No specific coverage requirements

        default:
            return false;
    }
}

void CoverageRTMIntegration::mapCodeCoverageToRequirements() {
    // Build reverse mapping from files to requirements
    file_to_requirements_.clear();

    for (const auto& [req_id, status] : requirement_coverage_cache_) {
        for (const auto& file : status.implementing_files) {
            file_to_requirements_[file].insert(req_id);
        }
    }
}

RequirementCoverageStatus CoverageRTMIntegration::getRequirementCoverageStatus(
    const std::string& requirement_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = requirement_coverage_cache_.find(requirement_id);
    if (it != requirement_coverage_cache_.end()) {
        return it->second;
    }

    // Return empty status if not found
    return RequirementCoverageStatus{};
}

std::map<std::string, RequirementCoverageStatus>
CoverageRTMIntegration::getAllRequirementsCoverage() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return requirement_coverage_cache_;
}

std::vector<RequirementCoverageStatus>
CoverageRTMIntegration::findNonCompliantRequirements(DesignAssuranceLevel dal_level) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<RequirementCoverageStatus> non_compliant;

    for (const auto& [req_id, status] : requirement_coverage_cache_) {
        if (status.dal_level <= dal_level && !status.meets_dal_requirements) {
            non_compliant.push_back(status);
        }
    }

    return non_compliant;
}

IntegratedCoverageAnalysis CoverageRTMIntegration::performIntegratedAnalysis() {
    IntegratedCoverageAnalysis analysis;

    std::lock_guard<std::mutex> lock(data_mutex_);

    analysis.total_requirements = requirement_coverage_cache_.size();

    // Analyze requirement coverage
    for (const auto& [req_id, status] : requirement_coverage_cache_) {
        // Determine coverage status
        if (status.statement_coverage == 0.0 && status.covering_test_cases.empty()) {
            analysis.uncovered_requirements++;
            analysis.untested_requirements.push_back(req_id);
        } else if (status.meets_dal_requirements) {
            analysis.covered_requirements++;
        } else {
            analysis.partially_covered_requirements++;
            analysis.insufficient_coverage.push_back(req_id + ": " +
                (status.coverage_gaps.empty() ? "Unknown gap" : status.coverage_gaps[0]));
        }

        // Coverage by type
        if (analysis.coverage_by_type.find(status.type) == analysis.coverage_by_type.end()) {
            analysis.coverage_by_type[status.type] = 0.0;
        }
        if (status.statement_coverage > 0.0) {
            analysis.coverage_by_type[status.type] += status.statement_coverage;
        }

        // Coverage by DAL
        if (analysis.coverage_by_dal.find(status.dal_level) == analysis.coverage_by_dal.end()) {
            analysis.coverage_by_dal[status.dal_level] = 0.0;
        }
        if (status.statement_coverage > 0.0) {
            analysis.coverage_by_dal[status.dal_level] += status.statement_coverage;
        }
    }

    // Normalize coverage percentages
    for (auto& [type, coverage] : analysis.coverage_by_type) {
        size_t count = std::count_if(requirement_coverage_cache_.begin(),
                                    requirement_coverage_cache_.end(),
                                    [type](const auto& pair) {
                                        return pair.second.type == type;
                                    });
        if (count > 0) {
            coverage /= count;
        }
    }

    for (auto& [dal, coverage] : analysis.coverage_by_dal) {
        size_t count = std::count_if(requirement_coverage_cache_.begin(),
                                    requirement_coverage_cache_.end(),
                                    [dal](const auto& pair) {
                                        return pair.second.dal_level == dal;
                                    });
        if (count > 0) {
            coverage /= count;
        }
    }

    // Find orphaned code (code without requirements)
    if (structural_analyzer_) {
        // In production, would analyze all source files
        // For now, simplified check
    }

    // Check overall compliance
    analysis.do178c_compliant = analysis.uncovered_requirements == 0 &&
                               analysis.insufficient_coverage.empty();

    if (!analysis.do178c_compliant) {
        if (analysis.uncovered_requirements > 0) {
            analysis.compliance_issues.push_back(
                std::to_string(analysis.uncovered_requirements) + " requirements have no coverage");
        }
        if (!analysis.insufficient_coverage.empty()) {
            analysis.compliance_issues.push_back(
                std::to_string(analysis.insufficient_coverage.size()) +
                " requirements have insufficient coverage for their DAL");
        }
    }

    return analysis;
}

bool CoverageRTMIntegration::generateIntegratedReport(const std::string& output_file,
                                                      const std::string& format) {
    auto analysis = performIntegratedAnalysis();

    if (format == "HTML" || format == "html") {
        std::string report = generateHTMLIntegratedReport(analysis);
        std::ofstream file(output_file);
        if (file.is_open()) {
            file << report;
            file.close();
            return true;
        }
    }

    return false;
}

std::string CoverageRTMIntegration::generateHTMLIntegratedReport(
    const IntegratedCoverageAnalysis& analysis) {

    std::stringstream html;

    // HTML header
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Integrated Coverage-RTM Analysis Report</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1, h2, h3 { color: #333; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin-bottom: 20px; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #4CAF50; color: white; }\n";
    html << ".compliant { color: #28a745; }\n";
    html << ".non-compliant { color: #dc3545; }\n";
    html << ".partial { color: #ffc107; }\n";
    html << "</style>\n</head>\n<body>\n";

    // Report header
    html << "<h1>Integrated Coverage-RTM Analysis Report</h1>\n";
    html << "<p>Generated: " << std::chrono::system_clock::now() << "</p>\n";

    // Executive summary
    html << "<h2>Executive Summary</h2>\n";
    html << "<table>\n";
    html << "<tr><td>Total Requirements</td><td>" << analysis.total_requirements << "</td></tr>\n";
    html << "<tr><td>Fully Covered</td><td class='compliant'>" << analysis.covered_requirements << "</td></tr>\n";
    html << "<tr><td>Partially Covered</td><td class='partial'>" << analysis.partially_covered_requirements << "</td></tr>\n";
    html << "<tr><td>Not Covered</td><td class='non-compliant'>" << analysis.uncovered_requirements << "</td></tr>\n";
    html << "<tr><td>DO-178C Compliance</td><td class='" << (analysis.do178c_compliant ? "compliant" : "non-compliant") << "'>"
         << (analysis.do178c_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "</td></tr>\n";
    html << "</table>\n";

    // Coverage by requirement type
    html << "<h2>Coverage by Requirement Type</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Type</th><th>Average Coverage</th></tr>\n";
    for (const auto& [type, coverage] : analysis.coverage_by_type) {
        std::string type_str;
        switch (type) {
            case RequirementType::SYSTEM_LEVEL: type_str = "System Level"; break;
            case RequirementType::SOFTWARE_HIGH_LEVEL: type_str = "Software High Level"; break;
            case RequirementType::SOFTWARE_LOW_LEVEL: type_str = "Software Low Level"; break;
            default: type_str = "Other"; break;
        }
        html << "<tr><td>" << type_str << "</td><td>"
             << std::fixed << std::setprecision(2) << coverage << "%</td></tr>\n";
    }
    html << "</table>\n";

    // Coverage by DAL level
    html << "<h2>Coverage by DAL Level</h2>\n";
    html << "<table>\n";
    html << "<tr><th>DAL Level</th><th>Average Coverage</th></tr>\n";
    for (const auto& [dal, coverage] : analysis.coverage_by_dal) {
        std::string dal_str = "DAL ";
        switch (dal) {
            case DesignAssuranceLevel::DAL_A: dal_str += "A"; break;
            case DesignAssuranceLevel::DAL_B: dal_str += "B"; break;
            case DesignAssuranceLevel::DAL_C: dal_str += "C"; break;
            default: dal_str += "D"; break;
        }
        html << "<tr><td>" << dal_str << "</td><td>"
             << std::fixed << std::setprecision(2) << coverage << "%</td></tr>\n";
    }
    html << "</table>\n";

    // Compliance issues
    if (!analysis.compliance_issues.empty()) {
        html << "<h2>Compliance Issues</h2>\n";
        html << "<ul class='non-compliant'>\n";
        for (const auto& issue : analysis.compliance_issues) {
            html << "<li>" << issue << "</li>\n";
        }
        html << "</ul>\n";
    }

    // Untested requirements
    if (!analysis.untested_requirements.empty()) {
        html << "<h2>Requirements Without Tests</h2>\n";
        html << "<ul>\n";
        size_t count = 0;
        for (const auto& req : analysis.untested_requirements) {
            if (count++ >= 20) {
                html << "<li>... and " << (analysis.untested_requirements.size() - 20) << " more</li>\n";
                break;
            }
            html << "<li>" << req << "</li>\n";
        }
        html << "</ul>\n";
    }

    html << "</body>\n</html>\n";

    return html.str();
}

bool CoverageRTMIntegration::generateRequirementCoverageMatrix(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        return false;
    }

    // HTML matrix
    file << "<!DOCTYPE html>\n<html>\n<head>\n";
    file << "<title>Requirement Coverage Matrix</title>\n";
    file << "<style>\n";
    file << "table { border-collapse: collapse; font-size: 12px; }\n";
    file << "th, td { border: 1px solid black; padding: 4px; }\n";
    file << "th { background: #ddd; position: sticky; top: 0; }\n";
    file << ".covered { background: #d4f4dd; }\n";
    file << ".partial { background: #fff3cd; }\n";
    file << ".uncovered { background: #f8d7da; }\n";
    file << "</style>\n</head>\n<body>\n";

    file << "<h1>Requirement Coverage Matrix</h1>\n";
    file << "<table>\n";
    file << "<tr><th>Requirement ID</th><th>Title</th><th>Type</th><th>DAL</th>";
    file << "<th>Statement</th><th>Decision</th><th>MC/DC</th><th>Tests</th><th>Status</th></tr>\n";

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [req_id, status] : requirement_coverage_cache_) {
        file << "<tr>";
        file << "<td>" << req_id << "</td>";
        file << "<td>" << status.requirement_title << "</td>";

        // Type
        std::string type_str;
        switch (status.type) {
            case RequirementType::SYSTEM_LEVEL: type_str = "SYS"; break;
            case RequirementType::SOFTWARE_HIGH_LEVEL: type_str = "SWH"; break;
            case RequirementType::SOFTWARE_LOW_LEVEL: type_str = "SWL"; break;
            default: type_str = "OTH"; break;
        }
        file << "<td>" << type_str << "</td>";

        // DAL
        file << "<td>DAL ";
        switch (status.dal_level) {
            case DesignAssuranceLevel::DAL_A: file << "A"; break;
            case DesignAssuranceLevel::DAL_B: file << "B"; break;
            case DesignAssuranceLevel::DAL_C: file << "C"; break;
            default: file << "D"; break;
        }
        file << "</td>";

        // Coverage metrics
        auto format_coverage = [](double coverage) -> std::string {
            if (coverage >= 100.0) return "covered";
            if (coverage > 0.0) return "partial";
            return "uncovered";
        };

        file << "<td class='" << format_coverage(status.statement_coverage) << "'>"
             << std::fixed << std::setprecision(1) << status.statement_coverage << "%</td>";
        file << "<td class='" << format_coverage(status.decision_coverage) << "'>"
             << std::fixed << std::setprecision(1) << status.decision_coverage << "%</td>";
        file << "<td class='" << format_coverage(status.mcdc_coverage) << "'>"
             << std::fixed << std::setprecision(1) << status.mcdc_coverage << "%</td>";

        // Test count
        file << "<td>" << status.covering_test_cases.size() << "</td>";

        // Overall status
        file << "<td class='" << (status.meets_dal_requirements ? "covered" : "uncovered") << "'>"
             << (status.meets_dal_requirements ? "PASS" : "FAIL") << "</td>";

        file << "</tr>\n";
    }

    file << "</table>\n";
    file << "</body>\n</html>\n";

    file.close();
    return true;
}

std::vector<std::string> CoverageRTMIntegration::validateBidirectionalTraceability() {
    std::vector<std::string> issues;

    // Check requirements -> code -> coverage
    for (const auto& [req_id, status] : requirement_coverage_cache_) {
        // Requirements with implementation but no tests
        if (!status.implementing_files.empty() && status.covering_test_cases.empty()) {
            issues.push_back("Requirement " + req_id + " has implementation but no tests");
        }

        // Requirements with tests but no implementation
        if (status.implementing_files.empty() && !status.covering_test_cases.empty()) {
            issues.push_back("Requirement " + req_id + " has tests but no implementation");
        }

        // Requirements with implementation but no coverage
        if (!status.implementing_files.empty() && status.statement_coverage == 0.0) {
            issues.push_back("Requirement " + req_id + " implementation has no coverage");
        }
    }

    // Check for orphaned tests
    for (const auto& [test_id, mapping] : test_case_mappings_) {
        if (mapping.covered_requirements.empty()) {
            issues.push_back("Test case " + test_id + " does not trace to any requirement");
        }
    }

    return issues;
}

// RequirementCoverageGapAnalyzer implementation

RequirementCoverageGapAnalyzer::GapAnalysisReport
RequirementCoverageGapAnalyzer::analyzeGaps(const CoverageRTMIntegration& integration,
                                           DesignAssuranceLevel dal_level) {

    GapAnalysisReport report;
    auto all_coverage = integration.getAllRequirementsCoverage();

    size_t total_applicable = 0;
    size_t gaps_found = 0;

    for (const auto& [req_id, status] : all_coverage) {
        if (status.dal_level > dal_level) {
            continue;  // Skip requirements with lower criticality
        }

        total_applicable++;

        // Check for completely uncovered requirements
        if (status.statement_coverage == 0.0) {
            report.uncovered_requirements.push_back(req_id);
            gaps_found++;
            continue;
        }

        // Check for partial coverage
        if (status.statement_coverage < 100.0 ||
            (dal_level <= DesignAssuranceLevel::DAL_B && status.decision_coverage < 100.0)) {
            report.partially_covered_requirements.push_back(req_id);
            gaps_found++;
        }

        // Check MC/DC for DAL A
        if (dal_level == DesignAssuranceLevel::DAL_A && status.mcdc_coverage < 100.0) {
            report.missing_mcdc_requirements.push_back(req_id);
        }

        // Check decision coverage for DAL A/B
        if (dal_level <= DesignAssuranceLevel::DAL_B && status.decision_coverage < 100.0) {
            report.missing_decision_requirements.push_back(req_id);
        }
    }

    // Calculate gap percentage
    if (total_applicable > 0) {
        report.overall_gap_percentage = (gaps_found * 100.0) / total_applicable;
    }

    // Generate test suggestions
    for (const auto& req_id : report.uncovered_requirements) {
        report.suggested_tests[req_id].push_back(
            "Create unit tests for requirement " + req_id);
        report.suggested_tests[req_id].push_back(
            "Add integration tests to verify requirement " + req_id);
    }

    return report;
}

// RequirementCoverageValidator implementation

std::vector<std::string> RequirementCoverageValidator::validateCompleteness(
    const CoverageRTMIntegration& integration) {

    std::vector<std::string> errors;
    auto all_coverage = integration.getAllRequirementsCoverage();

    // Check for requirements without any traceability
    for (const auto& [req_id, status] : all_coverage) {
        if (status.implementing_files.empty() && status.covering_test_cases.empty()) {
            errors.push_back("Requirement " + req_id + " has no implementation or test traces");
        }

        // Safety-critical requirements must have coverage
        if (status.type == RequirementType::SAFETY && status.statement_coverage < 100.0) {
            errors.push_back("Safety requirement " + req_id + " does not have 100% coverage");
        }
    }

    return errors;
}

std::vector<std::string> RequirementCoverageValidator::validateDO178CCompliance(
    const CoverageRTMIntegration& integration,
    DesignAssuranceLevel dal_level) {

    std::vector<std::string> violations;
    auto all_coverage = integration.getAllRequirementsCoverage();

    for (const auto& [req_id, status] : all_coverage) {
        if (status.dal_level > dal_level) {
            continue;
        }

        // Check Table A-7 objectives
        switch (dal_level) {
            case DesignAssuranceLevel::DAL_A:
                if (status.mcdc_coverage < 100.0) {
                    violations.push_back("Requirement " + req_id +
                        " fails DO-178C Table A-7.3 (MC/DC required for DAL A)");
                }
                // Fall through to check decision coverage
                [[fallthrough]];

            case DesignAssuranceLevel::DAL_B:
                if (status.decision_coverage < 100.0) {
                    violations.push_back("Requirement " + req_id +
                        " fails DO-178C Table A-7.2 (Decision coverage required for DAL A/B)");
                }
                // Fall through to check statement coverage
                [[fallthrough]];

            case DesignAssuranceLevel::DAL_C:
                if (status.statement_coverage < 100.0) {
                    violations.push_back("Requirement " + req_id +
                        " fails DO-178C Table A-7.1 (Statement coverage required)");
                }
                break;

            default:
                break;
        }

        // Check for verification evidence
        if (status.covering_test_cases.empty()) {
            violations.push_back("Requirement " + req_id +
                " lacks verification evidence (no test cases)");
        }
    }

    return violations;
}

// CoverageRTMSynchronizer implementation

CoverageRTMSynchronizer::CoverageRTMSynchronizer()
    : running_(false) {
    current_status_.sync_active = false;
    current_status_.requirements_updated = 0;
    current_status_.tests_mapped = 0;
}

CoverageRTMSynchronizer::~CoverageRTMSynchronizer() {
    stopSynchronization();
}

void CoverageRTMSynchronizer::startSynchronization(
    std::shared_ptr<CoverageRTMIntegration> integration,
    std::chrono::seconds sync_interval) {

    integration_ = integration;
    sync_interval_ = sync_interval;
    running_ = true;

    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        current_status_.sync_active = true;
    }

    sync_thread_ = std::thread(&CoverageRTMSynchronizer::syncLoop, this);
}

void CoverageRTMSynchronizer::stopSynchronization() {
    running_ = false;

    if (sync_thread_.joinable()) {
        sync_thread_.join();
    }

    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        current_status_.sync_active = false;
    }
}

void CoverageRTMSynchronizer::syncLoop() {
    while (running_) {
        // Perform synchronization
        size_t updated = integration_->synchronizeCoverageData();

        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            current_status_.last_sync = std::chrono::system_clock::now();
            current_status_.requirements_updated = updated;
        }

        // Notify callbacks
        for (const auto& callback : callbacks_) {
            callback(updated);
        }

        // Wait for next sync
        std::this_thread::sleep_for(sync_interval_);
    }
}

void CoverageRTMSynchronizer::onSyncComplete(std::function<void(size_t)> callback) {
    callbacks_.push_back(callback);
}

CoverageRTMSynchronizer::SyncStatus CoverageRTMSynchronizer::getStatus() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return current_status_;
}

} // namespace certification
} // namespace ap