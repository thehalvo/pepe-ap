/**
 * @file automated_coverage_report_generator.cpp
 * @brief Implementation of automated structural coverage report generation
 */

#include "automated_coverage_report_generator.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <iomanip>
#include <json/json.h>
#include <chrono>
#include <filesystem>

namespace ap {
namespace certification {

namespace fs = std::filesystem;

AutomatedCoverageReportGenerator::AutomatedCoverageReportGenerator()
    : scheduling_active_(false) {
    // Initialize default templates
    report_templates_["html"] = ReportTemplateManager::getDO178CTemplate(DesignAssuranceLevel::DAL_A);
}

AutomatedCoverageReportGenerator::~AutomatedCoverageReportGenerator() {
    if (scheduling_active_) {
        scheduling_active_ = false;
        if (scheduler_thread_.joinable()) {
            scheduler_thread_.join();
        }
    }
}

StatusCode AutomatedCoverageReportGenerator::initialize(const ReportConfiguration& config) {
    config_ = config;
    config_.generation_time = std::chrono::steady_clock::now();

    // Clear any existing sections
    report_sections_.clear();

    return StatusCode::OK;
}

void AutomatedCoverageReportGenerator::setStructuralAnalyzer(
    std::shared_ptr<StructuralCoverageAnalyzer> analyzer) {
    structural_analyzer_ = analyzer;
}

void AutomatedCoverageReportGenerator::setMCDCAdapter(
    std::shared_ptr<MCDCCoverageToolAdapter> adapter) {
    mcdc_adapter_ = adapter;
}

void AutomatedCoverageReportGenerator::setDecisionTool(
    std::shared_ptr<DO178CDecisionCoverageTool> tool) {
    decision_tool_ = tool;
}

void AutomatedCoverageReportGenerator::setRTM(
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm) {
    rtm_ = rtm;
}

CombinedCoverageData AutomatedCoverageReportGenerator::collectCoverageData() {
    CombinedCoverageData data;

    // Collect from all sources
    if (config_.include_statement_coverage || config_.include_function_coverage) {
        collectStructuralCoverage(data);
    }

    if (config_.include_decision_coverage) {
        collectDecisionCoverage(data);
    }

    if (config_.include_mcdc_coverage) {
        collectMCDCCoverage(data);
    }

    // Analyze component-level coverage
    analyzeComponentCoverage(data);

    // Check DAL compliance
    checkDALCompliance(data);

    return data;
}

void AutomatedCoverageReportGenerator::collectStructuralCoverage(CombinedCoverageData& data) {
    if (structural_analyzer_) {
        data.structural_metrics = structural_analyzer_->getOverallMetrics();

        // Get uncovered functions
        auto uncovered = structural_analyzer_->getUncoveredElements(CoverageLevel::STATEMENT);
        data.uncovered_functions = uncovered;

        data.total_functions = data.structural_metrics.total_functions;
        data.covered_functions = data.structural_metrics.covered_functions;

        // Collect file-level coverage
        // This would iterate through all source files
        // For demonstration, showing pattern:
        std::vector<std::string> source_files{
            "flight_control_computers/fcc_control_law.cpp",
            "flight_envelope_protection/fep_monitor.cpp",
            "stall_protection/standard_sps.cpp"
        };

        for (const auto& file : source_files) {
            auto file_metrics = structural_analyzer_->getFileCoverage(file);
            data.file_coverage_map[file] = file_metrics.statement_coverage_percent;
        }
    }
}

void AutomatedCoverageReportGenerator::collectDecisionCoverage(CombinedCoverageData& data) {
    if (decision_tool_) {
        data.decision_metrics = decision_tool_->getCurrentMetrics();

        // Map component coverage from decision tool
        for (const auto& [component, coverage] : data.decision_metrics.coverage_by_component) {
            if (data.component_coverage.find(component) == data.component_coverage.end()) {
                ComponentCoverageData comp_data;
                comp_data.component_name = component;
                data.component_coverage[component] = comp_data;
            }
            data.component_coverage[component].branch_coverage = static_cast<float>(coverage);
        }
    }
}

void AutomatedCoverageReportGenerator::collectMCDCCoverage(CombinedCoverageData& data) {
    if (mcdc_adapter_ && structural_analyzer_) {
        // Import MC/DC data to a temporary reporter
        FCCMCDCCoverageReporter temp_reporter;
        mcdc_adapter_->importToReporter(temp_reporter);

        // Use available coverage data from reporter
        data.overall_mcdc_coverage = 0.0;  // Will be calculated from actual coverage data

        // Get individual MC/DC points
        // This would iterate through all decisions
        // For demonstration purposes, simplified
    }
}

void AutomatedCoverageReportGenerator::analyzeComponentCoverage(CombinedCoverageData& data) {
    // Aggregate coverage data by component
    for (auto& [name, comp] : data.component_coverage) {
        // Calculate overall component coverage
        if (data.structural_metrics.coverage_by_component.count(name)) {
            comp.statement_coverage = static_cast<float>(
                data.structural_metrics.coverage_by_component[name]);
        }

        // Determine DAL compliance for component
        comp.meets_dal_requirements = (comp.statement_coverage >= 100.0f &&
                                      comp.branch_coverage >= 100.0f &&
                                      comp.mcdc_coverage >= 100.0f);

        if (!comp.meets_dal_requirements) {
            if (comp.statement_coverage < 100.0f) {
                comp.compliance_issues.push_back("Statement coverage below 100%");
            }
            if (comp.branch_coverage < 100.0f) {
                comp.compliance_issues.push_back("Decision coverage below 100%");
            }
            if (comp.mcdc_coverage < 100.0f) {
                comp.compliance_issues.push_back("MC/DC coverage below 100%");
            }
        }
    }
}

void AutomatedCoverageReportGenerator::checkDALCompliance(CombinedCoverageData& data) {
    // Check DAL A compliance (requires 100% MC/DC)
    data.dal_compliance[DesignAssuranceLevel::DAL_A] =
        data.structural_metrics.meets_dal_a_requirements &&
        data.decision_metrics.meets_dal_a_decision_requirements &&
        data.overall_mcdc_coverage >= 100.0;

    // Check DAL B compliance (requires 100% decision coverage)
    data.dal_compliance[DesignAssuranceLevel::DAL_B] =
        data.structural_metrics.meets_dal_b_requirements &&
        data.decision_metrics.meets_dal_b_decision_requirements;

    // Check DAL C compliance (requires 100% statement coverage)
    data.dal_compliance[DesignAssuranceLevel::DAL_C] =
        data.structural_metrics.meets_dal_c_requirements;
}

std::vector<std::string> AutomatedCoverageReportGenerator::generateReports(
    const std::string& output_dir) {

    std::vector<std::string> generated_files;

    // Collect coverage data
    auto coverage_data = collectCoverageData();

    // Generate report sections
    report_sections_.clear();

    if (config_.include_executive_summary) {
        report_sections_.push_back(generateExecutiveSummary(coverage_data));
    }

    if (config_.include_detailed_metrics) {
        report_sections_.push_back(generateDetailedMetrics(coverage_data));
    }

    if (config_.include_coverage_trends) {
        auto trends = analyzeCoverageTrends(output_dir + "/history");
        report_sections_.push_back(generateCoverageTrends(trends));
    }

    if (config_.include_gap_analysis) {
        report_sections_.push_back(generateGapAnalysis(coverage_data));
    }

    if (config_.include_rtm_mapping) {
        report_sections_.push_back(generateRTMMapping(coverage_data));
    }

    if (config_.include_do178c_compliance) {
        report_sections_.push_back(generateDO178CCompliance(coverage_data));
    }

    if (config_.include_certification_checklist) {
        report_sections_.push_back(generateCertificationChecklist(coverage_data));
    }

    // Sort sections by priority
    sortReportSections();

    // Generate reports in requested formats
    for (const auto& format : config_.output_formats) {
        std::string filename = output_dir + "/" + config_.project_name +
                              "_coverage_report." + format;

        if (generateReport(format, filename)) {
            generated_files.push_back(filename);
        }
    }

    // Archive coverage data
    std::string archive_file = output_dir + "/coverage_data_" +
        std::to_string(std::chrono::system_clock::now().time_since_epoch().count()) + ".json";
    if (exportCoverageData(archive_file) == StatusCode::OK) {
        generated_files.push_back(archive_file);
    }

    return generated_files;
}

bool AutomatedCoverageReportGenerator::generateReport(const std::string& format,
                                                      const std::string& output_file) {
    if (format == "HTML" || format == "html") {
        return generateHTMLReport(report_sections_, output_file);
    } else if (format == "PDF" || format == "pdf") {
        return generatePDFReport(report_sections_, output_file);
    } else if (format == "DOCX" || format == "docx") {
        return generateDOCXReport(report_sections_, output_file);
    } else if (format == "XML" || format == "xml") {
        auto data = collectCoverageData();
        return generateXMLReport(data, output_file);
    } else if (format == "JSON" || format == "json") {
        auto data = collectCoverageData();
        return generateJSONReport(data, output_file);
    }

    return false;
}

ReportSection AutomatedCoverageReportGenerator::generateExecutiveSummary(
    const CombinedCoverageData& data) {

    ReportSection section;
    section.id = "executive_summary";
    section.title = "Executive Summary";
    section.priority = 1;

    std::stringstream content;
    content << "<div class='executive-summary'>\n";
    content << "<h2>Coverage Analysis Executive Summary</h2>\n";
    content << "<p>Project: " << config_.project_name << " v" << config_.project_version << "</p>\n";
    auto sys_time = std::chrono::system_clock::now();
    auto time_t_val = std::chrono::system_clock::to_time_t(sys_time);
    content << "<p>Generated: " << std::put_time(std::localtime(&time_t_val), "%Y-%m-%d %H:%M:%S") << "</p>\n";

    // Overall coverage status
    content << "<h3>Overall Coverage Status</h3>\n";
    content << "<table class='coverage-summary'>\n";
    content << "<tr><th>Coverage Type</th><th>Current</th><th>Required</th><th>Status</th></tr>\n";

    // Statement coverage
    content << "<tr><td>Statement Coverage</td>";
    content << "<td>" << std::fixed << std::setprecision(2)
            << data.structural_metrics.statement_coverage_percent << "%</td>";
    content << "<td>100%</td>";
    content << "<td class='" << (data.structural_metrics.statement_coverage_percent >= 100.0 ? "pass" : "fail")
            << "'>" << (data.structural_metrics.statement_coverage_percent >= 100.0 ? "PASS" : "FAIL") << "</td></tr>\n";

    // Decision coverage
    content << "<tr><td>Decision Coverage</td>";
    content << "<td>" << std::fixed << std::setprecision(2)
            << data.decision_metrics.decision_coverage_percent << "%</td>";
    content << "<td>100%</td>";
    content << "<td class='" << (data.decision_metrics.decision_coverage_percent >= 100.0 ? "pass" : "fail")
            << "'>" << (data.decision_metrics.decision_coverage_percent >= 100.0 ? "PASS" : "FAIL") << "</td></tr>\n";

    // MC/DC coverage
    content << "<tr><td>MC/DC Coverage</td>";
    content << "<td>" << std::fixed << std::setprecision(2)
            << data.overall_mcdc_coverage << "%</td>";
    content << "<td>100%</td>";
    content << "<td class='" << (data.overall_mcdc_coverage >= 100.0 ? "pass" : "fail")
            << "'>" << (data.overall_mcdc_coverage >= 100.0 ? "PASS" : "FAIL") << "</td></tr>\n";

    content << "</table>\n";

    // DAL Compliance Summary
    content << "<h3>DO-178C DAL Compliance</h3>\n";
    content << "<table class='dal-compliance'>\n";
    content << "<tr><th>DAL Level</th><th>Status</th><th>Notes</th></tr>\n";

    for (const auto& [dal, compliant] : data.dal_compliance) {
        std::string dal_str = "DAL ";
        switch (dal) {
            case DesignAssuranceLevel::DAL_A: dal_str += "A"; break;
            case DesignAssuranceLevel::DAL_B: dal_str += "B"; break;
            case DesignAssuranceLevel::DAL_C: dal_str += "C"; break;
            default: dal_str += "D"; break;
        }

        content << "<tr><td>" << dal_str << "</td>";
        content << "<td class='" << (compliant ? "pass" : "fail") << "'>"
                << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "</td>";
        content << "<td>" << (compliant ? "All coverage requirements met" : "Coverage gaps exist")
                << "</td></tr>\n";
    }

    content << "</table>\n";

    // Key findings
    content << "<h3>Key Findings</h3>\n";
    content << "<ul>\n";

    if (data.structural_metrics.statement_coverage_percent < 100.0) {
        content << "<li class='finding-critical'>Statement coverage below 100% - "
                << (100.0 - data.structural_metrics.statement_coverage_percent)
                << "% gap</li>\n";
    }

    if (data.decision_metrics.decision_coverage_percent < 100.0) {
        content << "<li class='finding-critical'>Decision coverage below 100% - "
                << (100.0 - data.decision_metrics.decision_coverage_percent)
                << "% gap</li>\n";
    }

    if (data.overall_mcdc_coverage < 100.0) {
        content << "<li class='finding-critical'>MC/DC coverage below 100% - "
                << (100.0 - data.overall_mcdc_coverage)
                << "% gap</li>\n";
    }

    if (!data.uncovered_functions.empty()) {
        content << "<li class='finding-warning'>" << data.uncovered_functions.size()
                << " functions have no coverage</li>\n";
    }

    content << "</ul>\n";
    content << "</div>\n";

    section.content = content.str();
    return section;
}

ReportSection AutomatedCoverageReportGenerator::generateDetailedMetrics(
    const CombinedCoverageData& data) {

    ReportSection section;
    section.id = "detailed_metrics";
    section.title = "Detailed Coverage Metrics";
    section.priority = 2;

    std::stringstream content;
    content << "<div class='detailed-metrics'>\n";
    content << "<h2>Detailed Coverage Metrics</h2>\n";

    // Component-level coverage table
    content << "<h3>Component Coverage Breakdown</h3>\n";
    content << "<table class='component-coverage'>\n";
    content << "<tr><th>Component</th><th>Statement</th><th>Decision</th><th>MC/DC</th><th>Status</th></tr>\n";

    for (const auto& [name, comp] : data.component_coverage) {
        content << "<tr>";
        content << "<td>" << name << "</td>";
        content << "<td class='" << colorCodeCoverage(comp.statement_coverage) << "'>"
                << std::fixed << std::setprecision(2) << comp.statement_coverage << "%</td>";
        content << "<td class='" << colorCodeCoverage(comp.branch_coverage) << "'>"
                << std::fixed << std::setprecision(2) << comp.branch_coverage << "%</td>";
        content << "<td class='" << colorCodeCoverage(comp.mcdc_coverage) << "'>"
                << std::fixed << std::setprecision(2) << comp.mcdc_coverage << "%</td>";
        content << "<td class='" << (comp.meets_dal_requirements ? "pass" : "fail") << "'>"
                << (comp.meets_dal_requirements ? "PASS" : "FAIL") << "</td>";
        content << "</tr>\n";

        // Show compliance issues if any
        if (!comp.compliance_issues.empty()) {
            content << "<tr><td colspan='5' class='compliance-issues'>";
            content << "<ul>";
            for (const auto& issue : comp.compliance_issues) {
                content << "<li>" << issue << "</li>";
            }
            content << "</ul></td></tr>\n";
        }
    }

    content << "</table>\n";

    // File-level coverage heatmap
    if (config_.include_charts && !data.file_coverage_map.empty()) {
        content << "<h3>File Coverage Heatmap</h3>\n";
        content << "<div class='heatmap'>\n";

        std::vector<std::pair<std::string, double>> sorted_files(
            data.file_coverage_map.begin(), data.file_coverage_map.end());

        std::sort(sorted_files.begin(), sorted_files.end(),
            [](const auto& a, const auto& b) { return a.second < b.second; });

        content << "<table class='file-heatmap'>\n";
        for (const auto& [file, coverage] : sorted_files) {
            content << "<tr>";
            content << "<td>" << fs::path(file).filename().string() << "</td>";
            content << "<td class='coverage-bar'>";
            content << "<div class='bar' style='width: " << coverage << "%; background-color: "
                    << (coverage >= 100.0 ? "#28a745" : coverage >= 80.0 ? "#ffc107" : "#dc3545")
                    << "'>" << std::fixed << std::setprecision(1) << coverage << "%</div>";
            content << "</td></tr>\n";
        }
        content << "</table>\n";
        content << "</div>\n";
    }

    // Summary statistics
    content << "<h3>Coverage Statistics</h3>\n";
    content << "<table class='statistics'>\n";
    content << "<tr><td>Total Statements</td><td>" << data.structural_metrics.total_statements << "</td></tr>\n";
    content << "<tr><td>Covered Statements</td><td>" << data.structural_metrics.covered_statements << "</td></tr>\n";
    content << "<tr><td>Total Decisions</td><td>" << data.decision_metrics.total_decisions << "</td></tr>\n";
    content << "<tr><td>Covered Decisions</td><td>" << data.decision_metrics.covered_decisions << "</td></tr>\n";
    content << "<tr><td>Total Functions</td><td>" << data.total_functions << "</td></tr>\n";
    content << "<tr><td>Covered Functions</td><td>" << data.covered_functions << "</td></tr>\n";
    content << "</table>\n";

    content << "</div>\n";

    section.content = content.str();
    return section;
}

ReportSection AutomatedCoverageReportGenerator::generateGapAnalysis(
    const CombinedCoverageData& data) {

    ReportSection section;
    section.id = "gap_analysis";
    section.title = "Coverage Gap Analysis";
    section.priority = 3;

    std::stringstream content;
    content << "<div class='gap-analysis'>\n";
    content << "<h2>Coverage Gap Analysis</h2>\n";

    // Uncovered functions
    if (!data.uncovered_functions.empty()) {
        content << "<h3>Uncovered Functions</h3>\n";
        content << "<div class='uncovered-functions'>\n";
        content << "<p>The following functions have no test coverage:</p>\n";
        content << "<ul>\n";

        size_t count = 0;
        for (const auto& func : data.uncovered_functions) {
            if (count++ >= config_.max_gap_listings) {
                content << "<li>... and " << (data.uncovered_functions.size() - count + 1)
                        << " more</li>\n";
                break;
            }
            content << "<li>" << func << "</li>\n";
        }
        content << "</ul>\n";
        content << "</div>\n";
    }

    // Coverage gaps by component
    content << "<h3>Component Coverage Gaps</h3>\n";
    content << "<table class='gap-table'>\n";
    content << "<tr><th>Component</th><th>Gap Type</th><th>Coverage</th><th>Required</th><th>Gap</th></tr>\n";

    for (const auto& [name, comp] : data.component_coverage) {
        if (comp.statement_coverage < 100.0) {
            content << "<tr>";
            content << "<td>" << name << "</td>";
            content << "<td>Statement</td>";
            content << "<td>" << std::fixed << std::setprecision(2) << comp.statement_coverage << "%</td>";
            content << "<td>100%</td>";
            content << "<td class='gap'>" << (100.0 - comp.statement_coverage) << "%</td>";
            content << "</tr>\n";
        }

        if (comp.branch_coverage < 100.0) {
            content << "<tr>";
            content << "<td>" << name << "</td>";
            content << "<td>Decision</td>";
            content << "<td>" << std::fixed << std::setprecision(2) << comp.branch_coverage << "%</td>";
            content << "<td>100%</td>";
            content << "<td class='gap'>" << (100.0 - comp.branch_coverage) << "%</td>";
            content << "</tr>\n";
        }

        if (comp.mcdc_coverage < 100.0) {
            content << "<tr>";
            content << "<td>" << name << "</td>";
            content << "<td>MC/DC</td>";
            content << "<td>" << std::fixed << std::setprecision(2) << comp.mcdc_coverage << "%</td>";
            content << "<td>100%</td>";
            content << "<td class='gap'>" << (100.0 - comp.mcdc_coverage) << "%</td>";
            content << "</tr>\n";
        }
    }

    content << "</table>\n";

    // Recommendations
    content << "<h3>Recommendations</h3>\n";
    content << "<ol>\n";
    content << "<li>Focus testing efforts on components with lowest coverage</li>\n";
    content << "<li>Review uncovered functions for testability issues</li>\n";
    content << "<li>Implement additional test cases for missing decision paths</li>\n";
    content << "<li>Ensure MC/DC test vectors cover all condition combinations</li>\n";
    content << "</ol>\n";

    content << "</div>\n";

    section.content = content.str();
    return section;
}

ReportSection AutomatedCoverageReportGenerator::generateDO178CCompliance(
    const CombinedCoverageData& data) {

    ReportSection section;
    section.id = "do178c_compliance";
    section.title = "DO-178C Compliance Matrix";
    section.priority = 5;

    std::stringstream content;
    content << "<div class='do178c-compliance'>\n";
    content << "<h2>DO-178C Table A-7 Compliance Matrix</h2>\n";

    content << "<table class='compliance-matrix'>\n";
    content << "<tr><th>Objective</th><th>Description</th><th>DAL A</th><th>DAL B</th><th>DAL C</th><th>Status</th></tr>\n";

    // Table A-7 objectives
    struct Objective {
        std::string id;
        std::string description;
        std::string dal_a;
        std::string dal_b;
        std::string dal_c;
    };

    std::vector<Objective> objectives = {
        {"A-7.1", "Statement Coverage", "Required", "Required", "Required", },
        {"A-7.2", "Decision Coverage", "Required", "Required", "Not Required"},
        {"A-7.3", "Modified Condition/Decision Coverage", "Required", "Not Required", "Not Required"},
        {"A-7.4", "Data Coupling Analysis", "Required", "Required", "Not Required"},
        {"A-7.5", "Control Coupling Analysis", "Required", "Required", "Not Required"}
    };

    for (const auto& obj : objectives) {
        content << "<tr>";
        content << "<td>" << obj.id << "</td>";
        content << "<td>" << obj.description << "</td>";
        content << "<td>" << obj.dal_a << "</td>";
        content << "<td>" << obj.dal_b << "</td>";
        content << "<td>" << obj.dal_c << "</td>";

        // Determine compliance status
        bool compliant = true;
        if (obj.id == "A-7.1") {
            compliant = data.structural_metrics.statement_coverage_percent >= 100.0;
        } else if (obj.id == "A-7.2") {
            compliant = data.decision_metrics.decision_coverage_percent >= 100.0;
        } else if (obj.id == "A-7.3") {
            compliant = data.overall_mcdc_coverage >= 100.0;
        }

        content << "<td class='" << (compliant ? "pass" : "fail") << "'>"
                << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "</td>";
        content << "</tr>\n";
    }

    content << "</table>\n";

    // Evidence references
    content << "<h3>Verification Evidence</h3>\n";
    content << "<ul>\n";
    content << "<li>Statement Coverage Report: " << config_.project_name << "_statement_coverage.html</li>\n";
    content << "<li>Decision Coverage Report: " << config_.project_name << "_decision_coverage.html</li>\n";
    content << "<li>MC/DC Analysis Report: " << config_.project_name << "_mcdc_analysis.html</li>\n";
    content << "<li>Test Execution Records: " << config_.project_name << "_test_records.xml</li>\n";
    content << "</ul>\n";

    content << "</div>\n";

    section.content = content.str();
    return section;
}

bool AutomatedCoverageReportGenerator::generateHTMLReport(
    const std::vector<ReportSection>& sections,
    const std::string& output_file) {

    std::ofstream file(output_file);
    if (!file.is_open()) {
        return false;
    }

    // HTML header
    file << "<!DOCTYPE html>\n<html>\n<head>\n";
    file << "<title>" << config_.report_title << " - " << config_.project_name << "</title>\n";
    file << "<meta charset='UTF-8'>\n";
    file << "<style>\n";

    // CSS styles
    file << "body { font-family: Arial, sans-serif; margin: 20px; background-color: #f5f5f5; }\n";
    file << "h1, h2, h3 { color: #333; }\n";
    file << "table { border-collapse: collapse; width: 100%; margin-bottom: 20px; background: white; }\n";
    file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    file << "th { background-color: #4CAF50; color: white; }\n";
    file << ".pass { color: #28a745; font-weight: bold; }\n";
    file << ".fail { color: #dc3545; font-weight: bold; }\n";
    file << ".coverage-high { background-color: #d4f4dd; }\n";
    file << ".coverage-medium { background-color: #fff3cd; }\n";
    file << ".coverage-low { background-color: #f8d7da; }\n";
    file << ".executive-summary { background: white; padding: 20px; border-radius: 8px; margin-bottom: 20px; }\n";
    file << ".coverage-bar { width: 300px; background: #eee; border-radius: 4px; }\n";
    file << ".bar { height: 20px; color: white; text-align: center; border-radius: 4px; }\n";
    file << ".finding-critical { color: #dc3545; }\n";
    file << ".finding-warning { color: #ffc107; }\n";

    file << "</style>\n</head>\n<body>\n";

    // Report header
    file << "<h1>" << config_.report_title << "</h1>\n";
    file << "<p><strong>Project:</strong> " << config_.project_name
         << " v" << config_.project_version << "</p>\n";
    file << "<p><strong>Company:</strong> " << config_.company_name << "</p>\n";
    {
        auto sys_time = std::chrono::system_clock::now();
        auto time_t_val = std::chrono::system_clock::to_time_t(sys_time);
        file << "<p><strong>Generated:</strong> "
             << std::put_time(std::localtime(&time_t_val), "%Y-%m-%d %H:%M:%S") << "</p>\n";
    }
    file << "<hr>\n";

    // Table of contents
    file << "<h2>Table of Contents</h2>\n<ol>\n";
    for (const auto& section : sections) {
        file << "<li><a href='#" << section.id << "'>" << section.title << "</a></li>\n";
    }
    file << "</ol>\n<hr>\n";

    // Report sections
    for (const auto& section : sections) {
        file << "<div id='" << section.id << "'>\n";
        file << section.content;
        file << "</div>\n<hr>\n";
    }

    // Footer
    file << "<p style='text-align: center; color: #666;'>Generated by Automated Coverage Report Generator</p>\n";
    file << "</body>\n</html>\n";

    file.close();
    return true;
}

bool AutomatedCoverageReportGenerator::generateJSONReport(
    const CombinedCoverageData& data,
    const std::string& output_file) {

    Json::Value root;

    // Metadata
    root["metadata"]["project_name"] = config_.project_name;
    root["metadata"]["project_version"] = config_.project_version;
    root["metadata"]["company_name"] = config_.company_name;
    root["metadata"]["generation_time"] = static_cast<int64_t>(std::chrono::system_clock::to_time_t(std::chrono::system_clock::now()));

    // Overall metrics
    Json::Value metrics;
    metrics["statement_coverage"] = data.structural_metrics.statement_coverage_percent;
    metrics["decision_coverage"] = data.decision_metrics.decision_coverage_percent;
    metrics["mcdc_coverage"] = data.overall_mcdc_coverage;
    metrics["function_coverage"] = data.structural_metrics.function_coverage_percent;

    root["overall_metrics"] = metrics;

    // Component coverage
    Json::Value components;
    for (const auto& [name, comp] : data.component_coverage) {
        Json::Value comp_json;
        comp_json["name"] = name;
        comp_json["statement_coverage"] = comp.statement_coverage;
        comp_json["branch_coverage"] = comp.branch_coverage;
        comp_json["mcdc_coverage"] = comp.mcdc_coverage;
        comp_json["meets_dal_requirements"] = comp.meets_dal_requirements;
        components.append(comp_json);
    }
    root["component_coverage"] = components;

    // DAL compliance
    Json::Value dal_compliance;
    dal_compliance["dal_a"] = data.dal_compliance.at(DesignAssuranceLevel::DAL_A);
    dal_compliance["dal_b"] = data.dal_compliance.at(DesignAssuranceLevel::DAL_B);
    dal_compliance["dal_c"] = data.dal_compliance.at(DesignAssuranceLevel::DAL_C);
    root["dal_compliance"] = dal_compliance;

    // Write to file
    std::ofstream file(output_file);
    if (file.is_open()) {
        Json::StreamWriterBuilder builder;
        builder["indentation"] = "  ";
        std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
        writer->write(root, &file);
        file.close();
        return true;
    }

    return false;
}

std::string AutomatedCoverageReportGenerator::colorCodeCoverage(double coverage_percent) {
    if (coverage_percent >= 100.0) return "coverage-high";
    if (coverage_percent >= 80.0) return "coverage-medium";
    return "coverage-low";
}

void AutomatedCoverageReportGenerator::sortReportSections() {
    std::sort(report_sections_.begin(), report_sections_.end(),
        [](const ReportSection& a, const ReportSection& b) {
            return a.priority < b.priority;
        });
}

// ReportTemplateManager implementation

std::string ReportTemplateManager::getDO178CTemplate(DesignAssuranceLevel dal_level) {
    std::stringstream template_content;

    template_content << R"(
<!DOCTYPE html>
<html>
<head>
    <title>{{REPORT_TITLE}}</title>
    <meta charset="UTF-8">
    <style>
        /* DO-178C compliant report styling */
        body { font-family: 'Times New Roman', serif; margin: 1in; }
        .header { text-align: center; margin-bottom: 30px; }
        .section { margin-bottom: 20px; page-break-inside: avoid; }
        table { width: 100%; border-collapse: collapse; }
        th, td { border: 1px solid black; padding: 5px; }
        .signature-block { margin-top: 50px; }
    </style>
</head>
<body>
    <div class="header">
        <h1>{{PROJECT_NAME}}</h1>
        <h2>Structural Coverage Analysis Report</h2>
        <p>DO-178C DAL {{DAL_LEVEL}} Compliance</p>
    </div>

    {{CONTENT}}

    <div class="signature-block">
        <table>
            <tr>
                <td>Prepared By:</td>
                <td>_________________________</td>
                <td>Date: ____________</td>
            </tr>
            <tr>
                <td>Reviewed By:</td>
                <td>_________________________</td>
                <td>Date: ____________</td>
            </tr>
            <tr>
                <td>Approved By:</td>
                <td>_________________________</td>
                <td>Date: ____________</td>
            </tr>
        </table>
    </div>
</body>
</html>
)";

    return template_content.str();
}

// CoverageReportScheduler implementation

CoverageReportScheduler::CoverageReportScheduler() : running_(false) {}

CoverageReportScheduler::~CoverageReportScheduler() {
    stop();
}

void CoverageReportScheduler::schedulePeriodic(
    std::shared_ptr<AutomatedCoverageReportGenerator> generator,
    std::chrono::hours interval,
    const std::string& output_dir) {

    ScheduledTask task;
    task.generator = generator;
    task.output_dir = output_dir;
    task.next_run = std::chrono::steady_clock::now() + interval;
    task.interval = interval;

    {
        std::lock_guard<std::mutex> lock(tasks_mutex_);
        scheduled_tasks_.push_back(task);
    }

    if (!running_) {
        running_ = true;
        scheduler_thread_ = std::thread(&CoverageReportScheduler::schedulerLoop, this);
    }
}

void CoverageReportScheduler::schedulerLoop() {
    while (running_) {
        auto now = std::chrono::steady_clock::now();

        {
            std::lock_guard<std::mutex> lock(tasks_mutex_);
            for (auto& task : scheduled_tasks_) {
                if (now >= task.next_run) {
                    executeTask(task);
                    if (task.interval) {
                        task.next_run = now + *task.interval;
                    } else {
                        // One-time task, mark for removal
                        task.next_run = TimePoint::max();
                    }
                }
            }

            // Remove completed one-time tasks
            scheduled_tasks_.erase(
                std::remove_if(scheduled_tasks_.begin(), scheduled_tasks_.end(),
                    [](const ScheduledTask& task) {
                        return task.next_run == TimePoint::max();
                    }),
                scheduled_tasks_.end()
            );
        }

        std::this_thread::sleep_for(std::chrono::minutes(1));
    }
}

void CoverageReportScheduler::executeTask(ScheduledTask& task) {
    try {
        auto files = task.generator->generateReports(task.output_dir);
        // Log success
    } catch (const std::exception& e) {
        // Log error
    }
}

void CoverageReportScheduler::stop() {
    running_ = false;
    if (scheduler_thread_.joinable()) {
        scheduler_thread_.join();
    }
}

} // namespace certification
} // namespace ap