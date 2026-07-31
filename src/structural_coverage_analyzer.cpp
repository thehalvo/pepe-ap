#include "structural_coverage_analyzer.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <regex>
#include <algorithm>
#include <iomanip>
#include <ctime>
#include <json/json.h>

namespace ap {
namespace certification {

namespace fs = std::filesystem;

StructuralCoverageAnalyzer::StructuralCoverageAnalyzer() 
    : analysis_timestamp_(std::chrono::system_clock::now()) {
}

StructuralCoverageAnalyzer::~StructuralCoverageAnalyzer() = default;

StatusCode StructuralCoverageAnalyzer::initialize(
    const std::string& project_name, 
    DesignAssuranceLevel dal_level) {
    
    project_name_ = project_name;
    dal_level_ = dal_level;
    analysis_timestamp_ = std::chrono::system_clock::now();
    
    std::cout << "Structural Coverage Analyzer initialized for project: " << project_name_
              << " with DAL " << static_cast<char>('A' + static_cast<int>(dal_level)) << std::endl;
    
    return StatusCode::SUCCESS;
}

size_t StructuralCoverageAnalyzer::importCodeStructure(const std::string& source_directory) {
    size_t elements_imported = 0;
    
    // C++ source file extensions
    std::vector<std::string> extensions = {".cpp", ".cc", ".cxx", ".h", ".hpp", ".hxx"};
    
    for (const auto& entry : fs::recursive_directory_iterator(source_directory)) {
        if (entry.is_regular_file()) {
            const auto& path = entry.path();
            
            // Check if it's a source file
            bool is_source = false;
            for (const auto& ext : extensions) {
                if (path.extension() == ext) {
                    is_source = true;
                    break;
                }
            }
            
            if (is_source) {
                parseSourceFile(path.string());
                elements_imported++;
            }
        }
    }
    
    return elements_imported;
}

void StructuralCoverageAnalyzer::parseSourceFile(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        return;
    }
    
    std::string line;
    size_t line_number = 0;
    std::string current_function;
    
    // Simple patterns for detecting code elements
    std::regex function_pattern(R"(^\s*(?:void|int|bool|double|float|auto)\s+(\w+)\s*\()");
    std::regex if_pattern(R"(^\s*if\s*\()");
    std::regex while_pattern(R"(^\s*while\s*\()");
    std::regex for_pattern(R"(^\s*for\s*\()");
    std::regex switch_pattern(R"(^\s*switch\s*\()");
    
    while (std::getline(file, line)) {
        line_number++;
        
        // Skip empty lines and comments
        if (line.empty() || line.find("//") == 0) {
            continue;
        }
        
        // Check for function definition
        std::smatch match;
        if (std::regex_search(line, match, function_pattern)) {
            current_function = match[1].str();
            
            CodeElement element;
            element.id = file_path + ":" + std::to_string(line_number) + ":func:" + current_function;
            element.file_path = file_path;
            element.start_line = line_number;
            element.end_line = line_number; // Will be updated
            element.function_name = current_function;
            element.element_type = "function";
            element.is_executable = true;
            element.is_reachable = true;
            
            code_elements_[element.id] = element;
        }
        
        // Check for decision points
        if (std::regex_search(line, if_pattern) || 
            std::regex_search(line, while_pattern) ||
            std::regex_search(line, for_pattern) ||
            std::regex_search(line, switch_pattern)) {
            
            CodeElement element;
            element.id = file_path + ":" + std::to_string(line_number) + ":decision";
            element.file_path = file_path;
            element.start_line = line_number;
            element.end_line = line_number;
            element.function_name = current_function;
            element.element_type = "decision";
            element.is_executable = true;
            element.is_reachable = true;
            
            code_elements_[element.id] = element;
        }
        
        // Track statements (simplified - any line with semicolon)
        if (line.find(';') != std::string::npos) {
            CodeElement element;
            element.id = file_path + ":" + std::to_string(line_number) + ":statement";
            element.file_path = file_path;
            element.start_line = line_number;
            element.end_line = line_number;
            element.function_name = current_function;
            element.element_type = "statement";
            element.is_executable = true;
            element.is_reachable = true;
            
            code_elements_[element.id] = element;
        }
    }
}

StatusCode StructuralCoverageAnalyzer::recordCoverageExecution(
    const CoverageExecution& execution) {
    
    // Verify element exists
    if (code_elements_.find(execution.element_id) == code_elements_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    coverage_executions_.push_back(execution);
    element_to_tests_[execution.element_id].insert(execution.test_case_id);
    
    return StatusCode::SUCCESS;
}

StructuralCoverageMetrics StructuralCoverageAnalyzer::getOverallMetrics() const {
    StructuralCoverageMetrics metrics{};
    
    // Count elements by type
    for (const auto& [id, element] : code_elements_) {
        if (element.element_type == "statement") {
            metrics.total_statements++;
            if (isElementCovered(id)) {
                metrics.covered_statements++;
            }
        } else if (element.element_type == "decision") {
            metrics.total_decisions++;
            if (isElementCovered(id)) {
                metrics.covered_decisions++;
            }
        } else if (element.element_type == "function") {
            metrics.total_functions++;
            if (isElementCovered(id)) {
                metrics.covered_functions++;
            }
        }
    }
    
    // Calculate percentages
    metrics.statement_coverage_percent = calculateCoveragePercent(
        metrics.covered_statements, metrics.total_statements);
    metrics.decision_coverage_percent = calculateCoveragePercent(
        metrics.covered_decisions, metrics.total_decisions);
    metrics.function_coverage_percent = calculateCoveragePercent(
        metrics.covered_functions, metrics.total_functions);
    
    // MC/DC coverage (if integrated with MC/DC reporter)
    if (mcdc_reporter_) {
        auto mcdc_stats = mcdc_reporter_->getOverallStatistics();
        metrics.total_conditions = mcdc_stats.total_conditions;
        metrics.covered_conditions = mcdc_stats.independent_conditions_shown;
        metrics.condition_coverage_percent = mcdc_stats.condition_coverage_percentage;
        metrics.mcdc_coverage_percent = mcdc_stats.overall_coverage_percentage;
    }
    
    // Check DAL compliance
    metrics.meets_dal_a_requirements = 
        (metrics.statement_coverage_percent == 100.0) &&
        (metrics.decision_coverage_percent == 100.0) &&
        (metrics.mcdc_coverage_percent == 100.0);
    
    metrics.meets_dal_b_requirements = 
        (metrics.statement_coverage_percent == 100.0) &&
        (metrics.decision_coverage_percent == 100.0);
    
    metrics.meets_dal_c_requirements = 
        (metrics.statement_coverage_percent == 100.0);
    
    return metrics;
}

bool StructuralCoverageAnalyzer::meetsDalRequirements(DesignAssuranceLevel dal) const {
    auto metrics = getOverallMetrics();
    
    switch (dal) {
        case DesignAssuranceLevel::DAL_A:
            return metrics.meets_dal_a_requirements;
        case DesignAssuranceLevel::DAL_B:
            return metrics.meets_dal_b_requirements;
        case DesignAssuranceLevel::DAL_C:
            return metrics.meets_dal_c_requirements;
        case DesignAssuranceLevel::DAL_D:
        case DesignAssuranceLevel::DAL_E:
            return true; // No structural coverage required
        default:
            return false;
    }
}

std::vector<CoverageGap> StructuralCoverageAnalyzer::findCoverageGaps(
    DesignAssuranceLevel dal) const {
    
    std::vector<CoverageGap> gaps;
    
    // Find uncovered statements
    if (dal <= DesignAssuranceLevel::DAL_C) {
        for (const auto& [id, element] : code_elements_) {
            if (element.element_type == "statement" && !isElementCovered(id)) {
                CoverageGap gap;
                gap.element_id = id;
                gap.file_path = element.file_path;
                gap.line_number = element.start_line;
                gap.description = "Uncovered statement in " + element.function_name;
                gap.gap_type = "uncovered_statement";
                gap.required_dal = dal;
                gap.suggested_test = suggestTestCase(element);
                gaps.push_back(gap);
            }
        }
    }
    
    // Find uncovered decisions
    if (dal <= DesignAssuranceLevel::DAL_B) {
        for (const auto& [id, element] : code_elements_) {
            if (element.element_type == "decision" && !isElementCovered(id)) {
                CoverageGap gap;
                gap.element_id = id;
                gap.file_path = element.file_path;
                gap.line_number = element.start_line;
                gap.description = "Uncovered decision in " + element.function_name;
                gap.gap_type = "uncovered_decision";
                gap.required_dal = dal;
                gap.suggested_test = suggestTestCase(element);
                gaps.push_back(gap);
            }
        }
    }
    
    // Find missing MC/DC pairs
    if (dal == DesignAssuranceLevel::DAL_A && mcdc_reporter_) {
        auto uncovered_decisions = mcdc_reporter_->getUncoveredDecisions();
        for (const auto& decision_id : uncovered_decisions) {
            auto missing_tests = mcdc_reporter_->getMissingTestCases(decision_id);
            for (const auto& test_desc : missing_tests) {
                CoverageGap gap;
                gap.element_id = decision_id;
                gap.description = "Missing MC/DC test case: " + test_desc;
                gap.gap_type = "missing_mcdc_pair";
                gap.required_dal = dal;
                gap.suggested_test = test_desc;
                gaps.push_back(gap);
            }
        }
    }
    
    return gaps;
}

bool StructuralCoverageAnalyzer::generateStructuralCoverageReport(
    const std::string& output_file) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        auto metrics = getOverallMetrics();
        auto time_t = std::chrono::system_clock::to_time_t(analysis_timestamp_);
        
        // HTML Report
        file << "<!DOCTYPE html>\n<html>\n<head>\n";
        file << "<title>Structural Coverage Analysis Report - " << project_name_ << "</title>\n";
        file << "<style>\n";
        file << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
        file << "h1, h2, h3 { color: #333; }\n";
        file << ".metric { display: inline-block; margin: 10px; padding: 15px; ";
        file << "border: 1px solid #ddd; border-radius: 5px; }\n";
        file << ".metric-value { font-size: 24px; font-weight: bold; }\n";
        file << ".pass { color: green; }\n";
        file << ".fail { color: red; }\n";
        file << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
        file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
        file << "th { background-color: #f2f2f2; }\n";
        file << ".coverage-bar { width: 200px; height: 20px; background: #f0f0f0; ";
        file << "border: 1px solid #ccc; position: relative; }\n";
        file << ".coverage-fill { height: 100%; background: #4CAF50; }\n";
        file << "</style>\n</head>\n<body>\n";
        
        // Header
        file << "<h1>Structural Coverage Analysis Report</h1>\n";
        file << "<p><strong>Project:</strong> " << project_name_ << "</p>\n";
        file << "<p><strong>DAL Level:</strong> " 
             << static_cast<char>('A' + static_cast<int>(dal_level_)) << "</p>\n";
        file << "<p><strong>Analysis Date:</strong> " 
             << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << "</p>\n";
        
        // Coverage Summary
        file << "<h2>Coverage Summary</h2>\n";
        file << "<div>\n";
        
        // Statement Coverage
        file << "<div class='metric'>\n";
        file << "<h3>Statement Coverage</h3>\n";
        file << "<div class='metric-value " 
             << (metrics.statement_coverage_percent == 100.0 ? "pass" : "fail") << "'>"
             << std::fixed << std::setprecision(1) << metrics.statement_coverage_percent << "%</div>\n";
        file << "<p>" << metrics.covered_statements << "/" << metrics.total_statements << " statements</p>\n";
        file << "</div>\n";
        
        // Decision Coverage
        file << "<div class='metric'>\n";
        file << "<h3>Decision Coverage</h3>\n";
        file << "<div class='metric-value "
             << (metrics.decision_coverage_percent == 100.0 ? "pass" : "fail") << "'>"
             << std::fixed << std::setprecision(1) << metrics.decision_coverage_percent << "%</div>\n";
        file << "<p>" << metrics.covered_decisions << "/" << metrics.total_decisions << " decisions</p>\n";
        file << "</div>\n";
        
        // MC/DC Coverage
        if (dal_level_ == DesignAssuranceLevel::DAL_A) {
            file << "<div class='metric'>\n";
            file << "<h3>MC/DC Coverage</h3>\n";
            file << "<div class='metric-value "
                 << (metrics.mcdc_coverage_percent == 100.0 ? "pass" : "fail") << "'>"
                 << std::fixed << std::setprecision(1) << metrics.mcdc_coverage_percent << "%</div>\n";
            file << "<p>" << metrics.covered_conditions << "/" << metrics.total_conditions << " conditions</p>\n";
            file << "</div>\n";
        }
        
        // Function Coverage
        file << "<div class='metric'>\n";
        file << "<h3>Function Coverage</h3>\n";
        file << "<div class='metric-value "
             << (metrics.function_coverage_percent == 100.0 ? "pass" : "fail") << "'>"
             << std::fixed << std::setprecision(1) << metrics.function_coverage_percent << "%</div>\n";
        file << "<p>" << metrics.covered_functions << "/" << metrics.total_functions << " functions</p>\n";
        file << "</div>\n";
        
        file << "</div>\n";
        
        // DO-178C Compliance
        file << "<h2>DO-178C Compliance Status</h2>\n";
        file << "<table>\n";
        file << "<tr><th>DAL Level</th><th>Requirements</th><th>Status</th></tr>\n";
        
        // DAL A
        file << "<tr><td>DAL A</td><td>100% Statement + Decision + MC/DC</td><td class='"
             << (metrics.meets_dal_a_requirements ? "pass" : "fail") << "'>"
             << (metrics.meets_dal_a_requirements ? "PASS" : "FAIL") << "</td></tr>\n";
        
        // DAL B
        file << "<tr><td>DAL B</td><td>100% Statement + Decision</td><td class='"
             << (metrics.meets_dal_b_requirements ? "pass" : "fail") << "'>"
             << (metrics.meets_dal_b_requirements ? "PASS" : "FAIL") << "</td></tr>\n";
        
        // DAL C
        file << "<tr><td>DAL C</td><td>100% Statement</td><td class='"
             << (metrics.meets_dal_c_requirements ? "pass" : "fail") << "'>"
             << (metrics.meets_dal_c_requirements ? "PASS" : "FAIL") << "</td></tr>\n";
        
        file << "</table>\n";
        
        // Coverage Gaps
        auto gaps = findCoverageGaps(dal_level_);
        if (!gaps.empty()) {
            file << "<h2>Coverage Gaps (" << gaps.size() << " found)</h2>\n";
            file << "<table>\n";
            file << "<tr><th>File</th><th>Line</th><th>Type</th><th>Description</th></tr>\n";
            
            for (const auto& gap : gaps) {
                file << "<tr>\n";
                file << "<td>" << gap.file_path << "</td>\n";
                file << "<td>" << gap.line_number << "</td>\n";
                file << "<td>" << gap.gap_type << "</td>\n";
                file << "<td>" << gap.description << "</td>\n";
                file << "</tr>\n";
            }
            
            file << "</table>\n";
        }
        
        // File Coverage Details
        file << "<h2>Coverage by File</h2>\n";
        file << "<table>\n";
        file << "<tr><th>File</th><th>Statements</th><th>Decisions</th><th>Functions</th></tr>\n";
        
        // Group elements by file
        std::map<std::string, StructuralCoverageMetrics> file_metrics;
        for (const auto& [id, element] : code_elements_) {
            auto& fm = file_metrics[element.file_path];
            
            if (element.element_type == "statement") {
                fm.total_statements++;
                if (isElementCovered(id)) fm.covered_statements++;
            } else if (element.element_type == "decision") {
                fm.total_decisions++;
                if (isElementCovered(id)) fm.covered_decisions++;
            } else if (element.element_type == "function") {
                fm.total_functions++;
                if (isElementCovered(id)) fm.covered_functions++;
            }
        }
        
        for (const auto& [file_path, fm] : file_metrics) {
            file << "<tr>\n";
            file << "<td>" << file_path << "</td>\n";
            file << "<td>" << fm.covered_statements << "/" << fm.total_statements << "</td>\n";
            file << "<td>" << fm.covered_decisions << "/" << fm.total_decisions << "</td>\n";
            file << "<td>" << fm.covered_functions << "/" << fm.total_functions << "</td>\n";
            file << "</tr>\n";
        }
        
        file << "</table>\n";
        
        file << "</body>\n</html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating coverage report: " << e.what() << std::endl;
        return false;
    }
}

bool StructuralCoverageAnalyzer::isElementCovered(const std::string& element_id) const {
    return element_to_tests_.find(element_id) != element_to_tests_.end() &&
           !element_to_tests_.at(element_id).empty();
}

double StructuralCoverageAnalyzer::calculateCoveragePercent(size_t covered, size_t total) const {
    if (total == 0) return 100.0;
    return (static_cast<double>(covered) / total) * 100.0;
}

std::string StructuralCoverageAnalyzer::suggestTestCase(const CodeElement& element) const {
    std::stringstream suggestion;
    
    if (element.element_type == "statement") {
        suggestion << "Add test case to execute statement at line " 
                   << element.start_line << " in function " << element.function_name;
    } else if (element.element_type == "decision") {
        suggestion << "Add test cases for both true and false outcomes of decision at line "
                   << element.start_line << " in function " << element.function_name;
    } else if (element.element_type == "function") {
        suggestion << "Add test case to call function " << element.function_name;
    }
    
    return suggestion.str();
}

// CoverageReportFormatter implementation
std::string CoverageReportFormatter::formatAsHTMLTable(
    const StructuralCoverageMetrics& metrics) {
    
    std::stringstream html;
    
    html << "<table class='coverage-metrics'>\n";
    html << "<tr><th>Metric</th><th>Covered</th><th>Total</th><th>Percentage</th></tr>\n";
    
    // Statement coverage
    html << "<tr><td>Statements</td>";
    html << "<td>" << metrics.covered_statements << "</td>";
    html << "<td>" << metrics.total_statements << "</td>";
    html << "<td>" << std::fixed << std::setprecision(1) 
         << metrics.statement_coverage_percent << "%</td></tr>\n";
    
    // Decision coverage
    html << "<tr><td>Decisions</td>";
    html << "<td>" << metrics.covered_decisions << "</td>";
    html << "<td>" << metrics.total_decisions << "</td>";
    html << "<td>" << std::fixed << std::setprecision(1) 
         << metrics.decision_coverage_percent << "%</td></tr>\n";
    
    // MC/DC coverage
    html << "<tr><td>MC/DC</td>";
    html << "<td>" << metrics.covered_mcdc_pairs << "</td>";
    html << "<td>" << metrics.total_mcdc_pairs << "</td>";
    html << "<td>" << std::fixed << std::setprecision(1) 
         << metrics.mcdc_coverage_percent << "%</td></tr>\n";
    
    // Function coverage
    html << "<tr><td>Functions</td>";
    html << "<td>" << metrics.covered_functions << "</td>";
    html << "<td>" << metrics.total_functions << "</td>";
    html << "<td>" << std::fixed << std::setprecision(1) 
         << metrics.function_coverage_percent << "%</td></tr>\n";
    
    html << "</table>\n";
    
    return html.str();
}

bool CoverageReportFormatter::createDO178CComplianceMatrix(
    const StructuralCoverageAnalyzer& analyzer,
    const std::string& output_file) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        file << "<!DOCTYPE html>\n<html>\n<head>\n";
        file << "<title>DO-178C Table A-7 Compliance Matrix</title>\n";
        file << "<style>\n";
        file << "table { border-collapse: collapse; width: 100%; }\n";
        file << "th, td { border: 1px solid black; padding: 8px; text-align: center; }\n";
        file << "th { background-color: #4CAF50; color: white; }\n";
        file << ".pass { background-color: #d4edda; }\n";
        file << ".fail { background-color: #f8d7da; }\n";
        file << ".na { background-color: #e7e7e7; }\n";
        file << "</style>\n</head>\n<body>\n";
        
        file << "<h1>DO-178C Table A-7 Structural Coverage Compliance</h1>\n";
        file << "<table>\n";
        file << "<tr><th>Coverage Type</th><th>DAL A</th><th>DAL B</th><th>DAL C</th>";
        file << "<th>DAL D</th><th>DAL E</th></tr>\n";
        
        auto metrics = analyzer.getOverallMetrics();
        
        // Statement Coverage
        file << "<tr><td>Statement Coverage</td>";
        file << "<td class='" << (metrics.statement_coverage_percent == 100.0 ? "pass" : "fail") 
             << "'>Required (100%)</td>";
        file << "<td class='" << (metrics.statement_coverage_percent == 100.0 ? "pass" : "fail") 
             << "'>Required (100%)</td>";
        file << "<td class='" << (metrics.statement_coverage_percent == 100.0 ? "pass" : "fail") 
             << "'>Required (100%)</td>";
        file << "<td class='na'>Not Required</td>";
        file << "<td class='na'>Not Required</td></tr>\n";
        
        // Decision Coverage
        file << "<tr><td>Decision Coverage</td>";
        file << "<td class='" << (metrics.decision_coverage_percent == 100.0 ? "pass" : "fail") 
             << "'>Required (100%)</td>";
        file << "<td class='" << (metrics.decision_coverage_percent == 100.0 ? "pass" : "fail") 
             << "'>Required (100%)</td>";
        file << "<td class='na'>Not Required</td>";
        file << "<td class='na'>Not Required</td>";
        file << "<td class='na'>Not Required</td></tr>\n";
        
        // MC/DC Coverage
        file << "<tr><td>MC/DC Coverage</td>";
        file << "<td class='" << (metrics.mcdc_coverage_percent == 100.0 ? "pass" : "fail") 
             << "'>Required (100%)</td>";
        file << "<td class='na'>Not Required</td>";
        file << "<td class='na'>Not Required</td>";
        file << "<td class='na'>Not Required</td>";
        file << "<td class='na'>Not Required</td></tr>\n";
        
        file << "</table>\n";
        
        // Current coverage values
        file << "<h2>Current Coverage Values</h2>\n";
        file << "<ul>\n";
        file << "<li>Statement Coverage: " << std::fixed << std::setprecision(1) 
             << metrics.statement_coverage_percent << "%</li>\n";
        file << "<li>Decision Coverage: " << std::fixed << std::setprecision(1) 
             << metrics.decision_coverage_percent << "%</li>\n";
        file << "<li>MC/DC Coverage: " << std::fixed << std::setprecision(1) 
             << metrics.mcdc_coverage_percent << "%</li>\n";
        file << "</ul>\n";
        
        file << "</body>\n</html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error creating compliance matrix: " << e.what() << std::endl;
        return false;
    }
}

StatusCode StructuralCoverageAnalyzer::loadCoverageData(const std::string& coverage_dir, CoverageFormat format) {
    switch (format) {
        case CoverageFormat::LCOV:
            return importLCovData(coverage_dir + "/coverage.info");
        case CoverageFormat::GCOV:
            return importGCovData(coverage_dir);
        case CoverageFormat::BULLSEYE:
            return importBullseyeData(coverage_dir + "/test.cov");
        case CoverageFormat::VECTORCAST:
            return importVectorCastData(coverage_dir + "/coverage_data.xml");
        case CoverageFormat::CUSTOM:
            return importCustomCoverageData(coverage_dir + "/coverage.json");
        default:
            return StatusCode::INVALID_ARGUMENT;
    }
}

StructuralCoverageMetrics StructuralCoverageAnalyzer::analyzeCoverage() const {
    return getOverallMetrics();
}

} // namespace certification
} // namespace ap