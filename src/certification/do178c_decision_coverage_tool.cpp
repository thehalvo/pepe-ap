/**
 * @file do178c_decision_coverage_tool.cpp
 * @brief Implementation of automated DO-178C decision coverage measurement
 */

#include "do178c_decision_coverage_tool.h"
#include <fstream>
#include <sstream>
#include <regex>
#include <algorithm>
#include <iomanip>
#include <json/json.h>
#include <thread>

namespace ap {
namespace certification {

// Static instance for runtime hook
DO178CDecisionCoverageTool* DO178CDecisionCoverageTool::instance_ = nullptr;

DO178CDecisionCoverageTool::DO178CDecisionCoverageTool()
    : collection_active_(false) {
    // Set default DAL thresholds for decision coverage
    dal_thresholds_[DesignAssuranceLevel::DAL_A] = 100.0;  // DAL A requires 100% decision coverage
    dal_thresholds_[DesignAssuranceLevel::DAL_B] = 100.0;  // DAL B requires 100% decision coverage
    dal_thresholds_[DesignAssuranceLevel::DAL_C] = 100.0;  // DAL C requires 100% statement coverage
    dal_thresholds_[DesignAssuranceLevel::DAL_D] = 0.0;    // DAL D has no coverage requirements

    instance_ = this;
}

DO178CDecisionCoverageTool::~DO178CDecisionCoverageTool() {
    if (instance_ == this) {
        instance_ = nullptr;
    }
}

StatusCode DO178CDecisionCoverageTool::initialize(const std::string& project_name,
                                                  const std::string& build_path) {
    project_name_ = project_name;
    build_path_ = build_path;

    // Clear any existing data
    decision_points_.clear();
    executions_.clear();
    covered_outcomes_.clear();

    return StatusCode::OK;
}

StatusCode DO178CDecisionCoverageTool::startCoverageCollection(const std::string& test_run_id) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (collection_active_) {
        return StatusCode::ALREADY_ACTIVE;
    }

    current_test_run_ = test_run_id;
    collection_active_ = true;
    executions_.clear();  // Clear previous executions

    return StatusCode::OK;
}

StatusCode DO178CDecisionCoverageTool::stopCoverageCollection() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!collection_active_) {
        return StatusCode::NOT_ACTIVE;
    }

    collection_active_ = false;

    // Notify subscribers of final metrics
    auto metrics = getCurrentMetrics();
    for (const auto& callback : update_callbacks_) {
        callback(metrics);
    }

    return StatusCode::OK;
}

size_t DO178CDecisionCoverageTool::parseDecisionPoints(const std::string& source_directory) {
    size_t count = 0;

    // Parse all C++ source files in directory
    std::vector<std::string> source_files;
    // In production, use filesystem iterator to find all .cpp, .cc, .cxx, .h, .hpp files
    // For now, simplified example

    for (const auto& file : source_files) {
        parseSourceFile(file);
        count++;
    }

    return decision_points_.size();
}

void DO178CDecisionCoverageTool::parseSourceFile(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        return;
    }

    std::string line;
    size_t line_num = 0;
    std::string current_function;

    // Regular expressions for decision detection
    std::regex if_regex(R"(\s*if\s*\((.*)\))");
    std::regex while_regex(R"(\s*while\s*\((.*)\))");
    std::regex for_regex(R"(\s*for\s*\(.*;\s*(.*)\s*;.*\))");
    std::regex switch_regex(R"(\s*switch\s*\((.*)\))");
    std::regex ternary_regex(R"((.*)\s*\?\s*(.*)\s*:\s*(.*))");
    std::regex function_regex(R"(\s*(\w+)\s+(\w+)\s*\()");

    while (std::getline(file, line)) {
        line_num++;

        // Track current function
        std::smatch function_match;
        if (std::regex_search(line, function_match, function_regex)) {
            current_function = function_match[2];
        }

        // Check for decision points
        std::smatch match;
        DecisionPoint dp;

        if (std::regex_search(line, match, if_regex)) {
            dp = extractDecisionPoint(match[1], file_path, line_num);
            dp.function_name = current_function;
            decision_points_[dp.id] = dp;
        } else if (std::regex_search(line, match, while_regex)) {
            dp = extractDecisionPoint(match[1], file_path, line_num);
            dp.function_name = current_function;
            decision_points_[dp.id] = dp;
        } else if (std::regex_search(line, match, for_regex)) {
            if (!match[1].str().empty()) {
                dp = extractDecisionPoint(match[1], file_path, line_num);
                dp.function_name = current_function;
                decision_points_[dp.id] = dp;
            }
        } else if (std::regex_search(line, match, switch_regex)) {
            dp = extractDecisionPoint(match[1], file_path, line_num);
            dp.function_name = current_function;
            decision_points_[dp.id] = dp;
        } else if (std::regex_search(line, match, ternary_regex)) {
            dp = extractDecisionPoint(match[1], file_path, line_num);
            dp.function_name = current_function;
            decision_points_[dp.id] = dp;
        }
    }
}

DecisionPoint DO178CDecisionCoverageTool::extractDecisionPoint(const std::string& expression,
                                                               const std::string& file_path,
                                                               size_t line_num) {
    DecisionPoint dp;
    dp.file_path = file_path;
    dp.line_number = line_num;
    dp.expression = expression;

    // Generate unique ID
    std::stringstream ss;
    ss << file_path << ":" << line_num;
    dp.id = ss.str();

    // Parse conditions (simplified - in production use proper expression parser)
    if (expression.find("&&") != std::string::npos ||
        expression.find("||") != std::string::npos) {
        dp.is_compound = true;
        // Extract individual conditions
        // This is simplified - proper implementation would use AST parsing
    } else {
        dp.is_compound = false;
        dp.conditions.push_back(expression);
    }

    // Default DAL level (would be set based on component mapping)
    dp.dal_level = DesignAssuranceLevel::DAL_B;

    return dp;
}

StatusCode DO178CDecisionCoverageTool::recordDecisionExecution(const DecisionExecution& execution) {
    if (!collection_active_) {
        return StatusCode::NOT_ACTIVE;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    executions_.push_back(execution);
    covered_outcomes_[execution.decision_id].insert(execution.outcome);

    // Real-time update notification
    if (!update_callbacks_.empty()) {
        auto metrics = getCurrentMetrics();
        for (const auto& callback : update_callbacks_) {
            callback(metrics);
        }
    }

    return StatusCode::OK;
}

void DO178CDecisionCoverageTool::coverageHook(const char* file, int line,
                                              const char* decision_id, bool outcome,
                                              const bool* conditions, size_t num_conditions) {
    if (instance_ && instance_->collection_active_) {
        DecisionExecution exec;
        exec.decision_id = decision_id;
        exec.outcome = outcome;
        exec.execution_time = std::chrono::system_clock::now();
        exec.test_case_id = instance_->current_test_run_;
        exec.thread_id = std::hash<std::thread::id>{}(std::this_thread::get_id());

        if (conditions && num_conditions > 0) {
            exec.condition_values.assign(conditions, conditions + num_conditions);
        }

        instance_->recordDecisionExecution(exec);
    }
}

DecisionCoverageMetrics DO178CDecisionCoverageTool::getCurrentMetrics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    DecisionCoverageMetrics metrics{};

    // Calculate basic metrics
    analyzeDecisionCoverage(const_cast<DecisionCoverageMetrics&>(metrics));
    analyzeBranchCoverage(const_cast<DecisionCoverageMetrics&>(metrics));
    analyzeConditionCoverage(const_cast<DecisionCoverageMetrics&>(metrics));
    analyzeDALCompliance(const_cast<DecisionCoverageMetrics&>(metrics));

    return metrics;
}

void DO178CDecisionCoverageTool::analyzeDecisionCoverage(DecisionCoverageMetrics& metrics) const {
    metrics.total_decisions = decision_points_.size();
    metrics.covered_decisions = 0;
    metrics.partially_covered_decisions = 0;

    for (const auto& [id, dp] : decision_points_) {
        auto it = covered_outcomes_.find(id);
        if (it != covered_outcomes_.end()) {
            if (it->second.size() >= 2) {  // Both true and false covered
                metrics.covered_decisions++;
            } else {
                metrics.partially_covered_decisions++;
            }
        }
    }

    metrics.decision_coverage_percent = calculateCoveragePercent(
        metrics.covered_decisions, metrics.total_decisions);
}

void DO178CDecisionCoverageTool::analyzeBranchCoverage(DecisionCoverageMetrics& metrics) const {
    metrics.total_branches = metrics.total_decisions * 2;  // Each decision has 2 branches
    metrics.covered_branches = 0;

    for (const auto& [id, outcomes] : covered_outcomes_) {
        metrics.covered_branches += outcomes.size();
    }

    metrics.branch_coverage_percent = calculateCoveragePercent(
        metrics.covered_branches, metrics.total_branches);
}

void DO178CDecisionCoverageTool::analyzeConditionCoverage(DecisionCoverageMetrics& metrics) const {
    metrics.total_conditions = 0;
    metrics.covered_true_conditions = 0;
    metrics.covered_false_conditions = 0;

    // Count conditions in compound decisions
    for (const auto& [id, dp] : decision_points_) {
        metrics.total_conditions += dp.conditions.size();
        if (dp.is_compound) {
            metrics.compound_decisions++;
        }
    }

    // Analyze condition coverage from executions
    std::map<std::string, std::set<std::vector<bool>>> condition_coverage;
    for (const auto& exec : executions_) {
        if (!exec.condition_values.empty()) {
            condition_coverage[exec.decision_id].insert(exec.condition_values);
        }
    }

    // Calculate covered conditions
    for (const auto& [id, values_set] : condition_coverage) {
        for (const auto& values : values_set) {
            for (size_t i = 0; i < values.size(); ++i) {
                if (values[i]) metrics.covered_true_conditions++;
                else metrics.covered_false_conditions++;
            }
        }
    }

    size_t total_condition_outcomes = metrics.total_conditions * 2;
    size_t covered_condition_outcomes = metrics.covered_true_conditions +
                                       metrics.covered_false_conditions;

    metrics.condition_coverage_percent = calculateCoveragePercent(
        covered_condition_outcomes, total_condition_outcomes);
}

void DO178CDecisionCoverageTool::analyzeDALCompliance(DecisionCoverageMetrics& metrics) const {
    // Check DAL A compliance (requires 100% decision coverage)
    metrics.meets_dal_a_decision_requirements =
        metrics.decision_coverage_percent >= dal_thresholds_[DesignAssuranceLevel::DAL_A];

    // Check DAL B compliance (requires 100% decision coverage)
    metrics.meets_dal_b_decision_requirements =
        metrics.decision_coverage_percent >= dal_thresholds_[DesignAssuranceLevel::DAL_B];

    // Check DAL C compliance (requires statement coverage, but we check decision)
    metrics.meets_dal_c_decision_requirements =
        metrics.decision_coverage_percent >= dal_thresholds_[DesignAssuranceLevel::DAL_C];
}

double DO178CDecisionCoverageTool::calculateCoveragePercent(size_t covered, size_t total) const {
    if (total == 0) return 100.0;
    return (static_cast<double>(covered) / static_cast<double>(total)) * 100.0;
}

std::vector<DecisionCoverageGap> DO178CDecisionCoverageTool::findCoverageGaps(
    DesignAssuranceLevel dal_level) const {

    std::vector<DecisionCoverageGap> gaps;

    // Find simple decision gaps
    auto simple_gaps = analyzeSimpleDecisionGaps();
    gaps.insert(gaps.end(), simple_gaps.begin(), simple_gaps.end());

    // Find compound decision gaps
    auto compound_gaps = analyzeCompoundDecisionGaps();
    gaps.insert(gaps.end(), compound_gaps.begin(), compound_gaps.end());

    // Filter by DAL level
    gaps.erase(std::remove_if(gaps.begin(), gaps.end(),
        [dal_level](const DecisionCoverageGap& gap) {
            return gap.required_dal > dal_level;
        }), gaps.end());

    return gaps;
}

std::vector<DecisionCoverageGap> DO178CDecisionCoverageTool::analyzeSimpleDecisionGaps() const {
    std::vector<DecisionCoverageGap> gaps;

    for (const auto& [id, dp] : decision_points_) {
        if (!dp.is_compound) {
            auto it = covered_outcomes_.find(id);
            if (it == covered_outcomes_.end() || it->second.size() < 2) {
                DecisionCoverageGap gap;
                gap.decision_id = id;
                gap.file_path = dp.file_path;
                gap.line_number = dp.line_number;
                gap.required_dal = dp.dal_level;
                gap.linked_requirement = dp.requirement_id;

                if (it == covered_outcomes_.end()) {
                    gap.description = "Decision never executed";
                    gap.missing_outcomes = {true, false};
                } else if (!it->second.count(true)) {
                    gap.description = "True branch never taken";
                    gap.missing_outcomes = {true};
                } else {
                    gap.description = "False branch never taken";
                    gap.missing_outcomes = {false};
                }

                gap.suggested_test_input = suggestTestForGap(gap);
                gaps.push_back(gap);
            }
        }
    }

    return gaps;
}

std::vector<DecisionCoverageGap> DO178CDecisionCoverageTool::analyzeCompoundDecisionGaps() const {
    std::vector<DecisionCoverageGap> gaps;

    // Analyze compound decisions for missing condition combinations
    // This is a simplified implementation - production would need full MC/DC analysis

    for (const auto& [id, dp] : decision_points_) {
        if (dp.is_compound) {
            auto it = covered_outcomes_.find(id);
            if (it == covered_outcomes_.end() || it->second.size() < 2) {
                DecisionCoverageGap gap;
                gap.decision_id = id;
                gap.file_path = dp.file_path;
                gap.line_number = dp.line_number;
                gap.required_dal = dp.dal_level;
                gap.description = "Compound decision not fully covered";
                gap.suggested_test_input = suggestTestForGap(gap);
                gaps.push_back(gap);
            }
        }
    }

    return gaps;
}

std::string DO178CDecisionCoverageTool::suggestTestForGap(const DecisionCoverageGap& gap) const {
    std::stringstream ss;

    if (gap.missing_outcomes.size() == 2) {
        ss << "Add test case that exercises this decision point";
    } else if (gap.missing_outcomes[0]) {
        ss << "Add test case where condition evaluates to true";
    } else {
        ss << "Add test case where condition evaluates to false";
    }

    return ss.str();
}

bool DO178CDecisionCoverageTool::generateDecisionCoverageReport(const std::string& output_file,
                                                                const std::string& format) {
    auto metrics = getCurrentMetrics();

    if (format == "HTML") {
        std::string report = generateHTMLReport(metrics);
        std::ofstream file(output_file);
        if (file.is_open()) {
            file << report;
            return true;
        }
    } else if (format == "JSON") {
        std::string report = generateJSONReport(metrics);
        std::ofstream file(output_file);
        if (file.is_open()) {
            file << report;
            return true;
        }
    }

    return false;
}

std::string DO178CDecisionCoverageTool::generateHTMLReport(const DecisionCoverageMetrics& metrics) const {
    std::stringstream html;

    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>DO-178C Decision Coverage Report - " << project_name_ << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1, h2 { color: #333; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin-bottom: 20px; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".covered { background-color: #d4f4dd; }\n";
    html << ".partial { background-color: #fff3cd; }\n";
    html << ".uncovered { background-color: #f8d7da; }\n";
    html << ".metric { font-size: 24px; font-weight: bold; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<h1>DO-178C Decision Coverage Report</h1>\n";
    html << "<p>Project: " << project_name_ << "</p>\n";
    html << "<p>Generated: " << std::chrono::system_clock::now() << "</p>\n";

    // Summary metrics
    html << "<h2>Coverage Summary</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Metric</th><th>Value</th><th>Status</th></tr>\n";

    html << "<tr><td>Decision Coverage</td>";
    html << "<td class='metric'>" << std::fixed << std::setprecision(2)
         << metrics.decision_coverage_percent << "%</td>";
    html << "<td class='" << (metrics.decision_coverage_percent >= 100.0 ? "covered" :
            metrics.decision_coverage_percent >= 80.0 ? "partial" : "uncovered") << "'>";
    html << (metrics.decision_coverage_percent >= 100.0 ? "Pass" : "Fail") << "</td></tr>\n";

    html << "<tr><td>Branch Coverage</td>";
    html << "<td class='metric'>" << std::fixed << std::setprecision(2)
         << metrics.branch_coverage_percent << "%</td>";
    html << "<td class='" << (metrics.branch_coverage_percent >= 100.0 ? "covered" :
            metrics.branch_coverage_percent >= 80.0 ? "partial" : "uncovered") << "'>";
    html << (metrics.branch_coverage_percent >= 100.0 ? "Pass" : "Fail") << "</td></tr>\n";

    html << "</table>\n";

    // DAL Compliance
    html << "<h2>DAL Compliance</h2>\n";
    html << "<table>\n";
    html << "<tr><th>DAL Level</th><th>Required Coverage</th><th>Status</th></tr>\n";
    html << "<tr><td>DAL A</td><td>100% Decision Coverage</td>";
    html << "<td class='" << (metrics.meets_dal_a_decision_requirements ? "covered" : "uncovered") << "'>";
    html << (metrics.meets_dal_a_decision_requirements ? "Pass" : "Fail") << "</td></tr>\n";
    html << "<tr><td>DAL B</td><td>100% Decision Coverage</td>";
    html << "<td class='" << (metrics.meets_dal_b_decision_requirements ? "covered" : "uncovered") << "'>";
    html << (metrics.meets_dal_b_decision_requirements ? "Pass" : "Fail") << "</td></tr>\n";
    html << "</table>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

std::string DO178CDecisionCoverageTool::generateJSONReport(const DecisionCoverageMetrics& metrics) const {
    Json::Value root;
    Json::Value summary;

    summary["total_decisions"] = static_cast<Json::UInt>(metrics.total_decisions);
    summary["covered_decisions"] = static_cast<Json::UInt>(metrics.covered_decisions);
    summary["decision_coverage_percent"] = metrics.decision_coverage_percent;
    summary["branch_coverage_percent"] = metrics.branch_coverage_percent;
    summary["condition_coverage_percent"] = metrics.condition_coverage_percent;

    root["summary"] = summary;

    Json::Value compliance;
    compliance["dal_a"] = metrics.meets_dal_a_decision_requirements;
    compliance["dal_b"] = metrics.meets_dal_b_decision_requirements;
    compliance["dal_c"] = metrics.meets_dal_c_decision_requirements;

    root["dal_compliance"] = compliance;

    Json::StreamWriterBuilder builder;
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    std::stringstream ss;
    writer->write(root, &ss);

    return ss.str();
}

// ComplexDecisionAnalyzer implementation

ComplexDecisionAnalyzer::AnalysisResult ComplexDecisionAnalyzer::analyzeComplexDecision(
    const std::string& expression,
    const std::vector<DecisionExecution>& executions) {

    AnalysisResult result;
    auto parsed = parseExpression(expression);

    // Generate truth table for all possible combinations
    auto truth_table = generateTruthTable(parsed.conditions.size());
    std::set<std::vector<bool>> covered_combinations;

    // Check which combinations are covered
    for (const auto& exec : executions) {
        if (!exec.condition_values.empty()) {
            covered_combinations.insert(exec.condition_values);
        }
    }

    // Find missing combinations
    for (const auto& combination : truth_table) {
        if (covered_combinations.find(combination) == covered_combinations.end()) {
            result.missing_combinations.push_back(combination);
        }
    }

    result.fully_covered = result.missing_combinations.empty();
    result.coverage_percentage = calculateCoveragePercent(
        covered_combinations.size(), truth_table.size());

    // Generate summary
    std::stringstream ss;
    ss << "Complex decision with " << parsed.conditions.size() << " conditions. ";
    ss << "Covered " << covered_combinations.size() << " of " << truth_table.size()
       << " combinations (" << result.coverage_percentage << "%)";
    result.coverage_summary = ss.str();

    return result;
}

ComplexDecisionAnalyzer::ParsedExpression ComplexDecisionAnalyzer::parseExpression(
    const std::string& expression) {

    ParsedExpression parsed;

    // Simplified parser - production would use proper expression parsing
    if (expression.find("&&") != std::string::npos) {
        parsed.logic_operator = "AND";
    } else if (expression.find("||") != std::string::npos) {
        parsed.logic_operator = "OR";
    } else {
        parsed.logic_operator = "SIMPLE";
    }

    parsed.has_negation = (expression.find("!") != std::string::npos);

    // Extract conditions (simplified)
    // In production, would properly parse the expression tree

    return parsed;
}

std::vector<std::vector<bool>> ComplexDecisionAnalyzer::generateTruthTable(size_t num_conditions) {
    std::vector<std::vector<bool>> truth_table;
    size_t num_combinations = 1 << num_conditions;  // 2^n combinations

    for (size_t i = 0; i < num_combinations; ++i) {
        std::vector<bool> combination;
        for (size_t j = 0; j < num_conditions; ++j) {
            combination.push_back((i >> j) & 1);
        }
        truth_table.push_back(combination);
    }

    return truth_table;
}

// DecisionCoverageMonitor implementation

DecisionCoverageMonitor::DecisionCoverageMonitor()
    : monitoring_active_(false), alert_threshold_(0.0) {
}

void DecisionCoverageMonitor::startMonitoring(std::shared_ptr<DO178CDecisionCoverageTool> tool,
                                              std::chrono::milliseconds update_interval) {
    tool_ = tool;
    update_interval_ = update_interval;
    monitoring_active_ = true;

    monitor_thread_ = std::thread(&DecisionCoverageMonitor::monitorLoop, this);
}

void DecisionCoverageMonitor::stopMonitoring() {
    monitoring_active_ = false;
    if (monitor_thread_.joinable()) {
        monitor_thread_.join();
    }
}

void DecisionCoverageMonitor::monitorLoop() {
    while (monitoring_active_) {
        auto metrics = tool_->getCurrentMetrics();

        {
            std::lock_guard<std::mutex> lock(history_mutex_);
            coverage_history_.emplace_back(std::chrono::system_clock::now(), metrics);
        }

        checkAlerts(metrics);

        std::this_thread::sleep_for(update_interval_);
    }
}

void DecisionCoverageMonitor::checkAlerts(const DecisionCoverageMetrics& metrics) {
    if (alert_callback_ && metrics.decision_coverage_percent < alert_threshold_) {
        std::stringstream msg;
        msg << "Decision coverage (" << metrics.decision_coverage_percent
            << "%) below threshold (" << alert_threshold_ << "%)";
        alert_callback_(msg.str());
    }
}

} // namespace certification
} // namespace ap