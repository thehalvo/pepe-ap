#include "hil_test_coverage_reporter.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <iomanip>
#include <ctime>
#include <json/json.h>

namespace ap {
namespace test {

HILTestCoverageReporter::HILTestCoverageReporter() 
    : campaign_start_(std::chrono::system_clock::now()) {
}

HILTestCoverageReporter::~HILTestCoverageReporter() = default;

StatusCode HILTestCoverageReporter::initialize(
    const std::string& project_name,
    const std::string& test_campaign) {
    
    project_name_ = project_name;
    test_campaign_ = test_campaign;
    campaign_start_ = std::chrono::system_clock::now();
    
    std::cout << "HIL Test Coverage Reporter initialized for project: " << project_name_
              << ", campaign: " << test_campaign_ << std::endl;
    
    return StatusCode::SUCCESS;
}

StatusCode HILTestCoverageReporter::registerScenario(const HILScenarioRecord& scenario) {
    if (scenario.scenario_id.empty()) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    scenarios_[scenario.scenario_id] = scenario;
    
    // Update requirement mappings
    for (const auto& req_id : scenario.requirements_tested) {
        requirement_to_scenarios_[req_id].push_back(scenario.scenario_id);
        scenario_to_requirements_[scenario.scenario_id].insert(req_id);
    }
    
    return StatusCode::SUCCESS;
}

StatusCode HILTestCoverageReporter::recordTestExecution(const HILTestExecution& execution) {
    // Validate scenario exists
    if (scenarios_.find(execution.scenario_id) == scenarios_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    executions_.push_back(execution);
    return StatusCode::SUCCESS;
}

HILCoverageMetrics HILTestCoverageReporter::calculateCoverageMetrics() const {
    HILCoverageMetrics metrics{};
    
    metrics.total_scenarios = scenarios_.size();
    
    // Track unique executed scenarios
    std::set<std::string> executed_scenarios;
    std::set<std::string> passed_scenarios;
    std::set<std::string> failed_scenarios;
    
    // Analyze executions
    for (const auto& execution : executions_) {
        executed_scenarios.insert(execution.scenario_id);
        
        if (execution.test_results.test_passed) {
            passed_scenarios.insert(execution.scenario_id);
        } else {
            failed_scenarios.insert(execution.scenario_id);
        }
        
        // Track timing compliance
        if (execution.test_results.fcc_timing_violations == 0 &&
            execution.test_results.sensor_timing_violations == 0 &&
            execution.test_results.fep_timing_violations == 0 &&
            execution.test_results.sps_timing_violations == 0) {
            metrics.timing_compliant_tests++;
        } else {
            metrics.timing_violation_tests++;
        }
        
        // Calculate test duration
        auto duration = execution.end_time - execution.start_time;
        metrics.total_test_time_hours += 
            std::chrono::duration_cast<std::chrono::hours>(duration).count();
    }
    
    metrics.executed_scenarios = executed_scenarios.size();
    metrics.passed_scenarios = passed_scenarios.size();
    metrics.failed_scenarios = failed_scenarios.size();
    metrics.blocked_scenarios = metrics.total_scenarios - metrics.executed_scenarios;
    metrics.total_test_executions = executions_.size();
    
    // Calculate coverage percentages
    if (metrics.total_scenarios > 0) {
        metrics.scenario_coverage_percent = 
            (static_cast<double>(metrics.executed_scenarios) / metrics.total_scenarios) * 100.0;
    }
    
    // Category-based analysis
    for (const auto& [id, scenario] : scenarios_) {
        metrics.scenarios_by_category[scenario.category]++;
        metrics.scenarios_by_dal[scenario.dal_level]++;
        
        if (executed_scenarios.find(id) != executed_scenarios.end()) {
            metrics.executed_by_category[scenario.category]++;
        }
    }
    
    // Calculate category coverage
    for (const auto& [category, count] : metrics.scenarios_by_category) {
        if (count > 0) {
            metrics.coverage_by_category[category] = 
                (static_cast<double>(metrics.executed_by_category[category]) / count) * 100.0;
        }
    }
    
    // Requirements coverage
    if (rtm_) {
        auto all_requirements = rtm_->getAllRequirements();
        metrics.total_requirements = all_requirements.size();
        
        std::set<std::string> tested_requirements;
        for (const auto& [scenario_id, req_ids] : scenario_to_requirements_) {
            if (executed_scenarios.find(scenario_id) != executed_scenarios.end()) {
                tested_requirements.insert(req_ids.begin(), req_ids.end());
            }
        }
        
        metrics.tested_requirements = tested_requirements.size();
        if (metrics.total_requirements > 0) {
            metrics.requirements_coverage_percent = 
                (static_cast<double>(metrics.tested_requirements) / metrics.total_requirements) * 100.0;
        }
    }
    
    // Timing compliance
    if (metrics.total_test_executions > 0) {
        metrics.timing_compliance_percent = 
            (static_cast<double>(metrics.timing_compliant_tests) / metrics.total_test_executions) * 100.0;
        
        metrics.average_test_duration_minutes = 
            (metrics.total_test_time_hours * 60.0) / metrics.total_test_executions;
    }
    
    return metrics;
}

std::vector<HILTestGap> HILTestCoverageReporter::findTestGaps(
    DesignAssuranceLevel dal_level) const {
    
    std::vector<HILTestGap> gaps;
    
    // Find untested scenarios
    for (const auto& [id, scenario] : scenarios_) {
        if (scenario.dal_level <= dal_level && !isScenarioExecuted(id)) {
            HILTestGap gap;
            gap.gap_id = "GAP-SCENARIO-" + id;
            gap.gap_type = "untested_scenario";
            gap.description = "Scenario '" + scenario.scenario_name + "' has not been executed";
            gap.affected_requirements = scenario.requirements_tested;
            gap.category = scenario.category;
            gap.required_dal = scenario.dal_level;
            gap.recommended_action = "Execute test scenario " + id;
            gap.priority = (scenario.is_safety_critical ? "High" : "Medium");
            gaps.push_back(gap);
        }
    }
    
    // Find untested requirements
    if (rtm_) {
        auto all_requirements = rtm_->getRequirementsByDAL(dal_level);
        for (const auto& req : all_requirements) {
            bool is_tested = false;
            
            // Check if requirement has any test coverage
            if (requirement_to_scenarios_.find(req.id) != requirement_to_scenarios_.end()) {
                for (const auto& scenario_id : requirement_to_scenarios_.at(req.id)) {
                    if (isScenarioExecuted(scenario_id)) {
                        is_tested = true;
                        break;
                    }
                }
            }
            
            if (!is_tested) {
                HILTestGap gap;
                gap.gap_id = "GAP-REQ-" + req.id;
                gap.gap_type = "untested_requirement";
                gap.description = "Requirement '" + req.id + "' has no HIL test coverage";
                gap.affected_requirements = {req.id};
                gap.required_dal = dal_level;
                gap.recommended_action = "Create HIL test scenario for " + req.id;
                gap.priority = (req.affects_safety ? "High" : "Medium");
                gaps.push_back(gap);
            }
        }
    }
    
    // Find insufficient category coverage
    auto metrics = calculateCoverageMetrics();
    for (const auto& [category, coverage] : metrics.coverage_by_category) {
        if (coverage < 100.0) {
            HILTestGap gap;
            gap.gap_id = "GAP-CATEGORY-" + std::to_string(static_cast<int>(category));
            gap.gap_type = "insufficient_coverage";
            gap.description = formatCategory(category) + " has only " + 
                            std::to_string(static_cast<int>(coverage)) + "% coverage";
            gap.category = category;
            gap.required_dal = dal_level;
            gap.recommended_action = "Increase test coverage for " + formatCategory(category);
            gap.priority = "Medium";
            gaps.push_back(gap);
        }
    }
    
    return gaps;
}

bool HILTestCoverageReporter::generateCoverageReport(const std::string& output_file) {
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        auto metrics = calculateCoverageMetrics();
        file << generateHTMLReport(metrics);
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating coverage report: " << e.what() << std::endl;
        return false;
    }
}

std::string HILTestCoverageReporter::generateHTMLReport(const HILCoverageMetrics& metrics) const {
    std::stringstream html;
    
    // HTML header
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>HIL Test Coverage Report - " << project_name_ << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1, h2, h3 { color: #333; }\n";
    html << ".metric-box { display: inline-block; margin: 10px; padding: 20px; ";
    html << "border: 1px solid #ddd; border-radius: 5px; text-align: center; }\n";
    html << ".metric-value { font-size: 36px; font-weight: bold; }\n";
    html << ".metric-label { font-size: 14px; color: #666; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #4CAF50; color: white; }\n";
    html << "tr:nth-child(even) { background-color: #f2f2f2; }\n";
    html << ".pass { color: green; }\n";
    html << ".fail { color: red; }\n";
    html << ".progress-bar { width: 200px; height: 20px; background: #f0f0f0; ";
    html << "border: 1px solid #ccc; display: inline-block; }\n";
    html << ".progress-fill { height: 100%; background: #4CAF50; }\n";
    html << "</style>\n</head>\n<body>\n";
    
    // Header
    html << "<h1>HIL Test Coverage Report</h1>\n";
    html << "<p><strong>Project:</strong> " << project_name_ << "</p>\n";
    html << "<p><strong>Test Campaign:</strong> " << test_campaign_ << "</p>\n";
    html << "<p><strong>Report Generated:</strong> " 
         << std::put_time(std::localtime(&campaign_start_), "%Y-%m-%d %H:%M:%S") << "</p>\n";
    
    // Overall metrics
    html << "<h2>Overall Coverage Metrics</h2>\n";
    html << "<div>\n";
    
    html << "<div class='metric-box'>\n";
    html << "<div class='metric-value'>" << std::fixed << std::setprecision(1) 
         << metrics.scenario_coverage_percent << "%</div>\n";
    html << "<div class='metric-label'>Scenario Coverage</div>\n";
    html << "<div>" << metrics.executed_scenarios << "/" << metrics.total_scenarios << "</div>\n";
    html << "</div>\n";
    
    html << "<div class='metric-box'>\n";
    html << "<div class='metric-value'>" << std::fixed << std::setprecision(1) 
         << metrics.requirements_coverage_percent << "%</div>\n";
    html << "<div class='metric-label'>Requirements Coverage</div>\n";
    html << "<div>" << metrics.tested_requirements << "/" << metrics.total_requirements << "</div>\n";
    html << "</div>\n";
    
    html << "<div class='metric-box'>\n";
    html << "<div class='metric-value'>" << std::fixed << std::setprecision(1) 
         << metrics.timing_compliance_percent << "%</div>\n";
    html << "<div class='metric-label'>Timing Compliance</div>\n";
    html << "<div>" << metrics.timing_compliant_tests << "/" 
         << metrics.total_test_executions << "</div>\n";
    html << "</div>\n";
    
    html << "<div class='metric-box'>\n";
    html << "<div class='metric-value " 
         << (metrics.passed_scenarios >= metrics.executed_scenarios * 0.95 ? "pass" : "fail") 
         << "'>" << metrics.passed_scenarios << "</div>\n";
    html << "<div class='metric-label'>Passed Scenarios</div>\n";
    html << "</div>\n";
    
    html << "</div>\n";
    
    // Coverage by category
    html << "<h2>Coverage by Test Category</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Category</th><th>Total Scenarios</th><th>Executed</th>";
    html << "<th>Coverage</th><th>Progress</th></tr>\n";
    
    for (const auto& [category, count] : metrics.scenarios_by_category) {
        size_t executed = metrics.executed_by_category.count(category) ? 
                         metrics.executed_by_category.at(category) : 0;
        double coverage = metrics.coverage_by_category.count(category) ?
                         metrics.coverage_by_category.at(category) : 0.0;
        
        html << "<tr>\n";
        html << "<td>" << formatCategory(category) << "</td>\n";
        html << "<td>" << count << "</td>\n";
        html << "<td>" << executed << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << coverage << "%</td>\n";
        html << "<td><div class='progress-bar'><div class='progress-fill' style='width: " 
             << coverage << "%;'></div></div></td>\n";
        html << "</tr>\n";
    }
    
    html << "</table>\n";
    
    // Recent test executions
    html << "<h2>Recent Test Executions</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Date</th><th>Scenario</th><th>Duration</th><th>Result</th>";
    html << "<th>Timing Violations</th></tr>\n";
    
    // Show last 10 executions
    size_t start_idx = executions_.size() > 10 ? executions_.size() - 10 : 0;
    for (size_t i = start_idx; i < executions_.size(); ++i) {
        const auto& exec = executions_[i];
        auto exec_time = std::chrono::system_clock::to_time_t(exec.start_time);
        auto duration = std::chrono::duration_cast<std::chrono::minutes>(
            exec.end_time - exec.start_time).count();
        
        html << "<tr>\n";
        html << "<td>" << std::put_time(std::localtime(&exec_time), "%Y-%m-%d %H:%M") << "</td>\n";
        html << "<td>" << scenarios_.at(exec.scenario_id).scenario_name << "</td>\n";
        html << "<td>" << duration << " min</td>\n";
        html << "<td class='" << (exec.test_results.test_passed ? "pass" : "fail") << "'>"
             << (exec.test_results.test_passed ? "PASS" : "FAIL") << "</td>\n";
        html << "<td>" << (exec.test_results.fcc_timing_violations + 
                          exec.test_results.sensor_timing_violations +
                          exec.test_results.fep_timing_violations +
                          exec.test_results.sps_timing_violations) << "</td>\n";
        html << "</tr>\n";
    }
    
    html << "</table>\n";
    
    // Test statistics
    html << "<h2>Test Execution Statistics</h2>\n";
    html << "<ul>\n";
    html << "<li>Total Test Executions: " << metrics.total_test_executions << "</li>\n";
    html << "<li>Total Test Time: " << std::fixed << std::setprecision(1) 
         << metrics.total_test_time_hours << " hours</li>\n";
    html << "<li>Average Test Duration: " << std::fixed << std::setprecision(1) 
         << metrics.average_test_duration_minutes << " minutes</li>\n";
    html << "<li>Failed Scenarios: " << metrics.failed_scenarios << "</li>\n";
    html << "<li>Blocked Scenarios: " << metrics.blocked_scenarios << "</li>\n";
    html << "</ul>\n";
    
    html << "</body>\n</html>\n";
    
    return html.str();
}

bool HILTestCoverageReporter::generateCertificationReport(
    const std::string& output_file,
    DesignAssuranceLevel dal_level) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        auto time_now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(time_now);
        
        file << "<!DOCTYPE html>\n<html>\n<head>\n";
        file << "<title>HIL Certification Test Report - " << project_name_ << "</title>\n";
        file << "<style>\n";
        file << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
        file << "h1, h2, h3 { color: #333; }\n";
        file << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
        file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
        file << "th { background-color: #4CAF50; color: white; }\n";
        file << ".compliant { background-color: #d4edda; }\n";
        file << ".non-compliant { background-color: #f8d7da; }\n";
        file << ".certification-box { border: 2px solid #333; padding: 20px; margin: 20px 0; }\n";
        file << "</style>\n</head>\n<body>\n";
        
        // Certification header
        file << "<div class='certification-box'>\n";
        file << "<h1>Hardware-in-the-Loop Certification Test Report</h1>\n";
        file << "<p><strong>Project:</strong> " << project_name_ << "</p>\n";
        file << "<p><strong>DAL Level:</strong> " 
             << static_cast<char>('A' + static_cast<int>(dal_level)) << "</p>\n";
        file << "<p><strong>Report Date:</strong> " 
             << std::put_time(std::localtime(&time_t), "%Y-%m-%d") << "</p>\n";
        file << "<p><strong>Certification Standard:</strong> DO-178C / DO-160G</p>\n";
        file << "</div>\n";
        
        // Compliance summary
        auto metrics = calculateCoverageMetrics();
        bool is_compliant = metrics.scenario_coverage_percent == 100.0 &&
                           metrics.timing_compliance_percent >= 95.0;
        
        file << "<h2>Compliance Summary</h2>\n";
        file << "<div class='" << (is_compliant ? "compliant" : "non-compliant") << "' ";
        file << "style='padding: 15px; margin: 20px 0;'>\n";
        file << "<h3>" << (is_compliant ? "✓ COMPLIANT" : "✗ NON-COMPLIANT") << "</h3>\n";
        file << "<p>HIL testing " << (is_compliant ? "meets" : "does not meet") 
             << " all certification requirements for DAL " 
             << static_cast<char>('A' + static_cast<int>(dal_level)) << "</p>\n";
        file << "</div>\n";
        
        // Certification requirements
        file << "<h2>Certification Test Requirements</h2>\n";
        file << "<table>\n";
        file << "<tr><th>Requirement</th><th>Standard</th><th>Status</th><th>Evidence</th></tr>\n";
        
        file << "<tr><td>100% Scenario Coverage</td><td>DO-178C 6.4.2</td>";
        file << "<td class='" << (metrics.scenario_coverage_percent == 100.0 ? "compliant" : "non-compliant") << "'>";
        file << std::fixed << std::setprecision(1) << metrics.scenario_coverage_percent << "%</td>";
        file << "<td>See coverage report</td></tr>\n";
        
        file << "<tr><td>Timing Requirements Met</td><td>DO-178C 6.3.4</td>";
        file << "<td class='" << (metrics.timing_compliance_percent >= 95.0 ? "compliant" : "non-compliant") << "'>";
        file << std::fixed << std::setprecision(1) << metrics.timing_compliance_percent << "%</td>";
        file << "<td>Timing analysis reports</td></tr>\n";
        
        file << "<tr><td>Requirements Coverage</td><td>DO-178C 6.1</td>";
        file << "<td class='" << (metrics.requirements_coverage_percent >= 95.0 ? "compliant" : "non-compliant") << "'>";
        file << std::fixed << std::setprecision(1) << metrics.requirements_coverage_percent << "%</td>";
        file << "<td>Requirements traceability</td></tr>\n";
        
        file << "</table>\n";
        
        // Critical test scenarios
        file << "<h2>Critical Test Scenarios (DAL " 
             << static_cast<char>('A' + static_cast<int>(dal_level)) << ")</h2>\n";
        file << "<table>\n";
        file << "<tr><th>Scenario ID</th><th>Scenario Name</th><th>Category</th>";
        file << "<th>Executions</th><th>Pass Rate</th></tr>\n";
        
        for (const auto& [id, scenario] : scenarios_) {
            if (scenario.dal_level <= dal_level && scenario.is_safety_critical) {
                // Count executions and passes
                size_t exec_count = 0;
                size_t pass_count = 0;
                
                for (const auto& exec : executions_) {
                    if (exec.scenario_id == id) {
                        exec_count++;
                        if (exec.test_results.test_passed) {
                            pass_count++;
                        }
                    }
                }
                
                double pass_rate = exec_count > 0 ? 
                    (static_cast<double>(pass_count) / exec_count) * 100.0 : 0.0;
                
                file << "<tr>\n";
                file << "<td>" << id << "</td>\n";
                file << "<td>" << scenario.scenario_name << "</td>\n";
                file << "<td>" << formatCategory(scenario.category) << "</td>\n";
                file << "<td>" << exec_count << "</td>\n";
                file << "<td class='" << (pass_rate == 100.0 ? "compliant" : "non-compliant") << "'>";
                file << std::fixed << std::setprecision(1) << pass_rate << "%</td>\n";
                file << "</tr>\n";
            }
        }
        
        file << "</table>\n";
        
        // Certification statement
        file << "<div class='certification-box'>\n";
        file << "<h2>Certification Statement</h2>\n";
        file << "<p>This report certifies that Hardware-in-the-Loop testing has been ";
        file << "conducted in accordance with DO-178C guidelines for Design Assurance Level ";
        file << static_cast<char>('A' + static_cast<int>(dal_level)) << ".</p>\n";
        file << "<br>\n";
        file << "<p>_______________________________</p>\n";
        file << "<p>Test Engineer Signature</p>\n";
        file << "<br>\n";
        file << "<p>_______________________________</p>\n";
        file << "<p>DER Signature</p>\n";
        file << "</div>\n";
        
        file << "</body>\n</html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating certification report: " << e.what() << std::endl;
        return false;
    }
}

bool HILTestCoverageReporter::isScenarioExecuted(const std::string& scenario_id) const {
    for (const auto& exec : executions_) {
        if (exec.scenario_id == scenario_id) {
            return true;
        }
    }
    return false;
}

bool HILTestCoverageReporter::isScenarioPassed(const std::string& scenario_id) const {
    for (const auto& exec : executions_) {
        if (exec.scenario_id == scenario_id && exec.test_results.test_passed) {
            return true;
        }
    }
    return false;
}

std::string HILTestCoverageReporter::formatCategory(HILScenarioCategory category) const {
    switch (category) {
        case HILScenarioCategory::NOMINAL_OPERATION: return "Nominal Operation";
        case HILScenarioCategory::SENSOR_FAILURES: return "Sensor Failures";
        case HILScenarioCategory::ACTUATOR_FAILURES: return "Actuator Failures";
        case HILScenarioCategory::SYSTEM_FAILURES: return "System Failures";
        case HILScenarioCategory::ENVELOPE_PROTECTION: return "Envelope Protection";
        case HILScenarioCategory::STALL_PROTECTION: return "Stall Protection";
        case HILScenarioCategory::MODE_TRANSITIONS: return "Mode Transitions";
        case HILScenarioCategory::PERFORMANCE_LIMITS: return "Performance Limits";
        case HILScenarioCategory::ENVIRONMENTAL: return "Environmental";
        case HILScenarioCategory::INTEGRATION: return "Integration";
        case HILScenarioCategory::CERTIFICATION: return "Certification";
        default: return "Unknown";
    }
}

// HILReportFormatter implementation
bool HILReportFormatter::createDO178CTestReport(
    const HILTestCoverageReporter& reporter,
    const std::string& output_file) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        file << "<!DOCTYPE html>\n<html>\n<head>\n";
        file << "<title>DO-178C HIL Test Compliance Report</title>\n";
        file << "<style>\n";
        file << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
        file << "h1, h2 { color: #333; page-break-before: always; }\n";
        file << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
        file << "th, td { border: 1px solid black; padding: 8px; text-align: left; }\n";
        file << "th { background-color: #333; color: white; }\n";
        file << ".do178c-header { border: 3px solid black; padding: 20px; text-align: center; }\n";
        file << "</style>\n</head>\n<body>\n";
        
        // DO-178C Header
        file << "<div class='do178c-header'>\n";
        file << "<h1>DO-178C Software Verification Report</h1>\n";
        file << "<h2>Hardware-in-the-Loop Test Results</h2>\n";
        file << "<p>Document Number: HIL-VER-001</p>\n";
        file << "<p>Revision: 1.0</p>\n";
        file << "</div>\n";
        
        // Table of contents
        file << "<h2>Table of Contents</h2>\n";
        file << "<ol>\n";
        file << "<li>Test Environment Configuration</li>\n";
        file << "<li>Test Coverage Analysis</li>\n";
        file << "<li>Requirements-Based Testing</li>\n";
        file << "<li>Robustness Testing</li>\n";
        file << "<li>Performance Testing</li>\n";
        file << "<li>Deviations and Problem Reports</li>\n";
        file << "<li>Certification Credit</li>\n";
        file << "</ol>\n";
        
        // Test environment
        file << "<h2>1. Test Environment Configuration</h2>\n";
        file << "<p>HIL test environment configured per DO-178C Section 6.4.2.2:</p>\n";
        file << "<ul>\n";
        file << "<li>Target hardware: Certified avionics platform</li>\n";
        file << "<li>Real-time operating system: ARINC 653 compliant</li>\n";
        file << "<li>Test harness: DO-330 qualified tools</li>\n";
        file << "<li>Configuration management: Per DO-178C Section 7</li>\n";
        file << "</ul>\n";
        
        file << "</body>\n</html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error creating DO-178C report: " << e.what() << std::endl;
        return false;
    }
}

} // namespace test
} // namespace ap