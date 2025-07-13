#include "wcet_analysis_tools.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <algorithm>
#include <cmath>
#include <map>
#include <vector>
#include <string>
#include <chrono>

namespace ap {

// Helper function to generate a timestamp string
std::string generateTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time), "%Y%m%d_%H%M%S");
    return ss.str();
}

// Helper function to convert nanoseconds to milliseconds for display
double nsToMs(double ns) {
    return ns / 1e6;
}

// Generate HTML visualization for WCET analysis
void WCETAnalysisTools::generateWCETReport(const std::string& filename) {
    // Generate report data
    WCETAnalysisReport report = analyzeAutopilotSystem();
    
    std::ofstream file(filename);
    if (!file.is_open()) {
        // Log error
        return;
    }
    
    // Generate HTML report with visualization
    file << "<!DOCTYPE html>\n"
         << "<html lang=\"en\">\n"
         << "<head>\n"
         << "  <meta charset=\"UTF-8\">\n"
         << "  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
         << "  <title>WCET Analysis Report</title>\n"
         << "  <style>\n"
         << "    body { font-family: Arial, sans-serif; margin: 20px; }\n"
         << "    h1, h2, h3 { color: #333; }\n"
         << "    .container { max-width: 1200px; margin: 0 auto; }\n"
         << "    .summary { background: #f5f5f5; padding: 15px; border-radius: 5px; margin-bottom: 20px; }\n"
         << "    .pass { color: green; font-weight: bold; }\n"
         << "    .fail { color: red; font-weight: bold; }\n"
         << "    .warning { color: orange; font-weight: bold; }\n"
         << "    table { width: 100%; border-collapse: collapse; margin-bottom: 20px; }\n"
         << "    th, td { padding: 8px; text-align: left; border-bottom: 1px solid #ddd; }\n"
         << "    th { background-color: #f2f2f2; }\n"
         << "    tr:hover { background-color: #f5f5f5; }\n"
         << "    .chart { width: 100%; height: 400px; margin-bottom: 30px; }\n"
         << "    .bar-container { width: 100%; background-color: #f1f1f1; border-radius: 3px; }\n"
         << "    .bar { height: 20px; border-radius: 3px; }\n"
         << "    .bar-safe { background-color: #4CAF50; }\n"
         << "    .bar-warning { background-color: #FFC107; }\n"
         << "    .bar-exceeded { background-color: #F44336; }\n"
         << "    .detail-section { background-color: #f9f9f9; padding: 15px; margin: 10px 0; border-radius: 5px; }\n"
         << "    .bottleneck { background-color: #ffecb3; padding: 10px; margin: 5px 0; border-radius: 3px; }\n"
         << "  </style>\n"
         << "  <script src=\"https://cdn.jsdelivr.net/npm/chart.js\"></script>\n"
         << "</head>\n"
         << "<body>\n"
         << "<div class=\"container\">\n"
         << "  <h1>WCET Analysis Report</h1>\n"
         << "  <div class=\"summary\">\n"
         << "    <h2>Summary</h2>\n"
         << "    <p>Report ID: " << report.report_id << "</p>\n"
         << "    <p>Date: " << std::put_time(
                std::localtime(&std::chrono::system_clock::to_time_t(report.timestamp)),
                "%Y-%m-%d %H:%M:%S") << "</p>\n"
         << "    <p>Overall compliance: <span class=\""
         << (report.overall_compliance ? "pass\">PASS" : "fail\">FAIL") << "</span></p>\n"
         << "    <p>Total functions analyzed: " << report.results.size() << "</p>\n";
    
    size_t passed = 0;
    for (const auto& result : report.results) {
        if (result.passes_requirement) {
            passed++;
        }
    }
    
    file << "    <p>Functions passing requirements: <b>" << passed << " / " 
         << report.results.size() << " (" 
         << (report.results.empty() ? 100 : (passed * 100 / report.results.size())) 
         << "%)</b></p>\n"
         << "  </div>\n\n";
    
    // Generate component summary chart
    file << "  <h2>Component WCET Summary</h2>\n"
         << "  <div class=\"chart\">\n"
         << "    <canvas id=\"componentChart\"></canvas>\n"
         << "  </div>\n\n";
    
    // Generate function WCET table
    file << "  <h2>Function WCET Analysis</h2>\n"
         << "  <table>\n"
         << "    <tr>\n"
         << "      <th>Function</th>\n"
         << "      <th>Requirement</th>\n"
         << "      <th>Required (ms)</th>\n"
         << "      <th>WCET (ms)</th>\n"
         << "      <th>Margin (%)</th>\n"
         << "      <th>Safety Factor</th>\n"
         << "      <th>Status</th>\n"
         << "      <th>Utilization</th>\n"
         << "    </tr>\n";
    
    for (const auto& result : report.results) {
        std::string req_id = result.requirement_id;
        double req_time_ms = 0.0;
        
        auto req_it = report.requirements.find(req_id);
        if (req_it != report.requirements.end()) {
            req_time_ms = nsToMs(req_it->second.max_allowed_time_ns);
        }
        
        double wcet_ms = nsToMs(result.wcet_bound_ns);
        double utilization = req_time_ms > 0 ? (wcet_ms / req_time_ms) * 100.0 : 0.0;
        
        std::string status_class = "pass";
        if (utilization > 90.0) status_class = "warning";
        if (utilization >= 100.0) status_class = "fail";
        
        std::string status_text = "PASS";
        if (utilization > 90.0 && utilization < 100.0) status_text = "WARNING";
        if (utilization >= 100.0) status_text = "FAIL";
        
        double margin = req_time_ms > 0 ? ((req_time_ms - wcet_ms) / req_time_ms) * 100.0 : 0.0;
        
        file << "    <tr>\n"
             << "      <td>" << result.function_name << "</td>\n"
             << "      <td>" << req_id << "</td>\n"
             << "      <td>" << std::fixed << std::setprecision(3) << req_time_ms << "</td>\n"
             << "      <td>" << std::fixed << std::setprecision(3) << wcet_ms << "</td>\n"
             << "      <td>" << std::fixed << std::setprecision(1) 
                << (margin > 0 ? margin : 0.0) << "%</td>\n"
             << "      <td>" << std::fixed << std::setprecision(2) 
                << (1.0 + result.safety_margin) << "x</td>\n"
             << "      <td class=\"" << status_class << "\">" << status_text << "</td>\n"
             << "      <td>\n"
             << "        <div class=\"bar-container\">\n"
             << "          <div class=\"bar " 
                << (utilization >= 100.0 ? "bar-exceeded" : 
                    (utilization > 90.0 ? "bar-warning" : "bar-safe")) 
                << "\" style=\"width:" << std::min(100.0, utilization) << "%\"></div>\n"
             << "        </div>\n"
             << "      </td>\n"
             << "    </tr>\n";
    }
    
    file << "  </table>\n\n";
    
    // Generate detailed function reports
    file << "  <h2>Detailed Function Analysis</h2>\n";
    
    for (const auto& result : report.results) {
        file << "  <div class=\"detail-section\">\n"
             << "    <h3>" << result.function_name << "</h3>\n"
             << "    <p>Analysis method: ";
        
        switch (result.method_used) {
            case AnalysisMethod::STATIC_ANALYSIS:
                file << "Static Analysis";
                break;
            case AnalysisMethod::MEASUREMENT_BASED:
                file << "Measurement-Based";
                break;
            case AnalysisMethod::HYBRID:
                file << "Hybrid";
                break;
            case AnalysisMethod::ABSTRACT_INTERPRETATION:
                file << "Abstract Interpretation";
                break;
            case AnalysisMethod::PATH_ENUMERATION:
                file << "Path Enumeration";
                break;
            case AnalysisMethod::AIMD:
                file << "IPET";
                break;
            case AnalysisMethod::PROBABILISTIC:
                file << "Probabilistic";
                break;
            default:
                file << "Unknown";
        }
        
        file << "</p>\n"
             << "    <p>WCET estimate: " << std::fixed << std::setprecision(3) 
                << nsToMs(result.wcet_estimate_ns) << " ms</p>\n"
             << "    <p>WCET bound (with safety margin): " << std::fixed << std::setprecision(3) 
                << nsToMs(result.wcet_bound_ns) << " ms</p>\n"
             << "    <p>Maximum measured time: " << std::fixed << std::setprecision(3) 
                << nsToMs(result.wcet_measured_ns) << " ms</p>\n"
             << "    <p>Average execution time: " << std::fixed << std::setprecision(3) 
                << nsToMs(result.average_execution_ns) << " ms</p>\n"
             << "    <p>Standard deviation: " << std::fixed << std::setprecision(3) 
                << nsToMs(result.standard_deviation_ns) << " ms</p>\n"
             << "    <p>Safety margin: " << std::fixed << std::setprecision(1) 
                << (result.safety_margin * 100.0) << "%</p>\n"
             << "    <p>Confidence level: " << std::fixed << std::setprecision(2) 
                << (result.confidence_level * 100.0) << "%</p>\n";
        
        // Path-specific information
        if (!result.worst_case_path.empty()) {
            file << "    <p>Worst-case path: " << result.worst_case_path << "</p>\n";
        }
        
        // Bottleneck information
        if (!result.bottlenecks.empty()) {
            file << "    <h4>Bottlenecks</h4>\n";
            for (const auto& bottleneck : result.bottlenecks) {
                file << "    <div class=\"bottleneck\">" << bottleneck << "</div>\n";
            }
        }
        
        // Path WCET chart
        if (!result.path_wcets.empty() && result.path_wcets.size() <= 10) {
            file << "    <div class=\"chart\">\n"
                 << "      <canvas id=\"pathChart_" << result.function_name << "\"></canvas>\n"
                 << "    </div>\n";
        }
        
        file << "  </div>\n\n";
    }
    
    // Generate JavaScript for charts
    file << "  <script>\n"
         << "    // Component summary chart\n"
         << "    const componentCtx = document.getElementById('componentChart').getContext('2d');\n"
         << "    const componentChart = new Chart(componentCtx, {\n"
         << "      type: 'bar',\n"
         << "      data: {\n"
         << "        labels: [";
    
    // Group results by component
    std::map<std::string, std::vector<WCETResult>> component_results;
    std::map<std::string, std::string> req_to_component;
    
    for (const auto& req_pair : report.requirements) {
        req_to_component[req_pair.first] = req_pair.second.component_name;
    }
    
    for (const auto& result : report.results) {
        if (!result.requirement_id.empty()) {
            auto it = req_to_component.find(result.requirement_id);
            if (it != req_to_component.end()) {
                component_results[it->second].push_back(result);
            }
        }
    }
    
    // Write component labels
    bool first = true;
    for (const auto& comp_pair : component_results) {
        if (!first) file << ", ";
        file << "'" << comp_pair.first << "'";
        first = false;
    }
    
    file << "],\n"
         << "        datasets: [{\n"
         << "          label: 'WCET Utilization (%)',\n"
         << "          data: [";
    
    // Write component utilization data
    first = true;
    for (const auto& comp_pair : component_results) {
        if (!first) file << ", ";
        
        // Calculate average utilization for this component
        double total_util = 0.0;
        for (const auto& result : comp_pair.second) {
            std::string req_id = result.requirement_id;
            double req_time_ms = 0.0;
            
            auto req_it = report.requirements.find(req_id);
            if (req_it != report.requirements.end()) {
                req_time_ms = nsToMs(req_it->second.max_allowed_time_ns);
            }
            
            double wcet_ms = nsToMs(result.wcet_bound_ns);
            double util = req_time_ms > 0 ? (wcet_ms / req_time_ms) * 100.0 : 0.0;
            total_util += util;
        }
        
        double avg_util = comp_pair.second.empty() ? 
            0.0 : (total_util / comp_pair.second.size());
        file << avg_util;
        
        first = false;
    }
    
    file << "],\n"
         << "          backgroundColor: [";
    
    // Write component colors
    first = true;
    for (const auto& comp_pair : component_results) {
        if (!first) file << ", ";
        
        // Check if any function in this component fails its requirement
        bool any_fail = false;
        for (const auto& result : comp_pair.second) {
            if (!result.passes_requirement) {
                any_fail = true;
                break;
            }
        }
        
        if (any_fail) {
            file << "'rgba(244, 67, 54, 0.8)'"; // Red
        } else {
            file << "'rgba(76, 175, 80, 0.8)'"; // Green
        }
        
        first = false;
    }
    
    file << "],\n"
         << "          borderColor: [";
    
    // Write component border colors
    first = true;
    for (const auto& comp_pair : component_results) {
        if (!first) file << ", ";
        
        // Check if any function in this component fails its requirement
        bool any_fail = false;
        for (const auto& result : comp_pair.second) {
            if (!result.passes_requirement) {
                any_fail = true;
                break;
            }
        }
        
        if (any_fail) {
            file << "'rgba(244, 67, 54, 1)'"; // Red
        } else {
            file << "'rgba(76, 175, 80, 1)'"; // Green
        }
        
        first = false;
    }
    
    file << "],\n"
         << "          borderWidth: 1\n"
         << "        }]\n"
         << "      },\n"
         << "      options: {\n"
         << "        scales: {\n"
         << "          y: {\n"
         << "            beginAtZero: true,\n"
         << "            title: {\n"
         << "              display: true,\n"
         << "              text: 'WCET Utilization (%)'\n"
         << "            },\n"
         << "            suggestedMax: 120\n"
         << "          }\n"
         << "        },\n"
         << "        plugins: {\n"
         << "          legend: {\n"
         << "            display: false\n"
         << "          },\n"
         << "          tooltip: {\n"
         << "            callbacks: {\n"
         << "              label: function(context) {\n"
         << "                return context.raw.toFixed(1) + '% utilization';\n"
         << "              }\n"
         << "            }\n"
         << "          }\n"
         << "        }\n"
         << "      }\n"
         << "    });\n\n";
    
    // Generate path charts for each function
    for (const auto& result : report.results) {
        if (result.path_wcets.empty() || result.path_wcets.size() > 10) continue;
        
        file << "    // Path chart for " << result.function_name << "\n"
             << "    const pathCtx_" << result.function_name << " = document.getElementById('pathChart_" 
                << result.function_name << "').getContext('2d');\n"
             << "    const pathChart_" << result.function_name << " = new Chart(pathCtx_" 
                << result.function_name << ", {\n"
             << "      type: 'bar',\n"
             << "      data: {\n"
             << "        labels: [";
        
        // Write path labels
        first = true;
        size_t path_index = 1;
        for (const auto& path_pair : result.path_wcets) {
            if (!first) file << ", ";
            file << "'Path " << path_index++ << "'";
            first = false;
        }
        
        file << "],\n"
             << "        datasets: [{\n"
             << "          label: 'Path WCET (ms)',\n"
             << "          data: [";
        
        // Write path WCET data
        first = true;
        for (const auto& path_pair : result.path_wcets) {
            if (!first) file << ", ";
            file << nsToMs(path_pair.second);
            first = false;
        }
        
        file << "],\n"
             << "          backgroundColor: [";
        
        // Write path colors
        first = true;
        for (const auto& path_pair : result.path_wcets) {
            if (!first) file << ", ";
            
            // Worst case path gets a different color
            if (path_pair.first == result.worst_case_path) {
                file << "'rgba(255, 193, 7, 0.8)'"; // Amber
            } else {
                file << "'rgba(33, 150, 243, 0.8)'"; // Blue
            }
            
            first = false;
        }
        
        file << "],\n"
             << "          borderColor: [";
        
        // Write path border colors
        first = true;
        for (const auto& path_pair : result.path_wcets) {
            if (!first) file << ", ";
            
            // Worst case path gets a different color
            if (path_pair.first == result.worst_case_path) {
                file << "'rgba(255, 193, 7, 1)'"; // Amber
            } else {
                file << "'rgba(33, 150, 243, 1)'"; // Blue
            }
            
            first = false;
        }
        
        file << "],\n"
             << "          borderWidth: 1\n"
             << "        }]\n"
             << "      },\n"
             << "      options: {\n"
             << "        scales: {\n"
             << "          y: {\n"
             << "            beginAtZero: true,\n"
             << "            title: {\n"
             << "              display: true,\n"
             << "              text: 'WCET (ms)'\n"
             << "            }\n"
             << "          }\n"
             << "        },\n"
             << "        plugins: {\n"
             << "          legend: {\n"
             << "            display: false\n"
             << "          },\n"
             << "          tooltip: {\n"
             << "            callbacks: {\n"
             << "              title: function(context) {\n"
             << "                return context[0].label;\n"
             << "              },\n"
             << "              label: function(context) {\n"
             << "                return context.raw.toFixed(3) + ' ms';\n"
             << "              },\n"
             << "              afterLabel: function(context) {\n";
        
        // Write path descriptions to tooltips
        file << "                const paths = {";
        first = true;
        path_index = 1;
        for (const auto& path_pair : result.path_wcets) {
            if (!first) file << ", ";
            std::string path_str = path_pair.first;
            // Escape quotes for JavaScript string
            std::string escaped_path = path_str;
            size_t pos = 0;
            while ((pos = escaped_path.find('"', pos)) != std::string::npos) {
                escaped_path.replace(pos, 1, "\\\"");
                pos += 2;
            }
            file << path_index++ << ": \"" << escaped_path << "\"";
            first = false;
        }
        file << "};\n"
             << "                const idx = context.dataIndex + 1;\n"
             << "                return paths[idx] ? 'Path: ' + paths[idx] : '';\n"
             << "              }\n"
             << "            }\n"
             << "          }\n"
             << "        }\n"
             << "      }\n"
             << "    });\n\n";
    }
    
    file << "  </script>\n"
         << "</div>\n"
         << "</body>\n"
         << "</html>";
    
    file.close();
}

// Export WCET data to CSV format
void WCETAnalysisTools::exportWCETDataToCSV(const std::string& filename) {
    // Generate report data
    WCETAnalysisReport report = analyzeAutopilotSystem();
    
    std::ofstream file(filename);
    if (!file.is_open()) {
        // Log error
        return;
    }
    
    // Write CSV header
    file << "Function,Component,RequirementID,RequiredTime_ms,WCETBound_ms,SafetyMargin,"
         << "ConfidenceLevel,WCETEstimate_ms,WCETMeasured_ms,AverageTime_ms,"
         << "MedianTime_ms,StandardDeviation_ms,SampleCount,PathCount,Status\n";
    
    // Write function data
    for (const auto& result : report.results) {
        std::string req_id = result.requirement_id;
        std::string component = "";
        double req_time_ms = 0.0;
        
        auto req_it = report.requirements.find(req_id);
        if (req_it != report.requirements.end()) {
            component = req_it->second.component_name;
            req_time_ms = nsToMs(req_it->second.max_allowed_time_ns);
        }
        
        file << result.function_name << ","
             << component << ","
             << req_id << ","
             << std::fixed << std::setprecision(3) << req_time_ms << ","
             << std::fixed << std::setprecision(3) << nsToMs(result.wcet_bound_ns) << ","
             << std::fixed << std::setprecision(3) << result.safety_margin << ","
             << std::fixed << std::setprecision(3) << result.confidence_level << ","
             << std::fixed << std::setprecision(3) << nsToMs(result.wcet_estimate_ns) << ","
             << std::fixed << std::setprecision(3) << nsToMs(result.wcet_measured_ns) << ","
             << std::fixed << std::setprecision(3) << nsToMs(result.average_execution_ns) << ","
             << std::fixed << std::setprecision(3) << nsToMs(result.median_execution_ns) << ","
             << std::fixed << std::setprecision(3) << nsToMs(result.standard_deviation_ns) << ","
             << result.sample_count << ","
             << result.path_count << ","
             << (result.passes_requirement ? "PASS" : "FAIL") << "\n";
    }
    
    file.close();
}

// Generate a DO-178C compliance report with visualizations
void WCETAnalysisTools::generateDO178CComplianceReport(const std::string& filename) {
    // Generate report data
    WCETAnalysisReport report = analyzeAutopilotSystem();
    
    std::ofstream file(filename);
    if (!file.is_open()) {
        // Log error
        return;
    }
    
    // Write HTML report
    file << "<!DOCTYPE html>\n"
         << "<html lang=\"en\">\n"
         << "<head>\n"
         << "  <meta charset=\"UTF-8\">\n"
         << "  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
         << "  <title>DO-178C Timing Compliance Report</title>\n"
         << "  <style>\n"
         << "    body { font-family: Arial, sans-serif; margin: 20px; line-height: 1.6; }\n"
         << "    h1, h2, h3 { color: #333; }\n"
         << "    .container { max-width: 1200px; margin: 0 auto; }\n"
         << "    .summary { background: #f5f5f5; padding: 15px; border-radius: 5px; margin-bottom: 20px; }\n"
         << "    .pass { color: green; font-weight: bold; }\n"
         << "    .fail { color: red; font-weight: bold; }\n"
         << "    .warning { color: orange; font-weight: bold; }\n"
         << "    table { width: 100%; border-collapse: collapse; margin-bottom: 20px; }\n"
         << "    th, td { padding: 8px; text-align: left; border-bottom: 1px solid #ddd; }\n"
         << "    th { background-color: #f2f2f2; }\n"
         << "    tr:hover { background-color: #f5f5f5; }\n"
         << "    .chart { width: 100%; height: 400px; margin-bottom: 30px; }\n"
         << "    .certificate { border: 2px solid #333; padding: 20px; margin: 20px 0; text-align: center; }\n"
         << "    .certificate h2 { color: #333; margin-bottom: 10px; }\n"
         << "    .certificate-content { margin: 20px 0; }\n"
         << "    .signature { margin-top: 40px; border-top: 1px solid #333; padding-top: 10px; text-align: right; }\n"
         << "    .dal-section { margin: 20px 0; padding: 15px; border-radius: 5px; }\n"
         << "    .dal-a { background-color: #e8f5e9; border-left: 5px solid #4CAF50; }\n"
         << "    .dal-b { background-color: #e3f2fd; border-left: 5px solid #2196F3; }\n"
         << "    .dal-c { background-color: #fff8e1; border-left: 5px solid #FFC107; }\n"
         << "    .function-list { margin-left: 20px; }\n"
         << "  </style>\n"
         << "  <script src=\"https://cdn.jsdelivr.net/npm/chart.js\"></script>\n"
         << "</head>\n"
         << "<body>\n"
         << "<div class=\"container\">\n"
         << "  <h1>DO-178C Timing Compliance Report</h1>\n"
         << "  <div class=\"summary\">\n"
         << "    <h2>Executive Summary</h2>\n"
         << "    <p>Report ID: " << report.report_id << "</p>\n"
         << "    <p>Date: " << std::put_time(
                std::localtime(&std::chrono::system_clock::to_time_t(report.timestamp)),
                "%Y-%m-%d %H:%M:%S") << "</p>\n"
         << "    <p>Overall DO-178C timing compliance: <span class=\""
         << (report.overall_compliance ? "pass\">PASS" : "fail\">FAIL") << "</span></p>\n"
         << "  </div>\n\n";
    
    // Group results by DAL
    std::map<DevelopmentAssuranceLevel, std::vector<WCETResult>> dal_results;
    std::map<DevelopmentAssuranceLevel, size_t> dal_passes;
    std::map<DevelopmentAssuranceLevel, size_t> dal_failures;
    
    for (const auto& result : report.results) {
        const auto& req_id = result.requirement_id;
        if (req_id.empty()) continue;
        
        auto req_it = report.requirements.find(req_id);
        if (req_it == report.requirements.end()) continue;
        
        DevelopmentAssuranceLevel dal = req_it->second.dal;
        dal_results[dal].push_back(result);
        
        if (result.passes_requirement) {
            dal_passes[dal]++;
        } else {
            dal_failures[dal]++;
        }
    }
    
    // Generate DAL compliance chart
    file << "  <h2>Compliance by Development Assurance Level</h2>\n"
         << "  <div class=\"chart\">\n"
         << "    <canvas id=\"dalChart\"></canvas>\n"
         << "  </div>\n\n";
    
    // Generate detailed DAL sections
    for (const auto& dal_pair : dal_results) {
        DevelopmentAssuranceLevel dal = dal_pair.first;
        const auto& results = dal_pair.second;
        
        std::string dal_letter;
        std::string dal_class;
        
        switch (dal) {
            case DevelopmentAssuranceLevel::DAL_A:
                dal_letter = "A";
                dal_class = "dal-a";
                break;
            case DevelopmentAssuranceLevel::DAL_B:
                dal_letter = "B";
                dal_class = "dal-b";
                break;
            case DevelopmentAssuranceLevel::DAL_C:
                dal_letter = "C";
                dal_class = "dal-c";
                break;
            default:
                dal_letter = "Other";
                dal_class = "";
        }
        
        file << "  <div class=\"dal-section " << dal_class << "\">\n"
             << "    <h3>DAL " << dal_letter << " Functions</h3>\n"
             << "    <p>Total functions: " << results.size() << "</p>\n"
             << "    <p>Passing: " << dal_passes[dal] << "</p>\n"
             << "    <p>Failing: " << dal_failures[dal] << "</p>\n"
             << "    <p>Compliance rate: " << 
                (results.empty() ? 100 : (dal_passes[dal] * 100 / results.size())) << "%</p>\n\n"
             << "    <div class=\"function-list\">\n";
        
        for (const auto& result : results) {
            auto req_it = report.requirements.find(result.requirement_id);
            std::string desc;
            if (req_it != report.requirements.end()) {
                desc = req_it->second.description;
            }
            
            file << "      <p><span class=\"" << (result.passes_requirement ? "pass" : "fail") << "\">"
                 << (result.passes_requirement ? "✓" : "✗") << "</span> " 
                 << result.function_name;
                 
            if (!desc.empty()) {
                file << " - " << desc;
            }
            
            file << "</p>\n";
        }
        
        file << "    </div>\n"
             << "  </div>\n\n";
    }
    
    // Generate critical timing components section
    file << "  <h2>Critical Timing Components</h2>\n";
    
    struct ComponentRequirement {
        std::string name;
        std::string description;
        double requirement_ms;
    };
    
    std::vector<ComponentRequirement> critical_requirements = {
        {"FlightControlComputer", "Cycle time requirement", 20.0},
        {"FlightControlComputer", "Loop delay requirement", 40.0},
        {"AutopilotFlightDirector", "Mode transition requirement", 1000.0},
        {"AutopilotFlightDirector", "Annunciation requirement", 500.0},
        {"SensorInterface", "Update rate requirement (40Hz)", 25.0},
        {"SensorInterface", "End-to-end latency requirement", 50.0},
        {"FlightEnvelopeProtection", "Intervention timing requirement", 200.0},
        {"StallProtectionSystem", "Warning timing requirement", 3000.0},
        {"StallProtectionSystem", "Pusher activation requirement", 1000.0}
    };
    
    file << "  <table>\n"
         << "    <tr>\n"
         << "      <th>Component</th>\n"
         << "      <th>Timing Requirement</th>\n"
         << "      <th>Required (ms)</th>\n"
         << "      <th>Status</th>\n"
         << "    </tr>\n";
    
    for (const auto& cr : critical_requirements) {
        // Find if any function in this component fails this requirement
        bool requirement_met = true;
        for (const auto& result : report.results) {
            auto req_it = report.requirements.find(result.requirement_id);
            if (req_it != report.requirements.end() && 
                req_it->second.component_name == cr.name &&
                req_it->second.description.find(cr.description) != std::string::npos) {
                
                if (!result.passes_requirement) {
                    requirement_met = false;
                    break;
                }
            }
        }
        
        file << "    <tr>\n"
             << "      <td>" << cr.name << "</td>\n"
             << "      <td>" << cr.description << "</td>\n"
             << "      <td>" << cr.requirement_ms << " ms</td>\n"
             << "      <td class=\"" << (requirement_met ? "pass" : "fail") << "\">"
                << (requirement_met ? "PASS" : "FAIL") << "</td>\n"
             << "    </tr>\n";
    }
    
    file << "  </table>\n\n";
    
    // Generate WCET analysis methods section
    file << "  <h2>WCET Analysis Methods</h2>\n"
         << "  <table>\n"
         << "    <tr>\n"
         << "      <th>Method</th>\n"
         << "      <th>Description</th>\n"
         << "    </tr>\n";
    
    file << "    <tr><td>Primary method</td><td>";
    
    switch (report.options.method) {
        case AnalysisMethod::STATIC_ANALYSIS:
            file << "Static Analysis";
            break;
        case AnalysisMethod::MEASUREMENT_BASED:
            file << "Measurement-Based";
            break;
        case AnalysisMethod::HYBRID:
            file << "Hybrid";
            break;
        case AnalysisMethod::ABSTRACT_INTERPRETATION:
            file << "Abstract Interpretation";
            break;
        case AnalysisMethod::PATH_ENUMERATION:
            file << "Path Enumeration";
            break;
        case AnalysisMethod::AIMD:
            file << "IPET";
            break;
        case AnalysisMethod::PROBABILISTIC:
            file << "Probabilistic";
            break;
        default:
            file << "Unknown";
    }
    
    file << "</td></tr>\n";
    
    file << "    <tr><td>Path analysis level</td><td>";
    
    switch (report.options.level) {
        case PathAnalysisLevel::FUNCTION:
            file << "Function-level";
            break;
        case PathAnalysisLevel::BLOCK:
            file << "Basic block-level";
            break;
        case PathAnalysisLevel::INSTRUCTION:
            file << "Instruction-level";
            break;
        case PathAnalysisLevel::PIPELINE:
            file << "Pipeline-level";
            break;
        case PathAnalysisLevel::CACHE:
            file << "Cache-aware";
            break;
        case PathAnalysisLevel::MEMORY:
            file << "Memory-aware";
            break;
        case PathAnalysisLevel::FULL:
            file << "Full system";
            break;
        default:
            file << "Unknown";
    }
    
    file << "</td></tr>\n"
         << "    <tr><td>Statistical confidence level</td><td>" 
            << (report.options.confidence_level * 100.0) << "%</td></tr>\n"
         << "    <tr><td>Safety margin</td><td>" 
            << (report.options.safety_margin * 100.0) << "%</td></tr>\n"
         << "  </table>\n\n";
    
    // Generate certification section
    file << "  <div class=\"certificate\">\n"
         << "    <h2>DO-178C Certification Attestation</h2>\n"
         << "    <div class=\"certificate-content\">\n"
         << "      <p>This report attests that the WCET analysis for the autopilot system "
         << (report.overall_compliance ? "meets" : "does not meet")
         << " all timing requirements specified in DO-178C.</p>\n"
         << "      <p>The analysis was performed using "
         << (report.options.method == AnalysisMethod::HYBRID ? "hybrid static and measurement-based" : 
             report.options.method == AnalysisMethod::STATIC_ANALYSIS ? "static" : 
             report.options.method == AnalysisMethod::MEASUREMENT_BASED ? "measurement-based" : "advanced")
         << " WCET analysis techniques with a safety margin of "
         << (report.options.safety_margin * 100.0) << "% and confidence level of "
         << (report.options.confidence_level * 100.0) << "%.</p>\n";
         
    if (!report.overall_compliance) {
        file << "      <p>Remediation is required for the following functions:</p>\n"
             << "      <ul>\n";
        
        for (const auto& result : report.results) {
            if (!result.passes_requirement) {
                auto req_it = report.requirements.find(result.requirement_id);
                std::string component = req_it != report.requirements.end() ? 
                    req_it->second.component_name : "";
                
                file << "        <li>" << result.function_name;
                if (!component.empty()) {
                    file << " (" << component << ")";
                }
                file << "</li>\n";
            }
        }
        
        file << "      </ul>\n";
    }
    
    file << "    </div>\n"
         << "    <div class=\"signature\">\n"
         << "      <p>Generated: " << std::put_time(
                std::localtime(&std::chrono::system_clock::to_time_t(report.timestamp)),
                "%Y-%m-%d %H:%M:%S") << "</p>\n"
         << "      <p>Report ID: " << report.report_id << "</p>\n"
         << "    </div>\n"
         << "  </div>\n";
    
    // Generate JavaScript for charts
    file << "  <script>\n"
         << "    // DAL compliance chart\n"
         << "    const dalCtx = document.getElementById('dalChart').getContext('2d');\n"
         << "    const dalChart = new Chart(dalCtx, {\n"
         << "      type: 'bar',\n"
         << "      data: {\n"
         << "        labels: [";
    
    // Write DAL labels
    first = true;
    for (const auto& dal_pair : dal_results) {
        if (!first) file << ", ";
        
        switch (dal_pair.first) {
            case DevelopmentAssuranceLevel::DAL_A:
                file << "'DAL A'";
                break;
            case DevelopmentAssuranceLevel::DAL_B:
                file << "'DAL B'";
                break;
            case DevelopmentAssuranceLevel::DAL_C:
                file << "'DAL C'";
                break;
            case DevelopmentAssuranceLevel::DAL_D:
                file << "'DAL D'";
                break;
            case DevelopmentAssuranceLevel::DAL_E:
                file << "'DAL E'";
                break;
            default:
                file << "'Unknown'";
        }
        
        first = false;
    }
    
    file << "],\n"
         << "        datasets: [{\n"
         << "          label: 'Compliant',\n"
         << "          data: [";
    
    // Write passing function counts
    first = true;
    for (const auto& dal_pair : dal_results) {
        if (!first) file << ", ";
        file << dal_passes[dal_pair.first];
        first = false;
    }
    
    file << "],\n"
         << "          backgroundColor: 'rgba(76, 175, 80, 0.8)',\n" // Green
         << "          borderColor: 'rgba(76, 175, 80, 1)',\n"
         << "          borderWidth: 1\n"
         << "        }, {\n"
         << "          label: 'Non-Compliant',\n"
         << "          data: [";
    
    // Write failing function counts
    first = true;
    for (const auto& dal_pair : dal_results) {
        if (!first) file << ", ";
        file << dal_failures[dal_pair.first];
        first = false;
    }
    
    file << "],\n"
         << "          backgroundColor: 'rgba(244, 67, 54, 0.8)',\n" // Red
         << "          borderColor: 'rgba(244, 67, 54, 1)',\n"
         << "          borderWidth: 1\n"
         << "        }]\n"
         << "      },\n"
         << "      options: {\n"
         << "        scales: {\n"
         << "          x: {\n"
         << "            stacked: true\n"
         << "          },\n"
         << "          y: {\n"
         << "            stacked: true,\n"
         << "            beginAtZero: true,\n"
         << "            title: {\n"
         << "              display: true,\n"
         << "              text: 'Number of Functions'\n"
         << "            }\n"
         << "          }\n"
         << "        },\n"
         << "        plugins: {\n"
         << "          tooltip: {\n"
         << "            callbacks: {\n"
         << "              footer: function(tooltipItems) {\n"
         << "                const total = tooltipItems[0].parsed.y + tooltipItems[1].parsed.y;\n"
         << "                const percent = tooltipItems[0].datasetIndex === 0 ?\n"
         << "                  (tooltipItems[0].parsed.y / total * 100).toFixed(1) :\n"
         << "                  (tooltipItems[0].parsed.y / total * 100).toFixed(1);\n"
         << "                return 'Compliance: ' + percent + '%';\n"
         << "              }\n"
         << "            }\n"
         << "          }\n"
         << "        }\n"
         << "      }\n"
         << "    });\n"
         << "  </script>\n"
         << "</div>\n"
         << "</body>\n"
         << "</html>";
    
    file.close();
}

} // namespace ap