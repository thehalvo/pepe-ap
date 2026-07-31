#include "formal_timing_verification_reporter.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <algorithm>
#include <iomanip>
#include <ctime>
#include <cmath>
#include <json/json.h>

namespace ap {

namespace fs = std::filesystem;

FormalTimingVerificationReporter::FormalTimingVerificationReporter()
    : analysis_date_(std::chrono::system_clock::now()) {
}

FormalTimingVerificationReporter::~FormalTimingVerificationReporter() = default;

StatusCode FormalTimingVerificationReporter::initialize(
    const std::string& project_name,
    const TimingAnalysisConfig& analysis_config) {
    
    project_name_ = project_name;
    analysis_config_ = analysis_config;
    analysis_date_ = std::chrono::system_clock::now();
    
    std::cout << "Formal Timing Verification Reporter initialized for: " << project_name_
              << " on " << analysis_config_.hardware_platform << std::endl;
    
    return StatusCode::SUCCESS;
}

StatusCode FormalTimingVerificationReporter::registerRequirement(
    const TimingRequirement& requirement) {
    
    if (requirement.requirement_id.empty()) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    requirements_[requirement.requirement_id] = requirement;
    function_to_requirements_[requirement.function_scope].push_back(requirement.requirement_id);
    
    return StatusCode::SUCCESS;
}

StatusCode FormalTimingVerificationReporter::recordVerificationResult(
    const TimingVerificationResult& result) {
    
    // Validate requirement exists
    if (requirements_.find(result.requirement_id) == requirements_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    verification_results_.push_back(result);
    return StatusCode::SUCCESS;
}

StatusCode FormalTimingVerificationReporter::recordTimingAnomaly(
    const TimingAnomaly& anomaly) {
    
    timing_anomalies_.push_back(anomaly);
    return StatusCode::SUCCESS;
}

TimingVerificationSummary FormalTimingVerificationReporter::calculateVerificationSummary() const {
    TimingVerificationSummary summary{};
    
    summary.total_requirements = requirements_.size();
    
    // Track verified requirements
    std::set<std::string> verified_requirements;
    std::set<std::string> passed_requirements;
    
    double total_margin = 0.0;
    size_t margin_count = 0;
    
    for (const auto& result : verification_results_) {
        verified_requirements.insert(result.requirement_id);
        
        if (result.meets_requirement) {
            passed_requirements.insert(result.requirement_id);
        } else {
            summary.failed_requirements++;
        }
        
        // Track margins
        if (result.margin_percent > 0) {
            total_margin += result.margin_percent;
            margin_count++;
        } else if (result.margin_percent < 10.0 && result.meets_requirement) {
            summary.marginal_functions.push_back(result.function_name);
        }
        
        // Track critical functions (negative margin)
        if (result.margin_percent < 0) {
            summary.critical_functions.push_back(result.function_name);
        }
        
        // Update component metrics
        auto& req = requirements_.at(result.requirement_id);
        summary.requirements_by_component[req.function_scope]++;
        if (result.meets_requirement) {
            summary.passed_by_component[req.function_scope]++;
        }
        summary.wcet_by_component[req.function_scope] = 
            std::max(summary.wcet_by_component[req.function_scope], result.measured_wcet_ms);
    }
    
    summary.verified_requirements = verified_requirements.size();
    summary.passed_requirements = passed_requirements.size();
    
    if (summary.total_requirements > 0) {
        summary.verification_coverage_percent = 
            (static_cast<double>(summary.verified_requirements) / summary.total_requirements) * 100.0;
    }
    
    if (margin_count > 0) {
        summary.average_margin_percent = total_margin / margin_count;
    }
    
    // Calculate total system WCET
    for (const auto& [component, wcet] : summary.wcet_by_component) {
        summary.total_system_wcet_ms += wcet;
    }
    
    summary.timing_anomalies_found = timing_anomalies_.size();
    
    return summary;
}

bool FormalTimingVerificationReporter::generateTimingVerificationReport(
    const std::string& output_file) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        auto summary = calculateVerificationSummary();
        
        file << generateHTMLHeader("Formal Timing Verification Report");
        
        // Report header
        file << "<div style='border: 3px solid black; padding: 20px; margin-bottom: 20px;'>\n";
        file << "<h1>Formal Timing Verification Report</h1>\n";
        file << "<table style='width: 100%;'>\n";
        file << "<tr><td><strong>Project:</strong></td><td>" << project_name_ << "</td></tr>\n";
        file << "<tr><td><strong>Hardware Platform:</strong></td><td>" 
             << analysis_config_.hardware_platform << "</td></tr>\n";
        file << "<tr><td><strong>Processor:</strong></td><td>" 
             << analysis_config_.processor_model << " @ " 
             << analysis_config_.clock_frequency_mhz << " MHz</td></tr>\n";
        file << "<tr><td><strong>RTOS:</strong></td><td>" 
             << analysis_config_.rtos_name << " " << analysis_config_.rtos_version << "</td></tr>\n";
        auto analysis_time = std::chrono::system_clock::to_time_t(analysis_date_);
        file << "<tr><td><strong>Analysis Date:</strong></td><td>"
             << std::put_time(std::localtime(&analysis_time), "%Y-%m-%d") << "</td></tr>\n";
        file << "</table>\n</div>\n";
        
        // Executive summary
        generateExecutiveSummary(file, summary);
        
        // Timing requirements verification
        file << "<h2>2. Timing Requirements Verification</h2>\n";
        generateDetailedResults(file);
        
        // Critical path analysis
        file << "<h2>3. Critical Path Analysis</h2>\n";
        generateCriticalPathAnalysis(file);
        
        // Timing anomalies
        if (!timing_anomalies_.empty()) {
            file << "<h2>4. Timing Anomalies</h2>\n";
            file << "<table>\n";
            file << "<tr><th>Function</th><th>Anomaly Type</th><th>Description</th>";
            file << "<th>Impact (ms)</th><th>Mitigation</th></tr>\n";
            
            for (const auto& anomaly : timing_anomalies_) {
                file << "<tr>\n";
                file << "<td>" << anomaly.function_name << "</td>\n";
                file << "<td>" << anomaly.anomaly_type << "</td>\n";
                file << "<td>" << anomaly.description << "</td>\n";
                file << "<td>" << std::fixed << std::setprecision(3) 
                     << anomaly.impact_ms << "</td>\n";
                file << "<td>" << anomaly.mitigation << "</td>\n";
                file << "</tr>\n";
            }
            
            file << "</table>\n";
        }
        
        // Hardware assumptions
        file << "<h2>5. Hardware Configuration & Assumptions</h2>\n";
        generateHardwareAssumptions(file);
        
        // Certification statement
        generateCertificationStatement(file);
        
        file << "</body></html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating timing verification report: " << e.what() << std::endl;
        return false;
    }
}

bool FormalTimingVerificationReporter::generateComplianceMatrix(
    const std::string& output_file) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        file << generateHTMLHeader("Timing Requirements Compliance Matrix");
        
        file << "<h1>Timing Requirements Compliance Matrix</h1>\n";
        auto matrix_gen_time = std::chrono::system_clock::to_time_t(analysis_date_);
        file << "<p>Generated: " << std::put_time(std::localtime(&matrix_gen_time), "%Y-%m-%d %H:%M:%S") << "</p>\n";
        
        // Compliance matrix
        file << "<table>\n";
        file << "<tr><th>Requirement ID</th><th>Description</th><th>Component</th>";
        file << "<th>Bound (ms)</th><th>Measured (ms)</th><th>Analytical (ms)</th>";
        file << "<th>Margin</th><th>Status</th><th>Evidence</th></tr>\n";
        
        for (const auto& [req_id, requirement] : requirements_) {
            // Find verification result
            const TimingVerificationResult* result = nullptr;
            for (const auto& res : verification_results_) {
                if (res.requirement_id == req_id) {
                    result = &res;
                    break;
                }
            }
            
            file << "<tr>\n";
            file << "<td>" << req_id << "</td>\n";
            file << "<td>" << requirement.description << "</td>\n";
            file << "<td>" << requirement.function_scope << "</td>\n";
            file << "<td>" << std::fixed << std::setprecision(3) 
                 << requirement.bound_ms << "</td>\n";
            
            if (result) {
                file << "<td>" << std::fixed << std::setprecision(3) 
                     << result->measured_wcet_ms << "</td>\n";
                file << "<td>" << std::fixed << std::setprecision(3) 
                     << result->analytical_wcet_ms << "</td>\n";
                file << "<td>" << std::fixed << std::setprecision(1) 
                     << result->margin_percent << "%</td>\n";
                file << "<td style='color: " 
                     << (result->meets_requirement ? "green" : "red") << ";'>"
                     << (result->meets_requirement ? "PASS" : "FAIL") << "</td>\n";
                file << "<td>" << result->evidence_reference << "</td>\n";
            } else {
                file << "<td>-</td><td>-</td><td>-</td>\n";
                file << "<td style='color: orange;'>NOT VERIFIED</td>\n";
                file << "<td>-</td>\n";
            }
            
            file << "</tr>\n";
        }
        
        file << "</table>\n";
        
        // Summary statistics
        auto summary = calculateVerificationSummary();
        file << "<h2>Compliance Summary</h2>\n";
        file << "<ul>\n";
        file << "<li>Total Requirements: " << summary.total_requirements << "</li>\n";
        file << "<li>Verified: " << summary.verified_requirements << " ("
             << std::fixed << std::setprecision(1) << summary.verification_coverage_percent 
             << "%)</li>\n";
        file << "<li>Passed: " << summary.passed_requirements << "</li>\n";
        file << "<li>Failed: " << summary.failed_requirements << "</li>\n";
        file << "<li>Average Margin: " << std::fixed << std::setprecision(1) 
             << summary.average_margin_percent << "%</li>\n";
        file << "</ul>\n";
        
        file << "</body></html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating compliance matrix: " << e.what() << std::endl;
        return false;
    }
}

bool FormalTimingVerificationReporter::generateCertificationEvidence(
    const std::string& output_directory) {
    
    try {
        // Create output directory
        fs::create_directories(output_directory);
        
        bool success = true;
        
        // 1. Main timing verification report
        success &= generateTimingVerificationReport(
            output_directory + "/Timing_Verification_Report.html");
        
        // 2. WCET analysis report
        success &= generateWCETAnalysisReport(
            output_directory + "/WCET_Analysis_Report.html");
        
        // 3. Compliance matrix
        success &= generateComplianceMatrix(
            output_directory + "/Timing_Compliance_Matrix.html");
        
        // 4. Anomaly report
        if (!timing_anomalies_.empty()) {
            success &= generateAnomalyReport(
                output_directory + "/Timing_Anomaly_Report.html");
        }
        
        // 5. Timing budget report
        success &= generateTimingBudgetReport(
            output_directory + "/Timing_Budget_Allocation.html");
        
        // 6. Export raw data
        success &= (exportTimingData(
            output_directory + "/timing_verification_data.json", "JSON") == StatusCode::SUCCESS);
        
        return success;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating certification evidence: " << e.what() << std::endl;
        return false;
    }
}

void FormalTimingVerificationReporter::generateExecutiveSummary(
    std::ofstream& file, 
    const TimingVerificationSummary& summary) const {
    
    file << "<h2>1. Executive Summary</h2>\n";
    
    bool all_passed = summary.failed_requirements == 0 && 
                     summary.verified_requirements == summary.total_requirements;
    
    file << "<div style='background-color: " 
         << (all_passed ? "#d4edda" : "#f8d7da") 
         << "; padding: 15px; margin: 20px 0; border-radius: 5px;'>\n";
    file << "<h3>" << (all_passed ? "✓ All Timing Requirements Met" : 
                                    "✗ Timing Requirements Not Fully Met") << "</h3>\n";
    file << "<p>Verification Coverage: " << std::fixed << std::setprecision(1) 
         << summary.verification_coverage_percent << "%</p>\n";
    file << "<p>Requirements Passed: " << summary.passed_requirements << "/" 
         << summary.total_requirements << "</p>\n";
    file << "</div>\n";
    
    // Key metrics
    file << "<table>\n";
    file << "<tr><th>Metric</th><th>Value</th></tr>\n";
    file << "<tr><td>Total System WCET</td><td>" << std::fixed << std::setprecision(3) 
         << summary.total_system_wcet_ms << " ms</td></tr>\n";
    file << "<tr><td>Average Timing Margin</td><td>" << std::fixed << std::setprecision(1) 
         << summary.average_margin_percent << "%</td></tr>\n";
    file << "<tr><td>Timing Anomalies Found</td><td>" 
         << summary.timing_anomalies_found << "</td></tr>\n";
    file << "<tr><td>Critical Functions</td><td>" 
         << summary.critical_functions.size() << "</td></tr>\n";
    file << "</table>\n";
    
    // Critical issues
    if (!summary.critical_functions.empty()) {
        file << "<h3 style='color: red;'>Critical Functions Exceeding Timing Bounds:</h3>\n";
        file << "<ul>\n";
        for (const auto& func : summary.critical_functions) {
            file << "<li>" << func << "</li>\n";
        }
        file << "</ul>\n";
    }
}

void FormalTimingVerificationReporter::generateDetailedResults(std::ofstream& file) const {
    // Group results by component
    std::map<std::string, std::vector<TimingVerificationResult>> results_by_component;
    
    for (const auto& result : verification_results_) {
        auto req_it = requirements_.find(result.requirement_id);
        if (req_it != requirements_.end()) {
            results_by_component[req_it->second.function_scope].push_back(result);
        }
    }
    
    for (const auto& [component, results] : results_by_component) {
        file << "<h3>" << component << "</h3>\n";
        file << "<table>\n";
        file << "<tr><th>Requirement</th><th>Bound</th><th>Measured WCET</th>";
        file << "<th>Analytical WCET</th><th>Margin</th><th>Method</th><th>Result</th></tr>\n";
        
        for (const auto& result : results) {
            auto req_it = requirements_.find(result.requirement_id);
            
            file << "<tr>\n";
            file << "<td>" << (req_it != requirements_.end() ? req_it->second.description : 
                              result.requirement_id) << "</td>\n";
            file << "<td>" << formatTimingValue(result.requirement_bound_ms) << "</td>\n";
            file << "<td>" << formatTimingValue(result.measured_wcet_ms) << "</td>\n";
            file << "<td>" << formatTimingValue(result.analytical_wcet_ms) << "</td>\n";
            file << "<td style='color: " 
                 << (result.margin_percent >= 10.0 ? "green" : 
                    (result.margin_percent >= 0 ? "orange" : "red")) << ";'>"
                 << std::fixed << std::setprecision(1) << result.margin_percent << "%</td>\n";
            file << "<td>" << result.verification_method << "</td>\n";
            file << "<td style='color: " << (result.meets_requirement ? "green" : "red") << ";'>"
                 << (result.meets_requirement ? "PASS" : "FAIL") << "</td>\n";
            file << "</tr>\n";
        }
        
        file << "</table>\n";
    }
}

void FormalTimingVerificationReporter::generateCriticalPathAnalysis(std::ofstream& file) const {
    file << "<p>Analysis of system critical timing paths:</p>\n";
    
    // Identify critical paths
    std::vector<std::pair<std::string, double>> critical_paths;
    
    // FCC control loop
    double fcc_loop_time = 0.0;
    std::vector<std::string> fcc_components = {
        "SensorDataFusion", "AutopilotFlightDirector", "FlightControlComputer"
    };
    for (const auto& comp : fcc_components) {
        auto it = std::find_if(verification_results_.begin(), verification_results_.end(),
            [&comp](const TimingVerificationResult& r) {
                return r.function_name.find(comp) != std::string::npos;
            });
        if (it != verification_results_.end()) {
            fcc_loop_time += it->measured_wcet_ms;
        }
    }
    critical_paths.push_back({"FCC Control Loop", fcc_loop_time});
    
    // Envelope protection path
    double fep_response_time = 0.0;
    std::vector<std::string> fep_components = {
        "EnvelopeDetection", "FEPIntervention", "ActuatorCommand"
    };
    for (const auto& comp : fep_components) {
        auto it = std::find_if(verification_results_.begin(), verification_results_.end(),
            [&comp](const TimingVerificationResult& r) {
                return r.function_name.find(comp) != std::string::npos;
            });
        if (it != verification_results_.end()) {
            fep_response_time += it->measured_wcet_ms;
        }
    }
    critical_paths.push_back({"Envelope Protection Response", fep_response_time});
    
    // Display critical paths
    file << "<table>\n";
    file << "<tr><th>Critical Path</th><th>Total WCET (ms)</th><th>Components</th></tr>\n";
    
    for (const auto& [path_name, wcet] : critical_paths) {
        file << "<tr>\n";
        file << "<td>" << path_name << "</td>\n";
        file << "<td>" << std::fixed << std::setprecision(3) << wcet << "</td>\n";
        file << "<td>";
        
        if (path_name == "FCC Control Loop") {
            file << "Sensors → Data Fusion → Autopilot → FCC → Actuators";
        } else if (path_name == "Envelope Protection Response") {
            file << "Envelope Detection → Protection Logic → Override Command";
        }
        
        file << "</td>\n";
        file << "</tr>\n";
    }
    
    file << "</table>\n";
}

void FormalTimingVerificationReporter::generateHardwareAssumptions(std::ofstream& file) const {
    file << "<table>\n";
    file << "<tr><th>Parameter</th><th>Configuration</th></tr>\n";
    file << "<tr><td>Hardware Platform</td><td>" << analysis_config_.hardware_platform << "</td></tr>\n";
    file << "<tr><td>Processor</td><td>" << analysis_config_.processor_model << "</td></tr>\n";
    file << "<tr><td>Clock Frequency</td><td>" << analysis_config_.clock_frequency_mhz << " MHz</td></tr>\n";
    file << "<tr><td>Cache Configuration</td><td>" << analysis_config_.cache_configuration << "</td></tr>\n";
    file << "<tr><td>Memory Configuration</td><td>" << analysis_config_.memory_configuration << "</td></tr>\n";
    file << "<tr><td>RTOS</td><td>" << analysis_config_.rtos_name << " " << analysis_config_.rtos_version << "</td></tr>\n";
    file << "<tr><td>Cache Analysis</td><td>" << (analysis_config_.cache_analysis_enabled ? "Enabled" : "Disabled") << "</td></tr>\n";
    file << "<tr><td>Pipeline Analysis</td><td>" << (analysis_config_.pipeline_analysis_enabled ? "Enabled" : "Disabled") << "</td></tr>\n";
    file << "</table>\n";
    
    file << "<h3>Compiler Options</h3>\n";
    file << "<ul>\n";
    for (const auto& [option, value] : analysis_config_.compiler_options) {
        file << "<li>" << option << ": " << value << "</li>\n";
    }
    file << "</ul>\n";
}

void FormalTimingVerificationReporter::generateCertificationStatement(std::ofstream& file) const {
    auto summary = calculateVerificationSummary();
    
    file << "<div style='border: 2px solid black; padding: 30px; margin-top: 50px;'>\n";
    file << "<h2>Certification Statement</h2>\n";
    file << "<p>This formal timing verification has been conducted in accordance with ";
    file << "DO-178C guidelines for real-time safety-critical software.</p>\n";
    
    if (summary.failed_requirements == 0 && 
        summary.verification_coverage_percent == 100.0) {
        file << "<p style='color: green; font-weight: bold;'>✓ All timing requirements ";
        file << "have been formally verified and meet their specified bounds.</p>\n";
    } else {
        file << "<p style='color: red; font-weight: bold;'>✗ Timing verification incomplete ";
        file << "or requirements not met. See detailed results.</p>\n";
    }
    
    file << "<br><br>\n";
    file << "<table style='width: 100%; border: none;'>\n";
    file << "<tr>\n";
    file << "<td style='border: none; width: 45%;'>\n";
    file << "_______________________________<br>\n";
    file << "Timing Analysis Engineer<br>\n";
    file << "Date: _____________\n";
    file << "</td>\n";
    file << "<td style='border: none; width: 10%;'>&nbsp;</td>\n";
    file << "<td style='border: none; width: 45%;'>\n";
    file << "_______________________________<br>\n";
    file << "DER (Software)<br>\n";
    file << "Date: _____________\n";
    file << "</td>\n";
    file << "</tr>\n";
    file << "</table>\n";
    file << "</div>\n";
}

std::string FormalTimingVerificationReporter::generateHTMLHeader(const std::string& title) const {
    std::stringstream header;
    
    header << "<!DOCTYPE html>\n<html>\n<head>\n";
    header << "<title>" << title << " - " << project_name_ << "</title>\n";
    header << "<style>\n";
    header << "body { font-family: 'Courier New', monospace; margin: 20px; line-height: 1.6; }\n";
    header << "h1, h2, h3 { color: #333; }\n";
    header << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    header << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    header << "th { background-color: #4CAF50; color: white; }\n";
    header << "tr:nth-child(even) { background-color: #f2f2f2; }\n";
    header << ".timing-value { font-family: 'Courier New', monospace; }\n";
    header << "</style>\n</head>\n<body>\n";
    
    return header.str();
}

std::string FormalTimingVerificationReporter::formatTimingValue(double time_ms) const {
    std::stringstream ss;
    ss << std::fixed << std::setprecision(3) << time_ms << " ms";
    return ss.str();
}

// AutopilotTimingRequirements implementation
std::vector<TimingRequirement> AutopilotTimingRequirements::getFCCTimingRequirements() {
    return {
        {"TIM-FCC-001", "FCC control loop execution time", "FlightControlComputer::update", 
         20.0, "execution_time", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"measurement", "analysis"}},
        
        {"TIM-FCC-002", "Sensor to actuator latency", "FCC_Pipeline", 
         40.0, "response_time", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"measurement", "analysis"}},
        
        {"TIM-FCC-003", "Cross-channel comparison", "CrossChannelComparison::compare", 
         5.0, "execution_time", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"analysis"}}
    };
}

std::vector<TimingRequirement> AutopilotTimingRequirements::getSensorFusionRequirements() {
    return {
        {"TIM-SENS-001", "Sensor data fusion cycle", "DataFusionManager::fuseData", 
         10.0, "execution_time", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"measurement", "analysis"}},
        
        {"TIM-SENS-002", "Sensor pipeline latency", "SensorPipeline", 
         50.0, "response_time", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"measurement"}},
        
        {"TIM-SENS-003", "Fault detection time", "SensorFaultDetection::detect", 
         200.0, "deadline", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"analysis", "test"}}
    };
}

std::vector<TimingRequirement> AutopilotTimingRequirements::getFEPTimingRequirements() {
    return {
        {"TIM-FEP-001", "Envelope exceedance detection", "FEP::detectExceedance", 
         50.0, "execution_time", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"analysis"}},
        
        {"TIM-FEP-002", "FEP intervention response", "FEP_Response", 
         200.0, "response_time", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"measurement", "test"}},
        
        {"TIM-FEP-003", "Overspeed protection", "FEP::overspeedProtection", 
         100.0, "deadline", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"analysis", "test"}}
    };
}

std::vector<TimingRequirement> AutopilotTimingRequirements::getStallProtectionRequirements() {
    return {
        {"TIM-SPS-001", "Stall condition detection", "StallProtection::detectStall", 
         50.0, "execution_time", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"analysis"}},
        
        {"TIM-SPS-002", "Stick shaker activation", "StallProtection::activateShaker", 
         100.0, "deadline", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"measurement", "test"}},
        
        {"TIM-SPS-003", "Stick pusher activation", "StallProtection::activatePusher", 
         1000.0, "deadline", DesignAssuranceLevel::DAL_A, true, "DO-178C", {"measurement", "test"}}
    };
}

} // namespace ap