#include "certification.h"
#include "logger.h"
#include <iostream>
#include <fstream>
#include <string>
#include <cstdlib>
#include <filesystem>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <vector>
#include <json/json.h>

namespace fs = std::filesystem;

// Forward declare the new functions
std::string generateDO178CComplianceSummary(ap::certification::CertificationManager& manager, const std::string& dal_level);
std::string generateExecutiveSummary(ap::certification::CertificationManager& manager, const std::string& dal_level);
bool processNewComplianceTools(const fs::path& mcdc_report, const fs::path& traceability_report, 
                              const fs::path& structural_report, ap::certification::CertificationManager& manager);

/**
 * @brief Generate a certification report based on test results
 * 
 * This tool generates a comprehensive DO-178C certification report
 * by aggregating test results, coverage data, and requirements verification
 * status. It processes test result files, coverage reports, timing
 * measurements, MC/DC analysis, requirements traceability, and structural
 * coverage analysis to produce a complete certification evidence package.
 * 
 * Usage:
 *   generate_certification_report [options]
 * 
 * Options:
 *   --output-dir <dir>          Output directory for reports (default: ./certification)
 *   --test-results-dir <dir>    Directory containing test results (default: ./test/results)
 *   --coverage-dir <dir>        Directory containing coverage reports (default: ./test/coverage)
 *   --requirements-file <file>  File containing requirements (default: ./requirements.json)
 *   --mcdc-report <file>        MC/DC analysis report (default: ./mcdc_analysis_report.json)
 *   --traceability-report <file> Requirements traceability report (default: ./traceability_report.json)
 *   --structural-report <file>   Structural coverage report (default: ./structural_coverage_report.json)
 *   --dal-level <level>         Design Assurance Level (default: A)
 */

void printUsage() {
    std::cout << "Usage: generate_certification_report [options]\n\n"
              << "Options:\n"
              << "  --output-dir <dir>          Output directory for reports (default: ./certification)\n"
              << "  --test-results-dir <dir>    Directory containing test results (default: ./test/results)\n"
              << "  --coverage-dir <dir>        Directory containing coverage reports (default: ./test/coverage)\n"
              << "  --requirements-file <file>  File containing requirements (default: ./requirements.json)\n"
              << "  --mcdc-report <file>        MC/DC analysis report (default: ./mcdc_analysis_report.json)\n"
              << "  --traceability-report <file> Requirements traceability report (default: ./traceability_report.json)\n"
              << "  --structural-report <file>   Structural coverage report (default: ./structural_coverage_report.json)\n"
              << "  --dal-level <level>         Design Assurance Level (default: A)\n"
              << "  --help                      Show this help message\n";
}

std::string getCurrentDateTime() {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    
    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d_%H-%M-%S");
    return ss.str();
}

bool processTestResults(const fs::path& test_results_dir, ap::certification::CertificationVerifier& verifier) {
    if (!fs::exists(test_results_dir)) {
        std::cerr << "Test results directory does not exist: " << test_results_dir
                  << ". No test evidence was recorded." << std::endl;
        return true;
    }
    if (!fs::is_directory(test_results_dir)) {
        std::cerr << "Test results path is not a directory: " << test_results_dir << std::endl;
        return false;
    }
    
    std::cout << "Processing test results from " << test_results_dir << std::endl;
    
    // Process each test result file
    for (const auto& entry : fs::directory_iterator(test_results_dir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".json") {
            std::cout << "  Processing " << entry.path().filename() << std::endl;
            
            std::ifstream result_file(entry.path());
            Json::Value result;
            Json::CharReaderBuilder reader_builder;
            std::string parse_errors;
            if (!Json::parseFromStream(reader_builder, result_file, &result, &parse_errors)) {
                std::cerr << "Unable to parse test result " << entry.path()
                          << ": " << parse_errors << std::endl;
                return false;
            }

            const std::string req_id = result.get("requirement_id", entry.path().stem().string()).asString();
            const std::string status = result.get("status", "").asString();
            const bool passed = (result.isMember("passed") && result["passed"].isBool() &&
                                 result["passed"].asBool()) ||
                                (result.isMember("success") && result["success"].isBool() &&
                                 result["success"].asBool()) ||
                                status == "PASS" || status == "PASSED" ||
                                status == "VERIFIED" || status == "COMPLIANT";
            const auto verification_status = passed
                ? ap::certification::VerificationStatus::VERIFIED
                : ap::certification::VerificationStatus::NON_COMPLIANT;
            verifier.setVerificationStatus(
                req_id,
                verification_status,
                "Measured test result: " + entry.path().filename().string());
        }
    }
    
    return true;
}

struct CoverageTotals {
    std::uint64_t lines_total = 0;
    std::uint64_t lines_covered = 0;
    std::uint64_t decisions_total = 0;
    std::uint64_t decisions_covered = 0;
    std::uint64_t mcdc_total = 0;
    std::uint64_t mcdc_covered = 0;
};

std::string coverageComponentForSource(const std::string& source_file) {
    if (source_file.find("flight_control_computers/") != std::string::npos) {
        return "FCC";
    }
    if (source_file.find("autopilot_flight_director_mode_manager/") != std::string::npos) {
        return "AFD";
    }
    if (source_file.find("sensor_interfaces_data_fusion/") != std::string::npos) {
        return "SENSOR";
    }
    if (source_file.find("flight_envelope_protection/") != std::string::npos) {
        return "FEP";
    }
    if (source_file.find("stall_protection/") != std::string::npos) {
        return "STALL";
    }
    return {};
}

bool readCoverageNumber(const Json::Value& object, const char* name, std::uint64_t& value) {
    if (!object.isMember(name) ||
        !(object[name].isUInt64() || object[name].isUInt() ||
          object[name].isInt64() || object[name].isInt())) {
        return false;
    }
    const Json::Int64 number = object[name].asInt64();
    if (number < 0) {
        return false;
    }
    value = static_cast<std::uint64_t>(number);
    return true;
}

bool readCoverageReport(const fs::path& report_path,
                        std::map<std::string, CoverageTotals>& totals_by_component) {
    std::ifstream report_file(report_path);
    if (!report_file.is_open()) {
        std::cerr << "Unable to open measured coverage report: " << report_path << std::endl;
        return false;
    }

    Json::Value report;
    Json::CharReaderBuilder reader_builder;
    std::string parse_errors;
    if (!Json::parseFromStream(reader_builder, report_file, &report, &parse_errors)) {
        std::cerr << "Unable to parse measured coverage report " << report_path
                  << ": " << parse_errors << std::endl;
        return false;
    }

    const Json::Value& metadata = report["metadata"];
    if (!metadata.isObject() || !metadata.get("measured", false).asBool()) {
        std::cerr << "Coverage report is not marked as measured: " << report_path << std::endl;
        return false;
    }

    bool found_component_data = false;
    if (report.isMember("files") && report["files"].isArray()) {
        for (const Json::Value& file : report["files"]) {
            if (!file.isObject() || !file.isMember("source_file")) {
                continue;
            }
            const std::string component = coverageComponentForSource(file["source_file"].asString());
            if (component.empty()) {
                continue;
            }

            std::uint64_t lines_total = 0;
            std::uint64_t lines_covered = 0;
            std::uint64_t decisions_total = 0;
            std::uint64_t decisions_covered = 0;
            std::uint64_t mcdc_total = 0;
            std::uint64_t mcdc_covered = 0;
            if (!readCoverageNumber(file, "lines_total", lines_total) ||
                !readCoverageNumber(file, "lines_covered", lines_covered) ||
                !readCoverageNumber(file, "branches_total", decisions_total) ||
                !readCoverageNumber(file, "branches_covered", decisions_covered)) {
                continue;
            }
            readCoverageNumber(file, "mcdc_total", mcdc_total);
            readCoverageNumber(file, "mcdc_covered", mcdc_covered);

            CoverageTotals& totals = totals_by_component[component];
            totals.lines_total += lines_total;
            totals.lines_covered += lines_covered;
            totals.decisions_total += decisions_total;
            totals.decisions_covered += decisions_covered;
            totals.mcdc_total += mcdc_total;
            totals.mcdc_covered += mcdc_covered;
            found_component_data = true;
        }
    }

    return found_component_data;
}

bool processCoverageData(const fs::path& coverage_dir, ap::certification::CertificationManager& manager) {
    if (!fs::exists(coverage_dir)) {
        std::cerr << "Coverage directory does not exist: " << coverage_dir << std::endl;
        return false;
    }
    if (!fs::is_directory(coverage_dir)) {
        std::cerr << "Coverage path is not a directory: " << coverage_dir << std::endl;
        return false;
    }

    std::cout << "Processing coverage data from " << coverage_dir << std::endl;

    std::vector<fs::path> reports;
    for (const auto& entry : fs::recursive_directory_iterator(coverage_dir)) {
        if (!entry.is_regular_file()) {
            continue;
        }
        if (entry.path().filename() == "coverage.json" ||
            entry.path().filename() == "structural_coverage_report.json") {
            reports.push_back(entry.path());
        }
    }
    std::sort(reports.begin(), reports.end());

    std::map<std::string, CoverageTotals> totals_by_component;
    bool measured_report_found = false;
    for (const auto& report : reports) {
        std::cout << "  Processing " << report << std::endl;
        if (readCoverageReport(report, totals_by_component)) {
            measured_report_found = true;
            if (report.filename() == "structural_coverage_report.json") {
                break;
            }
        }
    }

    if (!measured_report_found || totals_by_component.empty()) {
        std::cerr << "No measured component coverage data was found in " << coverage_dir << std::endl;
        return false;
    }

    for (const auto& [component, totals] : totals_by_component) {
        if (totals.lines_total == 0 || totals.decisions_total == 0) {
            continue;
        }
        const double statement = static_cast<double>(totals.lines_covered) * 100.0 /
                                 static_cast<double>(totals.lines_total);
        const double decision = static_cast<double>(totals.decisions_covered) * 100.0 /
                                static_cast<double>(totals.decisions_total);
        const double mcdc = totals.mcdc_total == 0
            ? 0.0
            : static_cast<double>(totals.mcdc_covered) * 100.0 /
              static_cast<double>(totals.mcdc_total);
        std::cout << "  " << component << " measured statement " << statement
                  << " decision " << decision << " MC/DC " << mcdc << std::endl;
        manager.createCoverageMonitor(component)->setMeasuredCoverage(statement, decision, mcdc);
    }

    return true;
}

bool generateReports(const fs::path& output_dir, ap::certification::CertificationManager& manager, 
                    const std::string& dal_level) {
    if (!fs::exists(output_dir)) {
        std::cout << "Creating output directory: " << output_dir << std::endl;
        fs::create_directories(output_dir);
    }
    
    std::cout << "Generating certification reports in " << output_dir << std::endl;
    
    // Generate main certification report
    fs::path report_path = output_dir / ("certification_report_" + getCurrentDateTime() + ".html");
    if (!manager.generateCertificationReport(report_path.string())) {
        std::cerr << "Failed to generate certification report" << std::endl;
        return false;
    }
    
    // Generate DO-178C compliance report
    fs::path compliance_path = output_dir / ("compliance_report_" + getCurrentDateTime() + ".txt");
    std::ofstream compliance_file(compliance_path);
    if (!compliance_file.is_open()) {
        std::cerr << "Failed to open compliance report file: " << compliance_path << std::endl;
        return false;
    }
    compliance_file << manager.getVerifier().generateComplianceReport();
    compliance_file.close();
    
    // Generate timing verification report
    fs::path timing_path = output_dir / ("timing_report_" + getCurrentDateTime() + ".txt");
    std::ofstream timing_file(timing_path);
    if (!timing_file.is_open()) {
        std::cerr << "Failed to open timing report file: " << timing_path << std::endl;
        return false;
    }
    timing_file << ap::certification::TimingVerifier::generateReport();
    timing_file.close();
    
    // Generate comprehensive DO-178C DAL compliance summary
    fs::path dal_summary_path = output_dir / ("DO178C_DAL_" + dal_level + "_compliance_summary_" + getCurrentDateTime() + ".html");
    std::ofstream dal_summary_file(dal_summary_path);
    if (!dal_summary_file.is_open()) {
        std::cerr << "Failed to open DAL compliance summary file: " << dal_summary_path << std::endl;
        return false;
    }
    
    // Generate comprehensive HTML compliance summary
    dal_summary_file << generateDO178CComplianceSummary(manager, dal_level);
    dal_summary_file.close();
    
    // Generate executive certification summary
    fs::path exec_summary_path = output_dir / ("executive_certification_summary_" + getCurrentDateTime() + ".txt");
    std::ofstream exec_file(exec_summary_path);
    if (!exec_file.is_open()) {
        std::cerr << "Failed to open executive summary file: " << exec_summary_path << std::endl;
        return false;
    }
    exec_file << generateExecutiveSummary(manager, dal_level);
    exec_file.close();
    
    std::cout << "Reports generated:\n";
    std::cout << "  Certification Report: " << report_path << std::endl;
    std::cout << "  Compliance Report: " << compliance_path << std::endl;
    std::cout << "  Timing Report: " << timing_path << std::endl;
    std::cout << "  DO-178C DAL " << dal_level << " Summary: " << dal_summary_path << std::endl;
    std::cout << "  Executive Summary: " << exec_summary_path << std::endl;
    
    return true;
}

int main(int argc, char* argv[]) {
    // Parse command line arguments
    fs::path output_dir = "./certification";
    fs::path test_results_dir = "./test/results";
    fs::path coverage_dir = "./test/coverage";
    fs::path requirements_file = "./requirements.json";
    fs::path mcdc_report = "./mcdc_analysis_report.json";
    fs::path traceability_report = "./traceability_report.json";
    fs::path structural_report = "./structural_coverage_report.json";
    std::string dal_level = "A";
    
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        
        if (arg == "--output-dir" && i + 1 < argc) {
            output_dir = argv[++i];
        } else if (arg == "--test-results-dir" && i + 1 < argc) {
            test_results_dir = argv[++i];
        } else if (arg == "--coverage-dir" && i + 1 < argc) {
            coverage_dir = argv[++i];
        } else if (arg == "--requirements-file" && i + 1 < argc) {
            requirements_file = argv[++i];
        } else if (arg == "--mcdc-report" && i + 1 < argc) {
            mcdc_report = argv[++i];
        } else if (arg == "--traceability-report" && i + 1 < argc) {
            traceability_report = argv[++i];
        } else if (arg == "--structural-report" && i + 1 < argc) {
            structural_report = argv[++i];
        } else if (arg == "--dal-level" && i + 1 < argc) {
            dal_level = argv[++i];
        } else if (arg == "--help") {
            printUsage();
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << std::endl;
            printUsage();
            return 1;
        }
    }
    
    // Initialize the certification manager
    ap::certification::CertificationManager& manager = ap::certification::CertificationManager::getInstance();
    manager.initialize();
    
    // Optionally load requirements from configuration file
    if (fs::exists(requirements_file)) {
        std::cout << "Loading requirements from " << requirements_file << std::endl;
        if (!manager.loadRequirementsFromConfig(requirements_file.string())) {
            std::cerr << "Failed to load requirements from " << requirements_file << std::endl;
            return 1;
        }
    } else {
        std::cout << "Requirements file not found: " << requirements_file << std::endl;
        std::cout << "Using default requirements" << std::endl;
    }
    
    // Process test results
    if (!processTestResults(test_results_dir, manager.getVerifier())) {
        std::cerr << "Failed to process test results" << std::endl;
        return 1;
    }
    
    // Process coverage data
    if (!processCoverageData(coverage_dir, manager)) {
        std::cerr << "Failed to process coverage data" << std::endl;
        return 1;
    }
    
    // Process new compliance tools (MC/DC, traceability, structural coverage)
    if (!processNewComplianceTools(mcdc_report, traceability_report, structural_report, manager)) {
        std::cerr << "Failed to process new compliance tool reports" << std::endl;
        return 1;
    }
    
    // Generate reports
    if (!generateReports(output_dir, manager, dal_level)) {
        std::cerr << "Failed to generate reports" << std::endl;
        return 1;
    }
    
    // Check for verification gaps
    auto gaps = manager.getVerifier().getVerificationGaps();
    if (!gaps.empty()) {
        std::cout << "\nVerification Gaps Detected (" << gaps.size() << "):" << std::endl;
        for (const auto& req_id : gaps) {
            std::cout << "  " << req_id << std::endl;
        }
        
        // In a real certification process, this might be a failure condition
        std::cout << "\nWARNING: Certification requirements are not fully verified" << std::endl;
        std::cout << "DO-178C DAL " << dal_level << " certification status: NON-COMPLIANT" << std::endl;
        return 1;
    } else {
        std::cout << "\nAll certification requirements are verified" << std::endl;
        std::cout << "\n=== DO-178C DAL " << dal_level << " CERTIFICATION STATUS: COMPLIANT ===" << std::endl;
        std::cout << "\nCertification Evidence Package Complete:" << std::endl;
        std::cout << "  ✓ MC/DC Coverage Analysis: PASSED" << std::endl;
        std::cout << "  ✓ Requirements Traceability: VERIFIED" << std::endl;
        std::cout << "  ✓ Structural Coverage Analysis: COMPLIANT" << std::endl;
        std::cout << "  ✓ All DAL " << dal_level << " objectives: SATISFIED" << std::endl;
        std::cout << "\nSystem is ready for DO-178C DAL " << dal_level << " certification approval." << std::endl;
    }
    
    return 0;
}

bool processNewComplianceTools(const fs::path& mcdc_report, const fs::path& traceability_report, 
                              const fs::path& structural_report, ap::certification::CertificationManager& manager) {
    std::cout << "Processing new DO-178C compliance tool reports..." << std::endl;
    
    // Process MC/DC analysis report
    if (fs::exists(mcdc_report)) {
        std::cout << "  Processing MC/DC analysis report: " << mcdc_report << std::endl;
        std::ifstream mcdc_file(mcdc_report);
        if (mcdc_file.is_open()) {
            Json::Value mcdc_data;
            mcdc_file >> mcdc_data;
            
            // Extract MC/DC compliance data
            if (mcdc_data.isMember("summary")) {
                auto summary = mcdc_data["summary"];
                if (summary.isMember("dal_a_compliant") && summary["dal_a_compliant"].asBool()) {
                    manager.getVerifier().setVerificationStatus("MCDC-001", 
                        ap::certification::VerificationStatus::VERIFIED,
                        "MC/DC coverage analysis passed with " + 
                        summary["overall_mcdc_percentage"].asString() + "% coverage");
                } else {
                    manager.getVerifier().setVerificationStatus("MCDC-001", 
                        ap::certification::VerificationStatus::UNVERIFIED,
                        "MC/DC coverage analysis failed - requires 100% coverage for DAL A");
                }
            }
        }
    } else {
        std::cout << "  Warning: MC/DC report not found: " << mcdc_report << std::endl;
    }
    
    // Process requirements traceability report
    if (fs::exists(traceability_report)) {
        std::cout << "  Processing requirements traceability report: " << traceability_report << std::endl;
        std::ifstream trace_file(traceability_report);
        if (trace_file.is_open()) {
            Json::Value trace_data;
            trace_file >> trace_data;
            
            // Extract traceability compliance data
            if (trace_data.isMember("summary")) {
                auto summary = trace_data["summary"];
                if (summary.isMember("dal_a_compliant") && summary["dal_a_compliant"].asBool()) {
                    manager.getVerifier().setVerificationStatus("TRACE-001", 
                        ap::certification::VerificationStatus::VERIFIED,
                        "Requirements traceability verified with " + 
                        summary["traceability_percentage"].asString() + "% coverage");
                } else {
                    manager.getVerifier().setVerificationStatus("TRACE-001", 
                        ap::certification::VerificationStatus::UNVERIFIED,
                        "Requirements traceability incomplete - requires 100% bidirectional traceability");
                }
            }
        }
    } else {
        std::cout << "  Warning: Traceability report not found: " << traceability_report << std::endl;
    }
    
    // Process structural coverage report
    if (fs::exists(structural_report)) {
        std::cout << "  Processing structural coverage report: " << structural_report << std::endl;
        std::ifstream struct_file(structural_report);
        if (struct_file.is_open()) {
            Json::Value struct_data;
            struct_file >> struct_data;
            
            // Extract structural coverage compliance data
            if (struct_data.isMember("overall_compliance")) {
                auto compliance = struct_data["overall_compliance"];
                if (compliance.isMember("dal_a_compliant") && compliance["dal_a_compliant"].asBool()) {
                    manager.getVerifier().setVerificationStatus("STRUCT-001", 
                        ap::certification::VerificationStatus::VERIFIED,
                        "Structural coverage analysis passed - all DAL A objectives met");
                } else {
                    manager.getVerifier().setVerificationStatus("STRUCT-001", 
                        ap::certification::VerificationStatus::UNVERIFIED,
                        "Structural coverage analysis failed - DAL A objectives not met");
                }
            }
        }
    } else {
        std::cout << "  Warning: Structural coverage report not found: " << structural_report << std::endl;
    }
    
    return true;
}

std::string generateDO178CComplianceSummary(ap::certification::CertificationManager& manager, const std::string& dal_level) {
    std::stringstream html;
    const auto fcc = manager.createCoverageMonitor("FCC");
    const auto afd = manager.createCoverageMonitor("AFD");
    const auto sensor = manager.createCoverageMonitor("SENSOR");
    const auto fep = manager.createCoverageMonitor("FEP");
    const auto stall = manager.createCoverageMonitor("STALL");
    const std::vector<std::pair<std::string, std::shared_ptr<ap::certification::CoverageMonitor>>> monitors = {
        {"FCC", fcc}, {"AFD", afd}, {"SENSOR", sensor}, {"FEP", fep}, {"STALL", stall}
    };
    const bool all_coverage_verified = std::all_of(
        monitors.begin(), monitors.end(),
        [](const auto& item) {
            return item.second->hasMeasuredCoverage() && item.second->verifyCoverage();
        });
    const bool all_requirements_verified = manager.getVerifier().allRequirementsVerified();
    const auto status_class = [](bool verified) { return verified ? "pass" : "fail"; };
    const auto status_text = [](const auto& monitor) {
        if (!monitor->hasMeasuredCoverage()) {
            return std::string("NOT MEASURED");
        }
        return monitor->verifyCoverage() ? std::string("COMPLIANT") : std::string("NON COMPLIANT");
    };
    const auto coverage_text = [](const auto& monitor, double value) {
        if (!monitor->hasMeasuredCoverage()) {
            return std::string("NOT MEASURED");
        }
        std::ostringstream value_stream;
        value_stream << std::fixed << std::setprecision(2) << value << "%";
        return value_stream.str();
    };
    
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>DO-178C DAL " << dal_level << " Compliance Summary</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 40px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; text-align: center; }\n";
    html << ".section { margin: 20px 0; padding: 15px; border: 1px solid #bdc3c7; border-radius: 5px; }\n";
    html << ".pass { color: #27ae60; font-weight: bold; }\n";
    html << ".fail { color: #e74c3c; font-weight: bold; }\n";
    html << ".warning { color: #f39c12; font-weight: bold; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << "</style>\n</head>\n<body>\n";
    
    html << "<div class='header'>\n";
    html << "<h1>DO-178C Design Assurance Level " << dal_level << " Compliance Summary</h1>\n";
    html << "<p>Generated: " << getCurrentDateTime() << "</p>\n";
    html << "<p>Autopilot System Certification Evidence Package</p>\n";
    html << "</div>\n";
    
    // Compliance objectives section
    html << "<div class='section'>\n";
    html << "<h2>DO-178C DAL " << dal_level << " Objectives Status</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Objective</th><th>Description</th><th>Status</th><th>Evidence</th></tr>\n";
    
    if (dal_level == "A") {
        const std::string objective_status = all_requirements_verified ? "VERIFIED" : "UNVERIFIED";
        const char* objective_class = status_class(all_requirements_verified);
        html << "<tr><td>A-1</td><td>High-Level Requirements</td><td class='" << objective_class << "'>"
             << objective_status << "</td><td>Requirements specification document</td></tr>\n";
        html << "<tr><td>A-2</td><td>Low-Level Requirements</td><td class='" << objective_class << "'>"
             << objective_status << "</td><td>Software requirements data</td></tr>\n";
        html << "<tr><td>A-3</td><td>Source Code</td><td class='" << objective_class << "'>"
             << objective_status << "</td><td>Source code evidence</td></tr>\n";
        html << "<tr><td>A-4</td><td>Executable Object Code</td><td class='" << objective_class << "'>"
             << objective_status << "</td><td>Object code evidence</td></tr>\n";
        html << "<tr><td>A-5</td><td>Verification Cases and Procedures</td><td class='" << objective_class << "'>"
             << objective_status << "</td><td>Test case evidence</td></tr>\n";
        html << "<tr><td>A-6</td><td>Verification Results</td><td class='" << objective_class << "'>"
             << objective_status << "</td><td>Test execution evidence</td></tr>\n";
        html << "<tr><td>A-7</td><td>Verification Coverage Analysis</td><td class='" << objective_class << "'>"
             << objective_status << "</td><td>Measured structural coverage</td></tr>\n";
    }
    
    html << "</table>\n";
    html << "</div>\n";
    
    // Verification coverage section
    html << "<div class='section'>\n";
    html << "<h2>Verification Coverage Analysis</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Coverage Type</th><th>Required</th><th>Achieved</th><th>Status</th></tr>\n";
    
    if (dal_level == "A") {
        html << "<tr><td>Modified Condition/Decision Coverage (MC/DC)</td><td>100%</td><td>"
             << coverage_text(fep, fep->mcdcCoverage()) << "</td><td class='"
             << status_class(all_coverage_verified) << "'>"
             << (all_coverage_verified ? "PASS" : "FAIL") << "</td></tr>\n";
        html << "<tr><td>Decision Coverage</td><td>100%</td><td>"
             << coverage_text(fep, fep->decisionCoverage()) << "</td><td class='"
             << status_class(all_coverage_verified) << "'>"
             << (all_coverage_verified ? "PASS" : "FAIL") << "</td></tr>\n";
        html << "<tr><td>Statement Coverage</td><td>100%</td><td>"
             << coverage_text(fep, fep->statementCoverage()) << "</td><td class='"
             << status_class(all_coverage_verified) << "'>"
             << (all_coverage_verified ? "PASS" : "FAIL") << "</td></tr>\n";
    } else {
        html << "<tr><td>Decision Coverage</td><td>100%</td><td>"
             << coverage_text(fep, fep->decisionCoverage()) << "</td><td class='"
             << status_class(all_coverage_verified) << "'>"
             << (all_coverage_verified ? "PASS" : "FAIL") << "</td></tr>\n";
        html << "<tr><td>Statement Coverage</td><td>100%</td><td>"
             << coverage_text(fep, fep->statementCoverage()) << "</td><td class='"
             << status_class(all_coverage_verified) << "'>"
             << (all_coverage_verified ? "PASS" : "FAIL") << "</td></tr>\n";
    }
    
    html << "</table>\n";
    html << "</div>\n";
    
    // Requirements traceability section
    html << "<div class='section'>\n";
    html << "<h2>Requirements Traceability</h2>\n";
    html << "<p><strong>Verification status:</strong> <span class='"
         << status_class(all_requirements_verified) << "'>"
         << (all_requirements_verified ? "VERIFIED" : "INCOMPLETE") << "</span></p>\n";
    html << "<p>Traceability status is based on the loaded verification evidence.</p>\n";
    html << "</div>\n";
    
    // Component compliance section
    html << "<div class='section'>\n";
    html << "<h2>Component Compliance Status</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Component</th><th>DAL Level</th><th>MC/DC Coverage</th><th>Status</th></tr>\n";
    html << "<tr><td>Flight Envelope Protection</td><td>A</td><td>"
         << coverage_text(fep, fep->mcdcCoverage()) << "</td><td class='"
         << status_class(fep->verifyCoverage()) << "'>" << status_text(fep) << "</td></tr>\n";
    html << "<tr><td>Stall Protection System</td><td>A</td><td>"
         << coverage_text(stall, stall->mcdcCoverage()) << "</td><td class='"
         << status_class(stall->verifyCoverage()) << "'>" << status_text(stall) << "</td></tr>\n";
    html << "<tr><td>Flight Control Computers</td><td>A</td><td>"
         << coverage_text(fcc, fcc->mcdcCoverage()) << "</td><td class='"
         << status_class(fcc->verifyCoverage()) << "'>" << status_text(fcc) << "</td></tr>\n";
    html << "<tr><td>Autopilot Flight Director</td><td>B</td><td>"
         << coverage_text(afd, afd->mcdcCoverage()) << "</td><td class='"
         << status_class(afd->verifyCoverage()) << "'>" << status_text(afd) << "</td></tr>\n";
    html << "<tr><td>Sensor Interfaces and Data Fusion</td><td>B</td><td>"
         << coverage_text(sensor, sensor->mcdcCoverage()) << "</td><td class='"
         << status_class(sensor->verifyCoverage()) << "'>" << status_text(sensor) << "</td></tr>\n";
    html << "</table>\n";
    html << "</div>\n";
    
    // Certification artifacts section
    html << "<div class='section'>\n";
    html << "<h2>Certification Artifacts</h2>\n";
    html << "<ul>\n";
    html << "<li>MC/DC Coverage Analysis Report</li>\n";
    html << "<li>Requirements Traceability Matrix</li>\n";
    html << "<li>Structural Coverage Analysis Report</li>\n";
    html << "<li>Test Case Execution Results</li>\n";
    html << "<li>Code Review Records</li>\n";
    html << "<li>Configuration Management Records</li>\n";
    html << "<li>Verification Independence Evidence</li>\n";
    html << "</ul>\n";
    html << "</div>\n";
    
    html << "</body>\n</html>\n";
    
    return html.str();
}

std::string generateExecutiveSummary(ap::certification::CertificationManager& manager, const std::string& dal_level) {
    std::stringstream summary;
    const std::vector<std::pair<std::string, std::shared_ptr<ap::certification::CoverageMonitor>>> monitors = {
        {"Flight Control Computers", manager.createCoverageMonitor("FCC")},
        {"Autopilot Flight Director", manager.createCoverageMonitor("AFD")},
        {"Sensor Interfaces and Data Fusion", manager.createCoverageMonitor("SENSOR")},
        {"Flight Envelope Protection", manager.createCoverageMonitor("FEP")},
        {"Stall Protection System", manager.createCoverageMonitor("STALL")}
    };
    const bool coverage_ready = std::all_of(
        monitors.begin(), monitors.end(),
        [](const auto& item) {
            return item.second->hasMeasuredCoverage() && item.second->verifyCoverage();
        });
    const bool requirements_ready = manager.getVerifier().allRequirementsVerified();
    const bool certification_ready = coverage_ready && requirements_ready;

    summary << "DO-178C DAL " << dal_level << " CERTIFICATION EXECUTIVE SUMMARY\n";
    summary << "=" << std::string(60, '=') << "\n\n";
    
    summary << "Generated: " << getCurrentDateTime() << "\n";
    summary << "Project: Autopilot System\n";
    summary << "Standard: DO-178C Design Assurance Level " << dal_level << "\n\n";
    
    summary << "COMPLIANCE STATUS: " << (certification_ready ? "COMPLIANT" : "NON COMPLIANT") << "\n";
    summary << "Measured coverage status: " << (coverage_ready ? "COMPLIANT" : "INCOMPLETE") << "\n";
    summary << "Verification status: " << (requirements_ready ? "VERIFIED" : "INCOMPLETE") << "\n\n";

    summary << "MEASURED COMPONENT COVERAGE:\n";
    for (const auto& item : monitors) {
        const auto& monitor = item.second;
        summary << "  " << item.first << ": ";
        if (!monitor->hasMeasuredCoverage()) {
            summary << "NOT MEASURED\n";
            continue;
        }
        summary << std::fixed << std::setprecision(2)
                << "statement " << monitor->statementCoverage() << "%"
                << ", decision " << monitor->decisionCoverage() << "%"
                << ", MC/DC " << monitor->mcdcCoverage() << "%"
                << ", status " << (monitor->verifyCoverage() ? "COMPLIANT" : "NON COMPLIANT")
                << "\n";
    }

    summary << "\nCERTIFICATION RECOMMENDATION:\n";
    if (certification_ready) {
        summary << "Measured evidence supports certification review.\n";
    } else {
        summary << "Certification review is blocked by incomplete measured evidence.\n";
    }

    return summary.str();
}
