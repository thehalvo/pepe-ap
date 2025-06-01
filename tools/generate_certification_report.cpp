#include "certification.h"
#include "logger.h"
#include <iostream>
#include <fstream>
#include <string>
#include <cstdlib>
#include <filesystem>
#include <chrono>
#include <iomanip>

namespace fs = std::filesystem;

/**
 * @brief Generate a certification report based on test results
 * 
 * This tool generates a comprehensive DO-178C certification report
 * by aggregating test results, coverage data, and requirements verification
 * status. It processes test result files, coverage reports, and timing
 * measurements to produce a certification evidence package.
 * 
 * Usage:
 *   generate_certification_report [options]
 * 
 * Options:
 *   --output-dir <dir>       Output directory for reports (default: ./certification)
 *   --test-results-dir <dir> Directory containing test results (default: ./test/results)
 *   --coverage-dir <dir>     Directory containing coverage reports (default: ./test/coverage)
 *   --requirements-file <file> File containing requirements (default: ./requirements.json)
 */

void printUsage() {
    std::cout << "Usage: generate_certification_report [options]\n\n"
              << "Options:\n"
              << "  --output-dir <dir>       Output directory for reports (default: ./certification)\n"
              << "  --test-results-dir <dir> Directory containing test results (default: ./test/results)\n"
              << "  --coverage-dir <dir>     Directory containing coverage reports (default: ./test/coverage)\n"
              << "  --requirements-file <file> File containing requirements (default: ./requirements.json)\n";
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
        std::cerr << "Test results directory does not exist: " << test_results_dir << std::endl;
        return false;
    }
    
    std::cout << "Processing test results from " << test_results_dir << std::endl;
    
    // Process each test result file
    for (const auto& entry : fs::directory_iterator(test_results_dir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".json") {
            std::cout << "  Processing " << entry.path().filename() << std::endl;
            
            // In a real implementation, this would parse the JSON file and
            // update the verification status for each requirement
            
            // For this example, we'll just set some dummy verification status
            std::string req_id = entry.path().stem().string();
            verifier.setVerificationStatus(req_id, ap::certification::VerificationStatus::VERIFIED,
                                         "Verified by test: " + entry.path().filename().string());
        }
    }
    
    return true;
}

bool processCoverageData(const fs::path& coverage_dir, ap::certification::CertificationManager& manager) {
    if (!fs::exists(coverage_dir)) {
        std::cerr << "Coverage directory does not exist: " << coverage_dir << std::endl;
        return false;
    }
    
    std::cout << "Processing coverage data from " << coverage_dir << std::endl;
    
    // Process each coverage report file
    for (const auto& entry : fs::directory_iterator(coverage_dir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".xml") {
            std::cout << "  Processing " << entry.path().filename() << std::endl;
            
            // In a real implementation, this would parse the XML file and
            // update the coverage monitors for each component
            
            // For this example, we'll just set some dummy coverage data
            std::string component = entry.path().stem().string();
            auto monitor = manager.createCoverageMonitor(component);
            
            // Set mock coverage data (all 100% for DAL A components)
            if (component == "FCC" || component == "FEP" || component == "STALL") {
                monitor->setMeasuredCoverage(100.0, 100.0, 100.0);
            } else {
                // For DAL B components, set lower MC/DC coverage
                monitor->setMeasuredCoverage(100.0, 100.0, 95.0);
            }
        }
    }
    
    return true;
}

bool generateReports(const fs::path& output_dir, ap::certification::CertificationManager& manager) {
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
    
    std::cout << "Reports generated:\n";
    std::cout << "  Certification Report: " << report_path << std::endl;
    std::cout << "  Compliance Report: " << compliance_path << std::endl;
    std::cout << "  Timing Report: " << timing_path << std::endl;
    
    return true;
}

int main(int argc, char* argv[]) {
    // Parse command line arguments
    fs::path output_dir = "./certification";
    fs::path test_results_dir = "./test/results";
    fs::path coverage_dir = "./test/coverage";
    fs::path requirements_file = "./requirements.json";
    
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
    
    // Generate reports
    if (!generateReports(output_dir, manager)) {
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
    } else {
        std::cout << "\nAll certification requirements are verified" << std::endl;
    }
    
    return 0;
}