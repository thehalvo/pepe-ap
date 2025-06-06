#include "hil_test_framework.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <algorithm>

namespace ap {
namespace test {

/**
 * @brief DO-178C certification report generator
 */
class DO178CReportGenerator {
public:
    struct RequirementValidation {
        std::string requirement_id;
        std::string description;
        bool validated;
        double measured_value;
        double requirement_limit;
        std::string units;
        std::string comments;
    };
    
    struct TestSection {
        std::string section_name;
        std::vector<RequirementValidation> requirements;
        bool section_passed;
    };
    
    DO178CReportGenerator(const std::string& aircraft_type, const std::string& software_version) 
        : aircraft_type_(aircraft_type), software_version_(software_version) {
        initializeRequirements();
    }
    
    void addTestResults(const HILTestResults& results, const std::string& test_name) {
        test_results_[test_name] = results;
        updateRequirementValidation(results, test_name);
    }
    
    void generateComprehensiveReport(const std::string& output_file) {
        std::ofstream report(output_file);
        if (!report.is_open()) {
            throw std::runtime_error("Cannot open report file: " + output_file);
        }
        
        generateReportHeader(report);
        generateExecutiveSummary(report);
        generateTestSummary(report);
        generateRequirementValidation(report);
        generateDetailedResults(report);
        generateConclusionsAndRecommendations(report);
        generateAppendices(report);
        
        report.close();
    }
    
    void generateCertificationMatrix(const std::string& output_file) {
        std::ofstream matrix(output_file);
        if (!matrix.is_open()) {
            throw std::runtime_error("Cannot open matrix file: " + output_file);
        }
        
        matrix << "DO-178C Certification Matrix\n";
        matrix << "============================\n\n";
        
        matrix << std::left << std::setw(15) << "Requirement ID" 
               << std::setw(50) << "Description"
               << std::setw(12) << "Status"
               << std::setw(15) << "Test Method"
               << std::setw(20) << "Evidence\n";
        matrix << std::string(112, '-') << "\n";
        
        for (const auto& section : test_sections_) {
            for (const auto& req : section.requirements) {
                matrix << std::left << std::setw(15) << req.requirement_id
                       << std::setw(50) << req.description
                       << std::setw(12) << (req.validated ? "VERIFIED" : "FAILED")
                       << std::setw(15) << "HIL Test"
                       << std::setw(20) << "Test Report\n";
            }
        }
        
        matrix.close();
    }

private:
    std::string aircraft_type_;
    std::string software_version_;
    std::map<std::string, HILTestResults> test_results_;
    std::vector<TestSection> test_sections_;
    
    void initializeRequirements() {
        // Flight Control Computer Requirements (DAL A/B)
        TestSection fcc_section;
        fcc_section.section_name = "Flight Control Computer (DAL A/B)";
        
        RequirementValidation fcc_timing;
        fcc_timing.requirement_id = "FCC-1.1.1";
        fcc_timing.description = "FCC execution cycle shall complete within 20ms";
        fcc_timing.requirement_limit = 20.0;
        fcc_timing.units = "ms";
        fcc_section.requirements.push_back(fcc_timing);
        
        RequirementValidation fcc_latency;
        fcc_latency.requirement_id = "FCC-1.1.2";
        fcc_latency.description = "Total loop delay from sensor to actuator shall not exceed 40ms";
        fcc_latency.requirement_limit = 40.0;
        fcc_latency.units = "ms";
        fcc_section.requirements.push_back(fcc_latency);
        
        RequirementValidation fcc_fault_detection;
        fcc_fault_detection.requirement_id = "FCC-1.3.3";
        fcc_fault_detection.description = "Input data discrepancies shall be detected within 100ms";
        fcc_fault_detection.requirement_limit = 100.0;
        fcc_fault_detection.units = "ms";
        fcc_section.requirements.push_back(fcc_fault_detection);
        
        test_sections_.push_back(fcc_section);
        
        // Sensor Interface Requirements
        TestSection sensor_section;
        sensor_section.section_name = "Sensor Interfaces & Data Fusion";
        
        RequirementValidation sensor_update_rate;
        sensor_update_rate.requirement_id = "SI-2.1.1";
        sensor_update_rate.description = "Sensor data processing at minimum 40Hz";
        sensor_update_rate.requirement_limit = 40.0;
        sensor_update_rate.units = "Hz";
        sensor_section.requirements.push_back(sensor_update_rate);
        
        RequirementValidation sensor_latency;
        sensor_latency.requirement_id = "SI-2.2.3";
        sensor_latency.description = "End-to-end sensor pipeline latency < 50ms";
        sensor_latency.requirement_limit = 50.0;
        sensor_latency.units = "ms";
        sensor_section.requirements.push_back(sensor_latency);
        
        RequirementValidation sensor_fault_detection;
        sensor_fault_detection.requirement_id = "SI-2.3.1";
        sensor_fault_detection.description = "Invalid sensor data flagged within 200ms";
        sensor_fault_detection.requirement_limit = 200.0;
        sensor_fault_detection.units = "ms";
        sensor_section.requirements.push_back(sensor_fault_detection);
        
        test_sections_.push_back(sensor_section);
        
        // Flight Envelope Protection Requirements (DAL A)
        TestSection fep_section;
        fep_section.section_name = "Flight Envelope Protection (DAL A)";
        
        RequirementValidation fep_intervention;
        fep_intervention.requirement_id = "FEP-4.2.1";
        fep_intervention.description = "Envelope exceedance to override command within 200ms";
        fep_intervention.requirement_limit = 200.0;
        fep_intervention.units = "ms";
        fep_section.requirements.push_back(fep_intervention);
        
        RequirementValidation fep_aoa_accuracy;
        fep_aoa_accuracy.requirement_id = "FEP-4.2.2";
        fep_aoa_accuracy.description = "AoA limiting accuracy within ±0.5°";
        fep_aoa_accuracy.requirement_limit = 0.5;
        fep_aoa_accuracy.units = "degrees";
        fep_section.requirements.push_back(fep_aoa_accuracy);
        
        test_sections_.push_back(fep_section);
        
        // Stall Protection Requirements (DAL A)
        TestSection sps_section;
        sps_section.section_name = "Stall Protection System (DAL A)";
        
        RequirementValidation sps_warning_time;
        sps_warning_time.requirement_id = "SPS-5.2.1";
        sps_warning_time.description = "Minimum 3 seconds warning before stall";
        sps_warning_time.requirement_limit = 3.0;
        sps_warning_time.units = "seconds";
        sps_section.requirements.push_back(sps_warning_time);
        
        RequirementValidation sps_pusher_timing;
        sps_pusher_timing.requirement_id = "SPS-5.2.2";
        sps_pusher_timing.description = "Stick pusher activation within 1 second of critical AoA";
        sps_pusher_timing.requirement_limit = 1.0;
        sps_pusher_timing.units = "seconds";
        sps_section.requirements.push_back(sps_pusher_timing);
        
        test_sections_.push_back(sps_section);
        
        // Performance Requirements
        TestSection perf_section;
        perf_section.section_name = "Autopilot Performance";
        
        RequirementValidation alt_accuracy;
        alt_accuracy.requirement_id = "AP-1.2.1";
        alt_accuracy.description = "Altitude hold accuracy ±50 ft in cruise";
        alt_accuracy.requirement_limit = 50.0;
        alt_accuracy.units = "ft";
        perf_section.requirements.push_back(alt_accuracy);
        
        RequirementValidation hdg_accuracy;
        hdg_accuracy.requirement_id = "AP-1.2.2";
        hdg_accuracy.description = "Heading hold accuracy ±2° in nominal envelope";
        hdg_accuracy.requirement_limit = 2.0;
        hdg_accuracy.units = "degrees";
        perf_section.requirements.push_back(hdg_accuracy);
        
        test_sections_.push_back(perf_section);
    }
    
    void updateRequirementValidation(const HILTestResults& results, const std::string& test_name) {
        // Update requirement validation based on test results
        for (auto& section : test_sections_) {
            for (auto& req : section.requirements) {
                if (req.requirement_id == "FCC-1.1.1") {
                    req.measured_value = results.max_fcc_execution_time_ms;
                    req.validated = (req.measured_value <= req.requirement_limit);
                } else if (req.requirement_id == "FCC-1.3.3") {
                    req.measured_value = results.fault_detection_time_ms;
                    req.validated = (req.measured_value <= req.requirement_limit);
                } else if (req.requirement_id == "SI-2.2.3") {
                    req.measured_value = results.max_loop_latency_ms;
                    req.validated = (req.measured_value <= req.requirement_limit);
                } else if (req.requirement_id == "FEP-4.2.1") {
                    req.measured_value = results.safety_response_time_ms;
                    req.validated = (req.measured_value <= req.requirement_limit);
                } else if (req.requirement_id == "AP-1.2.1") {
                    req.measured_value = results.max_altitude_error_ft;
                    req.validated = (req.measured_value <= req.requirement_limit);
                } else if (req.requirement_id == "AP-1.2.2") {
                    req.measured_value = results.max_heading_error_deg;
                    req.validated = (req.measured_value <= req.requirement_limit);
                }
                // Add comments based on validation status
                if (req.validated) {
                    req.comments = "Requirement satisfied by " + test_name;
                } else {
                    req.comments = "Requirement NOT satisfied in " + test_name;
                }
            }
        }
    }
    
    void generateReportHeader(std::ofstream& report) {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        
        report << "================================================================================\n";
        report << "                        DO-178C CERTIFICATION TEST REPORT\n";
        report << "                           Hardware-in-the-Loop Testing\n";
        report << "================================================================================\n\n";
        
        report << "Document Information:\n";
        report << "  Report Generated: " << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << "\n";
        report << "  Aircraft Type: " << aircraft_type_ << "\n";
        report << "  Software Version: " << software_version_ << "\n";
        report << "  Test Framework: HIL Test Framework v1.0\n";
        report << "  Compliance Standard: DO-178C, ARP4754A\n\n";
    }
    
    void generateExecutiveSummary(std::ofstream& report) {
        report << "EXECUTIVE SUMMARY\n";
        report << "=================\n\n";
        
        // Calculate overall compliance
        int total_requirements = 0;
        int validated_requirements = 0;
        
        for (const auto& section : test_sections_) {
            for (const auto& req : section.requirements) {
                total_requirements++;
                if (req.validated) {
                    validated_requirements++;
                }
            }
        }
        
        double compliance_percentage = (total_requirements > 0) ? 
            (100.0 * validated_requirements / total_requirements) : 0.0;
        
        report << "Overall Compliance Status: " << std::fixed << std::setprecision(1) 
               << compliance_percentage << "% (" << validated_requirements 
               << "/" << total_requirements << " requirements validated)\n\n";
        
        report << "Certification Objectives Status:\n";
        for (const auto& section : test_sections_) {
            int section_total = section.requirements.size();
            int section_validated = std::count_if(section.requirements.begin(), 
                section.requirements.end(), [](const RequirementValidation& req) {
                    return req.validated;
                });
            
            report << "  " << section.section_name << ": " 
                   << section_validated << "/" << section_total;
            if (section_validated == section_total) {
                report << " ✓ COMPLIANT\n";
            } else {
                report << " ✗ NON-COMPLIANT\n";
            }
        }
        
        report << "\nTest Summary:\n";
        report << "  Total HIL Tests Executed: " << test_results_.size() << "\n";
        
        int passed_tests = std::count_if(test_results_.begin(), test_results_.end(),
            [](const auto& pair) { return pair.second.test_passed; });
        
        report << "  Tests Passed: " << passed_tests << "/" << test_results_.size() << "\n";
        
        if (compliance_percentage >= 100.0) {
            report << "\nRECOMMENDATION: System meets all DO-178C requirements for certification.\n";
        } else {
            report << "\nRECOMMENDATION: System requires remediation before certification.\n";
        }
        
        report << "\n";
    }
    
    void generateTestSummary(std::ofstream& report) {
        report << "TEST EXECUTION SUMMARY\n";
        report << "======================\n\n";
        
        report << std::left << std::setw(30) << "Test Name" 
               << std::setw(12) << "Status"
               << std::setw(15) << "Duration (s)"
               << std::setw(12) << "Cycles"
               << std::setw(20) << "Key Metrics\n";
        report << std::string(89, '-') << "\n";
        
        for (const auto& test : test_results_) {
            report << std::left << std::setw(30) << test.first
                   << std::setw(12) << (test.second.test_passed ? "PASSED" : "FAILED")
                   << std::setw(15) << std::fixed << std::setprecision(1) << test.second.actual_duration_sec
                   << std::setw(12) << test.second.total_cycles
                   << "FCC: " << std::setprecision(2) << test.second.max_fcc_execution_time_ms << "ms\n";
        }
        
        report << "\n";
    }
    
    void generateRequirementValidation(std::ofstream& report) {
        report << "REQUIREMENT VALIDATION RESULTS\n";
        report << "==============================\n\n";
        
        for (const auto& section : test_sections_) {
            report << section.section_name << ":\n";
            report << std::string(section.section_name.length() + 1, '-') << "\n";
            
            report << std::left << std::setw(12) << "Req ID"
                   << std::setw(50) << "Description"
                   << std::setw(12) << "Limit"
                   << std::setw(12) << "Measured"
                   << std::setw(10) << "Status\n";
            report << std::string(96, '-') << "\n";
            
            for (const auto& req : section.requirements) {
                report << std::left << std::setw(12) << req.requirement_id
                       << std::setw(50) << req.description
                       << std::setw(12) << (std::to_string(req.requirement_limit) + " " + req.units)
                       << std::setw(12) << (std::to_string(req.measured_value) + " " + req.units)
                       << std::setw(10) << (req.validated ? "PASS" : "FAIL") << "\n";
                
                if (!req.comments.empty()) {
                    report << "    Comment: " << req.comments << "\n";
                }
            }
            report << "\n";
        }
    }
    
    void generateDetailedResults(std::ofstream& report) {
        report << "DETAILED TEST RESULTS\n";
        report << "=====================\n\n";
        
        for (const auto& test : test_results_) {
            report << "Test: " << test.first << "\n";
            report << std::string(test.first.length() + 6, '-') << "\n";
            
            const auto& results = test.second;
            
            report << "Execution Metrics:\n";
            report << "  Duration: " << results.actual_duration_sec << " seconds\n";
            report << "  Total Cycles: " << results.total_cycles << "\n";
            report << "  Failed Cycles: " << results.failed_cycles << "\n";
            
            report << "\nTiming Metrics:\n";
            report << "  FCC Execution Time - Max: " << results.max_fcc_execution_time_ms 
                   << "ms, Avg: " << results.avg_fcc_execution_time_ms << "ms\n";
            report << "  Loop Latency - Max: " << results.max_loop_latency_ms 
                   << "ms, Avg: " << results.avg_loop_latency_ms << "ms\n";
            
            report << "\nPerformance Metrics:\n";
            report << "  Altitude Error: " << results.max_altitude_error_ft << " ft\n";
            report << "  Heading Error: " << results.max_heading_error_deg << "°\n";
            report << "  Speed Error: " << results.max_speed_error_kts << " kts\n";
            
            if (results.sensor_faults_injected > 0 || results.actuator_faults_injected > 0) {
                report << "\nFault Injection Results:\n";
                report << "  Sensor Faults: " << results.sensor_faults_detected 
                       << "/" << results.sensor_faults_injected << " detected\n";
                report << "  Actuator Faults: " << results.actuator_faults_detected 
                       << "/" << results.actuator_faults_injected << " detected\n";
                report << "  Fault Detection Time: " << results.fault_detection_time_ms << "ms\n";
            }
            
            if (results.envelope_protection_triggered || results.stall_protection_triggered) {
                report << "\nSafety System Activation:\n";
                report << "  Envelope Protection: " << (results.envelope_protection_triggered ? "TRIGGERED" : "NOT TRIGGERED") << "\n";
                report << "  Stall Protection: " << (results.stall_protection_triggered ? "TRIGGERED" : "NOT TRIGGERED") << "\n";
                report << "  Safety Interventions: " << results.safety_intervention_count << "\n";
                report << "  Safety Response Time: " << results.safety_response_time_ms << "ms\n";
            }
            
            if (!results.error_messages.empty()) {
                report << "\nErrors:\n";
                for (const auto& error : results.error_messages) {
                    report << "  - " << error << "\n";
                }
            }
            
            if (!results.warning_messages.empty()) {
                report << "\nWarnings:\n";
                for (const auto& warning : results.warning_messages) {
                    report << "  - " << warning << "\n";
                }
            }
            
            report << "\n";
        }
    }
    
    void generateConclusionsAndRecommendations(std::ofstream& report) {
        report << "CONCLUSIONS AND RECOMMENDATIONS\n";
        report << "===============================\n\n";
        
        // Analyze overall results
        bool all_tests_passed = std::all_of(test_results_.begin(), test_results_.end(),
            [](const auto& pair) { return pair.second.test_passed; });
        
        bool all_requirements_met = std::all_of(test_sections_.begin(), test_sections_.end(),
            [](const TestSection& section) {
                return std::all_of(section.requirements.begin(), section.requirements.end(),
                    [](const RequirementValidation& req) { return req.validated; });
            });
        
        report << "Overall Assessment:\n";
        if (all_tests_passed && all_requirements_met) {
            report << "  ✓ All HIL tests passed successfully\n";
            report << "  ✓ All DO-178C requirements validated\n";
            report << "  ✓ System ready for certification\n\n";
            
            report << "Certification Recommendation:\n";
            report << "  The autopilot system has demonstrated compliance with all applicable\n";
            report << "  DO-178C requirements during comprehensive HIL testing. The system\n";
            report << "  exhibits proper timing characteristics, fault detection capabilities,\n";
            report << "  and safety system functionality required for DAL A/B certification.\n\n";
        } else {
            report << "  ✗ Some tests failed or requirements not met\n";
            report << "  ✗ System requires remediation before certification\n\n";
            
            report << "Required Actions:\n";
            for (const auto& section : test_sections_) {
                for (const auto& req : section.requirements) {
                    if (!req.validated) {
                        report << "  - Address " << req.requirement_id << ": " << req.description << "\n";
                        report << "    Measured: " << req.measured_value << " " << req.units 
                               << ", Required: ≤" << req.requirement_limit << " " << req.units << "\n";
                    }
                }
            }
        }
        
        report << "\nRecommendations for Future Testing:\n";
        report << "  - Conduct extended duration testing (24+ hours)\n";
        report << "  - Test additional environmental conditions (temperature extremes, vibration)\n";
        report << "  - Validate with actual hardware-in-the-loop setup\n";
        report << "  - Perform Monte Carlo analysis for statistical validation\n";
        report << "  - Conduct formal verification of safety-critical algorithms\n\n";
    }
    
    void generateAppendices(std::ofstream& report) {
        report << "APPENDICES\n";
        report << "==========\n\n";
        
        report << "Appendix A: Test Configuration\n";
        report << "------------------------------\n";
        if (!test_results_.empty()) {
            const auto& first_test = test_results_.begin()->second;
            report << "  Test Framework Version: HIL v1.0\n";
            report << "  Update Frequency: 50 Hz\n";
            report << "  Real-time Factor: 1.0\n";
            report << "  Data Logging: Enabled\n";
            report << "  Fault Injection: " << (first_test.sensor_faults_injected > 0 ? "Enabled" : "Disabled") << "\n";
        }
        
        report << "\nAppendix B: References\n";
        report << "----------------------\n";
        report << "  [1] DO-178C - Software Considerations in Airborne Systems and Equipment Certification\n";
        report << "  [2] ARP4754A - Guidelines for Development of Civil Aircraft and Systems\n";
        report << "  [3] DO-254 - Design Assurance Guidance for Airborne Electronic Hardware\n";
        report << "  [4] Federal Aviation Regulations Part 25\n";
        report << "  [5] EUROCAE ED-12C / RTCA DO-178C\n\n";
        
        report << "Appendix C: Acronyms and Definitions\n";
        report << "------------------------------------\n";
        report << "  AFD - Autopilot Flight Director\n";
        report << "  AoA - Angle of Attack\n";
        report << "  DAL - Design Assurance Level\n";
        report << "  FCC - Flight Control Computer\n";
        report << "  FEP - Flight Envelope Protection\n";
        report << "  HIL - Hardware-in-the-Loop\n";
        report << "  SPS - Stall Protection System\n";
        report << "  MC/DC - Modified Condition/Decision Coverage\n\n";
    }
};

// Implementation of HILTestUtils methods for report generation
void HILTestUtils::generateTestReport(const HILTestResults& results, const std::string& output_file) {
    DO178CReportGenerator generator("Generic Aircraft", "v1.0");
    generator.addTestResults(results, "Single Test");
    generator.generateComprehensiveReport(output_file);
}

void HILTestUtils::generateCertificationReport(const std::vector<HILTestResults>& results, const std::string& output_file) {
    DO178CReportGenerator generator("Generic Aircraft", "v1.0");
    
    for (size_t i = 0; i < results.size(); ++i) {
        generator.addTestResults(results[i], "Test_" + std::to_string(i + 1));
    }
    
    generator.generateComprehensiveReport(output_file);
    
    // Also generate certification matrix
    std::string matrix_file = output_file;
    size_t ext_pos = matrix_file.find_last_of('.');
    if (ext_pos != std::string::npos) {
        matrix_file = matrix_file.substr(0, ext_pos) + "_matrix.txt";
    } else {
        matrix_file += "_matrix.txt";
    }
    
    generator.generateCertificationMatrix(matrix_file);
}

} // namespace test
} // namespace ap