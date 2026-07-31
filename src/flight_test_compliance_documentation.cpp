#include "flight_test_compliance_documentation.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <algorithm>
#include <iomanip>
#include <ctime>
#include <json/json.h>

namespace ap {
namespace flight_test {

namespace fs = std::filesystem;

FlightTestComplianceDocumentation::FlightTestComplianceDocumentation()
    : program_start_(std::chrono::system_clock::now()) {
}

FlightTestComplianceDocumentation::~FlightTestComplianceDocumentation() = default;

StatusCode FlightTestComplianceDocumentation::initialize(
    const std::string& project_name,
    const std::string& aircraft_type,
    const std::string& certification_basis) {
    
    project_name_ = project_name;
    aircraft_type_ = aircraft_type;
    certification_basis_ = certification_basis;
    program_start_ = std::chrono::system_clock::now();
    
    std::cout << "Flight Test Compliance Documentation initialized for: " 
              << project_name_ << " on " << aircraft_type_ << std::endl;
    
    return StatusCode::SUCCESS;
}

StatusCode FlightTestComplianceDocumentation::registerTestPoint(
    const FlightTestPoint& test_point) {
    
    if (test_point.test_point_id.empty()) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    test_points_[test_point.test_point_id] = test_point;
    
    // Update requirement mappings
    for (const auto& req_id : test_point.requirements_verified) {
        requirement_to_tests_[req_id].insert(test_point.test_point_id);
    }
    
    return StatusCode::SUCCESS;
}

StatusCode FlightTestComplianceDocumentation::recordTestExecution(
    const FlightTestExecution& execution) {
    
    // Validate test point exists
    if (test_points_.find(execution.test_point_id) == test_points_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    test_executions_.push_back(execution);
    flight_to_tests_[execution.flight_number].push_back(execution.test_point_id);
    
    return StatusCode::SUCCESS;
}

StatusCode FlightTestComplianceDocumentation::recordTestFinding(
    const FlightTestFinding& finding) {
    
    test_findings_.push_back(finding);
    return StatusCode::SUCCESS;
}

FlightTestComplianceMetrics FlightTestComplianceDocumentation::calculateComplianceMetrics() const {
    FlightTestComplianceMetrics metrics{};
    
    metrics.total_test_points = test_points_.size();
    
    // Track completed test points
    std::set<std::string> completed_tests;
    std::set<std::string> passed_tests;
    
    for (const auto& execution : test_executions_) {
        if (execution.test_completed) {
            completed_tests.insert(execution.test_point_id);
            
            if (execution.test_passed) {
                passed_tests.insert(execution.test_point_id);
            }
        }
        
        // Update flight statistics
        metrics.total_test_flights++;
        auto duration = execution.test_date - program_start_;
        metrics.total_flight_hours += std::chrono::duration<double, std::ratio<3600>>(duration).count();
        
        // Data quality
        metrics.average_data_quality += execution.data_quality_score;
        if (execution.data_quality_score >= 0.9) {
            metrics.high_quality_tests++;
        } else if (execution.data_quality_score < 0.7) {
            metrics.low_quality_tests++;
        }
    }
    
    metrics.completed_test_points = completed_tests.size();
    metrics.passed_test_points = passed_tests.size();
    metrics.failed_test_points = metrics.completed_test_points - metrics.passed_test_points;
    
    if (metrics.total_test_points > 0) {
        metrics.test_point_coverage_percent = 
            (static_cast<double>(metrics.completed_test_points) / metrics.total_test_points) * 100.0;
    }
    
    if (test_executions_.size() > 0) {
        metrics.average_data_quality /= test_executions_.size();
    }
    
    // Phase analysis
    for (const auto& [id, test_point] : test_points_) {
        metrics.test_points_by_phase[test_point.phase]++;
        
        if (completed_tests.find(id) != completed_tests.end()) {
            metrics.completed_by_phase[test_point.phase]++;
        }
        
        if (test_point.is_certification_credit) {
            metrics.certification_test_points++;
            if (completed_tests.find(id) != completed_tests.end()) {
                metrics.certification_completed++;
            }
        }
    }
    
    // Calculate phase progress
    for (const auto& [phase, count] : metrics.test_points_by_phase) {
        if (count > 0) {
            metrics.progress_by_phase[phase] = 
                (static_cast<double>(metrics.completed_by_phase[phase]) / count) * 100.0;
        }
    }
    
    // Certification readiness
    if (metrics.certification_test_points > 0) {
        metrics.certification_readiness_percent = 
            (static_cast<double>(metrics.certification_completed) / 
             metrics.certification_test_points) * 100.0;
    }
    
    // Requirements verification
    if (rtm_) {
        auto all_requirements = rtm_->getAllRequirements();
        for (const auto& req : all_requirements) {
            if (req.type == certification::RequirementType::PERFORMANCE ||
                req.type == certification::RequirementType::SAFETY) {
                metrics.total_flight_requirements++;
                
                // Check if requirement is verified by flight test
                bool verified = false;
                if (requirement_to_tests_.find(req.id) != requirement_to_tests_.end()) {
                    for (const auto& test_id : requirement_to_tests_.at(req.id)) {
                        if (passed_tests.find(test_id) != passed_tests.end()) {
                            verified = true;
                            break;
                        }
                    }
                }
                
                if (verified) {
                    metrics.verified_requirements++;
                }
            }
        }
        
        if (metrics.total_flight_requirements > 0) {
            metrics.requirements_verification_percent = 
                (static_cast<double>(metrics.verified_requirements) / 
                 metrics.total_flight_requirements) * 100.0;
        }
    }
    
    return metrics;
}

bool FlightTestComplianceDocumentation::generateFlightTestPlan(
    const std::string& output_file) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        file << generateHTMLHeader("Flight Test Plan");
        
        // Document header
        file << "<div style='border: 2px solid black; padding: 20px; margin-bottom: 20px;'>\n";
        file << "<h1>Flight Test Plan</h1>\n";
        file << "<table style='width: 100%;'>\n";
        file << "<tr><td><strong>Project:</strong></td><td>" << project_name_ << "</td></tr>\n";
        file << "<tr><td><strong>Aircraft Type:</strong></td><td>" << aircraft_type_ << "</td></tr>\n";
        file << "<tr><td><strong>Certification Basis:</strong></td><td>" 
             << certification_basis_ << "</td></tr>\n";
        auto program_start_time = std::chrono::system_clock::to_time_t(program_start_);
        file << "<tr><td><strong>Document Date:</strong></td><td>"
             << std::put_time(std::localtime(&program_start_time), "%Y-%m-%d") << "</td></tr>\n";
        file << "</table>\n</div>\n";
        
        // Executive summary
        file << "<h2>1. Executive Summary</h2>\n";
        file << "<p>This Flight Test Plan defines the test program for certification of the ";
        file << project_name_ << " autopilot system on the " << aircraft_type_ << " aircraft. ";
        file << "The test program consists of " << test_points_.size() << " test points ";
        file << "covering all certification requirements.</p>\n";
        
        // Test phases
        file << "<h2>2. Test Program Phases</h2>\n";
        file << "<table>\n";
        file << "<tr><th>Phase</th><th>Description</th><th>Test Points</th><th>Duration</th></tr>\n";
        
        std::map<FlightTestPhase, size_t> phase_counts;
        std::map<FlightTestPhase, std::chrono::minutes> phase_durations;
        
        for (const auto& [id, test_point] : test_points_) {
            phase_counts[test_point.phase]++;
            phase_durations[test_point.phase] += test_point.estimated_duration;
        }
        
        for (const auto& [phase, count] : phase_counts) {
            file << "<tr>\n";
            file << "<td>" << formatPhase(phase) << "</td>\n";
            file << "<td>";
            
            switch (phase) {
                case FlightTestPhase::GROUND_TESTING:
                    file << "Ground integration and systems testing";
                    break;
                case FlightTestPhase::ENVELOPE_EXPANSION:
                    file << "Flight envelope exploration and limits";
                    break;
                case FlightTestPhase::FAILURE_TESTING:
                    file << "Failure modes and safety testing";
                    break;
                case FlightTestPhase::CERTIFICATION_DEMOS:
                    file << "Certification demonstration flights";
                    break;
                default:
                    file << "Various test activities";
            }
            
            file << "</td>\n";
            file << "<td>" << count << "</td>\n";
            file << "<td>" << phase_durations[phase].count() / 60 << " hours</td>\n";
            file << "</tr>\n";
        }
        
        file << "</table>\n";
        
        // Test matrix
        file << "<h2>3. Test Point Matrix</h2>\n";
        generateTestMatrixSection(file);
        
        // Safety considerations
        file << "<h2>4. Safety Considerations</h2>\n";
        file << "<ul>\n";
        file << "<li>All failure testing conducted with safety pilot on board</li>\n";
        file << "<li>Envelope protection testing performed incrementally</li>\n";
        file << "<li>Emergency procedures briefed before each test flight</li>\n";
        file << "<li>Telemetry monitoring throughout all test flights</li>\n";
        file << "</ul>\n";
        
        // Data requirements
        file << "<h2>5. Data Requirements</h2>\n";
        file << "<p>The following parameters shall be recorded at minimum 50 Hz:</p>\n";
        file << "<ul>\n";
        file << "<li>Aircraft state (position, attitude, rates)</li>\n";
        file << "<li>Control surface positions</li>\n";
        file << "<li>Autopilot mode and status</li>\n";
        file << "<li>Sensor data (air data, inertial)</li>\n";
        file << "<li>System health parameters</li>\n";
        file << "</ul>\n";
        
        file << "</body></html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating flight test plan: " << e.what() << std::endl;
        return false;
    }
}

bool FlightTestComplianceDocumentation::generateCertificationReport(
    const std::string& output_file,
    DesignAssuranceLevel dal_level) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        auto metrics = calculateComplianceMetrics();
        
        file << generateHTMLHeader("Flight Test Certification Report");
        
        // Certification header
        file << "<div style='border: 3px solid black; padding: 30px; text-align: center;'>\n";
        file << "<h1>FLIGHT TEST CERTIFICATION REPORT</h1>\n";
        file << "<h2>" << aircraft_type_ << " - " << project_name_ << "</h2>\n";
        file << "<p>Design Assurance Level: " 
             << static_cast<char>('A' + static_cast<int>(dal_level)) << "</p>\n";
        file << "<p>Document Number: FT-CERT-001</p>\n";
        auto cert_report_time = std::chrono::system_clock::to_time_t(program_start_);
        file << "<p>Date: " << std::put_time(std::localtime(&cert_report_time), "%Y-%m-%d")
             << "</p>\n";
        file << "</div>\n";
        
        // Compliance summary
        file << "<h2>1. Compliance Summary</h2>\n";
        bool is_compliant = metrics.certification_readiness_percent == 100.0;
        
        file << "<div style='background-color: " 
             << (is_compliant ? "#d4edda" : "#f8d7da") 
             << "; padding: 15px; margin: 20px 0;'>\n";
        file << "<h3>" << (is_compliant ? "✓ COMPLIANT" : "✗ NON-COMPLIANT") << "</h3>\n";
        file << "<p>Flight testing " << (is_compliant ? "has been" : "has not been") 
             << " completed in accordance with certification requirements.</p>\n";
        file << "</div>\n";
        
        // Test completion status
        file << "<h2>2. Test Completion Status</h2>\n";
        file << "<table>\n";
        file << "<tr><th>Category</th><th>Required</th><th>Completed</th><th>Status</th></tr>\n";
        
        file << "<tr><td>Certification Test Points</td>";
        file << "<td>" << metrics.certification_test_points << "</td>";
        file << "<td>" << metrics.certification_completed << "</td>";
        file << "<td>" << std::fixed << std::setprecision(1) 
             << metrics.certification_readiness_percent << "%</td></tr>\n";
        
        file << "<tr><td>Safety Requirements</td>";
        file << "<td>" << metrics.total_flight_requirements << "</td>";
        file << "<td>" << metrics.verified_requirements << "</td>";
        file << "<td>" << std::fixed << std::setprecision(1) 
             << metrics.requirements_verification_percent << "%</td></tr>\n";
        
        file << "</table>\n";
        
        // Certification test points
        file << "<h2>3. Certification Test Points</h2>\n";
        file << "<table>\n";
        file << "<tr><th>Test ID</th><th>Description</th><th>Requirements</th>";
        file << "<th>Status</th><th>Evidence</th></tr>\n";
        
        for (const auto& [id, test_point] : test_points_) {
            if (test_point.is_certification_credit && test_point.dal_level <= dal_level) {
                bool is_complete = isTestPointComplete(id);
                
                file << "<tr>\n";
                file << "<td>" << id << "</td>\n";
                file << "<td>" << test_point.test_description << "</td>\n";
                file << "<td>";
                for (const auto& req : test_point.requirements_verified) {
                    file << req << "<br>";
                }
                file << "</td>\n";
                file << "<td style='color: " << (is_complete ? "green" : "red") << ";'>"
                     << (is_complete ? "Complete" : "Pending") << "</td>\n";
                file << "<td>";
                
                // Find execution evidence
                for (const auto& exec : test_executions_) {
                    if (exec.test_point_id == id && exec.test_passed) {
                        file << "Flight " << exec.flight_number << " (" 
                             << exec.data_package_id << ")";
                        break;
                    }
                }
                
                file << "</td>\n";
                file << "</tr>\n";
            }
        }
        
        file << "</table>\n";
        
        // Open findings
        file << "<h2>4. Open Findings</h2>\n";
        size_t open_findings = 0;
        for (const auto& finding : test_findings_) {
            if (finding.status == "open" && finding.affects_certification) {
                open_findings++;
            }
        }
        
        if (open_findings == 0) {
            file << "<p>No open findings affecting certification.</p>\n";
        } else {
            file << "<p style='color: red;'>WARNING: " << open_findings 
                 << " open findings affecting certification.</p>\n";
            generateFindingsSummary(file);
        }
        
        // Certification statement
        generateCertificationStatement(file);
        
        file << "</body></html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating certification report: " << e.what() << std::endl;
        return false;
    }
}

bool FlightTestComplianceDocumentation::generateTestCard(
    const std::string& test_point_id,
    const std::string& output_file) {
    
    try {
        auto it = test_points_.find(test_point_id);
        if (it == test_points_.end()) {
            return false;
        }
        
        const auto& test_point = it->second;
        
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        // Test card format
        file << "<!DOCTYPE html>\n<html>\n<head>\n";
        file << "<title>Flight Test Card - " << test_point_id << "</title>\n";
        file << "<style>\n";
        file << "body { font-family: Arial, sans-serif; margin: 10px; font-size: 14px; }\n";
        file << "h1 { font-size: 18px; }\n";
        file << "h2 { font-size: 16px; }\n";
        file << "table { border-collapse: collapse; width: 100%; }\n";
        file << "td, th { border: 1px solid black; padding: 5px; }\n";
        file << ".header { background-color: #333; color: white; text-align: center; }\n";
        file << ".data-box { border: 2px solid black; padding: 10px; margin: 10px 0; }\n";
        file << "</style>\n</head>\n<body>\n";
        
        // Header
        file << "<div class='header'>\n";
        file << "<h1>FLIGHT TEST CARD</h1>\n";
        file << "<p>" << aircraft_type_ << " - " << test_point_id << "</p>\n";
        file << "</div>\n";
        
        // Test information
        file << "<div class='data-box'>\n";
        file << "<h2>Test Description</h2>\n";
        file << "<p>" << test_point.test_description << "</p>\n";
        file << "<p><strong>Phase:</strong> " << formatPhase(test_point.phase) << "</p>\n";
        file << "<p><strong>Duration:</strong> " << test_point.estimated_duration.count() 
             << " minutes</p>\n";
        file << "</div>\n";
        
        // Test conditions
        file << "<div class='data-box'>\n";
        file << "<h2>Test Conditions</h2>\n";
        file << "<table>\n";
        
        for (const auto& condition : test_point.test_conditions) {
            file << "<tr><td><strong>Altitude:</strong></td><td>" 
                 << condition.altitude_min_ft << " - " << condition.altitude_max_ft 
                 << " ft</td></tr>\n";
            file << "<tr><td><strong>Airspeed:</strong></td><td>" 
                 << condition.airspeed_min_kts << " - " << condition.airspeed_max_kts 
                 << " kts</td></tr>\n";
            file << "<tr><td><strong>Weight:</strong></td><td>" 
                 << condition.weight_min_lbs << " - " << condition.weight_max_lbs 
                 << " lbs</td></tr>\n";
            file << "<tr><td><strong>CG:</strong></td><td>" 
                 << condition.cg_forward_limit << " - " << condition.cg_aft_limit 
                 << "</td></tr>\n";
            file << "<tr><td><strong>Weather:</strong></td><td>" 
                 << condition.weather_requirements << "</td></tr>\n";
        }
        
        file << "</table>\n";
        file << "</div>\n";
        
        // Test procedure
        file << "<div class='data-box'>\n";
        file << "<h2>Test Procedure</h2>\n";
        file << "<p>" << test_point.test_procedure << "</p>\n";
        file << "</div>\n";
        
        // Pass criteria
        file << "<div class='data-box'>\n";
        file << "<h2>Pass Criteria</h2>\n";
        file << "<p>" << test_point.pass_criteria << "</p>\n";
        file << "</div>\n";
        
        // Safety considerations
        file << "<div class='data-box'>\n";
        file << "<h2>Safety Considerations</h2>\n";
        file << "<p style='color: red;'>" << test_point.safety_considerations << "</p>\n";
        file << "</div>\n";
        
        // Data collection
        file << "<div class='data-box'>\n";
        file << "<h2>Data Collection</h2>\n";
        file << "<table>\n";
        file << "<tr><td>Flight Number:</td><td>_________________</td></tr>\n";
        file << "<tr><td>Date:</td><td>_________________</td></tr>\n";
        file << "<tr><td>Pilot:</td><td>_________________</td></tr>\n";
        file << "<tr><td>FTE:</td><td>_________________</td></tr>\n";
        file << "<tr><td>Start Time:</td><td>_________________</td></tr>\n";
        file << "<tr><td>End Time:</td><td>_________________</td></tr>\n";
        file << "</table>\n";
        file << "</div>\n";
        
        // Results
        file << "<div class='data-box'>\n";
        file << "<h2>Test Results</h2>\n";
        file << "<p>[ ] Pass &nbsp;&nbsp;&nbsp;&nbsp; [ ] Fail &nbsp;&nbsp;&nbsp;&nbsp; ";
        file << "[ ] Incomplete</p>\n";
        file << "<p>Comments:</p>\n";
        file << "<div style='border: 1px solid black; height: 100px;'></div>\n";
        file << "</div>\n";
        
        // Signatures
        file << "<div class='data-box'>\n";
        file << "<table>\n";
        file << "<tr><td>Pilot Signature:</td><td style='width: 50%;'>_________________</td></tr>\n";
        file << "<tr><td>FTE Signature:</td><td>_________________</td></tr>\n";
        file << "</table>\n";
        file << "</div>\n";
        
        file << "</body></html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating test card: " << e.what() << std::endl;
        return false;
    }
}

bool FlightTestComplianceDocumentation::isTestPointComplete(
    const std::string& test_point_id) const {
    
    for (const auto& execution : test_executions_) {
        if (execution.test_point_id == test_point_id && 
            execution.test_completed && 
            execution.test_passed) {
            return true;
        }
    }
    return false;
}

std::string FlightTestComplianceDocumentation::formatPhase(FlightTestPhase phase) const {
    switch (phase) {
        case FlightTestPhase::GROUND_TESTING: return "Ground Testing";
        case FlightTestPhase::TAXI_TESTS: return "Taxi Tests";
        case FlightTestPhase::FIRST_FLIGHT: return "First Flight";
        case FlightTestPhase::ENVELOPE_EXPANSION: return "Envelope Expansion";
        case FlightTestPhase::PERFORMANCE_TESTING: return "Performance Testing";
        case FlightTestPhase::FAILURE_TESTING: return "Failure Testing";
        case FlightTestPhase::CERTIFICATION_DEMOS: return "Certification Demonstrations";
        case FlightTestPhase::PRODUCTION_TESTING: return "Production Testing";
        default: return "Unknown";
    }
}

std::string FlightTestComplianceDocumentation::generateHTMLHeader(
    const std::string& title) const {
    
    std::stringstream header;
    
    header << "<!DOCTYPE html>\n<html>\n<head>\n";
    header << "<title>" << title << " - " << project_name_ << "</title>\n";
    header << "<style>\n";
    header << "body { font-family: Arial, sans-serif; margin: 20px; line-height: 1.6; }\n";
    header << "h1, h2, h3 { color: #333; }\n";
    header << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    header << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    header << "th { background-color: #4CAF50; color: white; }\n";
    header << "tr:nth-child(even) { background-color: #f2f2f2; }\n";
    header << "</style>\n</head>\n<body>\n";
    
    return header.str();
}

void FlightTestComplianceDocumentation::generateTestMatrixSection(std::ofstream& file) const {
    file << "<table>\n";
    file << "<tr><th>Test ID</th><th>Description</th><th>Phase</th>";
    file << "<th>Requirements</th><th>Duration</th><th>Certification</th></tr>\n";
    
    for (const auto& [id, test_point] : test_points_) {
        file << "<tr>\n";
        file << "<td>" << id << "</td>\n";
        file << "<td>" << test_point.test_description << "</td>\n";
        file << "<td>" << formatPhase(test_point.phase) << "</td>\n";
        file << "<td>";
        
        for (size_t i = 0; i < test_point.requirements_verified.size(); ++i) {
            if (i > 0) file << ", ";
            file << test_point.requirements_verified[i];
        }
        
        file << "</td>\n";
        file << "<td>" << test_point.estimated_duration.count() << " min</td>\n";
        file << "<td>" << (test_point.is_certification_credit ? "Yes" : "No") << "</td>\n";
        file << "</tr>\n";
    }
    
    file << "</table>\n";
}

void FlightTestComplianceDocumentation::generateFindingsSummary(std::ofstream& file) const {
    file << "<table>\n";
    file << "<tr><th>Finding ID</th><th>Test Point</th><th>Description</th>";
    file << "<th>Impact</th><th>Status</th></tr>\n";
    
    for (const auto& finding : test_findings_) {
        if (finding.affects_certification) {
            file << "<tr>\n";
            file << "<td>" << finding.finding_id << "</td>\n";
            file << "<td>" << finding.test_point_id << "</td>\n";
            file << "<td>" << finding.description << "</td>\n";
            file << "<td>" << finding.impact_assessment << "</td>\n";
            file << "<td style='color: " 
                 << (finding.status == "open" ? "red" : "green") << ";'>"
                 << finding.status << "</td>\n";
            file << "</tr>\n";
        }
    }
    
    file << "</table>\n";
}

void FlightTestComplianceDocumentation::generateCertificationStatement(
    std::ofstream& file) const {
    
    file << "<div style='border: 2px solid black; padding: 30px; margin-top: 50px;'>\n";
    file << "<h2>Certification Statement</h2>\n";
    file << "<p>This certifies that flight testing of the " << project_name_ 
         << " autopilot system has been conducted in accordance with the ";
    file << "approved test plan and " << certification_basis_ << " requirements.</p>\n";
    file << "<br><br>\n";
    file << "<table style='width: 100%; border: none;'>\n";
    file << "<tr>\n";
    file << "<td style='border: none; width: 45%;'>\n";
    file << "_______________________________<br>\n";
    file << "Chief Test Pilot<br>\n";
    file << "Date: _____________\n";
    file << "</td>\n";
    file << "<td style='border: none; width: 10%;'>&nbsp;</td>\n";
    file << "<td style='border: none; width: 45%;'>\n";
    file << "_______________________________<br>\n";
    file << "DER (Flight Test)<br>\n";
    file << "Date: _____________\n";
    file << "</td>\n";
    file << "</tr>\n";
    file << "</table>\n";
    file << "</div>\n";
}

} // namespace flight_test
} // namespace ap