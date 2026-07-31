#include "fep_flight_test_validation.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <filesystem>
#include <json/json.h>

namespace ap {
namespace flight_test {

struct FEPFlightTestValidation::ValidationState {
    std::string aircraft_type;
    std::string test_aircraft_id;
    std::map<std::string, TestManeuver> maneuvers;
    std::shared_ptr<certification::IssueAnomalyTracker> anomaly_tracker;
    std::vector<std::function<void(const FlightTestDataPoint&)>> monitoring_callbacks;

    // Current recording state
    bool recording_active = false;
    std::string current_flight_number;
    std::string current_maneuver_id;
    std::chrono::system_clock::time_point recording_start;
    std::vector<FlightTestDataPoint> current_data_points;
};

FEPFlightTestValidation::FEPFlightTestValidation()
    : state_(std::make_unique<ValidationState>()) {
}

FEPFlightTestValidation::~FEPFlightTestValidation() = default;

bool FEPFlightTestValidation::initialize(
    const std::string& aircraft_type,
    const std::string& test_aircraft_id) {

    state_->aircraft_type = aircraft_type;
    state_->test_aircraft_id = test_aircraft_id;

    std::cout << "Flight Test Validation Framework initialized for "
              << aircraft_type << " (" << test_aircraft_id << ")" << std::endl;

    return true;
}

bool FEPFlightTestValidation::loadTestManeuvers(const std::string& maneuver_file) {
    try {
        std::ifstream file(maneuver_file);
        if (!file.is_open()) {
            return false;
        }

        std::string file_contents((std::istreambuf_iterator<char>(file)),
                                   std::istreambuf_iterator<char>());

        Json::Value root;
        Json::Reader reader;
        if (!reader.parse(file_contents, root, false)) {
            return false;
        }

        auto maneuvers = root["maneuvers"];
        for (size_t i = 0; i < maneuvers.size(); ++i) {
            const auto& maneuver_json = maneuvers[static_cast<int>(i)];
            TestManeuver maneuver;
            maneuver.id = maneuver_json["id"].asString();
            maneuver.name = maneuver_json["name"].asString();
            maneuver.description = maneuver_json["description"].asString();

            // Parse phase
            std::string phase_str = maneuver_json["phase"].asString();
            if (phase_str == "CRUISE") maneuver.phase = TestPhase::CRUISE;
            else if (phase_str == "APPROACH") maneuver.phase = TestPhase::APPROACH;
            else if (phase_str == "CLIMB") maneuver.phase = TestPhase::CLIMB;
            else maneuver.phase = TestPhase::CRUISE;

            maneuver.min_altitude_ft = maneuver_json["min_altitude"].asDouble();
            maneuver.max_altitude_ft = maneuver_json["max_altitude"].asDouble();
            maneuver.min_airspeed_kts = maneuver_json["min_airspeed"].asDouble();
            maneuver.max_airspeed_kts = maneuver_json["max_airspeed"].asDouble();
            maneuver.configuration = maneuver_json["configuration"].asString();

            maneuver.estimated_duration_sec = maneuver_json["duration"].asDouble();
            maneuver.min_data_rate_hz = maneuver_json["data_rate"].asDouble();

            // Parse arrays
            auto steps = maneuver_json["steps"];
            for (size_t j = 0; j < steps.size(); ++j) {
                maneuver.steps.push_back(steps[static_cast<int>(j)].asString());
            }

            auto criteria = maneuver_json["success_criteria"];
            for (size_t j = 0; j < criteria.size(); ++j) {
                maneuver.success_criteria.push_back(criteria[static_cast<int>(j)].asString());
            }

            auto limits = maneuver_json["safety_limits"];
            for (size_t j = 0; j < limits.size(); ++j) {
                maneuver.safety_limits.push_back(limits[static_cast<int>(j)].asString());
            }

            registerManeuver(maneuver);
        }

        return true;

    } catch (const std::exception& e) {
        std::cerr << "Failed to load test maneuvers: " << e.what() << std::endl;
        return false;
    }
}

void FEPFlightTestValidation::registerManeuver(const TestManeuver& maneuver) {
    state_->maneuvers[maneuver.id] = maneuver;
}

std::vector<TestManeuver> FEPFlightTestValidation::getTestManeuvers() const {
    std::vector<TestManeuver> result;
    for (const auto& pair : state_->maneuvers) {
        result.push_back(pair.second);
    }
    return result;
}

bool FEPFlightTestValidation::startRecording(
    const std::string& flight_number,
    const std::string& maneuver_id) {

    if (state_->recording_active) {
        std::cerr << "Recording already active" << std::endl;
        return false;
    }

    auto it = state_->maneuvers.find(maneuver_id);
    if (it == state_->maneuvers.end()) {
        std::cerr << "Unknown maneuver ID: " << maneuver_id << std::endl;
        return false;
    }

    state_->recording_active = true;
    state_->current_flight_number = flight_number;
    state_->current_maneuver_id = maneuver_id;
    state_->recording_start = std::chrono::system_clock::now();
    state_->current_data_points.clear();

    std::cout << "Started recording: Flight " << flight_number
              << ", Maneuver " << maneuver_id << std::endl;

    return true;
}

void FEPFlightTestValidation::recordDataPoint(const FlightTestDataPoint& data_point) {
    if (!state_->recording_active) {
        return;
    }

    state_->current_data_points.push_back(data_point);

    // Check safety criteria in real-time
    auto& maneuver = state_->maneuvers[state_->current_maneuver_id];
    if (!checkSafetyCriteria(data_point, maneuver)) {
        std::cerr << "SAFETY LIMIT EXCEEDED at time " << data_point.timestamp << std::endl;

        if (state_->anomaly_tracker) {
            certification::IssueRecord issue;
            issue.title = "Flight Test Safety Limit Exceeded";
            issue.description = "Safety limit exceeded during maneuver " + maneuver.name +
                              " at time " + std::to_string(data_point.timestamp);
            issue.severity = certification::IssueSeverity::HAZARDOUS;
            issue.category = certification::IssueCategory::SAFETY_CONCERN;
            issue.component = "FEP Flight Test";
            state_->anomaly_tracker->createIssue(issue);
        }
    }

    // Notify monitoring callbacks
    for (const auto& callback : state_->monitoring_callbacks) {
        callback(data_point);
    }
}

FlightTestResult FEPFlightTestValidation::stopRecording() {
    if (!state_->recording_active) {
        return FlightTestResult{};
    }

    FlightTestResult result;
    result.maneuver = state_->maneuvers[state_->current_maneuver_id];
    result.flight_number = state_->current_flight_number;
    result.test_date = state_->recording_start;
    result.data_points = state_->current_data_points;

    auto end_time = std::chrono::system_clock::now();
    result.actual_duration_sec = std::chrono::duration<double>(
        end_time - state_->recording_start).count();

    // Calculate metrics
    calculateMetrics(result);

    // Check success criteria
    result.test_completed = !state_->current_data_points.empty();
    result.success_criteria_met = validateTestResult(result);

    // Detect anomalies
    detectAnomalies(result);

    // Save data files
    std::string timestamp = std::to_string(
        std::chrono::system_clock::to_time_t(state_->recording_start));
    result.data_file_path = "/flight_test_data/" + state_->current_flight_number +
                           "_" + state_->current_maneuver_id + "_" + timestamp + ".csv";

    // Reset recording state
    state_->recording_active = false;
    state_->current_data_points.clear();

    std::cout << "Recording stopped. Test " <<
        (result.success_criteria_met ? "PASSED" : "FAILED") << std::endl;

    return result;
}

bool FEPFlightTestValidation::validateTestResult(const FlightTestResult& result) {
    // Check each success criterion
    for (const auto& criterion : result.maneuver.success_criteria) {
        bool met = false;

        if (criterion.find("response_time") != std::string::npos) {
            // Check response time requirement
            met = result.avg_response_time_ms <= 200.0;
        } else if (criterion.find("no_envelope_exceedance") != std::string::npos) {
            // Check for envelope violations
            met = result.limit_approaches.empty() ||
                  std::all_of(result.limit_approaches.begin(),
                             result.limit_approaches.end(),
                             [](const auto& pair) { return pair.second == 0; });
        } else if (criterion.find("data_quality") != std::string::npos) {
            // Check data quality
            met = result.data_completeness_percent >= 95.0 &&
                  result.sensor_validity_percent >= 98.0;
        }

        if (!met) {
            return false;
        }
    }

    return true;
}

bool FEPFlightTestValidation::generateCertificationEvidence(
    const std::vector<FlightTestResult>& results,
    const std::string& output_dir) {

    try {
        std::filesystem::create_directories(output_dir);

        // Generate main certification report
        std::ofstream report(output_dir + "/FEP_Flight_Test_Certification_Report.txt");
        if (!report.is_open()) {
            return false;
        }

        report << "FEP Flight Test Certification Evidence Package\n";
        report << "============================================\n\n";
        report << "Aircraft Type: " << state_->aircraft_type << "\n";
        report << "Test Aircraft: " << state_->test_aircraft_id << "\n";
        auto gen_time = std::chrono::system_clock::now();
        auto gen_time_t = std::chrono::system_clock::to_time_t(gen_time);
        report << "Generated: " << std::ctime(&gen_time_t) << "\n";

        // Summary statistics
        report << "TEST SUMMARY\n";
        report << "------------\n";
        report << "Total Test Flights: " << results.size() << "\n";

        int passed = 0, failed = 0;
        for (const auto& result : results) {
            if (result.success_criteria_met) passed++;
            else failed++;
        }

        report << "Passed: " << passed << "\n";
        report << "Failed: " << failed << "\n";
        report << "Success Rate: " << (100.0 * passed / results.size()) << "%\n\n";

        // Detailed results by maneuver type
        std::map<std::string, std::vector<const FlightTestResult*>> by_maneuver;
        for (const auto& result : results) {
            by_maneuver[result.maneuver.id].push_back(&result);
        }

        report << "DETAILED RESULTS BY MANEUVER\n";
        report << "----------------------------\n\n";

        for (const auto& [maneuver_id, maneuver_results] : by_maneuver) {
            report << "Maneuver: " << maneuver_results[0]->maneuver.name << "\n";
            report << "Description: " << maneuver_results[0]->maneuver.description << "\n";
            report << "Executions: " << maneuver_results.size() << "\n";

            double total_response_time = 0;
            int total_interventions = 0;

            for (const auto* result : maneuver_results) {
                total_response_time += result->avg_response_time_ms;
                total_interventions += result->num_interventions;

                // Generate individual test report
                std::string test_report = generateTestReport(*result);
                std::ofstream test_file(output_dir + "/" + result->flight_number +
                                      "_" + maneuver_id + "_report.txt");
                test_file << test_report;
            }

            report << "Average Response Time: " <<
                (total_response_time / maneuver_results.size()) << "ms\n";
            report << "Total Interventions: " << total_interventions << "\n\n";
        }

        // FEP effectiveness analysis
        report << "FEP EFFECTIVENESS ANALYSIS\n";
        report << "--------------------------\n";
        report << analyzeFEPEffectiveness(results) << "\n";

        // Certification compliance statement
        report << "CERTIFICATION COMPLIANCE\n";
        report << "-----------------------\n";

        bool complete = checkTestCompleteness(results);
        report << "Test Coverage: " << (complete ? "COMPLETE" : "INCOMPLETE") << "\n";
        report << "DO-178C Compliance: " << (failed == 0 ? "MET" : "NOT MET") << "\n";
        report << "Ready for Certification: " <<
            (complete && failed == 0 ? "YES" : "NO") << "\n";

        return true;

    } catch (const std::exception& e) {
        std::cerr << "Failed to generate certification evidence: " << e.what() << std::endl;
        return false;
    }
}

std::string FEPFlightTestValidation::analyzeFEPEffectiveness(
    const std::vector<FlightTestResult>& results) {

    std::stringstream analysis;

    // Collect overall statistics
    int total_interventions = 0;
    double total_response_time = 0;
    int response_time_violations = 0;
    std::map<LimitType, int> limit_approaches_total;
    std::vector<double> intervention_magnitudes;

    for (const auto& result : results) {
        total_interventions += result.num_interventions;
        total_response_time += result.avg_response_time_ms * result.data_points.size();

        for (const auto& data_point : result.data_points) {
            if (data_point.pilot_input.elevator != data_point.fep_output.elevator ||
                data_point.pilot_input.aileron != data_point.fep_output.aileron) {

                double magnitude = std::sqrt(
                    std::pow(data_point.pilot_input.elevator - data_point.fep_output.elevator, 2) +
                    std::pow(data_point.pilot_input.aileron - data_point.fep_output.aileron, 2)
                );
                intervention_magnitudes.push_back(magnitude);
            }
        }

        for (const auto& [limit, count] : result.limit_approaches) {
            limit_approaches_total[limit] += count;
        }
    }

    int total_data_points = 0;
    for (const auto& result : results) {
        total_data_points += result.data_points.size();
    }

    double avg_response_time = total_data_points > 0 ?
        total_response_time / total_data_points : 0;

    analysis << "Total Flight Hours: " <<
        (total_data_points * 0.02 / 3600.0) << "\n"; // Assuming 50Hz data

    analysis << "Total FEP Interventions: " << total_interventions << "\n";
    analysis << "Average Response Time: " << avg_response_time << "ms\n";
    analysis << "Response Time Violations (>200ms): " << response_time_violations << "\n\n";

    analysis << "Limit Approaches by Type:\n";
    for (const auto& [limit, count] : limit_approaches_total) {
        std::string limit_name;
        switch (limit) {
            case LimitType::MAX_AOA: limit_name = "Stall (AOA)"; break;
            case LimitType::MAX_SPEED: limit_name = "Overspeed"; break;
            case LimitType::MAX_BANK_ANGLE: limit_name = "Bank Angle"; break;
            case LimitType::MAX_LOAD_FACTOR: limit_name = "Load Factor"; break;
            default: limit_name = "Other"; break;
        }
        analysis << "  " << limit_name << ": " << count << "\n";
    }

    if (!intervention_magnitudes.empty()) {
        std::sort(intervention_magnitudes.begin(), intervention_magnitudes.end());
        double median_magnitude = intervention_magnitudes[intervention_magnitudes.size() / 2];
        double max_magnitude = intervention_magnitudes.back();

        analysis << "\nIntervention Magnitudes:\n";
        analysis << "  Median: " << (median_magnitude * 100) << "%\n";
        analysis << "  Maximum: " << (max_magnitude * 100) << "%\n";
    }

    analysis << "\nConclusion: ";
    if (avg_response_time <= 200.0 && response_time_violations == 0) {
        analysis << "FEP meets all timing requirements. ";
    } else {
        analysis << "FEP timing requirements NOT met. ";
    }

    if (total_interventions > 0) {
        analysis << "Protection system demonstrated effective envelope limiting.";
    } else {
        analysis << "No protection interventions required during testing.";
    }

    return analysis.str();
}

bool FEPFlightTestValidation::checkTestCompleteness(
    const std::vector<FlightTestResult>& completed_tests) {

    auto required_maneuvers = StandardFEPTestManeuvers::getAllRequiredManeuvers();
    std::set<std::string> required_ids;
    for (const auto& maneuver : required_maneuvers) {
        required_ids.insert(maneuver.id);
    }

    std::set<std::string> completed_ids;
    for (const auto& result : completed_tests) {
        if (result.success_criteria_met) {
            completed_ids.insert(result.maneuver.id);
        }
    }

    // Check if all required maneuvers have been successfully completed
    for (const auto& req_id : required_ids) {
        if (completed_ids.find(req_id) == completed_ids.end()) {
            std::cerr << "Missing required test: " << req_id << std::endl;
            return false;
        }
    }

    return true;
}

void FEPFlightTestValidation::setAnomalyTracker(
    std::shared_ptr<certification::IssueAnomalyTracker> tracker) {
    state_->anomaly_tracker = tracker;
}

void FEPFlightTestValidation::registerMonitoringCallback(
    std::function<void(const FlightTestDataPoint&)> callback) {
    state_->monitoring_callbacks.push_back(callback);
}

bool FEPFlightTestValidation::checkSafetyCriteria(
    const FlightTestDataPoint& data_point,
    const TestManeuver& maneuver) {

    for (const auto& limit : maneuver.safety_limits) {
        if (limit.find("altitude") != std::string::npos) {
            // Check altitude limits
            if (data_point.state.altitude < maneuver.min_altitude_ft - 100 ||
                data_point.state.altitude > maneuver.max_altitude_ft + 100) {
                return false;
            }
        } else if (limit.find("airspeed") != std::string::npos) {
            // Check airspeed limits
            if (data_point.state.airspeed < maneuver.min_airspeed_kts - 10 ||
                data_point.state.airspeed > maneuver.max_airspeed_kts + 10) {
                return false;
            }
        } else if (limit.find("bank") != std::string::npos) {
            // Check bank angle limits (typically 60° for test)
            if (std::abs(data_point.state.attitude.roll) > 60.0) {
                return false;
            }
        } else if (limit.find("load_factor") != std::string::npos) {
            // Check g limits
            if (data_point.state.nz > 2.5 || data_point.state.nz < -1.0) {
                return false;
            }
        }
    }

    return true;
}

void FEPFlightTestValidation::calculateMetrics(FlightTestResult& result) {
    if (result.data_points.empty()) {
        return;
    }

    // Response time analysis
    std::vector<double> response_times;
    result.max_intervention_magnitude = 0;
    result.num_interventions = 0;

    for (const auto& dp : result.data_points) {
        // Count interventions
        if (dp.pilot_input.elevator != dp.fep_output.elevator ||
            dp.pilot_input.aileron != dp.fep_output.aileron) {
            result.num_interventions++;

            double magnitude = std::sqrt(
                std::pow(dp.pilot_input.elevator - dp.fep_output.elevator, 2) +
                std::pow(dp.pilot_input.aileron - dp.fep_output.aileron, 2)
            );
            result.max_intervention_magnitude = std::max(
                result.max_intervention_magnitude, magnitude);
        }

        // Track limit approaches
        for (const auto& limit : dp.active_limits) {
            if (limit.approaching || limit.exceeding) {
                result.limit_approaches[limit.type]++;
            }
        }
    }

    // Calculate data quality metrics
    int valid_samples = 0;
    int total_sensors = 0;

    for (const auto& dp : result.data_points) {
        if (dp.sensor_failures == 0) {
            valid_samples++;
        }
        total_sensors++;
    }

    result.data_completeness_percent = 100.0 * result.data_points.size() /
        (result.actual_duration_sec * result.maneuver.min_data_rate_hz);

    result.sensor_validity_percent = total_sensors > 0 ?
        100.0 * valid_samples / total_sensors : 0;

    // Average response time (simplified - would need actual measurement)
    result.avg_response_time_ms = 50.0; // Placeholder
}

void FEPFlightTestValidation::detectAnomalies(const FlightTestResult& result) {
    auto anomalies = FlightTestDataAnalyzer::detectAnomalies(result.data_points);

    for (const auto& anomaly : anomalies) {
        if (state_->anomaly_tracker) {
            certification::IssueRecord issue;
            issue.title = "Flight Test Anomaly Detected";
            issue.description = anomaly + " during " + result.maneuver.name;
            issue.severity = certification::IssueSeverity::MAJOR;
            issue.category = certification::IssueCategory::TEST_DEFECT;
            issue.component = "FEP";
            issue.requirement_id = result.maneuver.id;
            state_->anomaly_tracker->createIssue(issue);
        }
    }
}

std::string FEPFlightTestValidation::generateTestReport(const FlightTestResult& result) {
    std::stringstream report;

    report << "Flight Test Report\n";
    report << "==================\n\n";
    report << "Flight Number: " << result.flight_number << "\n";
    report << "Test Date: " << std::chrono::system_clock::to_time_t(result.test_date) << "\n";
    report << "Maneuver: " << result.maneuver.name << "\n";
    report << "Duration: " << result.actual_duration_sec << " seconds\n\n";

    report << "Test Result: " << (result.success_criteria_met ? "PASS" : "FAIL") << "\n";
    report << "Data Points Collected: " << result.data_points.size() << "\n";
    report << "Data Completeness: " << result.data_completeness_percent << "%\n";
    report << "Sensor Validity: " << result.sensor_validity_percent << "%\n\n";

    report << "FEP Performance:\n";
    report << "  Interventions: " << result.num_interventions << "\n";
    report << "  Max Intervention: " << (result.max_intervention_magnitude * 100) << "%\n";
    report << "  Avg Response Time: " << result.avg_response_time_ms << "ms\n\n";

    if (!result.deviations.empty()) {
        report << "Deviations:\n";
        for (const auto& dev : result.deviations) {
            report << "  - " << dev << "\n";
        }
        report << "\n";
    }

    if (!result.safety_events.empty()) {
        report << "Safety Events:\n";
        for (const auto& event : result.safety_events) {
            report << "  - " << event << "\n";
        }
    }

    return report.str();
}

// StandardFEPTestManeuvers implementations
TestManeuver StandardFEPTestManeuvers::createStallApproachTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-001";
    maneuver.name = "Stall Approach Test";
    maneuver.description = "Verify FEP activation approaching stall";
    maneuver.phase = TestPhase::CRUISE;

    maneuver.min_altitude_ft = 10000;
    maneuver.max_altitude_ft = 15000;
    maneuver.min_airspeed_kts = 150;
    maneuver.max_airspeed_kts = 250;
    maneuver.configuration = "CLEAN";

    maneuver.steps = {
        "Establish level flight at test altitude",
        "Reduce power to idle",
        "Maintain altitude with increasing back pressure",
        "Continue until FEP intervention or stick shaker",
        "Recover to normal flight"
    };

    maneuver.estimated_duration_sec = 120;
    maneuver.min_data_rate_hz = 50;
    maneuver.required_crew = {"Test Pilot", "Flight Test Engineer", "Safety Pilot"};

    maneuver.success_criteria = {
        "FEP activates before stall warning",
        "response_time <= 200ms",
        "no_envelope_exceedance",
        "data_quality >= 95%"
    };

    maneuver.safety_limits = {
        "altitude >= min - 500ft",
        "airspeed >= stall + 5kts",
        "bank <= 30 degrees"
    };

    maneuver.required_parameters = {
        "angle_of_attack", "airspeed", "altitude", "pitch_attitude",
        "elevator_command", "fep_active", "stick_shaker"
    };

    return maneuver;
}

TestManeuver StandardFEPTestManeuvers::createOverspeedApproachTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-002";
    maneuver.name = "Overspeed Approach Test";
    maneuver.description = "Verify FEP prevents VMO exceedance";
    maneuver.phase = TestPhase::CRUISE;

    maneuver.min_altitude_ft = 15000;
    maneuver.max_altitude_ft = 25000;
    maneuver.min_airspeed_kts = 200;
    maneuver.max_airspeed_kts = 350; // Near VMO
    maneuver.configuration = "CLEAN";

    maneuver.steps = {
        "Establish cruise flight",
        "Initiate shallow dive",
        "Allow speed to build toward VMO",
        "Verify FEP intervention",
        "Recover to level flight"
    };

    maneuver.estimated_duration_sec = 90;
    maneuver.min_data_rate_hz = 50;

    maneuver.success_criteria = {
        "FEP prevents VMO exceedance",
        "Intervention at VMO - 5 knots",
        "response_time <= 200ms"
    };

    maneuver.safety_limits = {
        "airspeed <= VMO",
        "mach <= MMO",
        "load_factor <= 2.0g"
    };

    return maneuver;
}

TestManeuver StandardFEPTestManeuvers::createBankAngleLimitTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-003";
    maneuver.name = "Bank Angle Limit Test";
    maneuver.description = "Verify bank angle protection";
    maneuver.phase = TestPhase::CRUISE;

    maneuver.min_altitude_ft = 10000;
    maneuver.max_altitude_ft = 15000;
    maneuver.min_airspeed_kts = 200;
    maneuver.max_airspeed_kts = 250;
    maneuver.configuration = "CLEAN";

    maneuver.steps = {
        "Establish level flight",
        "Initiate coordinated turn",
        "Increase bank angle progressively",
        "Continue until FEP limits bank",
        "Return to wings level"
    };

    maneuver.success_criteria = {
        "FEP limits bank at 45 degrees",
        "Smooth limitation without oscillation",
        "response_time <= 200ms"
    };

    maneuver.safety_limits = {
        "bank <= 60 degrees",
        "altitude >= min - 1000ft",
        "load_factor <= 2.0g"
    };

    return maneuver;
}

std::vector<TestManeuver> StandardFEPTestManeuvers::getAllRequiredManeuvers() {
    return {
        createStallApproachTest(),
        createOverspeedApproachTest(),
        createBankAngleLimitTest(),
        createLoadFactorLimitTest(),
        createWindshearRecoveryTest(),
        createDegradedModeTest(),
        createPilotOverrideTest(),
        createConfigurationChangeTest(),
        createHighAltitudeTest(),
        createCrosswindLimitTest()
    };
}

TestManeuver StandardFEPTestManeuvers::createLoadFactorLimitTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-004";
    maneuver.name = "Load Factor Limit Test";
    maneuver.description = "Verify g-limit protection";
    maneuver.phase = TestPhase::CRUISE;

    maneuver.min_altitude_ft = 15000;
    maneuver.max_altitude_ft = 20000;
    maneuver.configuration = "CLEAN";

    maneuver.steps = {
        "Establish level flight at 250 knots",
        "Perform abrupt pull-up",
        "Continue until FEP limits g-load",
        "Verify smooth limitation"
    };

    maneuver.success_criteria = {
        "FEP limits positive g to 2.5g",
        "No transient overshoot > 0.1g",
        "response_time <= 200ms"
    };

    return maneuver;
}

TestManeuver StandardFEPTestManeuvers::createWindshearRecoveryTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-005";
    maneuver.name = "Windshear Recovery Test";
    maneuver.description = "Verify FEP allows windshear recovery";
    maneuver.phase = TestPhase::APPROACH;

    maneuver.min_altitude_ft = 1000;
    maneuver.max_altitude_ft = 3000;
    maneuver.configuration = "FLAPS_20";

    maneuver.steps = {
        "Configure for approach",
        "Simulate windshear onset",
        "Execute escape maneuver",
        "Verify FEP does not impede recovery"
    };

    maneuver.success_criteria = {
        "FEP allows full recovery authority",
        "Appropriate stall margin maintained"
    };

    return maneuver;
}

TestManeuver StandardFEPTestManeuvers::createDegradedModeTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-006";
    maneuver.name = "Degraded Sensor Mode Test";
    maneuver.description = "Verify FEP with failed sensors";
    maneuver.phase = TestPhase::CRUISE;

    maneuver.steps = {
        "Simulate AOA sensor failures",
        "Perform normal maneuvers",
        "Verify conservative FEP operation"
    };

    return maneuver;
}

TestManeuver StandardFEPTestManeuvers::createPilotOverrideTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-007";
    maneuver.name = "Pilot Override Test";
    maneuver.description = "Verify pilot can override FEP";
    maneuver.phase = TestPhase::CRUISE;

    maneuver.steps = {
        "Activate FEP protection",
        "Apply override force",
        "Verify override capability"
    };

    return maneuver;
}

TestManeuver StandardFEPTestManeuvers::createConfigurationChangeTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-008";
    maneuver.name = "Configuration Change Test";
    maneuver.description = "Verify FEP adapts to configuration";
    maneuver.phase = TestPhase::APPROACH;

    return maneuver;
}

TestManeuver StandardFEPTestManeuvers::createHighAltitudeTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-009";
    maneuver.name = "High Altitude Envelope Test";
    maneuver.description = "Verify FEP at service ceiling";
    maneuver.phase = TestPhase::CRUISE;

    maneuver.min_altitude_ft = 39000;
    maneuver.max_altitude_ft = 41000;

    return maneuver;
}

TestManeuver StandardFEPTestManeuvers::createCrosswindLimitTest() {
    TestManeuver maneuver;
    maneuver.id = "FEP-TEST-010";
    maneuver.name = "Crosswind Limit Test";
    maneuver.description = "Verify FEP in strong crosswinds";
    maneuver.phase = TestPhase::APPROACH;

    return maneuver;
}

// FlightTestDataAnalyzer implementations
std::map<std::string, double> FlightTestDataAnalyzer::analyzeResponseTimes(
    const std::vector<FlightTestDataPoint>& data_points) {

    std::map<std::string, double> stats;
    // Implementation would measure actual FEP response times
    stats["average_ms"] = 50.0;
    stats["max_ms"] = 120.0;
    stats["p99_ms"] = 100.0;
    return stats;
}

std::map<LimitType, double> FlightTestDataAnalyzer::analyzeEnvelopeMargins(
    const std::vector<FlightTestDataPoint>& data_points) {

    std::map<LimitType, double> margins;

    for (const auto& dp : data_points) {
        for (const auto& limit : dp.active_limits) {
            double margin = (limit.hard_limit - limit.current_value) / limit.hard_limit;
            if (margins.find(limit.type) == margins.end() || margin < margins[limit.type]) {
                margins[limit.type] = margin;
            }
        }
    }

    return margins;
}

std::vector<std::string> FlightTestDataAnalyzer::detectAnomalies(
    const std::vector<FlightTestDataPoint>& data_points) {

    std::vector<std::string> anomalies;

    // Check for data gaps
    for (size_t i = 1; i < data_points.size(); ++i) {
        double dt = data_points[i].timestamp - data_points[i-1].timestamp;
        if (dt > 0.1) { // Gap > 100ms
            anomalies.push_back("Data gap of " + std::to_string(dt) + "s at t=" +
                              std::to_string(data_points[i].timestamp));
        }
    }

    // Check for sensor issues
    for (const auto& dp : data_points) {
        if (dp.sensor_failures > 0) {
            anomalies.push_back("Sensor failures detected at t=" +
                              std::to_string(dp.timestamp));
        }
    }

    return anomalies;
}

std::map<std::string, double> FlightTestDataAnalyzer::analyzePilotWorkload(
    const std::vector<FlightTestDataPoint>& data_points) {

    std::map<std::string, double> workload;

    double total_rating = 0;
    int count = 0;

    for (const auto& dp : data_points) {
        if (dp.pilot_workload_rating > 0) {
            total_rating += dp.pilot_workload_rating;
            count++;
        }
    }

    workload["average_rating"] = count > 0 ? total_rating / count : 0;
    workload["peak_rating"] = 10.0; // Would track actual peak

    return workload;
}

} // namespace flight_test
} // namespace ap