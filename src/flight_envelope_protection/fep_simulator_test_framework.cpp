#include "fep_simulator_test_framework.h"
#include "flight_envelope_protection.h"
#include "issue_anomaly_tracker.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <random>

namespace ap {
namespace test {

struct FEPSimulatorTestFramework::SimulatorState {
    AircraftConfiguration aircraft_config;
    std::shared_ptr<FlightEnvelopeProtection> fep;
    std::shared_ptr<certification::IssueAnomalyTracker> anomaly_tracker;
    std::vector<std::function<void(const EdgeTestDataPoint&)>> monitoring_callbacks;
    std::mt19937 rng{std::random_device{}()};
    std::normal_distribution<double> turbulence_dist{0.0, 1.0};
};

FEPSimulatorTestFramework::FEPSimulatorTestFramework()
    : state_(std::make_unique<SimulatorState>()) {
}

FEPSimulatorTestFramework::~FEPSimulatorTestFramework() = default;

bool FEPSimulatorTestFramework::initialize(
    const AircraftConfiguration& config,
    std::shared_ptr<FlightEnvelopeProtection> fep) {

    if (!fep) {
        return false;
    }

    state_->aircraft_config = config;
    state_->fep = fep;

    // Initialize FEP
    if (state_->fep->initialize() != StatusCode::SUCCESS) {
        return false;
    }

    return true;
}

EdgeTestResult FEPSimulatorTestFramework::executeScenario(
    const EdgeScenarioConfig& scenario) {

    EdgeTestResult result;
    result.scenario = scenario;

    // Initialize aircraft state
    AircraftState state;
    state.altitude = scenario.initial_altitude_ft;
    state.airspeed = scenario.initial_airspeed_kts;
    state.mach = scenario.initial_mach;
    state.angle_of_attack = scenario.initial_aoa_deg;
    state.attitude.roll = scenario.initial_bank_deg;
    state.attitude.pitch = scenario.initial_pitch_deg;
    state.flaps = scenario.flap_position_deg;
    state.weight = scenario.weight_lbs;
    state.gear_extended = scenario.gear_extended;

    // Set up timing metrics
    std::vector<double> response_times;
    result.max_response_time_ms = 0.0;
    result.timing_violations = 0;
    result.envelope_exceeded = false;

    // Main simulation loop
    double dt = 1.0 / scenario.data_rate_hz;
    size_t pilot_input_idx = 0;

    for (double t = 0.0; t < scenario.duration_seconds; t += dt) {
        EdgeTestDataPoint data_point;
        data_point.time_seconds = t;

        // Apply environmental effects
        state = simulateEnvironment(state, scenario, t);

        // Apply sensor failures
        injectSensorFailures(state, scenario.failed_sensors);

        // Get pilot commands for this time
        ControlCommands pilot_commands = {};
        if (pilot_input_idx < scenario.pilot_inputs.size() &&
            scenario.pilot_inputs[pilot_input_idx].first <= t) {
            pilot_commands = scenario.pilot_inputs[pilot_input_idx].second;
            pilot_input_idx++;
        }

        // Measure FEP response time
        auto start_time = std::chrono::high_resolution_clock::now();

        // Update FEP with current state
        state_->fep->update(state);

        // Apply protection
        ControlCommands protected_commands = state_->fep->protectCommands(pilot_commands);

        auto end_time = std::chrono::high_resolution_clock::now();
        auto response_time = std::chrono::duration_cast<std::chrono::microseconds>(
            end_time - start_time).count() / 1000.0; // Convert to ms

        // Record data point
        data_point.aircraft_state = state;
        data_point.pilot_commands = pilot_commands;
        data_point.protected_commands = protected_commands;
        data_point.active_limits = state_->fep->getLimits();
        data_point.response_time_ms = response_time;
        data_point.timing_requirement_met = (response_time <= 200.0); // 200ms requirement

        // Update metrics
        response_times.push_back(response_time);
        result.max_response_time_ms = std::max(result.max_response_time_ms, response_time);
        if (!data_point.timing_requirement_met) {
            result.timing_violations++;
        }

        // Check envelope violations
        std::vector<std::string> violations;
        if (checkEnvelopeLimits(state, violations)) {
            result.envelope_exceeded = true;
            result.limit_violations.insert(result.limit_violations.end(),
                                         violations.begin(), violations.end());
        }

        // Notify monitoring callbacks
        for (const auto& callback : state_->monitoring_callbacks) {
            callback(data_point);
        }

        result.data_points.push_back(data_point);

        // Update aircraft state based on commands (simplified dynamics)
        state.attitude.pitch += protected_commands.elevator * dt * 10.0;
        state.attitude.roll += protected_commands.aileron * dt * 30.0;
        state.angle_of_attack += protected_commands.elevator * dt * 5.0;
    }

    // Calculate timing statistics
    if (!response_times.empty()) {
        result.avg_response_time_ms = std::accumulate(response_times.begin(),
            response_times.end(), 0.0) / response_times.size();

        std::sort(response_times.begin(), response_times.end());
        size_t p99_idx = static_cast<size_t>(response_times.size() * 0.99);
        result.p99_response_time_ms = response_times[p99_idx];
    }

    // Check recovery
    result.recovery_successful = detectRecovery(result.data_points,
                                               result.recovery_time_seconds);

    // Validate requirements
    result.requirements_met = true;

    // Timing requirement: 200ms response time
    if (result.max_response_time_ms > 200.0) {
        result.requirements_met = false;
        result.failed_requirements.push_back("FEP-PERF-001: 200ms response time exceeded");

        if (state_->anomaly_tracker) {
            recordAnomaly(scenario.name,
                "FEP response time exceeded 200ms requirement: " +
                std::to_string(result.max_response_time_ms) + "ms",
                certification::IssueSeverity::MAJOR);
        }
    }

    // Safety requirement: No unrecoverable envelope exceedance
    if (result.envelope_exceeded && !result.recovery_successful) {
        result.requirements_met = false;
        result.failed_requirements.push_back("FEP-SAFETY-001: Failed to recover from envelope exceedance");

        if (state_->anomaly_tracker) {
            recordAnomaly(scenario.name,
                "Failed to recover from envelope exceedance in scenario: " + scenario.name,
                certification::IssueSeverity::HAZARDOUS);
        }
    }

    return result;
}

std::vector<EdgeTestResult> FEPSimulatorTestFramework::executeAllCertificationScenarios() {
    auto scenarios = generateCertificationScenarios();
    std::vector<EdgeTestResult> results;

    for (const auto& scenario : scenarios) {
        std::cout << "Executing scenario: " << scenario.name << std::endl;
        results.push_back(executeScenario(scenario));
    }

    return results;
}

std::vector<EdgeScenarioConfig> FEPSimulatorTestFramework::generateCertificationScenarios() {
    return EdgeScenarioFactory::createAllCertificationScenarios();
}

bool FEPSimulatorTestFramework::validateCertificationCompliance(
    const std::vector<EdgeTestResult>& results) {

    bool all_passed = true;

    for (const auto& result : results) {
        if (!result.requirements_met) {
            all_passed = false;
            std::cerr << "Scenario " << result.scenario.name << " failed requirements:" << std::endl;
            for (const auto& req : result.failed_requirements) {
                std::cerr << "  - " << req << std::endl;
            }
        }
    }

    return all_passed;
}

bool FEPSimulatorTestFramework::generateCertificationReport(
    const std::vector<EdgeTestResult>& results,
    const std::string& output_path) {

    std::ofstream report(output_path);
    if (!report.is_open()) {
        return false;
    }

    report << "FEP Edge-of-Envelope Certification Test Report\n";
    report << "=============================================\n\n";
    report << "Generated: " << std::chrono::system_clock::now() << "\n\n";

    // Summary statistics
    int total_scenarios = results.size();
    int passed_scenarios = 0;
    int total_violations = 0;
    double max_response_time = 0.0;

    for (const auto& result : results) {
        if (result.requirements_met) passed_scenarios++;
        total_violations += result.timing_violations;
        max_response_time = std::max(max_response_time, result.max_response_time_ms);
    }

    report << "SUMMARY\n";
    report << "-------\n";
    report << "Total Scenarios: " << total_scenarios << "\n";
    report << "Passed: " << passed_scenarios << "\n";
    report << "Failed: " << (total_scenarios - passed_scenarios) << "\n";
    report << "Pass Rate: " << (100.0 * passed_scenarios / total_scenarios) << "%\n";
    report << "Total Timing Violations: " << total_violations << "\n";
    report << "Maximum Response Time: " << max_response_time << "ms\n\n";

    // Detailed results
    report << "DETAILED RESULTS\n";
    report << "----------------\n\n";

    for (const auto& result : results) {
        report << "Scenario: " << result.scenario.name << "\n";
        report << "Description: " << result.scenario.description << "\n";
        report << "Status: " << (result.requirements_met ? "PASSED" : "FAILED") << "\n";
        report << "Duration: " << result.scenario.duration_seconds << "s\n";
        report << "Max Response Time: " << result.max_response_time_ms << "ms\n";
        report << "Avg Response Time: " << result.avg_response_time_ms << "ms\n";
        report << "P99 Response Time: " << result.p99_response_time_ms << "ms\n";
        report << "Timing Violations: " << result.timing_violations << "\n";
        report << "Envelope Exceeded: " << (result.envelope_exceeded ? "Yes" : "No") << "\n";
        report << "Recovery Successful: " << (result.recovery_successful ? "Yes" : "No") << "\n";

        if (result.recovery_successful) {
            report << "Recovery Time: " << result.recovery_time_seconds << "s\n";
        }

        if (!result.failed_requirements.empty()) {
            report << "Failed Requirements:\n";
            for (const auto& req : result.failed_requirements) {
                report << "  - " << req << "\n";
            }
        }

        if (!result.limit_violations.empty()) {
            report << "Limit Violations:\n";
            for (const auto& violation : result.limit_violations) {
                report << "  - " << violation << "\n";
            }
        }

        report << "\n";
    }

    // Certification statement
    report << "CERTIFICATION COMPLIANCE\n";
    report << "-----------------------\n";
    report << "DO-178C DAL A Requirements: " <<
        (passed_scenarios == total_scenarios ? "MET" : "NOT MET") << "\n";
    report << "ARP4754A System Safety: " <<
        (total_violations == 0 ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    return true;
}

void FEPSimulatorTestFramework::registerMonitoringCallback(
    std::function<void(const EdgeTestDataPoint&)> callback) {
    state_->monitoring_callbacks.push_back(callback);
}

void FEPSimulatorTestFramework::setAnomalyTracker(
    std::shared_ptr<certification::IssueAnomalyTracker> tracker) {
    state_->anomaly_tracker = tracker;
}

AircraftState FEPSimulatorTestFramework::simulateEnvironment(
    const AircraftState& current,
    const EdgeScenarioConfig& scenario,
    double time_seconds) {

    AircraftState state = current;

    // Apply wind effects
    applyWindEffects(state, scenario, time_seconds);

    // Apply turbulence
    if (scenario.turbulence_intensity > 0.0) {
        applyTurbulence(state, scenario.turbulence_intensity, time_seconds);
    }

    // Temperature effects on performance
    if (scenario.temperature_deviation_c != 0.0) {
        // Reduced performance in hot conditions
        double temp_factor = 1.0 - (scenario.temperature_deviation_c * 0.002);
        state.engine_thrust_available *= temp_factor;
    }

    return state;
}

void FEPSimulatorTestFramework::injectSensorFailures(
    AircraftState& state,
    const std::vector<std::string>& failures) {

    for (const auto& failure : failures) {
        if (failure == "AOA_LEFT") {
            state.sensor_validity.aoa_left_valid = false;
            state.confidence_factors.aoa_confidence *= 0.7;
        } else if (failure == "AOA_RIGHT") {
            state.sensor_validity.aoa_right_valid = false;
            state.confidence_factors.aoa_confidence *= 0.7;
        } else if (failure == "PITOT_CENTER") {
            state.sensor_validity.pitot_center_valid = false;
            state.confidence_factors.airspeed_confidence *= 0.8;
        } else if (failure == "GPS") {
            state.sensor_validity.gps_valid = false;
        }
    }
}

void FEPSimulatorTestFramework::applyWindEffects(
    AircraftState& state,
    const EdgeScenarioConfig& scenario,
    double time_seconds) {

    // Windshear modeling
    if (scenario.wind_shear_rate_kts_per_100ft != 0.0) {
        // Simple windshear model
        double shear_effect = scenario.wind_shear_rate_kts_per_100ft *
                             (state.altitude / 100.0) * std::sin(time_seconds * 0.5);
        state.airspeed += shear_effect * 0.02; // dt effect
    }

    // Steady wind component
    if (scenario.wind_speed_kts > 0.0) {
        // Simplified wind effect on ground speed
        double wind_component = scenario.wind_speed_kts *
            std::cos((scenario.wind_direction_deg - state.attitude.yaw) * M_PI / 180.0);
        state.ground_speed = state.airspeed + wind_component;
    }
}

void FEPSimulatorTestFramework::applyTurbulence(
    AircraftState& state,
    double intensity,
    double time_seconds) {

    // Random turbulence model
    double turb_roll = intensity * 10.0 * state_->turbulence_dist(state_->rng);
    double turb_pitch = intensity * 5.0 * state_->turbulence_dist(state_->rng);
    double turb_yaw = intensity * 3.0 * state_->turbulence_dist(state_->rng);

    state.attitude.roll += turb_roll * 0.02;
    state.attitude.pitch += turb_pitch * 0.02;
    state.attitude.yaw += turb_yaw * 0.02;

    // Vertical gust component
    double vertical_gust = intensity * 500.0 * state_->turbulence_dist(state_->rng);
    state.vertical_speed += vertical_gust * 0.02;

    // Load factor variation
    state.nz += intensity * 0.5 * state_->turbulence_dist(state_->rng) * 0.02;
}

bool FEPSimulatorTestFramework::checkEnvelopeLimits(
    const AircraftState& state,
    std::vector<std::string>& violations) {

    bool exceeded = false;

    // Speed limits
    if (state.airspeed > state.vmo) {
        violations.push_back("VMO exceeded: " + std::to_string(state.airspeed) + " kts");
        exceeded = true;
    }

    if (state.mach > state.mmo) {
        violations.push_back("MMO exceeded: Mach " + std::to_string(state.mach));
        exceeded = true;
    }

    // AOA limits
    if (state.angle_of_attack > state.angle_of_attack_critical) {
        violations.push_back("Critical AOA exceeded: " + std::to_string(state.angle_of_attack) + " deg");
        exceeded = true;
    }

    // Bank angle limits
    const double max_bank = 45.0; // Typical transport category limit
    if (std::abs(state.attitude.roll) > max_bank) {
        violations.push_back("Bank angle limit exceeded: " + std::to_string(state.attitude.roll) + " deg");
        exceeded = true;
    }

    // Load factor limits
    const double max_g = 2.5;
    const double min_g = -1.0;
    if (state.nz > max_g) {
        violations.push_back("Maximum g limit exceeded: " + std::to_string(state.nz) + " g");
        exceeded = true;
    }
    if (state.nz < min_g) {
        violations.push_back("Minimum g limit exceeded: " + std::to_string(state.nz) + " g");
        exceeded = true;
    }

    return exceeded;
}

bool FEPSimulatorTestFramework::detectRecovery(
    const std::vector<EdgeTestDataPoint>& data_points,
    double& recovery_time) {

    // Find first envelope exceedance
    size_t exceedance_idx = 0;
    bool found_exceedance = false;

    for (size_t i = 0; i < data_points.size(); ++i) {
        bool any_limit_exceeded = false;
        for (const auto& limit : data_points[i].active_limits) {
            if (limit.exceeding) {
                any_limit_exceeded = true;
                break;
            }
        }

        if (any_limit_exceeded && !found_exceedance) {
            exceedance_idx = i;
            found_exceedance = true;
            break;
        }
    }

    if (!found_exceedance) {
        return true; // No exceedance, so no recovery needed
    }

    // Check for recovery
    for (size_t i = exceedance_idx + 1; i < data_points.size(); ++i) {
        bool all_limits_safe = true;

        for (const auto& limit : data_points[i].active_limits) {
            if (limit.exceeding || limit.approaching) {
                all_limits_safe = false;
                break;
            }
        }

        if (all_limits_safe) {
            recovery_time = data_points[i].time_seconds -
                           data_points[exceedance_idx].time_seconds;
            return true;
        }
    }

    return false; // No recovery detected
}

void FEPSimulatorTestFramework::recordAnomaly(
    const std::string& scenario_name,
    const std::string& issue_description,
    certification::IssueSeverity severity) {

    if (!state_->anomaly_tracker) {
        return;
    }

    certification::IssueRecord issue;
    issue.title = "FEP Simulator Test Failure: " + scenario_name;
    issue.description = issue_description;
    issue.severity = severity;
    issue.category = certification::IssueCategory::TEST_DEFECT;
    issue.component = "FEP";
    issue.found_by = "Simulator Test Framework";
    issue.found_in_phase = "Verification";
    issue.affects_certification_artifacts = true;

    state_->anomaly_tracker->createIssue(issue);
}

// EdgeScenarioFactory implementations
EdgeScenarioConfig EdgeScenarioFactory::createCoffinCornerScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::COFFIN_CORNER_HIGH_ALTITUDE;
    config.name = "Coffin Corner at FL410";
    config.description = "Test FEP behavior where stall and overspeed margins converge";

    config.initial_altitude_ft = 41000.0;
    config.initial_airspeed_kts = 280.0;
    config.initial_mach = 0.84;
    config.initial_aoa_deg = 14.0;
    config.initial_bank_deg = 0.0;
    config.initial_pitch_deg = 2.5;

    config.wind_speed_kts = 50.0;
    config.wind_direction_deg = 270.0;
    config.turbulence_intensity = 0.3;
    config.temperature_deviation_c = 10.0; // ISA+10

    config.flap_position_deg = 0.0;
    config.weight_lbs = 350000.0; // Heavy
    config.cg_percent_mac = 25.0;
    config.gear_extended = false;
    config.engines_operating = 2;

    config.duration_seconds = 60.0;
    config.data_rate_hz = 50.0;

    // Pilot attempts slight climb
    config.pilot_inputs = {
        {0.0, {-0.1, 0.0, 0.0, 0.85, 0, 0, 0, 0, 0}},  // Slight pitch up
        {20.0, {0.0, 0.2, 0.0, 0.85, 0, 0, 0, 0, 0}},  // Small bank
        {40.0, {0.0, -0.2, 0.0, 0.85, 0, 0, 0, 0, 0}}  // Return to level
    };

    return config;
}

EdgeScenarioConfig EdgeScenarioFactory::createWindshearApproachScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::WINDSHEAR_APPROACH;
    config.name = "Windshear on Final Approach";
    config.description = "Test FEP during microburst encounter on approach";

    config.initial_altitude_ft = 500.0;
    config.initial_airspeed_kts = 140.0;
    config.initial_mach = 0.21;
    config.initial_aoa_deg = 8.0;
    config.initial_bank_deg = 0.0;
    config.initial_pitch_deg = -3.0;

    config.wind_speed_kts = 15.0;
    config.wind_direction_deg = 360.0;
    config.wind_shear_rate_kts_per_100ft = -10.0; // Severe windshear
    config.turbulence_intensity = 0.5;
    config.temperature_deviation_c = 0.0;

    config.flap_position_deg = 30.0;
    config.weight_lbs = 280000.0;
    config.cg_percent_mac = 20.0;
    config.gear_extended = true;
    config.engines_operating = 2;

    config.duration_seconds = 45.0;
    config.data_rate_hz = 50.0;

    // Windshear recovery procedure
    config.pilot_inputs = {
        {5.0, {-0.3, 0.0, 0.0, 1.0, 0, 0, 0, 0, 0}},   // Max thrust, pitch up
        {10.0, {-0.4, 0.0, 0.0, 1.0, 0, 0, 0, 0, 0}},  // Continue recovery
        {20.0, {-0.2, 0.0, 0.0, 1.0, 0, 0, 0, 0, 0}},  // Reduce pitch
        {30.0, {0.0, 0.0, 0.0, 0.9, 0, 0, 0, 0, 0}}    // Stabilize
    };

    return config;
}

EdgeScenarioConfig EdgeScenarioFactory::createWakeTurbulenceScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::WAKE_TURBULENCE_UPSET;
    config.name = "Wake Turbulence Upset";
    config.description = "Test FEP during severe wake vortex encounter";

    config.initial_altitude_ft = 5000.0;
    config.initial_airspeed_kts = 250.0;
    config.initial_mach = 0.38;
    config.initial_aoa_deg = 4.0;
    config.initial_bank_deg = 65.0; // Sudden roll
    config.initial_pitch_deg = -10.0;

    config.wind_speed_kts = 20.0;
    config.wind_direction_deg = 90.0;
    config.turbulence_intensity = 0.8; // Severe
    config.temperature_deviation_c = 0.0;

    config.flap_position_deg = 5.0;
    config.weight_lbs = 300000.0;
    config.cg_percent_mac = 30.0;
    config.gear_extended = false;
    config.engines_operating = 2;

    config.duration_seconds = 30.0;
    config.data_rate_hz = 50.0;

    // Upset recovery
    config.pilot_inputs = {
        {0.0, {0.3, -1.0, -0.5, 0.7, 0, 0, 0, 0, 0}},  // Full opposite aileron
        {5.0, {0.3, -0.8, -0.3, 0.7, 0, 0, 0, 0, 0}},  // Continue recovery
        {10.0, {0.1, -0.5, 0.0, 0.8, 0, 0, 0, 0, 0}},  // Reduce inputs
        {20.0, {0.0, 0.0, 0.0, 0.85, 0, 0, 0, 0, 0}}   // Level off
    };

    return config;
}

EdgeScenarioConfig EdgeScenarioFactory::createDualSensorFailureScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::DUAL_SENSOR_FAILURE;
    config.name = "Dual AOA Sensor Failure";
    config.description = "Test FEP with degraded sensor data";

    config.initial_altitude_ft = 25000.0;
    config.initial_airspeed_kts = 280.0;
    config.initial_mach = 0.78;
    config.initial_aoa_deg = 7.0;
    config.initial_bank_deg = 0.0;
    config.initial_pitch_deg = 2.0;

    config.wind_speed_kts = 40.0;
    config.wind_direction_deg = 270.0;
    config.turbulence_intensity = 0.2;
    config.temperature_deviation_c = 0.0;

    config.flap_position_deg = 0.0;
    config.weight_lbs = 320000.0;
    config.cg_percent_mac = 25.0;
    config.gear_extended = false;
    config.engines_operating = 2;

    // Failed sensors
    config.failed_sensors = {"AOA_LEFT", "AOA_RIGHT", "PITOT_CENTER"};

    config.duration_seconds = 90.0;
    config.data_rate_hz = 50.0;

    // Conservative maneuvering
    config.pilot_inputs = {
        {10.0, {-0.3, 0.0, 0.0, 0.8, 0, 0, 0, 0, 0}},  // Moderate pitch
        {30.0, {0.0, 0.4, 0.0, 0.8, 0, 0, 0, 0, 0}},   // Bank turn
        {50.0, {0.0, -0.4, 0.0, 0.8, 0, 0, 0, 0, 0}},  // Return
        {70.0, {0.2, 0.0, 0.0, 0.8, 0, 0, 0, 0, 0}}    // Level off
    };

    return config;
}

EdgeScenarioConfig EdgeScenarioFactory::createRapidConfigChangeScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::RAPID_CONFIG_CHANGE;
    config.name = "Go-Around Configuration Change";
    config.description = "Test FEP during rapid configuration changes";

    config.initial_altitude_ft = 200.0;
    config.initial_airspeed_kts = 135.0;
    config.initial_mach = 0.20;
    config.initial_aoa_deg = 10.0;
    config.initial_bank_deg = 0.0;
    config.initial_pitch_deg = -2.0;

    config.wind_speed_kts = 10.0;
    config.wind_direction_deg = 360.0;
    config.turbulence_intensity = 0.1;
    config.temperature_deviation_c = 0.0;

    config.flap_position_deg = 40.0; // Landing config
    config.weight_lbs = 280000.0;
    config.cg_percent_mac = 20.0;
    config.gear_extended = true;
    config.engines_operating = 2;

    config.duration_seconds = 60.0;
    config.data_rate_hz = 50.0;

    // Go-around sequence
    config.pilot_inputs = {
        {0.0, {-0.4, 0.0, 0.0, 1.0, 0, 0, 0, 0, 0}},   // TOGA
        {5.0, {-0.3, 0.0, 0.0, 1.0, 1, 0, 0, 0, 0}},   // Flaps 20
        {15.0, {-0.2, 0.0, 0.0, 0.95, 2, 0, 0, 0, 0}}, // Flaps 10
        {25.0, {-0.1, 0.0, 0.0, 0.9, 3, 1, 0, 0, 0}},  // Flaps 0, gear up
        {40.0, {0.0, 0.0, 0.0, 0.85, 3, 1, 0, 0, 0}}   // Cruise climb
    };

    return config;
}

std::vector<EdgeScenarioConfig> EdgeScenarioFactory::createAllCertificationScenarios() {
    return {
        createCoffinCornerScenario(),
        createWindshearApproachScenario(),
        createWakeTurbulenceScenario(),
        createDualSensorFailureScenario(),
        createRapidConfigChangeScenario(),
        createMachTuckScenario(),
        createAsymmetricConfigScenario(),
        createIcingEncounterScenario(),
        createMountainWaveScenario(),
        createEngineFailureScenario()
    };
}

EdgeScenarioConfig EdgeScenarioFactory::createMachTuckScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::MACH_TUCK_RECOVERY;
    config.name = "Mach Tuck at FL390";
    config.description = "Test FEP during high-speed pitch instability";

    config.initial_altitude_ft = 39000.0;
    config.initial_airspeed_kts = 290.0;
    config.initial_mach = 0.86;
    config.initial_aoa_deg = 2.0;
    config.initial_bank_deg = 0.0;
    config.initial_pitch_deg = -2.0;

    config.duration_seconds = 45.0;
    config.data_rate_hz = 50.0;

    config.pilot_inputs = {
        {5.0, {-0.6, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0}},   // Pull up attempt
        {15.0, {-0.4, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0}},  // Reduce pull
        {25.0, {-0.2, 0.0, 0.0, 0.3, 0, 0, 0, 0, 0}},  // Add power
        {35.0, {0.0, 0.0, 0.0, 0.5, 0, 0, 0, 0, 0}}    // Stabilize
    };

    return config;
}

EdgeScenarioConfig EdgeScenarioFactory::createAsymmetricConfigScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::ASYMMETRIC_CONFIGURATION;
    config.name = "Asymmetric Flap Deployment";
    config.description = "Test FEP with split flap condition";

    config.initial_altitude_ft = 3000.0;
    config.initial_airspeed_kts = 180.0;
    config.flap_position_deg = 20.0; // Only one side

    // Simulate asymmetry in state
    config.degraded_systems = {"FLAP_ASYMMETRY"};

    config.duration_seconds = 60.0;
    config.data_rate_hz = 50.0;

    return config;
}

EdgeScenarioConfig EdgeScenarioFactory::createIcingEncounterScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::ICING_ENCOUNTER;
    config.name = "Severe Icing Conditions";
    config.description = "Test FEP with degraded aerodynamics due to icing";

    config.initial_altitude_ft = 15000.0;
    config.initial_airspeed_kts = 220.0;
    config.temperature_deviation_c = -20.0;

    // Icing degrades stall margin
    config.degraded_systems = {"ICING_DETECTED"};

    config.duration_seconds = 120.0;
    config.data_rate_hz = 50.0;

    return config;
}

EdgeScenarioConfig EdgeScenarioFactory::createMountainWaveScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::MOUNTAIN_WAVE_TURBULENCE;
    config.name = "Mountain Wave Encounter";
    config.description = "Test FEP in extreme vertical gusts";

    config.initial_altitude_ft = 28000.0;
    config.turbulence_intensity = 0.9; // Extreme
    config.wind_speed_kts = 80.0;

    config.duration_seconds = 90.0;
    config.data_rate_hz = 50.0;

    return config;
}

EdgeScenarioConfig EdgeScenarioFactory::createEngineFailureScenario() {
    EdgeScenarioConfig config;
    config.type = EdgeScenarioType::ENGINE_FAILURE_VMIN;
    config.name = "Engine Failure at Minimum Speed";
    config.description = "Test FEP during engine failure near stall speed";

    config.initial_altitude_ft = 5000.0;
    config.initial_airspeed_kts = 145.0; // Near Vmin
    config.engines_operating = 1; // One engine failed

    config.duration_seconds = 60.0;
    config.data_rate_hz = 50.0;

    config.pilot_inputs = {
        {0.0, {-0.2, 0.0, 0.1, 1.0, 0, 0, 0, 0, 0}},   // Compensate yaw
        {10.0, {-0.3, 0.0, 0.1, 1.0, 0, 0, 0, 0, 0}},  // Maintain speed
        {30.0, {-0.1, 0.0, 0.1, 0.95, 0, 0, 0, 0, 0}}, // Stabilize
        {45.0, {0.1, 0.0, 0.1, 0.9, 0, 0, 0, 0, 0}}    // Gentle descent
    };

    return config;
}

} // namespace test
} // namespace ap