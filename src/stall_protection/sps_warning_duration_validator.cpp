#include "sps_warning_duration_validator.h"
#include "logger.h"
#include "certification_test_framework.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <thread>

namespace ap {

SPSWarningDurationValidator::SPSWarningDurationValidator(const AircraftConfiguration& config)
    : aircraft_config_(config)
    , required_duration_sec_(3.0)
    , time_step_sec_(0.1)  // 100ms steps
    , max_simulation_time_sec_(30.0)
    , verbose_logging_(false) {
}

SPSWarningDurationValidator::WarningDurationResult
SPSWarningDurationValidator::validateScenario(
    StallProtectionSystem* sps,
    const ApproachScenario& scenario) {

    AP_REQUIREMENT_TRACE("STALL-2.2",
        "Validate 3-second warning duration under nominal conditions per Section 5.2");

    WarningDurationResult result;
    result.scenario_name = scenario.scenario_name;
    result.conditions = scenario.conditions;
    result.required_duration_sec = required_duration_sec_;
    result.warning_activated = false;
    result.meets_requirement = false;
    result.warning_duration_sec = 0.0;
    result.margin_sec = 0.0;

    // Verify nominal conditions
    if (!scenario.conditions.isNominal()) {
        result.failure_reason = "Scenario does not meet nominal conditions criteria";
        logProgress("VALIDATION FAILURE: " + result.failure_reason);
        return result;
    }

    logProgress("Starting validation scenario: " + scenario.scenario_name);
    logProgress("  Initial conditions: " +
        std::to_string(scenario.initial_airspeed_kts) + " kts, " +
        std::to_string(scenario.initial_aoa_deg) + " deg AoA");

    // Initialize SPS
    if (sps->initialize() != StatusCode::OK) {
        result.failure_reason = "Failed to initialize SPS";
        return result;
    }

    sps->setEnabled(true);

    // Run approach-to-stall simulation
    int simulation_step = 0;
    bool warning_started = false;
    bool stall_entered = false;
    double warning_start_elapsed_time = -1.0;
    double stall_entry_elapsed_time = -1.0;
    const auto simulation_epoch = std::chrono::steady_clock::now();

    while ((static_cast<double>(simulation_step) * time_step_sec_) <
               max_simulation_time_sec_ &&
           !stall_entered) {
        const double elapsed_time =
            static_cast<double>(simulation_step) * time_step_sec_;

        // Create current state
        AircraftState state = createStateFromScenario(scenario, elapsed_time);
        state.timestamp = simulation_epoch +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(elapsed_time));

        // Update SPS
        StatusCode status = sps->update(state);
        if (status != StatusCode::OK) {
            result.failure_reason = "SPS update failed at t=" +
                std::to_string(elapsed_time) + "s";
            break;
        }

        // Check for warning activation
        if (!warning_started && isWarningActive(sps)) {
            warning_started = true;
            result.warning_activated = true;
            warning_start_elapsed_time = elapsed_time;
            result.warning_start = simulation_epoch +
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(elapsed_time));
            result.warning_airspeed_kts = state.airspeed;
            result.warning_aoa_deg = state.angle_of_attack;

            logProgress("  WARNING ACTIVATED at t=" + std::to_string(elapsed_time) +
                "s, airspeed=" + std::to_string(state.airspeed) +
                " kts, AoA=" + std::to_string(state.angle_of_attack) + " deg");
        }

        // Check for stall entry
        if (isStalled(sps, state)) {
            stall_entered = true;
            stall_entry_elapsed_time = elapsed_time;
            result.stall_entry = simulation_epoch +
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(elapsed_time));
            result.stall_airspeed_kts = state.airspeed;
            result.stall_aoa_deg = state.angle_of_attack;

            logProgress("  STALL ENTERED at t=" + std::to_string(elapsed_time) +
                "s, airspeed=" + std::to_string(state.airspeed) +
                " kts, AoA=" + std::to_string(state.angle_of_attack) + " deg");
        }

        ++simulation_step;
    }

    // Calculate warning duration if both warning and stall occurred
    if (result.warning_activated && stall_entered) {
        result.warning_duration_sec = stall_entry_elapsed_time - warning_start_elapsed_time;

        result.meets_requirement = (result.warning_duration_sec >= required_duration_sec_);
        result.margin_sec = result.warning_duration_sec - required_duration_sec_;

        logProgress("  Warning duration: " + std::to_string(result.warning_duration_sec) +
            " seconds (required: " + std::to_string(required_duration_sec_) + " seconds)");
        logProgress("  Margin: " + std::to_string(result.margin_sec) + " seconds");
        logProgress("  Requirement: " + std::string(result.meets_requirement ? "PASS" : "FAIL"));

        // Certification evidence recorded
    } else {
        // Test did not complete properly
        if (!result.warning_activated) {
            result.failure_reason = "Warning never activated during approach to stall";
        } else if (!stall_entered) {
            result.failure_reason = "Stall never occurred during simulation";
        }

        logProgress("  VALIDATION INCOMPLETE: " + result.failure_reason);
    }

    return result;
}

SPSWarningDurationValidator::ValidationStatistics
SPSWarningDurationValidator::validateMultipleScenarios(StallProtectionSystem* sps) {
    auto scenarios = createStandardNominalScenarios();
    return validateCustomScenarios(sps, scenarios);
}

SPSWarningDurationValidator::ValidationStatistics
SPSWarningDurationValidator::validateCustomScenarios(
    StallProtectionSystem* sps,
    const std::vector<ApproachScenario>& scenarios) {

    std::vector<WarningDurationResult> results;

    logProgress("=== SPS Warning Duration Validation - DO-178C DAL A ===");
    logProgress("Requirement: 3-second warning prior to stall under nominal conditions");
    logProgress("Testing " + std::to_string(scenarios.size()) + " scenarios...\n");

    for (const auto& scenario : scenarios) {
        auto result = validateScenario(sps, scenario);
        results.push_back(result);

        // Brief summary for each scenario
        std::cout << "Scenario: " << result.scenario_name
                  << " - " << (result.meets_requirement ? "PASS" : "FAIL");
        if (result.warning_activated && result.warning_duration_sec > 0) {
            std::cout << " (" << std::fixed << std::setprecision(2)
                      << result.warning_duration_sec << "s)";
        }
        std::cout << std::endl;
    }

    return calculateStatistics(results);
}

std::string SPSWarningDurationValidator::generateCertificationReport(
    const ValidationStatistics& stats) const {

    std::ostringstream report;

    report << "==================================================================\n";
    report << "  SPS WARNING DURATION VALIDATION REPORT - DO-178C DAL A\n";
    report << "==================================================================\n\n";

    report << "REQUIREMENT (Section 5.2):\n";
    report << "  The system shall maintain at least a 3-second warning prior to\n";
    report << "  entering a fully stalled condition, under nominal flight conditions.\n\n";

    report << "VALIDATION SUMMARY:\n";
    report << "  Total Scenarios Tested: " << stats.total_scenarios << "\n";
    report << "  Passed: " << stats.passed_scenarios << "\n";
    report << "  Failed: " << stats.failed_scenarios << "\n";
    report << "  Pass Rate: " << std::fixed << std::setprecision(1)
           << stats.pass_percentage << "%\n\n";

    report << "WARNING DURATION STATISTICS:\n";
    report << "  Average Duration: " << std::setprecision(3)
           << stats.average_duration_sec << " seconds\n";
    report << "  Minimum Duration: " << stats.min_duration_sec << " seconds\n";
    report << "  Maximum Duration: " << stats.max_duration_sec << " seconds\n";
    report << "  Average Margin: " << stats.average_margin_sec << " seconds\n\n";

    report << "CERTIFICATION STATUS: ";
    if (stats.passed_scenarios == stats.total_scenarios && stats.total_scenarios > 0) {
        report << "PASS - All scenarios meet the 3-second requirement\n";
    } else {
        report << "FAIL - Not all scenarios meet the requirement\n";
    }
    report << "\n";

    report << "DETAILED RESULTS:\n";
    report << std::string(66, '-') << "\n";
    report << std::left << std::setw(30) << "Scenario"
           << std::setw(12) << "Duration(s)"
           << std::setw(12) << "Margin(s)"
           << std::setw(12) << "Status"
           << "\n";
    report << std::string(66, '-') << "\n";

    for (const auto& result : stats.all_results) {
        report << std::left << std::setw(30) << result.scenario_name.substr(0, 29);

        if (result.warning_activated && result.warning_duration_sec > 0) {
            report << std::setw(12) << std::fixed << std::setprecision(3)
                   << result.warning_duration_sec;
            report << std::setw(12) << result.margin_sec;
            report << std::setw(12) << (result.meets_requirement ? "PASS" : "FAIL");
        } else {
            report << std::setw(12) << "N/A"
                   << std::setw(12) << "N/A"
                   << std::setw(12) << "ERROR";
        }
        report << "\n";

        if (!result.failure_reason.empty()) {
            report << "  Error: " << result.failure_reason << "\n";
        }
    }

    report << std::string(66, '-') << "\n\n";

    // Recommendations
    report << "RECOMMENDATIONS:\n";
    if (stats.passed_scenarios < stats.total_scenarios) {
        report << "  - CRITICAL: Address failed scenarios before certification\n";
    }
    if (stats.average_margin_sec < 0.5) {
        report << "  - WARNING: Low safety margin, consider increasing warning threshold\n";
    }
    if (stats.min_duration_sec < 3.5) {
        report << "  - WARNING: Minimum duration close to requirement, verify robustness\n";
    }
    if (stats.passed_scenarios == stats.total_scenarios) {
        report << "  - All scenarios passed validation\n";
        report << "  - System meets DO-178C DAL A certification criteria for warning duration\n";
    }

    report << "\n==================================================================\n";

    return report.str();
}

std::string SPSWarningDurationValidator::generateTestLog(
    const WarningDurationResult& result) const {

    std::ostringstream log;

    log << "Scenario: " << result.scenario_name << "\n";
    log << "Conditions:\n";
    log << "  Altitude: " << result.conditions.altitude_ft << " ft\n";
    log << "  Temperature: " << result.conditions.temperature_c << " C\n";
    log << "  Turbulence: " << result.conditions.turbulence_level << "\n";
    log << "  Ice: " << result.conditions.ice_contamination << "\n";
    log << "  Nominal: " << (result.conditions.isNominal() ? "YES" : "NO") << "\n\n";

    if (result.warning_activated) {
        log << "Warning Activation:\n";
        log << "  Airspeed: " << std::fixed << std::setprecision(1)
            << result.warning_airspeed_kts << " kts\n";
        log << "  AoA: " << result.warning_aoa_deg << " deg\n\n";
    }

    if (result.warning_duration_sec > 0) {
        log << "Stall Entry:\n";
        log << "  Airspeed: " << result.stall_airspeed_kts << " kts\n";
        log << "  AoA: " << result.stall_aoa_deg << " deg\n\n";

        log << "Warning Duration: " << std::setprecision(3)
            << result.warning_duration_sec << " seconds\n";
        log << "Required Duration: " << result.required_duration_sec << " seconds\n";
        log << "Margin: " << result.margin_sec << " seconds\n";
        log << "Result: " << (result.meets_requirement ? "PASS" : "FAIL") << "\n";
    }

    if (!result.failure_reason.empty()) {
        log << "Failure Reason: " << result.failure_reason << "\n";
    }

    return log.str();
}

std::vector<SPSWarningDurationValidator::ApproachScenario>
SPSWarningDurationValidator::createStandardNominalScenarios() {
    std::vector<ApproachScenario> scenarios;

    // Scenario 1: Slow deceleration approach
    ApproachScenario slow_approach;
    slow_approach.scenario_name = "Slow Deceleration";
    slow_approach.initial_airspeed_kts = 150.0;
    slow_approach.deceleration_rate_kts_sec = 1.5;
    slow_approach.initial_aoa_deg = 4.0;
    slow_approach.aoa_rate_deg_sec = 0.8;
    slow_approach.conditions.altitude_ft = 10000.0;
    scenarios.push_back(slow_approach);

    // Scenario 2: Moderate deceleration approach
    ApproachScenario moderate_approach;
    moderate_approach.scenario_name = "Moderate Deceleration";
    moderate_approach.initial_airspeed_kts = 160.0;
    moderate_approach.deceleration_rate_kts_sec = 2.5;
    moderate_approach.initial_aoa_deg = 3.0;
    moderate_approach.aoa_rate_deg_sec = 1.2;
    moderate_approach.conditions.altitude_ft = 8000.0;
    scenarios.push_back(moderate_approach);

    // Scenario 3: Fast deceleration approach
    ApproachScenario fast_approach;
    fast_approach.scenario_name = "Fast Deceleration";
    fast_approach.initial_airspeed_kts = 170.0;
    fast_approach.deceleration_rate_kts_sec = 3.5;
    fast_approach.initial_aoa_deg = 2.0;
    fast_approach.aoa_rate_deg_sec = 1.8;
    fast_approach.conditions.altitude_ft = 5000.0;
    scenarios.push_back(fast_approach);

    // Scenario 4: Low altitude approach
    ApproachScenario low_altitude;
    low_altitude.scenario_name = "Low Altitude";
    low_altitude.initial_airspeed_kts = 140.0;
    low_altitude.deceleration_rate_kts_sec = 2.0;
    low_altitude.initial_aoa_deg = 5.0;
    low_altitude.aoa_rate_deg_sec = 1.0;
    low_altitude.conditions.altitude_ft = 2000.0;
    scenarios.push_back(low_altitude);

    // Scenario 5: High altitude approach
    ApproachScenario high_altitude;
    high_altitude.scenario_name = "High Altitude";
    high_altitude.initial_airspeed_kts = 180.0;
    high_altitude.deceleration_rate_kts_sec = 2.0;
    high_altitude.initial_aoa_deg = 3.0;
    high_altitude.aoa_rate_deg_sec = 1.0;
    high_altitude.conditions.altitude_ft = 20000.0;
    high_altitude.conditions.temperature_c = -10.0;
    scenarios.push_back(high_altitude);

    // Scenario 6: Cruise altitude nominal
    ApproachScenario cruise_nominal;
    cruise_nominal.scenario_name = "Cruise Altitude Nominal";
    cruise_nominal.initial_airspeed_kts = 200.0;
    cruise_nominal.deceleration_rate_kts_sec = 2.0;
    cruise_nominal.initial_aoa_deg = 2.5;
    cruise_nominal.aoa_rate_deg_sec = 1.0;
    cruise_nominal.conditions.altitude_ft = 35000.0;
    cruise_nominal.conditions.temperature_c = -40.0;
    scenarios.push_back(cruise_nominal);

    return scenarios;
}

std::vector<SPSWarningDurationValidator::ApproachScenario>
SPSWarningDurationValidator::createAltitudeSweepScenarios(
    const std::vector<double>& altitudes) {

    std::vector<ApproachScenario> scenarios;

    for (double altitude : altitudes) {
        ApproachScenario scenario;
        scenario.scenario_name = "Altitude " + std::to_string(static_cast<int>(altitude)) + " ft";
        scenario.initial_airspeed_kts = 150.0;
        scenario.deceleration_rate_kts_sec = 2.0;
        scenario.initial_aoa_deg = 4.0;
        scenario.aoa_rate_deg_sec = 1.0;
        scenario.conditions.altitude_ft = altitude;

        // Adjust temperature based on altitude (standard atmosphere)
        scenario.conditions.temperature_c = 15.0 - (altitude * 0.002);

        scenarios.push_back(scenario);
    }

    return scenarios;
}

std::vector<SPSWarningDurationValidator::ApproachScenario>
SPSWarningDurationValidator::createConfigurationSweepScenarios() {

    std::vector<ApproachScenario> scenarios;

    // Clean configuration
    ApproachScenario clean;
    clean.scenario_name = "Clean Configuration";
    clean.initial_airspeed_kts = 180.0;
    clean.deceleration_rate_kts_sec = 2.5;
    clean.initial_aoa_deg = 3.0;
    clean.aoa_rate_deg_sec = 1.2;
    scenarios.push_back(clean);

    // Approach configuration (flaps extended)
    ApproachScenario approach_config;
    approach_config.scenario_name = "Approach Configuration";
    approach_config.initial_airspeed_kts = 130.0;
    approach_config.deceleration_rate_kts_sec = 1.5;
    approach_config.initial_aoa_deg = 6.0;
    approach_config.aoa_rate_deg_sec = 0.8;
    scenarios.push_back(approach_config);

    // Landing configuration (full flaps and gear)
    ApproachScenario landing_config;
    landing_config.scenario_name = "Landing Configuration";
    landing_config.initial_airspeed_kts = 110.0;
    landing_config.deceleration_rate_kts_sec = 1.2;
    landing_config.initial_aoa_deg = 7.0;
    landing_config.aoa_rate_deg_sec = 0.7;
    scenarios.push_back(landing_config);

    return scenarios;
}

AircraftState SPSWarningDurationValidator::createStateFromScenario(
    const ApproachScenario& scenario,
    double elapsed_time) const {

    AircraftState state;

    // Calculate current airspeed (decelerating)
    state.airspeed = scenario.initial_airspeed_kts -
        (scenario.deceleration_rate_kts_sec * elapsed_time);
    state.airspeed = std::max(state.airspeed, 50.0);  // Minimum airspeed

    // Calculate current AoA (increasing)
    state.angle_of_attack = scenario.initial_aoa_deg +
        (scenario.aoa_rate_deg_sec * elapsed_time);
    state.angle_of_attack = std::min(state.angle_of_attack, 25.0);  // Maximum AoA

    // Set environmental conditions
    state.altitude = scenario.conditions.altitude_ft;
    state.temperature_c = scenario.conditions.temperature_c;

    // Calculate pitch angle (approximate relationship to AoA)
    state.attitude.pitch = state.angle_of_attack + 2.0;

    // Other state parameters
    state.attitude.roll = 0.0;
    state.attitude.yaw = 0.0;
    state.vertical_speed = -100.0;  // Slight descent
    state.ground_speed = state.airspeed;
    state.heading = 0.0;
    state.track = 0.0;

    // Rates (small values for nominal conditions)
    state.pitch_rate = scenario.aoa_rate_deg_sec * 0.5;
    state.roll_rate = 0.0;
    state.yaw_rate = 0.0;

    // Accelerations (near zero for nominal)
    state.nx = 0.0;
    state.ny = 0.0;
    state.nz = 1.0;  // 1g vertical
    state.vertical_acceleration = 1.0;

    // Position
    state.position.latitude = 0.0;
    state.position.longitude = 0.0;

    // Configuration
    state.flap_position_deg = 0.0;
    state.gear_extended = false;

    return state;
}

bool SPSWarningDurationValidator::isStalled(
    StallProtectionSystem* sps,
    const AircraftState& state) const {

    auto sps_state = sps->getState();
    return (sps_state == StallProtectionState::STALLED);
}

bool SPSWarningDurationValidator::isWarningActive(StallProtectionSystem* sps) const {
    auto sps_state = sps->getState();
    return (sps_state == StallProtectionState::STALL_WARNING ||
            sps_state == StallProtectionState::APPROACHING_STALL);
}

void SPSWarningDurationValidator::logProgress(const std::string& message) const {
    if (verbose_logging_) {
        std::cout << message << std::endl;
    }
}

SPSWarningDurationValidator::ValidationStatistics
SPSWarningDurationValidator::calculateStatistics(
    const std::vector<WarningDurationResult>& results) const {

    ValidationStatistics stats;
    stats.all_results = results;
    stats.total_scenarios = results.size();
    stats.passed_scenarios = 0;
    stats.failed_scenarios = 0;
    stats.average_duration_sec = 0.0;
    stats.min_duration_sec = std::numeric_limits<double>::max();
    stats.max_duration_sec = 0.0;
    stats.average_margin_sec = 0.0;

    if (results.empty()) {
        stats.pass_percentage = 0.0;
        return stats;
    }

    double total_duration = 0.0;
    double total_margin = 0.0;
    size_t valid_results = 0;

    for (const auto& result : results) {
        if (result.meets_requirement) {
            stats.passed_scenarios++;
        } else {
            stats.failed_scenarios++;
        }

        if (result.warning_activated && result.warning_duration_sec > 0) {
            total_duration += result.warning_duration_sec;
            total_margin += result.margin_sec;
            valid_results++;

            stats.min_duration_sec = std::min(stats.min_duration_sec,
                                             result.warning_duration_sec);
            stats.max_duration_sec = std::max(stats.max_duration_sec,
                                             result.warning_duration_sec);
        }
    }

    if (valid_results > 0) {
        stats.average_duration_sec = total_duration / valid_results;
        stats.average_margin_sec = total_margin / valid_results;
    }

    stats.pass_percentage = (static_cast<double>(stats.passed_scenarios) /
                             static_cast<double>(stats.total_scenarios)) * 100.0;

    return stats;
}

} // namespace ap
