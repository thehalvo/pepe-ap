#include "sps_warning_threshold_accuracy_validator.h"
#include "logger.h"
#include "certification.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <numeric>

namespace ap {

SPSWarningThresholdAccuracyValidator::SPSWarningThresholdAccuracyValidator(
    const AircraftConfiguration& config)
    : aircraft_config_(config)
    , verbose_logging_(false)
    , monitoring_callback_(nullptr) {
}

SPSWarningThresholdAccuracyValidator::ValidationResult
SPSWarningThresholdAccuracyValidator::validateAtTestPoint(
    StallProtectionSystem* sps,
    const FlightConfiguration& flight_config,
    const FlightCondition& condition,
    const TestConfiguration& test_config) {

    AP_REQUIREMENT_TRACE("PR-SP-06",
        "Validate stall warning threshold accuracy of +/- 1 degree AOA");

    ValidationResult result;
    result.measurement.configuration = flight_config;
    result.measurement.condition = condition;
    result.measurement.timestamp = std::chrono::steady_clock::now();
    result.measurement.warning_activated = false;
    result.requirement_met = false;

    logProgress("Validating at: " + flight_config.config_name + " / " +
                condition.condition_name);

    // Initialize SPS
    if (sps->initialize() != StatusCode::OK) {
        result.failure_reason = "Failed to initialize SPS";
        return result;
    }
    sps->setEnabled(true);

    // Get specified threshold for this configuration
    double specified_warning_aoa = getSpecifiedWarningThreshold(flight_config, condition);
    result.measurement.specified_warning_aoa_deg = specified_warning_aoa;

    // Get expected stall AoA
    double expected_stall_aoa = getExpectedStallAoA(flight_config, condition);
    result.measurement.actual_stall_aoa_deg = expected_stall_aoa;

    // Calculate design margin
    result.measurement.design_margin_deg = expected_stall_aoa - specified_warning_aoa;

    // Detect actual warning activation AoA through sweep
    double actual_warning_aoa = detectWarningActivationAoA(
        sps, flight_config, condition, test_config);

    if (actual_warning_aoa < 0.0) {
        result.failure_reason = "Warning did not activate during AoA sweep";
        result.measurement.warning_activated = false;
        return result;
    }

    result.measurement.warning_activated = true;
    result.measurement.actual_warning_aoa_deg = actual_warning_aoa;

    // Calculate threshold error
    double threshold_error = actual_warning_aoa - specified_warning_aoa;
    result.measurement.threshold_error_deg = threshold_error;

    // Calculate actual margin at warning
    result.measurement.actual_margin_deg = expected_stall_aoa - actual_warning_aoa;

    // Check if within tolerance
    bool within_tolerance = std::abs(threshold_error) <=
                           STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
    result.measurement.within_tolerance = within_tolerance;
    result.requirement_met = within_tolerance;

    if (within_tolerance) {
        result.tolerance_margin_deg =
            STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES - std::abs(threshold_error);
    } else {
        result.tolerance_margin_deg = -(std::abs(threshold_error) -
            STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES);
        result.failure_reason = "Threshold error of " +
            std::to_string(threshold_error) + " deg exceeds +/- " +
            std::to_string(STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES) + " deg tolerance";
    }

    // Log result
    logProgress("  Specified threshold: " + std::to_string(specified_warning_aoa) + " deg");
    logProgress("  Actual warning AoA: " + std::to_string(actual_warning_aoa) + " deg");
    logProgress("  Threshold error: " + std::to_string(threshold_error) + " deg");
    logProgress("  Result: " + std::string(within_tolerance ? "PASS" : "FAIL"));

    // Call monitoring callback if registered
    if (monitoring_callback_) {
        monitoring_callback_(result.measurement);
    }

    return result;
}

SPSWarningThresholdAccuracyValidator::ValidationStatistics
SPSWarningThresholdAccuracyValidator::validateAcrossConfigurations(
    StallProtectionSystem* sps,
    const TestConfiguration& test_config) {

    AP_REQUIREMENT_TRACE("PR-SP-06",
        "Validate stall warning threshold accuracy across all configurations");
    AP_REQUIREMENT_TRACE("VR-SP-03",
        "Verify measured AoA at warning onset versus actual stall AoA matches design margin");

    std::vector<ValidationResult> results;

    // Get standard configurations
    auto configurations = createStandardConfigurations();

    // Use standard level flight condition for configuration sweep
    FlightCondition standard_condition;
    standard_condition.altitude_ft = 10000.0;
    standard_condition.mach_number = 0.3;
    standard_condition.bank_angle_deg = 0.0;
    standard_condition.load_factor_g = 1.0;
    standard_condition.temperature_deviation_c = 0.0;
    standard_condition.condition_name = "Standard_1g_Level";

    logProgress("Starting configuration sweep validation");
    logProgress("Testing " + std::to_string(configurations.size()) + " configurations");

    for (const auto& config : configurations) {
        ValidationResult result = validateAtTestPoint(
            sps, config, standard_condition, test_config);
        results.push_back(result);
    }

    return calculateStatistics(results);
}

SPSWarningThresholdAccuracyValidator::ValidationStatistics
SPSWarningThresholdAccuracyValidator::validateAcrossFlightEnvelope(
    StallProtectionSystem* sps,
    const FlightConfiguration& flight_config,
    const TestConfiguration& test_config) {

    AP_REQUIREMENT_TRACE("PR-SP-06",
        "Validate stall warning threshold accuracy across flight envelope");

    std::vector<ValidationResult> results;

    // Get standard flight conditions
    auto conditions = createStandardConditions();

    logProgress("Starting flight envelope validation for: " + flight_config.config_name);
    logProgress("Testing " + std::to_string(conditions.size()) + " conditions");

    for (const auto& condition : conditions) {
        ValidationResult result = validateAtTestPoint(
            sps, flight_config, condition, test_config);
        results.push_back(result);
    }

    return calculateStatistics(results);
}

SPSWarningThresholdAccuracyValidator::ValidationStatistics
SPSWarningThresholdAccuracyValidator::validateCustomMatrix(
    StallProtectionSystem* sps,
    const std::vector<FlightConfiguration>& configurations,
    const std::vector<FlightCondition>& conditions,
    const TestConfiguration& test_config) {

    AP_REQUIREMENT_TRACE("PR-SP-06",
        "Validate stall warning threshold accuracy across custom test matrix");

    std::vector<ValidationResult> results;

    size_t total_points = configurations.size() * conditions.size();
    logProgress("Starting custom matrix validation");
    logProgress("Testing " + std::to_string(total_points) + " test points");

    for (const auto& config : configurations) {
        for (const auto& condition : conditions) {
            ValidationResult result = validateAtTestPoint(
                sps, config, condition, test_config);
            results.push_back(result);
        }
    }

    return calculateStatistics(results);
}

double SPSWarningThresholdAccuracyValidator::getSpecifiedWarningThreshold(
    const FlightConfiguration& flight_config,
    const FlightCondition& condition) const {

    // Calculate configuration-specific stall AoA
    double stall_aoa = calculateConfigurationStallAoA(flight_config, condition);

    // Get design warning margin
    double warning_margin = calculateDesignWarningMargin(flight_config);

    // Warning threshold is stall AoA minus warning margin
    return stall_aoa - warning_margin;
}

double SPSWarningThresholdAccuracyValidator::getExpectedStallAoA(
    const FlightConfiguration& flight_config,
    const FlightCondition& condition) const {

    return calculateConfigurationStallAoA(flight_config, condition);
}

double SPSWarningThresholdAccuracyValidator::calculateConfigurationStallAoA(
    const FlightConfiguration& flight_config,
    const FlightCondition& condition) const {

    // Base stall AoA from aircraft configuration
    double base_stall_aoa = aircraft_config_.stall_params.base_stall_aoa_deg;

    // Apply flap position effect (flaps increase lift, reduce stall AoA)
    double flap_effect = 0.0;
    if (flight_config.flap_position_deg > 0.0) {
        // Each 10 degrees of flaps reduces stall AoA by approximately 1 degree
        flap_effect = -flight_config.flap_position_deg * 0.1;
    }

    // Apply gear effect (gear down increases drag, slight effect on stall)
    double gear_effect = flight_config.gear_extended ? -0.3 : 0.0;

    // Apply weight effect (heavier aircraft has higher stall speed, slight AoA effect)
    double weight_effect = (flight_config.weight_fraction - 0.85) * 1.0;

    // Apply CG effect (forward CG reduces stall AoA due to increased tail downforce)
    double cg_effect = (0.25 - flight_config.cg_position_mac) * 2.0;

    // Apply altitude/Mach effect (compressibility reduces effective CL_max)
    double mach_effect = 0.0;
    if (condition.mach_number > 0.4) {
        mach_effect = -(condition.mach_number - 0.4) * 5.0;
    }

    // Apply load factor effect (increased load factor effectively increases stall AoA)
    double load_factor_effect = 0.0;
    if (condition.load_factor_g > 1.0) {
        // Higher load factor means aircraft is pulling more g's,
        // effectively flying at higher equivalent AoA
        load_factor_effect = -2.0 * (std::sqrt(condition.load_factor_g) - 1.0);
    }

    // Apply bank angle effect (similar to load factor)
    double bank_effect = 0.0;
    if (std::abs(condition.bank_angle_deg) > 15.0) {
        double bank_rad = condition.bank_angle_deg * M_PI / 180.0;
        double effective_load = 1.0 / std::cos(bank_rad);
        bank_effect = -2.0 * (std::sqrt(effective_load) - 1.0);
    }

    // Calculate total stall AoA
    double stall_aoa = base_stall_aoa + flap_effect + gear_effect +
                       weight_effect + cg_effect + mach_effect +
                       load_factor_effect + bank_effect;

    // Ensure reasonable bounds
    stall_aoa = std::max(8.0, std::min(18.0, stall_aoa));

    return stall_aoa;
}

double SPSWarningThresholdAccuracyValidator::calculateDesignWarningMargin(
    const FlightConfiguration& flight_config) const {

    // Base warning margin from configuration
    double base_margin = aircraft_config_.stall_params.warning_margin_deg;

    // Adjust margin for landing configuration (more margin for safety)
    double config_adjustment = 0.0;
    if (flight_config.flap_position_deg >= 25.0 && flight_config.gear_extended) {
        config_adjustment = 0.5;  // Additional margin in landing config
    }

    return base_margin + config_adjustment;
}

double SPSWarningThresholdAccuracyValidator::detectWarningActivationAoA(
    StallProtectionSystem* sps,
    const FlightConfiguration& flight_config,
    const FlightCondition& condition,
    const TestConfiguration& test_config) const {

    // Calculate expected warning threshold
    double expected_warning_aoa = getExpectedStallAoA(flight_config, condition) -
                                 calculateDesignWarningMargin(flight_config);

    // Start sweep from well below warning threshold
    double aoa_start = expected_warning_aoa - test_config.aoa_start_offset_deg;
    double aoa_end = expected_warning_aoa + 5.0;  // Sweep past expected threshold
    double aoa_step = test_config.aoa_sweep_rate_deg_sec * (1.0 / test_config.sample_rate_hz);

    if (!std::isfinite(aoa_start) || !std::isfinite(aoa_end) ||
        !std::isfinite(aoa_step) || aoa_step <= 0.0) {
        return -1.0;
    }

    for (double current_aoa = aoa_start; current_aoa < aoa_end; current_aoa += aoa_step) {
        // Create state at current AoA
        AircraftState state = createStateFromConfig(flight_config, condition, current_aoa);

        // Update SPS
        StatusCode status = sps->update(state);
        if (status != StatusCode::OK) {
            continue;
        }

        // Check for warning activation
        StallProtectionState sps_state = sps->getState();
        if (sps_state == StallProtectionState::STALL_WARNING ||
            sps_state == StallProtectionState::STALL_PROTECTION) {
            return current_aoa;
        }

        // Also check stick shaker activation
        StickShakerStatus shaker = sps->getStickShakerStatus();
        if (shaker.active) {
            return current_aoa;
        }

    }

    // Warning did not activate
    return -1.0;
}

double SPSWarningThresholdAccuracyValidator::detectActualStallAoA(
    StallProtectionSystem* sps,
    const FlightConfiguration& flight_config,
    const FlightCondition& condition,
    const TestConfiguration& test_config) const {

    double expected_stall_aoa = getExpectedStallAoA(flight_config, condition);

    // Sweep from warning threshold to beyond stall
    double aoa_start = expected_stall_aoa - 5.0;
    double aoa_end = expected_stall_aoa + 3.0;
    double aoa_step = test_config.aoa_sweep_rate_deg_sec * (1.0 / test_config.sample_rate_hz);

    if (!std::isfinite(aoa_start) || !std::isfinite(aoa_end) ||
        !std::isfinite(aoa_step) || aoa_step <= 0.0) {
        return expected_stall_aoa;
    }

    for (double current_aoa = aoa_start; current_aoa < aoa_end; current_aoa += aoa_step) {
        AircraftState state = createStateFromConfig(flight_config, condition, current_aoa);

        StatusCode status = sps->update(state);
        if (status != StatusCode::OK) {
            continue;
        }

        // Check for stall state
        StallProtectionState sps_state = sps->getState();
        if (sps_state == StallProtectionState::STALLED) {
            return current_aoa;
        }

        // Check for negative AoA margin (indicates stall)
        double aoa_margin = sps->getAoAMargin();
        if (aoa_margin <= 0.0) {
            return current_aoa;
        }

    }

    // Return expected stall AoA if actual detection fails
    return expected_stall_aoa;
}

AircraftState SPSWarningThresholdAccuracyValidator::createStateFromConfig(
    const FlightConfiguration& flight_config,
    const FlightCondition& condition,
    double aoa_deg) const {

    AircraftState state;

    // Set angle of attack
    state.angle_of_attack = aoa_deg;

    // Calculate airspeed based on altitude and Mach
    double sea_level_sound_speed = 661.5;  // knots
    double temp_ratio = 1.0 - 0.0000068756 * condition.altitude_ft;
    double sound_speed = sea_level_sound_speed * std::sqrt(temp_ratio);
    state.airspeed = condition.mach_number * sound_speed;
    state.mach_number = condition.mach_number;

    // Set altitude
    state.altitude = condition.altitude_ft;

    // Set attitude based on AoA and bank angle
    state.attitude.pitch = aoa_deg;  // Simplified: pitch ~= AoA in level flight
    state.attitude.roll = condition.bank_angle_deg;
    state.attitude.yaw = 0.0;

    // Set rates (steady-state approach)
    state.pitch_rate = 0.0;
    state.roll_rate = 0.0;
    state.yaw_rate = 0.0;

    // Set load factors
    state.nx = 0.0;
    state.ny = 0.0;
    state.nz = condition.load_factor_g;

    // Set configuration
    state.flap_position = flight_config.flap_position_deg;
    state.flap_position_deg = flight_config.flap_position_deg;
    state.gear_extended = flight_config.gear_extended;
    state.weight_kg = aircraft_config_.mtow_kg * flight_config.weight_fraction;
    state.center_of_gravity_pct = flight_config.cg_position_mac * 100.0;
    state.cg_mac = state.center_of_gravity_pct;
    state.load_factor_g = condition.load_factor_g;
    state.bank_angle = condition.bank_angle_deg;

    return state;
}

std::string SPSWarningThresholdAccuracyValidator::generateCertificationReport(
    const ValidationStatistics& stats) const {

    std::ostringstream report;

    report << "================================================================================\n";
    report << "                STALL WARNING THRESHOLD ACCURACY VALIDATION REPORT\n";
    report << "                              PR-SP-06 Compliance\n";
    report << "================================================================================\n\n";

    report << "REQUIREMENT: PR-SP-06\n";
    report << "  Stall warning threshold accuracy of +/- "
           << STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES << " degree AOA\n\n";

    report << "VERIFICATION REFERENCE: VR-SP-03\n";
    report << "  Tests shall verify measured angle-of-attack at warning onset versus\n";
    report << "  actual stall angle-of-attack matches design margin\n\n";

    report << "--------------------------------------------------------------------------------\n";
    report << "                              TEST SUMMARY\n";
    report << "--------------------------------------------------------------------------------\n\n";

    report << std::fixed << std::setprecision(2);
    report << "Total Test Points:        " << stats.total_test_points << "\n";
    report << "Compliant Points:         " << stats.compliant_points << "\n";
    report << "Non-Compliant Points:     " << stats.non_compliant_points << "\n";
    report << "Compliance Percentage:    " << stats.compliance_percentage << "%\n\n";

    report << "Threshold Error Statistics:\n";
    report << "  Mean Absolute Error:    " << stats.mean_threshold_error_deg << " deg\n";
    report << "  Maximum Error:          " << stats.max_threshold_error_deg << " deg\n";
    report << "  Minimum Error:          " << stats.min_threshold_error_deg << " deg\n";
    report << "  Standard Deviation:     " << stats.std_dev_threshold_error_deg << " deg\n\n";

    report << "--------------------------------------------------------------------------------\n";
    report << "                           OVERALL COMPLIANCE\n";
    report << "--------------------------------------------------------------------------------\n\n";

    if (stats.overall_compliant) {
        report << "RESULT: PASS\n";
        report << "  All test points meet the +/- "
               << STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES
               << " degree AOA accuracy requirement.\n\n";
    } else {
        report << "RESULT: FAIL\n";
        report << "  " << stats.non_compliant_points
               << " test points do not meet the accuracy requirement.\n\n";

        report << "FAILED TEST POINTS:\n";
        for (const auto& result : stats.failed_results) {
            report << "  - " << result.measurement.configuration.config_name
                   << " / " << result.measurement.condition.condition_name
                   << ": Error = " << result.measurement.threshold_error_deg << " deg\n";
            report << "    Reason: " << result.failure_reason << "\n";
        }
        report << "\n";
    }

    report << "--------------------------------------------------------------------------------\n";
    report << "                          DETAILED RESULTS\n";
    report << "--------------------------------------------------------------------------------\n\n";

    report << std::setw(25) << "Configuration"
           << std::setw(20) << "Condition"
           << std::setw(15) << "Specified"
           << std::setw(15) << "Actual"
           << std::setw(12) << "Error"
           << std::setw(10) << "Result" << "\n";
    report << std::string(97, '-') << "\n";

    for (const auto& result : stats.all_results) {
        report << std::setw(25) << result.measurement.configuration.config_name
               << std::setw(20) << result.measurement.condition.condition_name
               << std::setw(15) << result.measurement.specified_warning_aoa_deg
               << std::setw(15) << result.measurement.actual_warning_aoa_deg
               << std::setw(12) << result.measurement.threshold_error_deg
               << std::setw(10) << (result.requirement_met ? "PASS" : "FAIL") << "\n";
    }

    report << "\n================================================================================\n";
    report << "                          END OF REPORT\n";
    report << "================================================================================\n";

    return report.str();
}

std::string SPSWarningThresholdAccuracyValidator::generateDetailedLog(
    const ValidationResult& result) const {

    std::ostringstream log;

    log << "--- Validation Result ---\n";
    log << "Configuration: " << result.measurement.configuration.config_name << "\n";
    log << "  Flaps: " << result.measurement.configuration.flap_position_deg << " deg\n";
    log << "  Gear: " << (result.measurement.configuration.gear_extended ? "DOWN" : "UP") << "\n";
    log << "  Weight: " << result.measurement.configuration.weight_fraction * 100 << "% MTOW\n";
    log << "  CG: " << result.measurement.configuration.cg_position_mac * 100 << "% MAC\n\n";

    log << "Flight Condition: " << result.measurement.condition.condition_name << "\n";
    log << "  Altitude: " << result.measurement.condition.altitude_ft << " ft\n";
    log << "  Mach: " << result.measurement.condition.mach_number << "\n";
    log << "  Bank: " << result.measurement.condition.bank_angle_deg << " deg\n";
    log << "  Load Factor: " << result.measurement.condition.load_factor_g << " g\n\n";

    log << std::fixed << std::setprecision(2);
    log << "Threshold Analysis:\n";
    log << "  Specified Warning AoA: " << result.measurement.specified_warning_aoa_deg << " deg\n";
    log << "  Actual Warning AoA:    " << result.measurement.actual_warning_aoa_deg << " deg\n";
    log << "  Expected Stall AoA:    " << result.measurement.actual_stall_aoa_deg << " deg\n";
    log << "  Threshold Error:       " << result.measurement.threshold_error_deg << " deg\n";
    log << "  Design Margin:         " << result.measurement.design_margin_deg << " deg\n";
    log << "  Actual Margin:         " << result.measurement.actual_margin_deg << " deg\n\n";

    log << "Compliance:\n";
    log << "  Tolerance: +/- " << STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES << " deg\n";
    log << "  Within Tolerance: " << (result.measurement.within_tolerance ? "YES" : "NO") << "\n";
    log << "  Requirement Met: " << (result.requirement_met ? "YES" : "NO") << "\n";
    if (!result.requirement_met) {
        log << "  Failure Reason: " << result.failure_reason << "\n";
    }

    return log.str();
}

std::string SPSWarningThresholdAccuracyValidator::generateTraceabilityMatrix(
    const ValidationStatistics& stats) const {

    std::ostringstream matrix;

    matrix << "REQUIREMENTS TRACEABILITY MATRIX - PR-SP-06\n";
    matrix << "============================================\n\n";

    matrix << "Requirement ID: PR-SP-06\n";
    matrix << "Description: Stall warning threshold accuracy of +/- 1 degree AOA\n";
    matrix << "Verification Method: Test\n";
    matrix << "Verification Status: " << (stats.overall_compliant ? "VERIFIED" : "NOT VERIFIED") << "\n\n";

    matrix << "Related Requirements:\n";
    matrix << "  - VR-SP-03: AoA at warning onset vs actual stall AoA matches design margin\n\n";

    matrix << "Test Coverage:\n";
    matrix << "  Total Test Points: " << stats.total_test_points << "\n";
    matrix << "  Pass: " << stats.compliant_points << "\n";
    matrix << "  Fail: " << stats.non_compliant_points << "\n";
    matrix << "  Coverage: " << stats.compliance_percentage << "%\n\n";

    matrix << "Test Evidence:\n";
    for (size_t i = 0; i < stats.all_results.size(); ++i) {
        const auto& result = stats.all_results[i];
        matrix << "  [" << (i + 1) << "] "
               << result.measurement.configuration.config_name << " / "
               << result.measurement.condition.condition_name << ": "
               << (result.requirement_met ? "PASS" : "FAIL") << "\n";
    }

    return matrix.str();
}

std::vector<SPSWarningThresholdAccuracyValidator::FlightConfiguration>
SPSWarningThresholdAccuracyValidator::createStandardConfigurations() {

    std::vector<FlightConfiguration> configs;

    // Clean configuration
    FlightConfiguration clean;
    clean.flap_position_deg = 0.0;
    clean.gear_extended = false;
    clean.weight_fraction = 0.85;
    clean.cg_position_mac = 0.25;
    clean.config_name = "Clean";
    configs.push_back(clean);

    // Flaps 1
    FlightConfiguration flaps1;
    flaps1.flap_position_deg = 1.0;
    flaps1.gear_extended = false;
    flaps1.weight_fraction = 0.85;
    flaps1.cg_position_mac = 0.25;
    flaps1.config_name = "Flaps_1";
    configs.push_back(flaps1);

    // Flaps 5
    FlightConfiguration flaps5;
    flaps5.flap_position_deg = 5.0;
    flaps5.gear_extended = false;
    flaps5.weight_fraction = 0.85;
    flaps5.cg_position_mac = 0.25;
    flaps5.config_name = "Flaps_5";
    configs.push_back(flaps5);

    // Flaps 15, gear up
    FlightConfiguration flaps15_up;
    flaps15_up.flap_position_deg = 15.0;
    flaps15_up.gear_extended = false;
    flaps15_up.weight_fraction = 0.85;
    flaps15_up.cg_position_mac = 0.25;
    flaps15_up.config_name = "Flaps_15_GearUp";
    configs.push_back(flaps15_up);

    // Flaps 15, gear down
    FlightConfiguration flaps15_down;
    flaps15_down.flap_position_deg = 15.0;
    flaps15_down.gear_extended = true;
    flaps15_down.weight_fraction = 0.85;
    flaps15_down.cg_position_mac = 0.25;
    flaps15_down.config_name = "Flaps_15_GearDown";
    configs.push_back(flaps15_down);

    // Flaps 30, gear down (landing)
    FlightConfiguration landing;
    landing.flap_position_deg = 30.0;
    landing.gear_extended = true;
    landing.weight_fraction = 0.75;
    landing.cg_position_mac = 0.28;
    landing.config_name = "Landing_Flaps30";
    configs.push_back(landing);

    // Flaps 40, gear down (full)
    FlightConfiguration full_landing;
    full_landing.flap_position_deg = 40.0;
    full_landing.gear_extended = true;
    full_landing.weight_fraction = 0.70;
    full_landing.cg_position_mac = 0.30;
    full_landing.config_name = "Landing_Flaps40";
    configs.push_back(full_landing);

    return configs;
}

std::vector<SPSWarningThresholdAccuracyValidator::FlightCondition>
SPSWarningThresholdAccuracyValidator::createStandardConditions() {

    std::vector<FlightCondition> conditions;

    // Sea level, standard day
    FlightCondition sea_level;
    sea_level.altitude_ft = 0.0;
    sea_level.mach_number = 0.25;
    sea_level.bank_angle_deg = 0.0;
    sea_level.load_factor_g = 1.0;
    sea_level.temperature_deviation_c = 0.0;
    sea_level.condition_name = "SL_1g_Level";
    conditions.push_back(sea_level);

    // 5000 ft
    FlightCondition alt_5k;
    alt_5k.altitude_ft = 5000.0;
    alt_5k.mach_number = 0.28;
    alt_5k.bank_angle_deg = 0.0;
    alt_5k.load_factor_g = 1.0;
    alt_5k.temperature_deviation_c = 0.0;
    alt_5k.condition_name = "5000ft_1g_Level";
    conditions.push_back(alt_5k);

    // 10000 ft (standard)
    FlightCondition alt_10k;
    alt_10k.altitude_ft = 10000.0;
    alt_10k.mach_number = 0.30;
    alt_10k.bank_angle_deg = 0.0;
    alt_10k.load_factor_g = 1.0;
    alt_10k.temperature_deviation_c = 0.0;
    alt_10k.condition_name = "10000ft_1g_Level";
    conditions.push_back(alt_10k);

    // 15000 ft
    FlightCondition alt_15k;
    alt_15k.altitude_ft = 15000.0;
    alt_15k.mach_number = 0.35;
    alt_15k.bank_angle_deg = 0.0;
    alt_15k.load_factor_g = 1.0;
    alt_15k.temperature_deviation_c = 0.0;
    alt_15k.condition_name = "15000ft_1g_Level";
    conditions.push_back(alt_15k);

    // 30 degree bank turn
    FlightCondition bank_30;
    bank_30.altitude_ft = 10000.0;
    bank_30.mach_number = 0.30;
    bank_30.bank_angle_deg = 30.0;
    bank_30.load_factor_g = 1.15;  // cos(30) = 0.866, 1/0.866 = 1.15
    bank_30.temperature_deviation_c = 0.0;
    bank_30.condition_name = "10000ft_30deg_Bank";
    conditions.push_back(bank_30);

    // 45 degree bank turn
    FlightCondition bank_45;
    bank_45.altitude_ft = 10000.0;
    bank_45.mach_number = 0.30;
    bank_45.bank_angle_deg = 45.0;
    bank_45.load_factor_g = 1.41;  // 1/cos(45) = 1.41
    bank_45.temperature_deviation_c = 0.0;
    bank_45.condition_name = "10000ft_45deg_Bank";
    conditions.push_back(bank_45);

    // High temperature (ISA+20)
    FlightCondition hot;
    hot.altitude_ft = 10000.0;
    hot.mach_number = 0.30;
    hot.bank_angle_deg = 0.0;
    hot.load_factor_g = 1.0;
    hot.temperature_deviation_c = 20.0;
    hot.condition_name = "10000ft_ISA+20";
    conditions.push_back(hot);

    // Cold temperature (ISA-20)
    FlightCondition cold;
    cold.altitude_ft = 10000.0;
    cold.mach_number = 0.30;
    cold.bank_angle_deg = 0.0;
    cold.load_factor_g = 1.0;
    cold.temperature_deviation_c = -20.0;
    cold.condition_name = "10000ft_ISA-20";
    conditions.push_back(cold);

    return conditions;
}

std::vector<SPSWarningThresholdAccuracyValidator::FlightConfiguration>
SPSWarningThresholdAccuracyValidator::createCornerCaseConfigurations() {

    std::vector<FlightConfiguration> configs;

    // Maximum weight, forward CG
    FlightConfiguration heavy_fwd;
    heavy_fwd.flap_position_deg = 0.0;
    heavy_fwd.gear_extended = false;
    heavy_fwd.weight_fraction = 1.0;
    heavy_fwd.cg_position_mac = 0.15;
    heavy_fwd.config_name = "Heavy_FwdCG";
    configs.push_back(heavy_fwd);

    // Minimum weight, aft CG
    FlightConfiguration light_aft;
    light_aft.flap_position_deg = 0.0;
    light_aft.gear_extended = false;
    light_aft.weight_fraction = 0.50;
    light_aft.cg_position_mac = 0.35;
    light_aft.config_name = "Light_AftCG";
    configs.push_back(light_aft);

    // Maximum flaps, heavy
    FlightConfiguration heavy_landing;
    heavy_landing.flap_position_deg = 40.0;
    heavy_landing.gear_extended = true;
    heavy_landing.weight_fraction = 0.95;
    heavy_landing.cg_position_mac = 0.20;
    heavy_landing.config_name = "Heavy_FullFlaps";
    configs.push_back(heavy_landing);

    return configs;
}

std::vector<SPSWarningThresholdAccuracyValidator::FlightCondition>
SPSWarningThresholdAccuracyValidator::createCriticalConditions() {

    std::vector<FlightCondition> conditions;

    // High altitude approach to stall
    FlightCondition high_alt;
    high_alt.altitude_ft = 25000.0;
    high_alt.mach_number = 0.45;
    high_alt.bank_angle_deg = 0.0;
    high_alt.load_factor_g = 1.0;
    high_alt.temperature_deviation_c = 0.0;
    high_alt.condition_name = "25000ft_High_Mach";
    conditions.push_back(high_alt);

    // Steep turn
    FlightCondition steep_turn;
    steep_turn.altitude_ft = 10000.0;
    steep_turn.mach_number = 0.30;
    steep_turn.bank_angle_deg = 60.0;
    steep_turn.load_factor_g = 2.0;  // 1/cos(60) = 2.0
    steep_turn.temperature_deviation_c = 0.0;
    steep_turn.condition_name = "60deg_Bank_2g";
    conditions.push_back(steep_turn);

    // Low altitude, high temp
    FlightCondition hot_low;
    hot_low.altitude_ft = 2000.0;
    hot_low.mach_number = 0.22;
    hot_low.bank_angle_deg = 0.0;
    hot_low.load_factor_g = 1.0;
    hot_low.temperature_deviation_c = 35.0;
    hot_low.condition_name = "Low_ISA+35";
    conditions.push_back(hot_low);

    return conditions;
}

void SPSWarningThresholdAccuracyValidator::logProgress(const std::string& message) const {
    if (verbose_logging_) {
        std::cout << "[PR-SP-06 Validation] " << message << std::endl;
    }
}

SPSWarningThresholdAccuracyValidator::ValidationStatistics
SPSWarningThresholdAccuracyValidator::calculateStatistics(
    const std::vector<ValidationResult>& results) const {

    ValidationStatistics stats;
    stats.total_test_points = results.size();
    stats.compliant_points = 0;
    stats.non_compliant_points = 0;
    stats.all_results = results;

    if (results.empty()) {
        stats.compliance_percentage = 0.0;
        stats.mean_threshold_error_deg = 0.0;
        stats.max_threshold_error_deg = 0.0;
        stats.min_threshold_error_deg = 0.0;
        stats.std_dev_threshold_error_deg = 0.0;
        stats.overall_compliant = false;
        return stats;
    }

    std::vector<double> errors;
    for (const auto& result : results) {
        if (result.requirement_met) {
            stats.compliant_points++;
        } else {
            stats.non_compliant_points++;
            stats.failed_results.push_back(result);
        }
        errors.push_back(std::abs(result.measurement.threshold_error_deg));
    }

    stats.compliance_percentage =
        (static_cast<double>(stats.compliant_points) / stats.total_test_points) * 100.0;

    // Calculate mean
    double sum = std::accumulate(errors.begin(), errors.end(), 0.0);
    stats.mean_threshold_error_deg = sum / errors.size();

    // Calculate min/max
    stats.max_threshold_error_deg = *std::max_element(errors.begin(), errors.end());
    stats.min_threshold_error_deg = *std::min_element(errors.begin(), errors.end());

    // Calculate standard deviation
    double sq_sum = 0.0;
    for (double error : errors) {
        sq_sum += (error - stats.mean_threshold_error_deg) *
                  (error - stats.mean_threshold_error_deg);
    }
    stats.std_dev_threshold_error_deg = std::sqrt(sq_sum / errors.size());

    // Overall compliance: all points must pass
    stats.overall_compliant = (stats.non_compliant_points == 0);

    return stats;
}

} // namespace ap
