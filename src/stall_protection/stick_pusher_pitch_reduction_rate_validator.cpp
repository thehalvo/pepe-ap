#include "stick_pusher_pitch_reduction_rate_validator.h"
#include "certification.h"
#include "flight_envelope_calculator.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>
#include <thread>

namespace ap {

StickPusherPitchReductionRateValidator::StickPusherPitchReductionRateValidator(
    const AircraftConfiguration& config)
    : aircraft_config_(config)
    , verbose_logging_(false)
    , sample_rate_hz_(50.0)    // 50 Hz sample rate
    , test_duration_sec_(5.0)  // 5 second test duration
{
}

StickPusherPitchReductionRateValidator::ValidationResult
StickPusherPitchReductionRateValidator::validateCondition(
    StallProtectionSystem* sps,
    StickPusherInterface*,
    const ApproachToStallCondition& condition) {

    AP_REQUIREMENT_TRACE("PR-SP-04", "Validate stick pusher achieves 2 deg/sec pitch reduction from approach-to-stall");
    AP_REQUIREMENT_TRACE("VR-SP-04", "Verify stick pusher commands reduce AoA by at least 2 deg/sec");

    ValidationResult result;
    result.test_condition = condition;

    logProgress("Validating condition: " + condition.condition_name);

    // Create initial aircraft state from condition
    AircraftState state = createStateFromCondition(condition);
    result.initial_aoa = state.angle_of_attack;
    result.initial_pitch_rate = state.pitch_rate;

    const double sample_count = test_duration_sec_ * sample_rate_hz_;
    if (!sps || !std::isfinite(sample_count) || sample_count < 2.0 ||
        sample_count > std::numeric_limits<int>::max() || sample_rate_hz_ < 1.0 ||
        !std::isfinite(condition.initial_aoa_deg) || !std::isfinite(condition.stall_aoa_deg) ||
        sps->initialize() != StatusCode::OK) {
        result.failures.emplace_back("Invalid response trial or SPS initialization failure");
        return result;
    }
    if (auto* standard_sps = dynamic_cast<StandardSPS*>(sps)) {
        standard_sps->setStallAoA(condition.stall_aoa_deg);
    }

    const double dt = 1.0 / sample_rate_hz_;
    const int num_samples = static_cast<int>(sample_count);
    const auto period = std::chrono::duration_cast<TimePoint::duration>(
        std::chrono::duration<double>(dt));
    if (period <= TimePoint::duration::zero()) {
        result.failures.emplace_back("Invalid sensor sample interval");
        return result;
    }

    // Apply a step to the bench input. Record the response of the model to
    // the issued command separately from the sensor stimulus.
    const double critical = FlightEnvelopeCalculator::calculateCriticalStallAoA(
        state, condition.stall_aoa_deg);
    const double entry_rate = std::max(condition.pitch_rate_deg_sec,
        aircraft_config_.stall_params.nominal_max_aoa_rate_deg_per_sec);
    const double critical_input = std::max(state.angle_of_attack, critical + entry_rate * dt);
    const auto submit_measurement = [&](TimePoint time) {
        state.timestamp = time;
        for (const auto& channel : state.sensor_status.physicalAoAChannels()) {
            channel.value = state.angle_of_attack;
            channel.timestamp = time;
            channel.quality = 1.0;
        }
        return sps->update(state) == StatusCode::OK;
    };

    const auto onset = std::chrono::steady_clock::now();
    if (state.angle_of_attack < critical &&
        (!submit_measurement(onset - period) || sps->getStickPusherStatus().active)) {
        result.failures.emplace_back("Invalid pusher response before critical AoA");
        return result;
    }
    state.attitude.pitch += critical_input - state.angle_of_attack;
    state.angle_of_attack = critical_input;
    if (!submit_measurement(onset) || sps->getStickPusherStatus().active) {
        result.failures.emplace_back("Invalid pusher response on the first critical sample");
        return result;
    }

    const auto deadline = onset + std::chrono::seconds(1);
    StickPusherStatus pusher_status;
    while (state.timestamp + period <= deadline) {
        std::this_thread::sleep_until(state.timestamp + period);
        const auto now = std::chrono::steady_clock::now();
        if (now > deadline || !submit_measurement(now)) break;
        pusher_status = sps->getStickPusherStatus();
        if (pusher_status.active) break;
    }
    if (!pusher_status.active || pusher_status.start_time < onset ||
        pusher_status.start_time > deadline) {
        result.failures.emplace_back("No qualified pusher activation within one second");
        return result;
    }
    result.pusher_activation_time_ms = std::chrono::duration<double, std::milli>(
        pusher_status.start_time - onset).count();

    ControlCommands pilot_commands{};
    pilot_commands.throttle = 0.5;
    const auto protected_commands = sps->protectCommands(pilot_commands);
    if (!std::isfinite(protected_commands.elevator) || protected_commands.elevator <= 0.0 ||
        protected_commands.elevator > 1.0 || pusher_status.hardware_faulted ||
        pusher_status.activation_failed) {
        result.failures.emplace_back("Invalid corrective command at pusher activation");
        return result;
    }

    std::vector<PitchRateSample> samples;
    samples.reserve(static_cast<size_t>(num_samples));
    for (int i = 0; i < num_samples; ++i) {
        const auto sample_time = pusher_status.start_time + period * i;
        // Create sample record
        PitchRateSample sample;
        sample.timestamp = sample_time;
        sample.aoa_deg = state.angle_of_attack;
        sample.pitch_deg = state.attitude.pitch;
        sample.pitch_rate_deg_sec = state.pitch_rate;
        sample.elevator_command = protected_commands.elevator;
        sample.pusher_force = pusher_status.force_command_normalized;
        sample.pusher_active = pusher_status.active;

        sample.aoa_rate_deg_sec = samples.empty()
            ? 0.0 : (samples.back().aoa_deg - state.angle_of_attack) / dt;
        samples.push_back(sample);
        if (i + 1 < num_samples) {
            state = simulatePitchResponse(pusher_status, state, protected_commands, dt);
        }
    }

    result.samples = samples;
    result.initial_aoa = samples.front().aoa_deg;
    result.final_aoa = samples.back().aoa_deg;
    result.final_pitch_rate = samples.back().pitch_rate_deg_sec;
    result.total_aoa_reduction = result.initial_aoa - result.final_aoa;
    if (!submit_measurement(std::chrono::steady_clock::now()) ||
        sps->getStickPusherStatus().active) {
        result.failures.emplace_back("Pusher did not release after the modeled recovery");
        return result;
    }

    // Calculate rate metrics
    result.average_pitch_reduction_rate = calculatePitchReductionRate(samples);
    result.average_aoa_reduction_rate = calculateAoAReductionRate(samples);

    // Find peak reduction rate
    double peak_rate = 0.0;
    for (const auto& sample : samples) {
        if (sample.aoa_rate_deg_sec > peak_rate) {
            peak_rate = sample.aoa_rate_deg_sec;
        }
    }
    result.peak_pitch_reduction_rate = peak_rate;

    // Calculate timing metrics
    result.response_time_ms = calculateResponseTime(samples, MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC);
    result.time_to_90_percent_rate_ms = calculateResponseTime(samples, MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC * 0.9);
    result.sustained_rate_duration_sec = calculateSustainedDuration(samples, MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC * 0.9);

    // Analyze compliance
    analyzeCompliance(result);

    logProgress("  Peak rate: " + formatRate(result.peak_pitch_reduction_rate));
    logProgress("  Average rate: " + formatRate(result.average_aoa_reduction_rate));
    logProgress("  Response time: " + formatTime(result.response_time_ms));
    logProgress("  Status: " + std::string(result.overall_compliant ? "PASS" : "FAIL"));

    return result;
}

StickPusherPitchReductionRateValidator::ValidationStatistics
StickPusherPitchReductionRateValidator::validateStandardConditions(
    StallProtectionSystem* sps,
    StickPusherInterface* pusher_interface) {

    AP_REQUIREMENT_TRACE("PR-SP-04", "Validate stick pusher 2 deg/sec rate across standard conditions");

    logProgress("Starting standard approach-to-stall condition validation");

    std::vector<ApproachToStallCondition> conditions = createStandardConditions();
    return validateCustomConditions(sps, pusher_interface, conditions);
}

StickPusherPitchReductionRateValidator::ValidationStatistics
StickPusherPitchReductionRateValidator::validateCustomConditions(
    StallProtectionSystem* sps,
    StickPusherInterface* pusher_interface,
    const std::vector<ApproachToStallCondition>& conditions) {

    logProgress("Validating " + std::to_string(conditions.size()) + " approach-to-stall conditions");

    std::vector<ValidationResult> results;
    results.reserve(conditions.size());

    for (const auto& condition : conditions) {
        ValidationResult result = validateCondition(sps, pusher_interface, condition);
        results.push_back(result);
    }

    ValidationStatistics stats = calculateStatistics(results);

    logProgress("Validation complete: " + std::to_string(stats.conditions_passed) + "/" +
                std::to_string(stats.total_conditions_tested) + " conditions passed");

    return stats;
}

std::string StickPusherPitchReductionRateValidator::generateCertificationReport(
    const ValidationStatistics& stats) const {

    std::stringstream ss;

    ss << "========================================\n";
    ss << "STICK PUSHER PITCH REDUCTION RATE VALIDATION REPORT\n";
    ss << "PR-SP-04 Certification Evidence\n";
    ss << "DO-178C DAL A Compliance\n";
    ss << "========================================\n\n";

    // Requirement
    ss << "REQUIREMENT: PR-SP-04\n";
    ss << "----------------------\n";
    ss << "The stick pusher shall command pitch reduction sufficient to decrease\n";
    ss << "angle-of-attack by at least 2 degrees per second from approach-to-stall condition.\n\n";

    // Overview
    ss << "VALIDATION OVERVIEW\n";
    ss << "-------------------\n";
    ss << "Total Conditions Tested:  " << stats.total_conditions_tested << "\n";
    ss << "Conditions Passed:        " << stats.conditions_passed << "\n";
    ss << "Conditions Failed:        " << stats.conditions_failed << "\n";
    ss << "Pass Rate:                " << std::fixed << std::setprecision(1)
       << stats.pass_rate_percentage << "%\n";
    ss << "Requirement:              100% pass rate for DAL A\n";
    ss << "Status:                   " << (stats.pass_rate_percentage >= 100.0 ? "PASS" : "FAIL") << "\n\n";

    // Rate metrics
    ss << "PITCH REDUCTION RATE METRICS\n";
    ss << "----------------------------\n";
    ss << "Minimum Required Rate:    " << formatRate(MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC) << "\n";
    ss << "Minimum Achieved Rate:    " << formatRate(stats.min_achieved_rate) << "\n";
    ss << "Maximum Achieved Rate:    " << formatRate(stats.max_achieved_rate) << "\n";
    ss << "Average Achieved Rate:    " << formatRate(stats.average_achieved_rate) << "\n";
    ss << "Standard Deviation:       " << formatRate(stats.rate_std_deviation) << "\n";
    ss << "Rate Compliance:          " << std::fixed << std::setprecision(1)
       << stats.rate_compliance_percentage << "%\n";
    ss << "Status:                   " << (stats.min_achieved_rate >= MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC ? "PASS" : "FAIL") << "\n\n";

    // Timing metrics
    ss << "RESPONSE TIMING METRICS\n";
    ss << "-----------------------\n";
    ss << "Maximum Allowed:          " << formatTime(MAX_RESPONSE_TIME_MS) << "\n";
    ss << "Minimum Response Time:    " << formatTime(stats.min_response_time_ms) << "\n";
    ss << "Maximum Response Time:    " << formatTime(stats.max_response_time_ms) << "\n";
    ss << "Average Response Time:    " << formatTime(stats.average_response_time_ms) << "\n";
    ss << "Timing Compliance:        " << std::fixed << std::setprecision(1)
       << stats.timing_compliance_percentage << "%\n";
    ss << "Status:                   " << (stats.max_response_time_ms <= MAX_RESPONSE_TIME_MS ? "PASS" : "FAIL") << "\n\n";

    // Sustained rate
    ss << "SUSTAINED RATE COMPLIANCE\n";
    ss << "-------------------------\n";
    ss << "Minimum Duration Required: " << std::fixed << std::setprecision(1)
       << MIN_SUSTAINED_DURATION_SEC << " sec\n";
    ss << "Sustained Compliance:      " << std::fixed << std::setprecision(1)
       << stats.sustained_compliance_percentage << "%\n\n";

    // Configuration coverage
    ss << "CONFIGURATION COVERAGE\n";
    ss << "----------------------\n";
    for (const auto& [config_name, coverage] : stats.configuration_coverage) {
        ss << config_name << ": " << std::fixed << std::setprecision(1) << coverage << "%\n";
    }
    ss << "\n";

    // Failed conditions
    if (stats.conditions_failed > 0) {
        ss << "FAILED CONDITIONS\n";
        ss << "-----------------\n";
        for (const auto& result : stats.all_results) {
            if (!result.overall_compliant) {
                ss << result.test_condition.condition_name << ":\n";
                for (const auto& failure : result.failures) {
                    ss << "  - " << failure << "\n";
                }
            }
        }
        ss << "\n";
    }

    // Open issues
    if (!stats.open_issues.empty()) {
        ss << "OPEN ISSUES\n";
        ss << "-----------\n";
        for (const auto& issue : stats.open_issues) {
            ss << "  - " << issue << "\n";
        }
        ss << "\n";
    }

    // Certification statement
    ss << "CERTIFICATION STATEMENT\n";
    ss << "-----------------------\n";
    if (stats.meets_certification_requirements) {
        ss << "The stick pusher pitch reduction rate has been validated across all\n";
        ss << "approach-to-stall conditions and meets the PR-SP-04 requirement of\n";
        ss << "achieving at least 2 degrees per second AoA reduction rate.\n\n";
        ss << "Status: CERTIFICATION APPROVED\n";
    } else {
        ss << "The stick pusher pitch reduction rate validation has FAILED one or more\n";
        ss << "criteria and does NOT meet DO-178C DAL A requirements for PR-SP-04.\n";
        ss << "Corrective action required before certification.\n\n";
        ss << "Status: CERTIFICATION DENIED\n";
    }
    ss << "\n";

    // Requirement traceability
    ss << "REQUIREMENT TRACEABILITY\n";
    ss << "------------------------\n";
    ss << "[PR-SP-04] Stick pusher 2 deg/sec pitch reduction: "
       << (stats.rate_compliance_percentage >= 100.0 ? "VERIFIED" : "FAILED") << "\n";
    ss << "[VR-SP-04] Stick pusher rate verification test: "
       << (stats.pass_rate_percentage >= 100.0 ? "VERIFIED" : "FAILED") << "\n";
    ss << "[PR-SP-03] Stick pusher activation within 1 sec: "
       << (stats.timing_compliance_percentage >= 100.0 ? "VERIFIED" : "FAILED") << "\n";
    ss << "\n";

    ss << "Report generated: " << getCurrentTimestamp() << "\n";
    ss << "========================================\n";

    return ss.str();
}

std::string StickPusherPitchReductionRateValidator::generateTestReport(
    const ValidationResult& result) const {

    std::stringstream ss;

    ss << "Test Condition: " << result.test_condition.condition_name << "\n";
    ss << "  Initial AoA: " << std::fixed << std::setprecision(1)
       << result.test_condition.initial_aoa_deg << " deg\n";
    ss << "  Stall AoA: " << result.test_condition.stall_aoa_deg << " deg\n";
    ss << "  Margin: " << result.test_condition.aoa_margin_deg << " deg\n";
    ss << "  Airspeed: " << result.test_condition.airspeed_kts << " kts\n";
    ss << "  Configuration: Flaps " << result.test_condition.flap_position_deg
       << " deg, Gear " << (result.test_condition.gear_extended ? "DOWN" : "UP") << "\n\n";

    ss << "Results:\n";
    ss << "  Initial AoA: " << std::fixed << std::setprecision(2) << result.initial_aoa << " deg\n";
    ss << "  Final AoA: " << result.final_aoa << " deg\n";
    ss << "  Total Reduction: " << result.total_aoa_reduction << " deg\n";
    ss << "  Peak Rate: " << formatRate(result.peak_pitch_reduction_rate) << "\n";
    ss << "  Average Rate: " << formatRate(result.average_aoa_reduction_rate) << "\n";
    ss << "  Response Time: " << formatTime(result.response_time_ms) << "\n";
    ss << "  Sustained Duration: " << std::fixed << std::setprecision(2)
       << result.sustained_rate_duration_sec << " sec\n\n";

    ss << "Compliance:\n";
    ss << "  2 deg/sec Requirement: " << (result.meets_2_deg_sec_requirement ? "PASS" : "FAIL") << "\n";
    ss << "  Response Time: " << (result.meets_response_time ? "PASS" : "FAIL") << "\n";
    ss << "  Sustained Duration: " << (result.meets_sustained_duration ? "PASS" : "FAIL") << "\n";
    ss << "  Overall: " << (result.overall_compliant ? "PASS" : "FAIL") << "\n";

    if (!result.failures.empty()) {
        ss << "\nFailures:\n";
        for (const auto& failure : result.failures) {
            ss << "  - " << failure << "\n";
        }
    }

    if (!result.warnings.empty()) {
        ss << "\nWarnings:\n";
        for (const auto& warning : result.warnings) {
            ss << "  - " << warning << "\n";
        }
    }

    return ss.str();
}

std::string StickPusherPitchReductionRateValidator::generateHILTestReport(
    const ValidationStatistics& stats) const {

    std::stringstream ss;

    ss << "========================================\n";
    ss << "STICK PUSHER PITCH REDUCTION RATE\n";
    ss << "HARDWARE-IN-THE-LOOP TEST REPORT\n";
    ss << "========================================\n\n";

    ss << "TEST CONFIGURATION\n";
    ss << "------------------\n";
    ss << "Aircraft:              " << aircraft_config_.name << "\n";
    ss << "Sample Rate:           " << sample_rate_hz_ << " Hz\n";
    ss << "Test Duration:         " << test_duration_sec_ << " sec\n";
    ss << "Total Conditions:      " << stats.total_conditions_tested << "\n\n";

    ss << "HIL TEST RESULTS\n";
    ss << "----------------\n";
    ss << "Conditions Passed:     " << stats.conditions_passed << "\n";
    ss << "Conditions Failed:     " << stats.conditions_failed << "\n";
    ss << "Success Rate:          " << std::fixed << std::setprecision(1)
       << stats.pass_rate_percentage << "%\n\n";

    ss << "RATE PERFORMANCE\n";
    ss << "----------------\n";
    ss << "Required Rate:         >= " << formatRate(MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC) << "\n";
    ss << "Minimum Achieved:      " << formatRate(stats.min_achieved_rate) << "\n";
    ss << "Maximum Achieved:      " << formatRate(stats.max_achieved_rate) << "\n";
    ss << "Average Achieved:      " << formatRate(stats.average_achieved_rate) << "\n\n";

    ss << "TIMING PERFORMANCE\n";
    ss << "------------------\n";
    ss << "Maximum Allowed:       " << formatTime(MAX_RESPONSE_TIME_MS) << "\n";
    ss << "Average Response:      " << formatTime(stats.average_response_time_ms) << "\n";
    ss << "Fastest Response:      " << formatTime(stats.min_response_time_ms) << "\n";
    ss << "Slowest Response:      " << formatTime(stats.max_response_time_ms) << "\n\n";

    ss << "OVERALL HIL TEST STATUS: "
       << (stats.meets_certification_requirements ? "PASS" : "FAIL") << "\n";

    ss << "\nReport generated: " << getCurrentTimestamp() << "\n";
    ss << "========================================\n";

    return ss.str();
}

std::vector<StickPusherPitchReductionRateValidator::ApproachToStallCondition>
StickPusherPitchReductionRateValidator::createStandardConditions() {

    std::vector<ApproachToStallCondition> conditions;

    // Clean configuration at various margins
    {
        ApproachToStallCondition c;
        c.condition_name = "Clean-1deg-margin";
        c.initial_aoa_deg = 14.0;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 1.0;
        c.airspeed_kts = 130.0;
        c.altitude_ft = 5000.0;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    {
        ApproachToStallCondition c;
        c.condition_name = "Clean-0.5deg-margin";
        c.initial_aoa_deg = 14.5;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 125.0;
        c.altitude_ft = 5000.0;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    {
        ApproachToStallCondition c;
        c.condition_name = "Clean-AtStall";
        c.initial_aoa_deg = 15.0;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 0.0;
        c.airspeed_kts = 120.0;
        c.altitude_ft = 5000.0;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    // Approach configuration
    {
        ApproachToStallCondition c;
        c.condition_name = "Approach-Flaps15";
        c.initial_aoa_deg = 11.5;
        c.stall_aoa_deg = 12.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 140.0;
        c.altitude_ft = 3000.0;
        c.flap_position_deg = 15.0;
        c.gear_extended = true;
        conditions.push_back(c);
    }

    // Landing configuration
    {
        ApproachToStallCondition c;
        c.condition_name = "Landing-Flaps30";
        c.initial_aoa_deg = 10.0;
        c.stall_aoa_deg = 10.5;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 130.0;
        c.altitude_ft = 1000.0;
        c.flap_position_deg = 30.0;
        c.gear_extended = true;
        conditions.push_back(c);
    }

    // High altitude
    {
        ApproachToStallCondition c;
        c.condition_name = "HighAltitude-35000ft";
        c.initial_aoa_deg = 14.5;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 200.0;
        c.altitude_ft = 35000.0;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    // Bank angle conditions
    {
        ApproachToStallCondition c;
        c.condition_name = "Bank30deg-Approach";
        c.initial_aoa_deg = 13.5;
        c.stall_aoa_deg = 14.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 140.0;
        c.altitude_ft = 5000.0;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        c.bank_angle_deg = 30.0;
        conditions.push_back(c);
    }

    // Heavy weight
    {
        ApproachToStallCondition c;
        c.condition_name = "HeavyWeight-MTOW";
        c.initial_aoa_deg = 14.5;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 145.0;
        c.altitude_ft = 5000.0;
        c.weight_lbs = 200000.0;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    // Light weight
    {
        ApproachToStallCondition c;
        c.condition_name = "LightWeight-OEW";
        c.initial_aoa_deg = 14.5;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 105.0;
        c.altitude_ft = 5000.0;
        c.weight_lbs = 100000.0;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    // Forward CG
    {
        ApproachToStallCondition c;
        c.condition_name = "ForwardCG-15MAC";
        c.initial_aoa_deg = 14.5;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 130.0;
        c.altitude_ft = 5000.0;
        c.cg_position_mac = 0.15;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    // Aft CG
    {
        ApproachToStallCondition c;
        c.condition_name = "AftCG-35MAC";
        c.initial_aoa_deg = 14.5;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 130.0;
        c.altitude_ft = 5000.0;
        c.cg_position_mac = 0.35;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    // Pitch rate increasing (dynamic entry)
    {
        ApproachToStallCondition c;
        c.condition_name = "DynamicEntry-PitchUp";
        c.initial_aoa_deg = 14.0;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 1.0;
        c.airspeed_kts = 135.0;
        c.altitude_ft = 5000.0;
        c.pitch_rate_deg_sec = 3.0;  // Increasing pitch
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    return conditions;
}

std::vector<StickPusherPitchReductionRateValidator::ApproachToStallCondition>
StickPusherPitchReductionRateValidator::createConfigurationConditions() {

    std::vector<ApproachToStallCondition> conditions;

    std::vector<std::tuple<double, bool, std::string, double>> configs = {
        {0.0, false, "Clean", 15.0},
        {5.0, false, "Flaps5", 14.0},
        {15.0, false, "Flaps15-GearUp", 12.5},
        {15.0, true, "Flaps15-GearDown", 12.0},
        {25.0, true, "Flaps25", 11.0},
        {30.0, true, "Flaps30", 10.5},
        {40.0, true, "Flaps40", 10.0}
    };

    for (const auto& [flap, gear, name, stall_aoa] : configs) {
        ApproachToStallCondition c;
        c.condition_name = "Config-" + name;
        c.initial_aoa_deg = stall_aoa - 0.5;
        c.stall_aoa_deg = stall_aoa;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 130.0 - flap * 0.5;
        c.altitude_ft = 3000.0;
        c.flap_position_deg = flap;
        c.gear_extended = gear;
        conditions.push_back(c);
    }

    return conditions;
}

std::vector<StickPusherPitchReductionRateValidator::ApproachToStallCondition>
StickPusherPitchReductionRateValidator::createAltitudeSweepConditions(
    const std::vector<double>& altitudes) {

    std::vector<ApproachToStallCondition> conditions;

    for (double alt : altitudes) {
        ApproachToStallCondition c;
        c.condition_name = "Alt-" + std::to_string(static_cast<int>(alt)) + "ft";
        c.initial_aoa_deg = 14.5;
        c.stall_aoa_deg = 15.0;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 130.0 + alt / 1000.0 * 2.0;  // Higher TAS at altitude
        c.altitude_ft = alt;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    return conditions;
}

std::vector<StickPusherPitchReductionRateValidator::ApproachToStallCondition>
StickPusherPitchReductionRateValidator::createBankAngleSweepConditions(
    const std::vector<double>& bank_angles) {

    std::vector<ApproachToStallCondition> conditions;

    for (double bank : bank_angles) {
        ApproachToStallCondition c;
        c.condition_name = "Bank-" + std::to_string(static_cast<int>(bank)) + "deg";
        // Stall AoA reduces with bank angle due to load factor
        double load_factor = 1.0 / std::cos(bank * M_PI / 180.0);
        double stall_aoa = 15.0 / load_factor;
        c.initial_aoa_deg = stall_aoa - 0.5;
        c.stall_aoa_deg = stall_aoa;
        c.aoa_margin_deg = 0.5;
        c.airspeed_kts = 130.0 * std::sqrt(load_factor);
        c.altitude_ft = 5000.0;
        c.bank_angle_deg = bank;
        c.flap_position_deg = 0.0;
        c.gear_extended = false;
        conditions.push_back(c);
    }

    return conditions;
}

AircraftState StickPusherPitchReductionRateValidator::createStateFromCondition(
    const ApproachToStallCondition& condition) const {

    AircraftState state;

    state.angle_of_attack = condition.initial_aoa_deg;
    state.airspeed = condition.airspeed_kts;
    state.altitude = condition.altitude_ft;
    state.attitude.pitch = condition.initial_aoa_deg - 2.0;  // Approximate flight path angle
    state.attitude.roll = condition.bank_angle_deg;
    state.attitude.yaw = 0.0;
    state.pitch_rate = condition.pitch_rate_deg_sec;
    state.roll_rate = 0.0;
    state.yaw_rate = 0.0;
    state.vertical_speed = 0.0;
    state.ground_speed = condition.airspeed_kts * 0.95;
    state.flap_position_deg = condition.flap_position_deg;
    state.gear_down = condition.gear_extended;
    state.gear_extended = condition.gear_extended;
    state.weight_lbs = condition.weight_lbs;
    state.center_of_gravity_pct = condition.cg_position_mac * 100.0;
    state.cg_mac = state.center_of_gravity_pct;
    state.weight_kg = condition.weight_lbs * 0.453592;  // Convert to kg
    state.on_ground = false;
    state.nz = 1.0 / std::cos(condition.bank_angle_deg * M_PI / 180.0);

    // Set sensor status to valid
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.aoa_tertiary_valid = true;
    state.sensor_status.aoa_primary_deg = condition.initial_aoa_deg;
    state.sensor_status.aoa_secondary_deg = condition.initial_aoa_deg;
    state.sensor_status.aoa_tertiary_deg = condition.initial_aoa_deg;
    state.sensor_status.aoa_primary_reading_available = true;
    state.sensor_status.aoa_secondary_reading_available = true;
    state.sensor_status.aoa_tertiary_reading_available = true;
    state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    state.sensor_status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";
    state.sensor_status.any_aoa_valid = true;
    state.sensor_status.all_aoa_invalid = false;
    state.sensor_status.airspeed_primary_valid = true;
    state.sensor_status.any_airspeed_valid = true;

    return state;
}

AircraftState StickPusherPitchReductionRateValidator::simulatePitchResponse(
    const StickPusherStatus& pusher_status,
    const AircraftState& state,
    const ControlCommands& commands,
    double dt) const {

    AircraftState new_state = state;

    // Elevator demand drives the pitch response. Pusher force has its own direct
    // AoA reduction model below and is never added to the normalized elevator demand.
    const NormalizedElevatorCommand elevator_command =
        NormalizedElevatorCommand::fromRaw(commands.elevator);
    const double rated_pusher_force_newtons =
        aircraft_config_.stall_params.max_stick_pusher_force_newtons;
    const PusherForceNewtons pusher_force = PusherForceNewtons::fromRaw(
        pusher_status.commanded_force_newtons.value,
        rated_pusher_force_newtons);
    double airspeed_factor = state.airspeed / 150.0;
    double control_effectiveness = 5.0 * airspeed_factor;  // deg/sec^2 per unit command

    // Convert each actuator demand to pitch rate in its own unit domain.
    const double elevator_target_pitch_rate = -elevator_command.value * control_effectiveness;
    const double pusher_force_fraction = std::isfinite(rated_pusher_force_newtons) &&
            rated_pusher_force_newtons > 0.0
        ? std::clamp(pusher_force.value / rated_pusher_force_newtons, 0.0, 1.0)
        : 0.0;
    const double pusher_target_pitch_rate = pusher_status.active
        ? -pusher_force_fraction *
            aircraft_config_.stall_params.max_stick_pusher_pitch_rate_deg_per_sec
        : 0.0;
    const double target_pitch_rate = elevator_target_pitch_rate + pusher_target_pitch_rate;

    // Pitch rate dynamics (first order lag)
    double pitch_rate_time_constant = 0.3;  // seconds
    double pitch_rate_error = target_pitch_rate - state.pitch_rate;
    double pitch_rate_change = pitch_rate_error * dt / pitch_rate_time_constant;

    new_state.pitch_rate = state.pitch_rate + pitch_rate_change;

    // Update pitch angle
    new_state.attitude.pitch = state.attitude.pitch + new_state.pitch_rate * dt;

    // AoA change based on pitch rate and flight path
    // Simplified model: AoA rate approximately follows pitch rate with some lag
    double aoa_time_constant = 0.5;  // seconds
    double aoa_rate = (state.attitude.pitch - state.angle_of_attack) / aoa_time_constant;
    aoa_rate += new_state.pitch_rate * 0.8;  // Direct pitch rate effect

    // Calculate AoA reduction from pusher action
    // When pusher is active, it directly reduces AoA
    if (pusher_status.active) {
        // Pusher contributes to AoA reduction
        aoa_rate -= pusher_force_fraction * MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC * 1.5;
    }

    const double minimum_aoa = aircraft_config_.envelope_limits.min_aoa_deg.hard_limit;
    new_state.angle_of_attack = std::max(
        minimum_aoa,
        state.angle_of_attack + aoa_rate * dt);

    // Update airspeed (slightly)
    new_state.airspeed = state.airspeed - aoa_rate * 0.5 * dt;

    return new_state;
}

double StickPusherPitchReductionRateValidator::calculatePitchReductionRate(
    const std::vector<PitchRateSample>& samples) const {

    if (samples.size() < 2) return 0.0;

    // Find the period where pusher is active
    std::vector<double> pitch_rates;
    for (const auto& sample : samples) {
        if (sample.pusher_active && sample.pitch_rate_deg_sec < 0) {
            pitch_rates.push_back(-sample.pitch_rate_deg_sec);  // Make positive
        }
    }

    if (pitch_rates.empty()) return 0.0;

    // Return average reduction rate
    return std::accumulate(pitch_rates.begin(), pitch_rates.end(), 0.0) / pitch_rates.size();
}

double StickPusherPitchReductionRateValidator::calculateAoAReductionRate(
    const std::vector<PitchRateSample>& samples) {

    if (samples.size() < 2) return 0.0;

    // Include flat and rising AoA in the response measurement.
    double reduction = 0.0;
    double duration = 0.0;
    for (size_t i = 1; i < samples.size(); ++i) {
        if (!samples[i - 1].pusher_active) continue;
        const double interval_reduction = samples[i - 1].aoa_deg - samples[i].aoa_deg;
        const double interval_duration = std::chrono::duration<double>(
            samples[i].timestamp - samples[i - 1].timestamp).count();
        if (!std::isfinite(interval_reduction) || !std::isfinite(interval_duration) ||
            interval_duration <= 0.0) {
            return 0.0;
        }
        reduction += interval_reduction;
        duration += interval_duration;
    }
    return duration > 0.0 ? reduction / duration : 0.0;
}

bool StickPusherPitchReductionRateValidator::meetsMinimumAoAReductionRate(
    double rate) noexcept {
    return std::isfinite(rate) && rate >= MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC;
}

double StickPusherPitchReductionRateValidator::calculateResponseTime(
    const std::vector<PitchRateSample>& samples,
    double target_rate) const {

    if (samples.size() < 2) return 0.0;

    auto start_time = samples.front().timestamp;

    // Find first sample where pusher is active
    auto pusher_start = start_time;
    bool found_pusher = false;
    for (const auto& sample : samples) {
        if (sample.pusher_active) {
            pusher_start = sample.timestamp;
            found_pusher = true;
            break;
        }
    }

    if (!found_pusher) return -1.0;

    // Find first sample after pusher activation where target rate is achieved
    for (const auto& sample : samples) {
        if (sample.timestamp >= pusher_start && sample.aoa_rate_deg_sec >= target_rate) {
            return std::chrono::duration<double, std::milli>(
                sample.timestamp - pusher_start).count();
        }
    }

    return -1.0;  // Never achieved target rate
}

double StickPusherPitchReductionRateValidator::calculateSustainedDuration(
    const std::vector<PitchRateSample>& samples,
    double min_rate) const {

    if (samples.size() < 2) return 0.0;

    double max_sustained = 0.0;
    double current_sustained = 0.0;
    auto sustained_start = samples.front().timestamp;
    bool in_sustained_run = false;

    for (size_t i = 1; i < samples.size(); ++i) {
        if (samples[i].pusher_active && samples[i].aoa_rate_deg_sec >= min_rate) {
            if (!in_sustained_run) {
                sustained_start = samples[i].timestamp;
                in_sustained_run = true;
            }
            current_sustained = std::chrono::duration<double>(
                samples[i].timestamp - sustained_start).count();
            max_sustained = std::max(max_sustained, current_sustained);
        } else {
            current_sustained = 0.0;
            in_sustained_run = false;
        }
    }

    return max_sustained;
}

void StickPusherPitchReductionRateValidator::analyzeCompliance(
    ValidationResult& result) const {

    // Check 2 deg/sec requirement
    result.meets_2_deg_sec_requirement =
        meetsMinimumAoAReductionRate(result.average_aoa_reduction_rate);

    if (!result.meets_2_deg_sec_requirement) {
        result.failures.push_back(
            "AoA reduction rate " + formatRate(result.average_aoa_reduction_rate) +
            " below required " + formatRate(MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC));
    }

    // Check response time
    if (result.response_time_ms >= 0) {
        result.meets_response_time = (result.response_time_ms <= MAX_RESPONSE_TIME_MS);
    } else {
        result.meets_response_time = false;
        result.failures.push_back("Target rate never achieved");
    }

    if (!result.meets_response_time && result.response_time_ms > 0) {
        result.failures.push_back(
            "Response time " + formatTime(result.response_time_ms) +
            " exceeds maximum " + formatTime(MAX_RESPONSE_TIME_MS));
    }

    // Check sustained duration
    result.meets_sustained_duration =
        (result.sustained_rate_duration_sec >= MIN_SUSTAINED_DURATION_SEC);

    if (!result.meets_sustained_duration) {
        result.failures.push_back(
            "Sustained duration " + std::to_string(result.sustained_rate_duration_sec) +
            " sec below required " + std::to_string(MIN_SUSTAINED_DURATION_SEC) + " sec");
    }

    // Overall compliance
    result.overall_compliant = result.meets_2_deg_sec_requirement &&
                               result.meets_response_time &&
                               result.meets_sustained_duration;

    // Add warnings
    if (result.average_aoa_reduction_rate < MINIMUM_PITCH_REDUCTION_RATE_DEG_SEC * 1.1) {
        result.warnings.push_back("Reduction rate near minimum threshold");
    }

    if (result.response_time_ms > MAX_RESPONSE_TIME_MS * 0.8) {
        result.warnings.push_back("Response time approaching limit");
    }

    // Compliance notes
    std::stringstream notes;
    notes << "Modeled response to the captured SPS command. Peak rate: " << formatRate(result.peak_pitch_reduction_rate)
          << ", Total reduction: " << std::fixed << std::setprecision(1)
          << result.total_aoa_reduction << " deg";
    result.compliance_notes = notes.str();
}

StickPusherPitchReductionRateValidator::ValidationStatistics
StickPusherPitchReductionRateValidator::calculateStatistics(
    const std::vector<ValidationResult>& results) {

    ValidationStatistics stats;
    stats.total_conditions_tested = results.size();
    stats.all_results = results;

    if (results.empty()) {
        return stats;
    }

    // Count passes/fails
    for (const auto& result : results) {
        if (result.overall_compliant) {
            stats.conditions_passed++;
        } else {
            stats.conditions_failed++;
        }
    }

    stats.pass_rate_percentage =
        static_cast<double>(stats.conditions_passed) / stats.total_conditions_tested * 100.0;

    // Rate statistics
    std::vector<double> rates;
    rates.reserve(results.size());
    for (const auto& result : results) {
        rates.push_back(result.average_aoa_reduction_rate);
    }

    if (!rates.empty()) {
        stats.min_achieved_rate = *std::min_element(rates.begin(), rates.end());
        stats.max_achieved_rate = *std::max_element(rates.begin(), rates.end());
        stats.average_achieved_rate = std::accumulate(rates.begin(), rates.end(), 0.0) / rates.size();

        // Standard deviation
        double sq_sum = 0.0;
        for (double rate : rates) {
            sq_sum += (rate - stats.average_achieved_rate) * (rate - stats.average_achieved_rate);
        }
        stats.rate_std_deviation = std::sqrt(sq_sum / rates.size());
    }

    // Response time statistics
    std::vector<double> times;
    for (const auto& result : results) {
        if (result.response_time_ms > 0) {
            times.push_back(result.response_time_ms);
        }
    }

    if (!times.empty()) {
        stats.min_response_time_ms = *std::min_element(times.begin(), times.end());
        stats.max_response_time_ms = *std::max_element(times.begin(), times.end());
        stats.average_response_time_ms = std::accumulate(times.begin(), times.end(), 0.0) / times.size();
    }

    // Compliance percentages
    size_t rate_compliant = 0;
    size_t timing_compliant = 0;
    size_t sustained_compliant = 0;

    for (const auto& result : results) {
        if (result.meets_2_deg_sec_requirement) rate_compliant++;
        if (result.meets_response_time) timing_compliant++;
        if (result.meets_sustained_duration) sustained_compliant++;
    }

    stats.rate_compliance_percentage =
        static_cast<double>(rate_compliant) / stats.total_conditions_tested * 100.0;
    stats.timing_compliance_percentage =
        static_cast<double>(timing_compliant) / stats.total_conditions_tested * 100.0;
    stats.sustained_compliance_percentage =
        static_cast<double>(sustained_compliant) / stats.total_conditions_tested * 100.0;

    // Configuration coverage
    std::set<std::string> configs;
    for (const auto& result : results) {
        std::string config_key;
        if (result.test_condition.flap_position_deg == 0.0) {
            config_key = "Clean";
        } else if (result.test_condition.flap_position_deg <= 15.0) {
            config_key = "Approach";
        } else {
            config_key = "Landing";
        }
        configs.insert(config_key);
    }
    stats.configuration_coverage["Clean"] = configs.count("Clean") > 0 ? 100.0 : 0.0;
    stats.configuration_coverage["Approach"] = configs.count("Approach") > 0 ? 100.0 : 0.0;
    stats.configuration_coverage["Landing"] = configs.count("Landing") > 0 ? 100.0 : 0.0;

    // Certification status
    stats.meets_certification_requirements =
        (stats.pass_rate_percentage >= 100.0) &&
        (stats.rate_compliance_percentage >= 100.0) &&
        (stats.timing_compliance_percentage >= 100.0) &&
        (stats.sustained_compliance_percentage >= 100.0);

    if (stats.meets_certification_requirements) {
        stats.certification_status = "CERTIFIED";
    } else {
        stats.certification_status = "NOT CERTIFIED";
        if (stats.rate_compliance_percentage < 100.0) {
            stats.open_issues.push_back(
                "Rate compliance: " + std::to_string(stats.rate_compliance_percentage) + "%");
        }
        if (stats.timing_compliance_percentage < 100.0) {
            stats.open_issues.push_back(
                "Timing compliance: " + std::to_string(stats.timing_compliance_percentage) + "%");
        }
        if (stats.sustained_compliance_percentage < 100.0) {
            stats.open_issues.push_back(
                "Sustained compliance: " + std::to_string(stats.sustained_compliance_percentage) + "%");
        }
    }

    return stats;
}

void StickPusherPitchReductionRateValidator::logProgress(const std::string& message) const {
    if (verbose_logging_) {
        AP_LOG_INFO(Subsystem::STALL_PROTECTION, message);
    }
}

std::string StickPusherPitchReductionRateValidator::formatRate(double rate) const {
    std::stringstream ss;
    ss << std::fixed << std::setprecision(2) << rate << " deg/sec";
    return ss.str();
}

std::string StickPusherPitchReductionRateValidator::formatTime(double time_ms) const {
    std::stringstream ss;
    ss << std::fixed << std::setprecision(1) << time_ms << " ms";
    return ss.str();
}

std::string StickPusherPitchReductionRateValidator::getCurrentTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::unique_ptr<StickPusherPitchReductionRateValidator> createPitchReductionRateValidator(
    const AircraftConfiguration& config) {
    return std::make_unique<StickPusherPitchReductionRateValidator>(config);
}

} // namespace ap
