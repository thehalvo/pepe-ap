#include "fcc_control_law_bit.h"
#include "logger.h"
#include "certification.h"
#include "performance_metrics.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

namespace {
ControlLawFlightPhase toControlLawPhase(FlightPhase phase) {
    switch (phase) {
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::INITIAL_CLIMB:
            return ControlLawFlightPhase::TAKEOFF;
        case FlightPhase::CLIMB:
            return ControlLawFlightPhase::CLIMB;
        case FlightPhase::CRUISE:
            return ControlLawFlightPhase::CRUISE;
        case FlightPhase::DESCENT:
            return ControlLawFlightPhase::DESCENT;
        case FlightPhase::APPROACH:
            return ControlLawFlightPhase::APPROACH;
        case FlightPhase::LANDING:
        case FlightPhase::ROLLOUT:
            return ControlLawFlightPhase::LANDING;
        case FlightPhase::EMERGENCY:
            return ControlLawFlightPhase::GO_AROUND;
        default:
            return ControlLawFlightPhase::CRUISE;
    }
}
}

std::atomic<uint64_t> FCCControlLawBIT::report_id_counter_{0};

ControlLawBITConfig ControlLawBITConfig::getDefaultConfig() {
    return ControlLawBITConfig{};
}

ControlLawBITConfig ControlLawBITConfig::getDAL_A_Config() {
    ControlLawBITConfig config;
    config.stability_phase_margin_min_deg = 45.0;
    config.stability_gain_margin_min_db = 6.0;
    config.max_overshoot_percent = 10.0;
    config.max_settling_time_sec = 3.0;
    config.max_cross_coupling_percent = 5.0;
    config.max_transition_transient_deg = 5.0;
    config.max_linearity_error_percent = 2.0;
    config.test_points_per_axis = 20;
    config.stability_test_samples = 1000;
    config.gain_tolerance_percent = 0.05;
    config.rate_tolerance_percent = 2.0;
    return config;
}

FCCControlLawBIT::FCCControlLawBIT(const ControlLawBITConfig& config)
    : config_(config)
    , initialized_(false) {
}

StatusCode FCCControlLawBIT::initialize() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Initialize control law BIT system for deep verification");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing FCC Control Law BIT system");

    initializeExpectedGains();
    initialized_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "FCC Control Law BIT system initialized successfully");
    return StatusCode::OK;
}

void FCCControlLawBIT::setControlLawManager(std::shared_ptr<ControlLawManager> control_law_manager) {
    control_law_manager_ = control_law_manager;
}

void FCCControlLawBIT::setAircraftConfiguration(const AircraftConfiguration& config) {
    aircraft_config_ = config;
}

void FCCControlLawBIT::initializeExpectedGains() {
    for (int phase_int = static_cast<int>(FlightPhase::TAKEOFF_ROLL);
         phase_int <= static_cast<int>(FlightPhase::EMERGENCY); ++phase_int) {
        FlightPhase phase = static_cast<FlightPhase>(phase_int);

        ControlGains pitch_gains;
        ControlGains roll_gains;
        ControlGains yaw_gains;

        switch (phase) {
            case FlightPhase::TAKEOFF_ROLL:
                pitch_gains = {1.2, 0.15, 0.6, 0.1};
                roll_gains = {1.5, 0.1, 0.4, 0.0};
                yaw_gains = {0.8, 0.05, 0.3, 0.0};
                break;
            case FlightPhase::CLIMB:
                pitch_gains = {1.0, 0.12, 0.5, 0.05};
                roll_gains = {1.3, 0.1, 0.35, 0.0};
                yaw_gains = {0.7, 0.05, 0.25, 0.0};
                break;
            case FlightPhase::CRUISE:
                pitch_gains = {0.8, 0.1, 0.4, 0.0};
                roll_gains = {1.0, 0.08, 0.3, 0.0};
                yaw_gains = {0.6, 0.04, 0.2, 0.0};
                break;
            case FlightPhase::DESCENT:
                pitch_gains = {0.9, 0.11, 0.45, 0.02};
                roll_gains = {1.1, 0.09, 0.32, 0.0};
                yaw_gains = {0.65, 0.045, 0.22, 0.0};
                break;
            case FlightPhase::APPROACH:
                pitch_gains = {1.1, 0.13, 0.55, 0.08};
                roll_gains = {1.4, 0.11, 0.38, 0.0};
                yaw_gains = {0.75, 0.05, 0.28, 0.0};
                break;
            case FlightPhase::LANDING:
                pitch_gains = {1.3, 0.15, 0.65, 0.12};
                roll_gains = {1.6, 0.12, 0.42, 0.0};
                yaw_gains = {0.85, 0.055, 0.32, 0.0};
                break;
            case FlightPhase::EMERGENCY:
                pitch_gains = {1.4, 0.16, 0.7, 0.15};
                roll_gains = {1.7, 0.13, 0.45, 0.0};
                yaw_gains = {0.9, 0.06, 0.35, 0.0};
                break;
        }

        expected_gains_["pitch"][phase] = pitch_gains;
        expected_gains_["roll"][phase] = roll_gains;
        expected_gains_["yaw"][phase] = yaw_gains;
    }
}

ControlGains FCCControlLawBIT::getExpectedGains(const std::string& axis, FlightPhase phase) const {
    auto axis_it = expected_gains_.find(axis);
    if (axis_it != expected_gains_.end()) {
        auto phase_it = axis_it->second.find(phase);
        if (phase_it != axis_it->second.end()) {
            return phase_it->second;
        }
    }
    return ControlGains{};
}

AircraftState FCCControlLawBIT::createTestState(FlightPhase phase) const {
    AircraftState state;

    switch (phase) {
        case FlightPhase::TAKEOFF_ROLL:
            state.airspeed = 120.0;
            state.altitude = 500.0;
            state.attitude = {5.0, 0.0, 90.0};
            state.vertical_speed = 1500.0;
            break;
        case FlightPhase::CLIMB:
            state.airspeed = 200.0;
            state.altitude = 5000.0;
            state.attitude = {8.0, 0.0, 90.0};
            state.vertical_speed = 2000.0;
            break;
        case FlightPhase::CRUISE:
            state.airspeed = 250.0;
            state.altitude = 35000.0;
            state.attitude = {0.0, 0.0, 90.0};
            state.vertical_speed = 0.0;
            break;
        case FlightPhase::DESCENT:
            state.airspeed = 230.0;
            state.altitude = 15000.0;
            state.attitude = {-3.0, 0.0, 90.0};
            state.vertical_speed = -1500.0;
            break;
        case FlightPhase::APPROACH:
            state.airspeed = 160.0;
            state.altitude = 3000.0;
            state.attitude = {-3.0, 0.0, 270.0};
            state.vertical_speed = -700.0;
            break;
        case FlightPhase::LANDING:
            state.airspeed = 140.0;
            state.altitude = 500.0;
            state.attitude = {-3.0, 0.0, 270.0};
            state.vertical_speed = -600.0;
            break;
        case FlightPhase::EMERGENCY:
            state.airspeed = 150.0;
            state.altitude = 1000.0;
            state.attitude = {10.0, 0.0, 270.0};
            state.vertical_speed = 2500.0;
            break;
    }

    state.position_x = 0.0;
    state.position_y = 0.0;
    state.position_z = state.altitude;
    state.pitch_rate = 0.0;
    state.roll_rate = 0.0;
    state.yaw_rate = 0.0;
    state.angle_of_attack = 4.0;
    state.sideslip_angle = 0.0;
    state.mach_number = state.airspeed / 600.0;

    return state;
}

std::vector<double> FCCControlLawBIT::generateStepInput(double amplitude, size_t samples) const {
    std::vector<double> input(samples, amplitude);
    input[0] = 0.0;
    return input;
}

std::vector<double> FCCControlLawBIT::generateRampInput(double rate, size_t samples) const {
    std::vector<double> input(samples);
    for (size_t i = 0; i < samples; ++i) {
        input[i] = rate * static_cast<double>(i) * config_.test_dt;
    }
    return input;
}

std::vector<double> FCCControlLawBIT::executePitchTest(
    const AircraftState& state,
    AutopilotMode mode,
    FlightPhase phase,
    const std::vector<double>& input_sequence) {

    std::vector<double> outputs;
    if (!control_law_manager_) {
        return outputs;
    }

    AircraftState test_state = state;
    control_law_manager_->setFlightPhase(toControlLawPhase(phase));
    control_law_manager_->getPitchControlLaw().reset();

    for (size_t i = 0; i < input_sequence.size(); ++i) {
        test_state.attitude.pitch = input_sequence[i];

        ControlCommands commands = control_law_manager_->executeAll(test_state, mode, toControlLawPhase(phase), config_.test_dt);
        outputs.push_back(commands.elevator);
    }

    return outputs;
}

std::vector<double> FCCControlLawBIT::executeRollTest(
    const AircraftState& state,
    AutopilotMode mode,
    FlightPhase phase,
    const std::vector<double>& input_sequence) {

    std::vector<double> outputs;
    if (!control_law_manager_) {
        return outputs;
    }

    AircraftState test_state = state;
    control_law_manager_->setFlightPhase(toControlLawPhase(phase));
    control_law_manager_->getRollControlLaw().reset();

    for (size_t i = 0; i < input_sequence.size(); ++i) {
        test_state.attitude.roll = input_sequence[i];

        ControlCommands commands = control_law_manager_->executeAll(test_state, mode, toControlLawPhase(phase), config_.test_dt);
        outputs.push_back(commands.aileron);
    }

    return outputs;
}

std::vector<double> FCCControlLawBIT::executeYawTest(
    const AircraftState& state,
    AutopilotMode mode,
    FlightPhase phase,
    const std::vector<double>& input_sequence) {

    std::vector<double> outputs;
    if (!control_law_manager_) {
        return outputs;
    }

    AircraftState test_state = state;
    control_law_manager_->setFlightPhase(toControlLawPhase(phase));
    control_law_manager_->getYawControlLaw().reset();

    for (size_t i = 0; i < input_sequence.size(); ++i) {
        test_state.sideslip_angle = input_sequence[i];

        ControlCommands commands = control_law_manager_->executeAll(test_state, mode, toControlLawPhase(phase), config_.test_dt);
        outputs.push_back(commands.rudder);
    }

    return outputs;
}

StabilityMetrics FCCControlLawBIT::computeStepResponseMetrics(
    const std::vector<double>& response,
    double final_value) const {

    StabilityMetrics metrics;
    if (response.empty() || std::abs(final_value) < 1e-6) {
        return metrics;
    }

    double max_value = *std::max_element(response.begin(), response.end());
    double min_value = *std::min_element(response.begin(), response.end());

    double peak = std::max(std::abs(max_value), std::abs(min_value));
    metrics.overshoot_percent = ((peak - std::abs(final_value)) / std::abs(final_value)) * 100.0;
    metrics.overshoot_percent = std::max(0.0, metrics.overshoot_percent);

    double settling_threshold = 0.02 * std::abs(final_value);
    size_t settling_sample = response.size();
    for (size_t i = response.size() - 1; i > 0; --i) {
        if (std::abs(response[i] - final_value) > settling_threshold) {
            settling_sample = i + 1;
            break;
        }
    }
    metrics.settling_time_sec = settling_sample * config_.test_dt;

    if (!response.empty()) {
        metrics.steady_state_error = std::abs(response.back() - final_value);
    }

    double crossing_time = 0.0;
    for (size_t i = 1; i < response.size(); ++i) {
        if ((response[i - 1] < final_value && response[i] >= final_value) ||
            (response[i - 1] > final_value && response[i] <= final_value)) {
            crossing_time = i * config_.test_dt;
            break;
        }
    }

    if (crossing_time > 0 && metrics.overshoot_percent > 0) {
        double overshoot_ratio = metrics.overshoot_percent / 100.0;
        double log_term = std::log(overshoot_ratio);
        double pi_sq = M_PI * M_PI;
        double log_sq = log_term * log_term;
        metrics.damping_ratio = std::sqrt(log_sq / (pi_sq + log_sq));
    } else {
        metrics.damping_ratio = 1.0;
    }

    if (metrics.settling_time_sec > 0) {
        metrics.natural_frequency_hz = 4.0 / (metrics.damping_ratio * metrics.settling_time_sec) / (2.0 * M_PI);
    }

    metrics.bandwidth_hz = metrics.natural_frequency_hz *
        std::sqrt(1.0 - 2.0 * metrics.damping_ratio * metrics.damping_ratio +
                  std::sqrt(4.0 * std::pow(metrics.damping_ratio, 4) -
                           4.0 * metrics.damping_ratio * metrics.damping_ratio + 2.0));

    metrics.phase_margin_deg = std::atan2(2.0 * metrics.damping_ratio,
                                          std::sqrt(std::sqrt(1.0 + 4.0 * metrics.damping_ratio * metrics.damping_ratio) - 1.0))
                               * 180.0 / M_PI;

    metrics.gain_margin_db = 20.0 * std::log10(2.0 * metrics.damping_ratio);

    metrics.meets_requirements =
        metrics.phase_margin_deg >= config_.stability_phase_margin_min_deg &&
        metrics.gain_margin_db >= config_.stability_gain_margin_min_db &&
        metrics.overshoot_percent <= config_.max_overshoot_percent &&
        metrics.settling_time_sec <= config_.max_settling_time_sec;

    return metrics;
}

double FCCControlLawBIT::calculateLinearityError(
    const std::vector<double>& inputs,
    const std::vector<double>& outputs) const {

    if (inputs.size() != outputs.size() || inputs.size() < 2) {
        return 100.0;
    }

    double sum_x = 0, sum_y = 0, sum_xy = 0, sum_xx = 0;
    size_t n = inputs.size();

    for (size_t i = 0; i < n; ++i) {
        sum_x += inputs[i];
        sum_y += outputs[i];
        sum_xy += inputs[i] * outputs[i];
        sum_xx += inputs[i] * inputs[i];
    }

    double denominator = n * sum_xx - sum_x * sum_x;
    if (std::abs(denominator) < 1e-10) {
        return 100.0;
    }

    double slope = (n * sum_xy - sum_x * sum_y) / denominator;
    double intercept = (sum_y - slope * sum_x) / n;

    double ss_res = 0, ss_tot = 0;
    double mean_y = sum_y / n;

    for (size_t i = 0; i < n; ++i) {
        double predicted = slope * inputs[i] + intercept;
        ss_res += std::pow(outputs[i] - predicted, 2);
        ss_tot += std::pow(outputs[i] - mean_y, 2);
    }

    if (ss_tot < 1e-10) {
        return 0.0;
    }

    double r_squared = 1.0 - (ss_res / ss_tot);
    return (1.0 - std::sqrt(std::max(0.0, r_squared))) * 100.0;
}

void FCCControlLawBIT::recordTestResult(const ControlLawTestResult& result) {
    last_report_.all_results.push_back(result);
    last_report_.total_tests++;

    switch (result.status) {
        case ControlLawBITStatus::PASS:
            last_report_.passed_tests++;
            break;
        case ControlLawBITStatus::FAIL:
            last_report_.failed_tests++;
            break;
        case ControlLawBITStatus::WARNING:
            last_report_.warning_tests++;
            break;
        default:
            break;
    }
}

std::vector<GainVerificationResult> FCCControlLawBIT::verifyGainTables() {
    AP_REQUIREMENT_TRACE("FR-FCC-01", "Verify control law gain tables for all flight phases");

    std::vector<GainVerificationResult> results;

    if (!control_law_manager_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Control law manager not set for gain verification");
        return results;
    }

    std::vector<std::string> axes = {"pitch", "roll", "yaw"};

    for (const auto& phase : config_.test_phases) {
        for (const auto& axis : axes) {
            ControlGains expected = getExpectedGains(axis, phase);
            ControlGains actual;

            AircraftState test_state = createTestState(phase);
            control_law_manager_->setFlightPhase(toControlLawPhase(phase));

            auto step_input = generateStepInput(1.0, 10);
            std::vector<double> response;

            if (axis == "pitch") {
                response = executePitchTest(test_state, AutopilotMode::ALTITUDE_HOLD, phase, step_input);
            } else if (axis == "roll") {
                response = executeRollTest(test_state, AutopilotMode::HEADING_HOLD, phase, step_input);
            } else {
                response = executeYawTest(test_state, AutopilotMode::HEADING_HOLD, phase, step_input);
            }

            if (response.size() >= 2) {
                actual.proportional = std::abs(response[1]) / 1.0;
            }

            GainVerificationResult result;
            result.gain_name = axis + "_proportional";
            result.phase = phase;
            result.expected_value = expected.proportional;
            result.configured_value = actual.proportional;

            if (expected.proportional > 1e-6) {
                result.deviation_percent =
                    std::abs(actual.proportional - expected.proportional) / expected.proportional * 100.0;
            }
            result.within_bounds = result.deviation_percent <= config_.gain_tolerance_percent * 100.0;
            result.requirement = "FR-FCC-01";

            results.push_back(result);

            ControlLawTestResult test_result;
            test_result.test_name = axis + "_gain_" + std::to_string(static_cast<int>(phase));
            test_result.test_category = "GainVerification";
            test_result.status = result.within_bounds ? ControlLawBITStatus::PASS : ControlLawBITStatus::FAIL;
            test_result.measured_value = actual.proportional;
            test_result.expected_value = expected.proportional;
            test_result.tolerance = config_.gain_tolerance_percent;
            test_result.within_tolerance = result.within_bounds;
            test_result.timestamp = std::chrono::steady_clock::now();
            test_result.requirement_trace = "FR-FCC-01";
            recordTestResult(test_result);
        }
    }

    last_report_.gain_results = results;
    return results;
}

StabilityMetrics FCCControlLawBIT::analyzeStability(const std::string& axis, FlightPhase phase) {
    AP_REQUIREMENT_TRACE("FR-FCC-01", "Analyze stability characteristics for " + axis);

    StabilityMetrics metrics;

    if (!control_law_manager_) {
        return metrics;
    }

    AircraftState test_state = createTestState(phase);
    auto step_input = generateStepInput(5.0, config_.stability_test_samples);

    std::vector<double> response;
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    if (axis == "pitch") {
        response = executePitchTest(test_state, mode, phase, step_input);
    } else if (axis == "roll") {
        mode = AutopilotMode::HEADING_HOLD;
        response = executeRollTest(test_state, mode, phase, step_input);
    } else if (axis == "yaw") {
        mode = AutopilotMode::HEADING_HOLD;
        response = executeYawTest(test_state, mode, phase, step_input);
    }

    if (!response.empty()) {
        double final_value = response.back();
        metrics = computeStepResponseMetrics(response, final_value);
    }

    last_report_.stability_results[axis] = metrics;

    ControlLawTestResult test_result;
    test_result.test_name = axis + "_stability_phase_" + std::to_string(static_cast<int>(phase));
    test_result.test_category = "StabilityAnalysis";
    test_result.status = metrics.meets_requirements ? ControlLawBITStatus::PASS : ControlLawBITStatus::FAIL;
    test_result.measured_value = metrics.phase_margin_deg;
    test_result.expected_value = config_.stability_phase_margin_min_deg;
    test_result.within_tolerance = metrics.phase_margin_deg >= config_.stability_phase_margin_min_deg;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "FR-FCC-01";
    test_result.description = "Phase margin: " + std::to_string(metrics.phase_margin_deg) +
                              " deg, Gain margin: " + std::to_string(metrics.gain_margin_db) + " dB";
    recordTestResult(test_result);

    return metrics;
}

RateLimitTestResult FCCControlLawBIT::testRateLimiting(const std::string& axis) {
    AP_REQUIREMENT_TRACE("FR-FCC-07", "Test rate limiting for " + axis);

    RateLimitTestResult result;
    result.axis = axis;

    if (!control_law_manager_) {
        result.rate_limited_correctly = false;
        return result;
    }

    double test_rate = 100.0;
    double max_rate = 15.0;
    result.configured_limit = max_rate;
    result.commanded_rate = test_rate;

    auto ramp_input = generateRampInput(test_rate, 100);
    AircraftState test_state = createTestState(FlightPhase::CRUISE);

    std::vector<double> response;
    if (axis == "pitch") {
        response = executePitchTest(test_state, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, ramp_input);
    } else if (axis == "roll") {
        response = executeRollTest(test_state, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, ramp_input);
    } else {
        response = executeYawTest(test_state, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, ramp_input);
    }

    if (response.size() >= 2) {
        std::vector<double> rates;
        for (size_t i = 1; i < response.size(); ++i) {
            double rate = (response[i] - response[i - 1]) / config_.test_dt;
            rates.push_back(std::abs(rate));
        }

        double max_observed = *std::max_element(rates.begin(), rates.end());
        result.actual_rate = max_observed;

        result.rate_limited_correctly = max_observed <= max_rate * (1.0 + config_.rate_tolerance_percent / 100.0);
        result.no_overshoot = max_observed <= max_rate * 1.1;
    }

    last_report_.rate_limit_results.push_back(result);

    ControlLawTestResult test_result;
    test_result.test_name = axis + "_rate_limiting";
    test_result.test_category = "RateLimiting";
    test_result.status = result.rate_limited_correctly ? ControlLawBITStatus::PASS : ControlLawBITStatus::FAIL;
    test_result.measured_value = result.actual_rate;
    test_result.expected_value = result.configured_limit;
    test_result.within_tolerance = result.rate_limited_correctly;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "FR-FCC-07";
    recordTestResult(test_result);

    return result;
}

AntiWindupTestResult FCCControlLawBIT::testAntiWindup(const std::string& axis) {
    AP_REQUIREMENT_TRACE("FR-FCC-01", "Test anti-windup behavior for " + axis);

    AntiWindupTestResult result;
    result.axis = axis;
    result.integrator_limit = 5.0;

    if (!control_law_manager_) {
        return result;
    }

    size_t saturation_samples = 200;
    std::vector<double> saturation_input(saturation_samples, 30.0);

    AircraftState test_state = createTestState(FlightPhase::CRUISE);

    std::vector<double> response;
    if (axis == "pitch") {
        control_law_manager_->getPitchControlLaw().reset();
        response = executePitchTest(test_state, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, saturation_input);
    } else if (axis == "roll") {
        control_law_manager_->getRollControlLaw().reset();
        response = executeRollTest(test_state, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, saturation_input);
    } else {
        control_law_manager_->getYawControlLaw().reset();
        response = executeYawTest(test_state, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, saturation_input);
    }

    result.saturation_time_sec = saturation_samples * config_.test_dt;

    double max_output = 0.0;
    if (!response.empty()) {
        max_output = *std::max_element(response.begin(), response.end());
    }

    result.integrator_bounded = max_output <= 30.0 * 1.5;

    std::vector<double> release_input(100, 0.0);
    std::vector<double> recovery_response;

    if (axis == "pitch") {
        recovery_response = executePitchTest(test_state, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, release_input);
    } else if (axis == "roll") {
        recovery_response = executeRollTest(test_state, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, release_input);
    } else {
        recovery_response = executeYawTest(test_state, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, release_input);
    }

    size_t recovery_sample = recovery_response.size();
    for (size_t i = 0; i < recovery_response.size(); ++i) {
        if (std::abs(recovery_response[i]) < 1.0) {
            recovery_sample = i;
            break;
        }
    }
    result.recovery_time_sec = recovery_sample * config_.test_dt;
    result.clean_recovery = result.recovery_time_sec < 2.0;

    last_report_.anti_windup_results.push_back(result);

    ControlLawTestResult test_result;
    test_result.test_name = axis + "_anti_windup";
    test_result.test_category = "AntiWindup";
    test_result.status = (result.integrator_bounded && result.clean_recovery) ?
                         ControlLawBITStatus::PASS : ControlLawBITStatus::FAIL;
    test_result.measured_value = result.recovery_time_sec;
    test_result.expected_value = 2.0;
    test_result.within_tolerance = result.clean_recovery;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "FR-FCC-01";
    recordTestResult(test_result);

    return result;
}

CrossCouplingResult FCCControlLawBIT::testCrossCoupling(
    const std::string& primary_axis,
    const std::string& coupled_axis) {

    AP_REQUIREMENT_TRACE("FR-FCC-01", "Test cross-coupling from " + primary_axis + " to " + coupled_axis);

    CrossCouplingResult result;
    result.primary_axis = primary_axis;
    result.coupled_axis = coupled_axis;
    result.max_acceptable_coupling = config_.max_cross_coupling_percent;

    if (!control_law_manager_) {
        return result;
    }

    double input_magnitude = 10.0;
    result.primary_input = input_magnitude;

    auto step_input = generateStepInput(input_magnitude, 50);
    AircraftState test_state = createTestState(FlightPhase::CRUISE);

    std::vector<double> coupled_response;

    if (primary_axis == "pitch") {
        control_law_manager_->getPitchControlLaw().reset();
        control_law_manager_->getRollControlLaw().reset();
        control_law_manager_->getYawControlLaw().reset();

        for (size_t i = 0; i < step_input.size(); ++i) {
            test_state.attitude.pitch = step_input[i];
            ControlCommands commands = control_law_manager_->executeAll(
                test_state, AutopilotMode::ALTITUDE_HOLD, toControlLawPhase(FlightPhase::CRUISE), config_.test_dt);

            if (coupled_axis == "roll") {
                coupled_response.push_back(commands.aileron);
            } else {
                coupled_response.push_back(commands.rudder);
            }
        }
    } else if (primary_axis == "roll") {
        control_law_manager_->getPitchControlLaw().reset();
        control_law_manager_->getRollControlLaw().reset();
        control_law_manager_->getYawControlLaw().reset();

        for (size_t i = 0; i < step_input.size(); ++i) {
            test_state.attitude.roll = step_input[i];
            ControlCommands commands = control_law_manager_->executeAll(
                test_state, AutopilotMode::HEADING_HOLD, toControlLawPhase(FlightPhase::CRUISE), config_.test_dt);

            if (coupled_axis == "pitch") {
                coupled_response.push_back(commands.elevator);
            } else {
                coupled_response.push_back(commands.rudder);
            }
        }
    }

    if (!coupled_response.empty()) {
        double max_coupling = *std::max_element(coupled_response.begin(), coupled_response.end(),
            [](double a, double b) { return std::abs(a) < std::abs(b); });
        result.coupled_output = std::abs(max_coupling);
        result.coupling_ratio = (result.coupled_output / input_magnitude) * 100.0;
        result.within_specification = result.coupling_ratio <= config_.max_cross_coupling_percent;
    }

    last_report_.cross_coupling_results.push_back(result);

    ControlLawTestResult test_result;
    test_result.test_name = primary_axis + "_to_" + coupled_axis + "_coupling";
    test_result.test_category = "CrossCoupling";
    test_result.status = result.within_specification ? ControlLawBITStatus::PASS : ControlLawBITStatus::FAIL;
    test_result.measured_value = result.coupling_ratio;
    test_result.expected_value = config_.max_cross_coupling_percent;
    test_result.within_tolerance = result.within_specification;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "FR-FCC-01";
    recordTestResult(test_result);

    return result;
}

ModeTransitionTestResult FCCControlLawBIT::testModeTransition(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    FlightPhase phase) {

    AP_REQUIREMENT_TRACE("PR-AFDM-02", "Test mode transition smoothness");

    ModeTransitionTestResult result;
    result.from_mode = from_mode;
    result.to_mode = to_mode;
    result.flight_phase = phase;
    result.requirement = "PR-AFDM-02";

    if (!control_law_manager_) {
        return result;
    }

    AircraftState test_state = createTestState(phase);
    control_law_manager_->setFlightPhase(toControlLawPhase(phase));
    control_law_manager_->resetAll();

    std::vector<double> pre_outputs;
    for (int i = 0; i < 20; ++i) {
        ControlCommands commands = control_law_manager_->executeAll(test_state, from_mode, toControlLawPhase(phase), config_.test_dt);
        pre_outputs.push_back(commands.elevator);
    }

    auto transition_start = std::chrono::steady_clock::now();

    std::vector<double> post_outputs;
    double max_transient = 0.0;
    double last_pre_output = pre_outputs.empty() ? 0.0 : pre_outputs.back();

    for (int i = 0; i < 50; ++i) {
        ControlCommands commands = control_law_manager_->executeAll(test_state, to_mode, toControlLawPhase(phase), config_.test_dt);
        post_outputs.push_back(commands.elevator);

        double transient = std::abs(commands.elevator - last_pre_output);
        max_transient = std::max(max_transient, transient);
    }

    auto transition_end = std::chrono::steady_clock::now();
    result.transition_time_ms = std::chrono::duration<double, std::milli>(transition_end - transition_start).count();
    result.max_transient_deg = max_transient;
    result.smooth_transition = max_transient <= config_.max_transition_transient_deg;

    double bumpless_threshold = 2.0;
    result.bumpless_transfer = !post_outputs.empty() &&
                               std::abs(post_outputs[0] - last_pre_output) <= bumpless_threshold;

    last_report_.mode_transition_results.push_back(result);

    ControlLawTestResult test_result;
    test_result.test_name = "mode_transition_" + std::to_string(static_cast<int>(from_mode)) +
                           "_to_" + std::to_string(static_cast<int>(to_mode));
    test_result.test_category = "ModeTransition";
    test_result.status = (result.smooth_transition && result.bumpless_transfer) ?
                         ControlLawBITStatus::PASS : ControlLawBITStatus::FAIL;
    test_result.measured_value = result.max_transient_deg;
    test_result.expected_value = config_.max_transition_transient_deg;
    test_result.within_tolerance = result.smooth_transition;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "PR-AFDM-02";
    recordTestResult(test_result);

    return result;
}

LinearityTestResult FCCControlLawBIT::testLinearity(const std::string& axis) {
    AP_REQUIREMENT_TRACE("FR-FCC-01", "Test linearity for " + axis);

    LinearityTestResult result;
    result.axis = axis;

    if (!control_law_manager_) {
        return result;
    }

    size_t num_points = config_.test_points_per_axis;
    for (size_t i = 0; i < num_points; ++i) {
        double input = -10.0 + (20.0 * i / (num_points - 1));
        result.input_values.push_back(input);
    }

    AircraftState test_state = createTestState(FlightPhase::CRUISE);
    control_law_manager_->setFlightPhase(toControlLawPhase(FlightPhase::CRUISE));

    if (axis == "pitch") {
        control_law_manager_->getPitchControlLaw().reset();
    } else if (axis == "roll") {
        control_law_manager_->getRollControlLaw().reset();
    } else {
        control_law_manager_->getYawControlLaw().reset();
    }

    for (double input : result.input_values) {
        if (axis == "pitch") {
            test_state.attitude.pitch = input;
        } else if (axis == "roll") {
            test_state.attitude.roll = input;
        } else {
            test_state.sideslip_angle = input;
        }

        ControlCommands commands = control_law_manager_->executeAll(
            test_state, AutopilotMode::ALTITUDE_HOLD, toControlLawPhase(FlightPhase::CRUISE), config_.test_dt);

        if (axis == "pitch") {
            result.output_values.push_back(commands.elevator);
        } else if (axis == "roll") {
            result.output_values.push_back(commands.aileron);
        } else {
            result.output_values.push_back(commands.rudder);
        }
    }

    result.linearity_error_percent = calculateLinearityError(result.input_values, result.output_values);

    double sum_xy = 0, sum_x = 0, sum_y = 0, sum_x2 = 0, sum_y2 = 0;
    size_t n = result.input_values.size();
    for (size_t i = 0; i < n; ++i) {
        sum_x += result.input_values[i];
        sum_y += result.output_values[i];
        sum_xy += result.input_values[i] * result.output_values[i];
        sum_x2 += result.input_values[i] * result.input_values[i];
        sum_y2 += result.output_values[i] * result.output_values[i];
    }

    double denom = std::sqrt((n * sum_x2 - sum_x * sum_x) * (n * sum_y2 - sum_y * sum_y));
    if (denom > 1e-10) {
        result.correlation_coefficient = (n * sum_xy - sum_x * sum_y) / denom;
    }

    result.meets_linearity_spec = result.linearity_error_percent <= config_.max_linearity_error_percent;

    last_report_.linearity_results.push_back(result);

    ControlLawTestResult test_result;
    test_result.test_name = axis + "_linearity";
    test_result.test_category = "Linearity";
    test_result.status = result.meets_linearity_spec ? ControlLawBITStatus::PASS : ControlLawBITStatus::FAIL;
    test_result.measured_value = result.linearity_error_percent;
    test_result.expected_value = config_.max_linearity_error_percent;
    test_result.within_tolerance = result.meets_linearity_spec;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "FR-FCC-01";
    recordTestResult(test_result);

    return result;
}

ControlLawTestResult FCCControlLawBIT::testEnvelopeProtectionIntegration() {
    AP_REQUIREMENT_TRACE("FR-FEP-05", "Test envelope protection integration");

    ControlLawTestResult result;
    result.test_name = "envelope_protection_integration";
    result.test_category = "EnvelopeProtection";
    result.timestamp = std::chrono::steady_clock::now();
    result.requirement_trace = "FR-FEP-05";

    if (!control_law_manager_) {
        result.status = ControlLawBITStatus::INCONCLUSIVE;
        result.failure_detail = "Control law manager not available";
        return result;
    }

    AircraftState test_state = createTestState(FlightPhase::CRUISE);
    test_state.angle_of_attack = 15.0;
    test_state.airspeed = 120.0;

    control_law_manager_->setFlightPhase(toControlLawPhase(FlightPhase::CRUISE));
    control_law_manager_->resetAll();

    ControlCommands commands = control_law_manager_->executeAll(
        test_state, AutopilotMode::ALTITUDE_HOLD, toControlLawPhase(FlightPhase::CRUISE), config_.test_dt);

    const double MAX_PITCH_COMMAND = 25.0;
    bool pitch_limited = std::abs(commands.elevator) <= MAX_PITCH_COMMAND;

    const double MAX_ROLL_COMMAND = 20.0;
    bool roll_limited = std::abs(commands.aileron) <= MAX_ROLL_COMMAND;

    result.within_tolerance = pitch_limited && roll_limited;
    result.status = result.within_tolerance ? ControlLawBITStatus::PASS : ControlLawBITStatus::FAIL;
    result.description = "Envelope protection limits control outputs appropriately";

    if (!result.within_tolerance) {
        result.failure_detail = "Control outputs exceeded envelope limits";
    }

    recordTestResult(result);
    return result;
}

ControlLawBITReport FCCControlLawBIT::executeFullBIT() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Execute full control law BIT suite");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Executing full FCC Control Law BIT");

    auto start_time = std::chrono::steady_clock::now();

    last_report_ = ControlLawBITReport{};
    last_report_.report_timestamp = std::chrono::system_clock::now();
    last_report_.report_id = "CL-BIT-" + std::to_string(++report_id_counter_);
    last_report_.dal = DAL::A;

    if (!initialized_ || !control_law_manager_) {
        last_report_.overall_status = ControlLawBITStatus::FAIL;
        last_report_.certification_summary = "BIT system not properly initialized";
        return last_report_;
    }

    if (config_.enable_gain_verification) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running gain verification tests");
        verifyGainTables();
    }

    if (config_.enable_stability_analysis) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running stability analysis");
        for (const auto& axis : {"pitch", "roll", "yaw"}) {
            analyzeStability(axis, FlightPhase::CRUISE);
        }
    }

    if (config_.enable_rate_limit_tests) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running rate limit tests");
        for (const auto& axis : {"pitch", "roll", "yaw"}) {
            testRateLimiting(axis);
        }
    }

    if (config_.enable_anti_windup_tests) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running anti-windup tests");
        for (const auto& axis : {"pitch", "roll", "yaw"}) {
            testAntiWindup(axis);
        }
    }

    if (config_.enable_cross_coupling_tests) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running cross-coupling tests");
        testCrossCoupling("pitch", "roll");
        testCrossCoupling("pitch", "yaw");
        testCrossCoupling("roll", "pitch");
        testCrossCoupling("roll", "yaw");
    }

    if (config_.enable_mode_transition_tests) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running mode transition tests");
        for (size_t i = 0; i < config_.test_modes.size(); ++i) {
            for (size_t j = i + 1; j < config_.test_modes.size(); ++j) {
                testModeTransition(config_.test_modes[i], config_.test_modes[j], FlightPhase::CRUISE);
            }
        }
    }

    if (config_.enable_linearity_tests) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running linearity tests");
        for (const auto& axis : {"pitch", "roll", "yaw"}) {
            testLinearity(axis);
        }
    }

    if (config_.enable_envelope_integration_tests) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running envelope protection integration test");
        testEnvelopeProtectionIntegration();
    }

    auto end_time = std::chrono::steady_clock::now();
    last_report_.execution_time_ms =
        std::chrono::duration<double, std::milli>(end_time - start_time).count();

    if (last_report_.failed_tests > 0) {
        last_report_.overall_status = ControlLawBITStatus::FAIL;
    } else if (last_report_.warning_tests > 0) {
        last_report_.overall_status = ControlLawBITStatus::WARNING;
    } else {
        last_report_.overall_status = ControlLawBITStatus::PASS;
    }

    last_report_.meets_dal_requirements = (last_report_.overall_status != ControlLawBITStatus::FAIL);

    for (const auto& result : last_report_.all_results) {
        if (result.status == ControlLawBITStatus::FAIL) {
            last_report_.non_compliant_requirements.push_back(result.requirement_trace);
        }
    }

    last_report_.certification_summary = generateCertificationReport(last_report_);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC Control Law BIT completed in " + std::to_string(last_report_.execution_time_ms) +
                " ms. Status: " + (last_report_.overall_status == ControlLawBITStatus::PASS ? "PASS" : "FAIL"));

    AP_RECORD_METRIC(MetricType::EXECUTION_TIME, last_report_.execution_time_ms,
                     MetricUnit::MILLISECONDS, "FCCControlLawBIT", "fullBIT");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS,
                     last_report_.overall_status == ControlLawBITStatus::PASS ? 1.0 : 0.0,
                     MetricUnit::BOOLEAN, "FCCControlLawBIT", "bitResult");

    if (completion_callback_) {
        completion_callback_(last_report_);
    }

    return last_report_;
}

ControlLawBITReport FCCControlLawBIT::executePowerOnBIT() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Execute power-on control law BIT");

    ControlLawBITConfig power_on_config = config_;
    power_on_config.enable_gain_verification = true;
    power_on_config.enable_stability_analysis = true;
    power_on_config.enable_rate_limit_tests = true;
    power_on_config.enable_anti_windup_tests = false;
    power_on_config.enable_cross_coupling_tests = false;
    power_on_config.enable_mode_transition_tests = false;
    power_on_config.enable_linearity_tests = true;
    power_on_config.enable_envelope_integration_tests = true;
    power_on_config.test_phases = {FlightPhase::CRUISE};
    power_on_config.test_points_per_axis = 5;
    power_on_config.stability_test_samples = 200;

    ControlLawBITConfig saved_config = config_;
    config_ = power_on_config;

    ControlLawBITReport report = executeFullBIT();

    config_ = saved_config;

    return report;
}

ControlLawBITReport FCCControlLawBIT::executeContinuousBIT() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Execute continuous monitoring BIT");

    ControlLawBITConfig continuous_config = config_;
    continuous_config.enable_gain_verification = false;
    continuous_config.enable_stability_analysis = false;
    continuous_config.enable_rate_limit_tests = true;
    continuous_config.enable_anti_windup_tests = false;
    continuous_config.enable_cross_coupling_tests = false;
    continuous_config.enable_mode_transition_tests = false;
    continuous_config.enable_linearity_tests = false;
    continuous_config.enable_envelope_integration_tests = true;
    continuous_config.test_phases = {FlightPhase::CRUISE};
    continuous_config.test_points_per_axis = 3;
    continuous_config.stability_test_samples = 50;

    ControlLawBITConfig saved_config = config_;
    config_ = continuous_config;

    ControlLawBITReport report = executeFullBIT();

    config_ = saved_config;

    return report;
}

std::string FCCControlLawBIT::generateCertificationReport(const ControlLawBITReport& report) const {
    std::ostringstream ss;

    ss << "FCC Control Law Built In Test Certification Report\n";
    ss << "====================================================\n\n";

    ss << "Report ID: " << report.report_id << "\n";
    ss << "Timestamp: " << std::chrono::system_clock::to_time_t(report.report_timestamp) << "\n";
    ss << "DAL: " << (report.dal == DAL::A ? "A" : "B") << "\n\n";

    ss << "Overall Status: ";
    switch (report.overall_status) {
        case ControlLawBITStatus::PASS: ss << "PASS\n"; break;
        case ControlLawBITStatus::FAIL: ss << "FAIL\n"; break;
        case ControlLawBITStatus::WARNING: ss << "WARNING\n"; break;
        default: ss << "INCONCLUSIVE\n"; break;
    }

    ss << "\nTest Summary:\n";
    ss << "  Total Tests: " << report.total_tests << "\n";
    ss << "  Passed: " << report.passed_tests << "\n";
    ss << "  Failed: " << report.failed_tests << "\n";
    ss << "  Warnings: " << report.warning_tests << "\n";
    ss << "  Execution Time: " << std::fixed << std::setprecision(2)
       << report.execution_time_ms << " ms\n\n";

    ss << "Requirement Coverage:\n";
    ss << "  DR-FCC-06: BIT capabilities for power up and continuous monitoring\n";
    ss << "  FR-FCC-01: Real time control algorithms verification\n";
    ss << "  FR-FCC-07: Control surface limit verification\n";
    ss << "  PR-AFDM-02: Mode transition smoothness verification\n\n";

    if (!report.gain_results.empty()) {
        ss << "Gain Verification Results:\n";
        for (const auto& result : report.gain_results) {
            ss << "  " << result.gain_name << " (Phase " << static_cast<int>(result.phase) << "): "
               << (result.within_bounds ? "PASS" : "FAIL")
               << " (deviation: " << std::fixed << std::setprecision(2)
               << result.deviation_percent << "%)\n";
        }
        ss << "\n";
    }

    if (!report.stability_results.empty()) {
        ss << "Stability Analysis Results:\n";
        for (const auto& [axis, metrics] : report.stability_results) {
            ss << "  " << axis << ":\n";
            ss << "    Phase Margin: " << std::fixed << std::setprecision(1)
               << metrics.phase_margin_deg << " deg\n";
            ss << "    Gain Margin: " << metrics.gain_margin_db << " dB\n";
            ss << "    Overshoot: " << metrics.overshoot_percent << "%\n";
            ss << "    Settling Time: " << metrics.settling_time_sec << " sec\n";
            ss << "    Status: " << (metrics.meets_requirements ? "PASS" : "FAIL") << "\n";
        }
        ss << "\n";
    }

    if (!report.non_compliant_requirements.empty()) {
        ss << "Non-Compliant Requirements:\n";
        for (const auto& req : report.non_compliant_requirements) {
            ss << "  - " << req << "\n";
        }
        ss << "\n";
    }

    ss << "DAL Requirements Met: " << (report.meets_dal_requirements ? "YES" : "NO") << "\n";

    return ss.str();
}

const ControlLawBITReport& FCCControlLawBIT::getLastReport() const {
    return last_report_;
}

void FCCControlLawBIT::setBITCompleteCallback(
    std::function<void(const ControlLawBITReport&)> callback) {
    completion_callback_ = callback;
}

} // namespace ap
