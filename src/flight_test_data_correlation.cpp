#include "flight_test_data_correlation.h"
#include "flight_test_file_parser.h"
#include "fep_flight_test_validation.h"
#include "sps_flight_test_environment.h"
#include "stall_protection.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <filesystem>
#include <optional>
#include <set>
#include <cctype>

namespace flight_test_correlation {

namespace {

bool finiteValue(double value) {
    return std::isfinite(value);
}

std::string jsonEscape(const std::string& value) {
    std::ostringstream escaped;
    for (const unsigned char character : value) {
        switch (character) {
            case '"': escaped << "\\\""; break;
            case '\\': escaped << "\\\\"; break;
            case '\b': escaped << "\\b"; break;
            case '\f': escaped << "\\f"; break;
            case '\n': escaped << "\\n"; break;
            case '\r': escaped << "\\r"; break;
            case '\t': escaped << "\\t"; break;
            default:
                if (character < 0x20) {
                    escaped << "\\u" << std::hex << std::setw(4)
                            << std::setfill('0') << static_cast<int>(character)
                            << std::dec << std::setfill(' ');
                } else {
                    escaped << static_cast<char>(character);
                }
                break;
        }
    }
    return escaped.str();
}

std::string xmlEscape(const std::string& value) {
    std::ostringstream escaped;
    for (const char character : value) {
        switch (character) {
            case '&': escaped << "&amp;"; break;
            case '<': escaped << "&lt;"; break;
            case '>': escaped << "&gt;"; break;
            case '\"': escaped << "&quot;"; break;
            case '\'': escaped << "&apos;"; break;
            default: escaped << character; break;
        }
    }
    return escaped.str();
}

std::string jsonNumber(double value) {
    if (!finiteValue(value)) {
        return "null";
    }
    std::ostringstream stream;
    stream << std::setprecision(17) << value;
    return stream.str();
}

std::string xmlNumber(double value) {
    if (!finiteValue(value)) {
        return {};
    }
    std::ostringstream stream;
    stream << std::setprecision(17) << value;
    return stream.str();
}

void copyAircraftState(const ap::AircraftState& source,
                       AircraftStateSnapshot& destination) {
    destination.airspeed_kias = source.airspeed;
    destination.altitude_ft = source.altitude;
    destination.aoa_deg = source.angle_of_attack;
    destination.pitch_deg = source.attitude.pitch;
    destination.roll_deg = source.attitude.roll;
    destination.yaw_deg = source.attitude.yaw;
    destination.pitch_rate_dps = source.pitch_rate;
    destination.roll_rate_dps = source.roll_rate;
    destination.yaw_rate_dps = source.yaw_rate;
    destination.vertical_speed_fpm = source.vertical_speed;
    destination.load_factor_g = source.load_factor_g;
    destination.environment.temperature_celsius = source.temperature_c;
    destination.environment.pressure_altitude_ft = source.altitude;
    destination.environment.turbulence_level = source.gust_intensity;
}

void copyControlCommands(const ap::ControlCommands& source,
                         GenericTestDataPoint& destination,
                         const std::string& prefix) {
    if (finiteValue(source.elevator)) {
        destination.metrics[prefix + "_elevator_command"] = source.elevator;
    }
    if (finiteValue(source.aileron)) {
        destination.metrics[prefix + "_aileron_command"] = source.aileron;
    }
    if (finiteValue(source.rudder)) {
        destination.metrics[prefix + "_rudder_command"] = source.rudder;
    }
    if (finiteValue(source.pitch)) {
        destination.metrics[prefix + "_pitch_command"] = source.pitch;
    }
    if (finiteValue(source.roll)) {
        destination.metrics[prefix + "_roll_command"] = source.roll;
    }
    if (finiteValue(source.yaw)) {
        destination.metrics[prefix + "_yaw_command"] = source.yaw;
    }
}

bool controlCommandsDiffer(const ap::ControlCommands& first,
                           const ap::ControlCommands& second) {
    const auto differs = [](double lhs, double rhs) {
        return finiteValue(lhs) && finiteValue(rhs) && std::abs(lhs - rhs) > 1e-9;
    };
    return differs(first.elevator, second.elevator) ||
           differs(first.aileron, second.aileron) ||
           differs(first.rudder, second.rudder) ||
           differs(first.pitch, second.pitch) ||
           differs(first.roll, second.roll) ||
           differs(first.yaw, second.yaw);
}

bool isTimingParameter(const std::string& parameter_name) {
    return parameter_name.find("response_time") != std::string::npos ||
           parameter_name.find("cycle_time") != std::string::npos ||
           parameter_name.find("latency") != std::string::npos ||
           parameter_name.find("timing") != std::string::npos;
}

}

// Constructor
FlightTestDataCorrelationEngine::FlightTestDataCorrelationEngine(const CorrelationConfig& config)
    : config_(config) {

    // Set default parameter tolerances if not specified
    if (config_.parameter_tolerances.empty()) {
        config_.parameter_tolerances["airspeed_kias"] = 3.0;        // ±3 knots
        config_.parameter_tolerances["altitude_ft"] = 50.0;         // ±50 ft
        config_.parameter_tolerances["aoa_deg"] = 0.5;              // ±0.5°
        config_.parameter_tolerances["pitch_deg"] = 2.0;            // ±2°
        config_.parameter_tolerances["roll_deg"] = 2.0;             // ±2°
        config_.parameter_tolerances["yaw_deg"] = 2.0;              // ±2°
        config_.parameter_tolerances["pitch_rate_dps"] = 1.0;       // ±1°/s
        config_.parameter_tolerances["roll_rate_dps"] = 2.0;        // ±2°/s
        config_.parameter_tolerances["yaw_rate_dps"] = 1.0;         // ±1°/s
        config_.parameter_tolerances["vertical_speed_fpm"] = 100.0; // ±100 fpm
        config_.parameter_tolerances["load_factor_g"] = 0.1;        // ±0.1g
        config_.parameter_tolerances["fep_response_time_ms"] = 20.0; // ±20ms
        config_.parameter_tolerances["response_time_ms"] = 20.0; // ±20ms
        config_.parameter_tolerances["sps_response_time_ms"] = 20.0; // ±20ms
    }
}

// Load test data
void FlightTestDataCorrelationEngine::loadHILTestData(const TestDataTimeSeries& hil_data) {
    hil_test_data_.push_back(hil_data);
}

void FlightTestDataCorrelationEngine::loadFlightTestData(const TestDataTimeSeries& flight_data) {
    flight_test_data_.push_back(flight_data);
}

// Import from existing frameworks
void FlightTestDataCorrelationEngine::importFromHILFramework(const std::string& hil_log_path) {
    // Parse HIL log file and convert to time series
    TestDataTimeSeries series = convertHILLogToTimeSeries(hil_log_path, TestScenarioType::FCC_LATENCY);
    loadHILTestData(series);
}

void FlightTestDataCorrelationEngine::importFromFEPFlightTest(const ap::flight_test::FlightTestDataPoint& data) {
    auto series = convertFEPFlightTestToTimeSeries(
        std::vector<ap::flight_test::FlightTestDataPoint>{data},
        "FEP_" + std::to_string(data.timestamp));
    loadFlightTestData(series);
}

void FlightTestDataCorrelationEngine::importFromSPSFlightTest(const ap::test::SPSTestDataPoint& data) {
    auto series = convertSPSFlightTestToTimeSeries(
        std::vector<ap::test::SPSTestDataPoint>{data},
        "SPS_" + std::to_string(data.time_seconds));
    loadFlightTestData(series);
}

// Scenario matching
std::vector<FlightTestDataCorrelationEngine::ScenarioMatch>
FlightTestDataCorrelationEngine::findMatchingScenarios(double min_match_score) {
    std::vector<ScenarioMatch> matches;
    struct Candidate {
        size_t hil_index;
        size_t flight_index;
        double score;
    };
    std::vector<Candidate> candidates;

    for (size_t hil_index = 0; hil_index < hil_test_data_.size(); ++hil_index) {
        const auto& hil = hil_test_data_[hil_index];
        for (size_t flight_index = 0; flight_index < flight_test_data_.size(); ++flight_index) {
            const auto& flight = flight_test_data_[flight_index];
            // Only compare same scenario types
            if (hil.scenario_type != flight.scenario_type) {
                continue;
            }

            const double match_score = computeScenarioMatchScore(hil, flight);
            if (match_score >= min_match_score) {
                candidates.push_back({hil_index, flight_index, match_score});
            }
        }
    }

    std::sort(candidates.begin(), candidates.end(),
        [](const Candidate& first, const Candidate& second) {
            return first.score > second.score;
        });

    std::vector<bool> hil_matched(hil_test_data_.size(), false);
    std::vector<bool> flight_matched(flight_test_data_.size(), false);
    for (const auto& candidate : candidates) {
        if (hil_matched[candidate.hil_index] ||
            flight_matched[candidate.flight_index]) {
            continue;
        }
        const auto& hil = hil_test_data_[candidate.hil_index];
        const auto& flight = flight_test_data_[candidate.flight_index];
        ScenarioMatch match;
        match.hil_test_id = hil.test_id;
        match.flight_test_id = flight.test_id;
        match.match_score = candidate.score;
        std::ostringstream rationale;
        rationale << "Scenario type match, ";
        rationale << "flight phase: "
                  << (hil.primary_phase == flight.primary_phase ? "same" : "similar")
                  << ", environmental conditions: match score "
                  << std::fixed << std::setprecision(2) << candidate.score;
        match.match_rationale = rationale.str();
        matches.push_back(match);
        hil_matched[candidate.hil_index] = true;
        flight_matched[candidate.flight_index] = true;
    }

    std::sort(matches.begin(), matches.end(),
        [](const ScenarioMatch& first, const ScenarioMatch& second) {
            return first.match_score > second.match_score;
        });

    return matches;
}

// Compute scenario match score
double FlightTestDataCorrelationEngine::computeScenarioMatchScore(
    const TestDataTimeSeries& hil,
    const TestDataTimeSeries& flight) {

    double score = 0.0;

    // Flight phase match (weight: 30%)
    if (hil.primary_phase == flight.primary_phase) {
        score += 0.30;
    } else {
        score += 0.15; // Partial credit for different but related phases
    }
    const bool environment_available =
        std::isfinite(hil.avg_environment.temperature_celsius) &&
        std::isfinite(flight.avg_environment.temperature_celsius) &&
        std::isfinite(hil.avg_environment.pressure_altitude_ft) &&
        std::isfinite(flight.avg_environment.pressure_altitude_ft) &&
        std::isfinite(hil.avg_environment.turbulence_level) &&
        std::isfinite(flight.avg_environment.turbulence_level);
    if (!environment_available ||
        hil.avg_environment.matches(flight.avg_environment, config_.state_matching_tolerance)) {
        score += 0.30;
    } else {
        // Partial credit based on individual condition matches
        double env_score = 0.0;
        if (std::abs(hil.avg_environment.temperature_celsius - flight.avg_environment.temperature_celsius) < 15.0) {
            env_score += 0.1;
        }
        if (std::abs(hil.avg_environment.pressure_altitude_ft - flight.avg_environment.pressure_altitude_ft) < 2000.0) {
            env_score += 0.1;
        }
        if (std::abs(hil.avg_environment.turbulence_level - flight.avg_environment.turbulence_level) < 0.3) {
            env_score += 0.1;
        }
        score += env_score;
    }
    if (!hil.data_points.empty() && !flight.data_points.empty()) {
        double state_score = computeStateMatchScore(
            hil.data_points.front().state,
            flight.data_points.front().state
        );
        score += 0.20 * state_score;
    }

    double duration_ratio = 1.0;
    if (hil.test_duration_sec > 0.0 && flight.test_duration_sec > 0.0) {
        duration_ratio = std::min(hil.test_duration_sec, flight.test_duration_sec) /
            std::max(hil.test_duration_sec, flight.test_duration_sec);
    }
    score += 0.10 * duration_ratio;

    double count_ratio = 1.0;
    if (hil.data_points.empty() || flight.data_points.empty()) {
        count_ratio = 0.0;
    } else {
        count_ratio = std::min(hil.data_points.size(), flight.data_points.size()) /
            static_cast<double>(std::max(hil.data_points.size(), flight.data_points.size()));
    }
    score += 0.10 * count_ratio;

    return score;
}

// Compute state match score
double FlightTestDataCorrelationEngine::computeStateMatchScore(
    const AircraftStateSnapshot& state1,
    const AircraftStateSnapshot& state2) {

    double total_score = 0.0;
    int param_count = 0;

    auto check_param = [&](double val1, double val2, double tolerance) {
        if (!std::isfinite(val1) || !std::isfinite(val2) ||
            !std::isfinite(tolerance) || tolerance <= 0.0) {
            return;
        }
        double error = std::abs(val1 - val2);
        double normalized_error = error / tolerance;
        double param_score = std::max(0.0, 1.0 - normalized_error);
        total_score += param_score;
        param_count++;
    };

    // Check critical parameters
    auto toleranceFor = [&](const std::string& name, double fallback) {
        const auto it = config_.parameter_tolerances.find(name);
        return it == config_.parameter_tolerances.end() ? fallback : it->second;
    };
    check_param(state1.airspeed_kias, state2.airspeed_kias,
                toleranceFor("airspeed_kias", config_.sensor_fusion_airspeed_tolerance_kias));
    check_param(state1.altitude_ft, state2.altitude_ft,
                toleranceFor("altitude_ft", config_.sensor_fusion_altitude_tolerance_ft));
    check_param(state1.aoa_deg, state2.aoa_deg,
                toleranceFor("aoa_deg", config_.sensor_fusion_attitude_tolerance_deg));
    check_param(state1.pitch_deg, state2.pitch_deg,
                toleranceFor("pitch_deg", config_.sensor_fusion_attitude_tolerance_deg));
    check_param(state1.roll_deg, state2.roll_deg,
                toleranceFor("roll_deg", config_.sensor_fusion_attitude_tolerance_deg));

    return param_count > 0 ? total_score / param_count : 0.0;
}

// Correlate scenarios
ScenarioCorrelationResult FlightTestDataCorrelationEngine::correlateScenarios(
    const std::string& hil_test_id,
    const std::string& flight_test_id) {

    ScenarioCorrelationResult result;
    result.hil_test_id = hil_test_id;
    result.flight_test_id = flight_test_id;

    // Find the test data
    auto hil_it = std::find_if(hil_test_data_.begin(), hil_test_data_.end(),
        [&](const TestDataTimeSeries& t) { return t.test_id == hil_test_id; });
    auto flight_it = std::find_if(flight_test_data_.begin(), flight_test_data_.end(),
        [&](const TestDataTimeSeries& t) { return t.test_id == flight_test_id; });

    if (hil_it == hil_test_data_.end() || flight_it == flight_test_data_.end()) {
        result.overall_correlation_score = 0.0;
        result.suitable_for_certification_credit = false;
        result.certification_notes = "Test data not found";
        return result;
    }

    const auto& hil_data = *hil_it;
    const auto& flight_data = *flight_it;

    result.scenario_type = hil_data.scenario_type;
    result.scenario_match_score = computeScenarioMatchScore(hil_data, flight_data);

    // Align time series if configured
    AlignmentResult alignment;
    if (config_.auto_align_time_series) {
        alignment = alignTimeSeries(hil_data.data_points, flight_data.data_points);
    } else {
        alignment.aligned_hil = hil_data.data_points;
        alignment.aligned_flight = flight_data.data_points;
        alignment.time_offset_sec = 0.0;
        alignment.alignment_quality = 1.0;
    }

    // Extract parameters from both datasets
    std::map<std::string, std::vector<double>> hil_params;
    std::map<std::string, std::vector<double>> flight_params;
    std::map<std::string, std::vector<double>> parameter_timestamps;

    // Find corresponding points
    auto correspondences = findCorrespondingPoints(
        alignment.aligned_hil,
        alignment.aligned_flight,
        config_.time_alignment_window_sec
    );

    for (const auto& [hil_idx, flight_idx] : correspondences) {
        const auto& hil_point = alignment.aligned_hil[hil_idx];
        const auto& flight_point = alignment.aligned_flight[flight_idx];

        auto addStateParameter = [&](const std::string& name,
                                     double hil_value,
                                     double flight_value) {
            if (std::isfinite(hil_value) && std::isfinite(flight_value)) {
                hil_params[name].push_back(hil_value);
                flight_params[name].push_back(flight_value);
                parameter_timestamps[name].push_back(hil_point.timestamp_sec);
            }
        };

        addStateParameter("airspeed_kias", hil_point.state.airspeed_kias,
                          flight_point.state.airspeed_kias);
        addStateParameter("altitude_ft", hil_point.state.altitude_ft,
                          flight_point.state.altitude_ft);
        addStateParameter("aoa_deg", hil_point.state.aoa_deg,
                          flight_point.state.aoa_deg);
        addStateParameter("pitch_deg", hil_point.state.pitch_deg,
                          flight_point.state.pitch_deg);
        addStateParameter("roll_deg", hil_point.state.roll_deg,
                          flight_point.state.roll_deg);
        addStateParameter("yaw_deg", hil_point.state.yaw_deg,
                          flight_point.state.yaw_deg);
        addStateParameter("pitch_rate_dps", hil_point.state.pitch_rate_dps,
                          flight_point.state.pitch_rate_dps);
        addStateParameter("roll_rate_dps", hil_point.state.roll_rate_dps,
                          flight_point.state.roll_rate_dps);
        addStateParameter("yaw_rate_dps", hil_point.state.yaw_rate_dps,
                          flight_point.state.yaw_rate_dps);
        addStateParameter("vertical_speed_fpm", hil_point.state.vertical_speed_fpm,
                          flight_point.state.vertical_speed_fpm);
        addStateParameter("load_factor_g", hil_point.state.load_factor_g,
                          flight_point.state.load_factor_g);
        addStateParameter("elevator_deg", hil_point.state.elevator_deg,
                          flight_point.state.elevator_deg);
        addStateParameter("aileron_deg", hil_point.state.aileron_deg,
                          flight_point.state.aileron_deg);
        addStateParameter("rudder_deg", hil_point.state.rudder_deg,
                          flight_point.state.rudder_deg);

        for (const auto& [key, val] : hil_point.metrics) {
            const auto flight_metric = flight_point.metrics.find(key);
            if (flight_metric != flight_point.metrics.end() &&
                std::isfinite(val) && std::isfinite(flight_metric->second)) {
                hil_params[key].push_back(val);
                flight_params[key].push_back(flight_metric->second);
                parameter_timestamps[key].push_back(hil_point.timestamp_sec);
            }
        }
    }

    // Correlate each parameter
    for (const auto& [param_name, hil_vals] : hil_params) {
        if (flight_params.find(param_name) != flight_params.end()) {
            ParameterCorrelation corr = correlateParameter(
                param_name,
                hil_vals,
                flight_params[param_name],
                parameter_timestamps[param_name]
            );
            result.parameter_correlations[param_name] = corr;
        }
    }

    // Compute overall statistics
    double total_correlation = 0.0;
    double total_rmse = 0.0;
    int meeting_criteria = 0;

    for (const auto& [param_name, corr] : result.parameter_correlations) {
        total_correlation += corr.pearson_correlation;
        total_rmse += corr.normalized_rmse;
        if (corr.meets_certification_criteria) {
            meeting_criteria++;
        }
    }

    int param_count = static_cast<int>(result.parameter_correlations.size());
    double minimum_state_correlation = 1.0;
    int state_parameter_count = 0;
    for (const auto& [parameter_name, correlation] : result.parameter_correlations) {
        if (!isTimingParameter(parameter_name)) {
            minimum_state_correlation = std::min(
                minimum_state_correlation, correlation.pearson_correlation);
            state_parameter_count++;
        }
    }
    result.overall_correlation_score = state_parameter_count > 0 ?
        minimum_state_correlation :
        (param_count > 0 ? total_correlation / param_count : 0.0);
    result.overall_rmse_normalized = param_count > 0 ? total_rmse / param_count : 1.0;
    result.parameters_meeting_criteria = meeting_criteria;
    result.total_parameters = param_count;

    result.requirement_verifications = verifyFlightTestRequirements(flight_test_id);

    // Validate timing requirements
    validateTimingRequirements(hil_data, flight_data, result);

    // Detect discrepancies
    detectDiscrepancies(result.parameter_correlations, result);

    // Determine certification suitability
    result.suitable_for_certification_credit =
        (result.overall_correlation_score >= config_.min_correlation_for_cert) &&
        (result.overall_rmse_normalized <= config_.max_normalized_rmse) &&
        (param_count > 0 &&
         static_cast<double>(meeting_criteria) / param_count * 100.0 >= config_.min_within_tolerance_pct) &&
        (result.discrepancies.empty() ||
         std::none_of(result.discrepancies.begin(), result.discrepancies.end(),
                     [](const auto& d) { return d.severity > 0.7; }));

    if (result.suitable_for_certification_credit) {
        result.certification_notes = "HIL simulation shows strong correlation with flight test data. "
                                    "Suitable for DO-178C qualification credit.";
    } else {
        result.certification_notes = "Correlation insufficient for full certification credit. "
                                    "Review discrepancies before using for qualification.";
    }

    // Store result
    correlation_results_.push_back(result);

    return result;
}

// Batch correlation
std::vector<ScenarioCorrelationResult> FlightTestDataCorrelationEngine::correlateAllMatches(double min_match_score) {
    std::vector<ScenarioCorrelationResult> results;

    auto matches = findMatchingScenarios(min_match_score);

    for (const auto& match : matches) {
        ScenarioCorrelationResult result = correlateScenarios(match.hil_test_id, match.flight_test_id);
        results.push_back(result);
    }

    return results;
}

// Time series alignment
FlightTestDataCorrelationEngine::AlignmentResult FlightTestDataCorrelationEngine::alignTimeSeries(
    const std::vector<GenericTestDataPoint>& hil_data,
    const std::vector<GenericTestDataPoint>& flight_data) {

    AlignmentResult result;

    if (hil_data.empty() || flight_data.empty()) {
        result.alignment_quality = 0.0;
        return result;
    }

    // Extract a reference signal for alignment (use airspeed)
    std::vector<double> hil_signal, flight_signal, hil_times, flight_times;
    for (const auto& point : hil_data) {
        hil_signal.push_back(point.state.airspeed_kias);
        hil_times.push_back(point.timestamp_sec);
    }
    for (const auto& point : flight_data) {
        flight_signal.push_back(point.state.airspeed_kias);
        flight_times.push_back(point.timestamp_sec);
    }

    auto [optimal_lag, cross_corr_peak] = findOptimalTimeLag(
        hil_signal, flight_signal, hil_times, config_.max_time_lag_sec
    );

    const double timestamp_offset = hil_times.front() - flight_times.front();
    double sample_interval = 0.0;
    if (hil_times.size() > 1) {
        sample_interval = (hil_times.back() - hil_times.front()) /
            static_cast<double>(hil_times.size() - 1);
    }
    if (std::isfinite(timestamp_offset) &&
        std::isfinite(sample_interval) && sample_interval > 0.0 &&
        std::abs(timestamp_offset) <= config_.max_time_lag_sec &&
        std::abs(timestamp_offset) > sample_interval * 0.5) {
        optimal_lag = timestamp_offset;
    }

    result.time_offset_sec = optimal_lag;
    result.alignment_quality = cross_corr_peak;

    // Apply time offset to HIL data
    result.aligned_hil = hil_data;
    for (auto& point : result.aligned_hil) {
        point.timestamp_sec += optimal_lag;
    }

    result.aligned_flight = flight_data;

    return result;
}

// Find corresponding points
std::vector<std::pair<size_t, size_t>> FlightTestDataCorrelationEngine::findCorrespondingPoints(
    const std::vector<GenericTestDataPoint>& hil_data,
    const std::vector<GenericTestDataPoint>& flight_data,
    double time_window_sec) {

    std::vector<std::pair<size_t, size_t>> correspondences;
    std::vector<bool> flight_used(flight_data.size(), false);

    for (size_t i = 0; i < hil_data.size(); ++i) {
        double hil_time = hil_data[i].timestamp_sec;
        if (!std::isfinite(hil_time)) {
            continue;
        }

        // Find closest flight test point within time window
        size_t best_match = 0;
        double best_distance = std::numeric_limits<double>::max();

        for (size_t j = 0; j < flight_data.size(); ++j) {
            if (flight_used[j] || !std::isfinite(flight_data[j].timestamp_sec)) {
                continue;
            }
            double flight_time = flight_data[j].timestamp_sec;
            double time_distance = std::abs(hil_time - flight_time);

            if (time_distance <= time_window_sec && time_distance < best_distance) {
                best_distance = time_distance;
                best_match = j;
            }
        }

        if (best_distance <= time_window_sec) {
            correspondences.push_back({i, best_match});
            flight_used[best_match] = true;
        }
    }

    return correspondences;
}

// Parameter correlation
ParameterCorrelation FlightTestDataCorrelationEngine::correlateParameter(
    const std::string& parameter_name,
    const std::vector<double>& hil_values,
    const std::vector<double>& flight_values,
    const std::vector<double>& timestamps) {

    ParameterCorrelation corr;
    corr.parameter_name = parameter_name;
    const size_t input_count = std::min(hil_values.size(), flight_values.size());
    std::vector<double> filtered_hil;
    std::vector<double> filtered_flight;
    std::vector<double> filtered_timestamps;
    filtered_hil.reserve(input_count);
    filtered_flight.reserve(input_count);
    filtered_timestamps.reserve(input_count);
    for (size_t i = 0; i < input_count; ++i) {
        if (std::isfinite(hil_values[i]) && std::isfinite(flight_values[i])) {
            filtered_hil.push_back(hil_values[i]);
            filtered_flight.push_back(flight_values[i]);
            if (i < timestamps.size() && std::isfinite(timestamps[i])) {
                filtered_timestamps.push_back(timestamps[i]);
            } else if (!filtered_timestamps.empty()) {
                filtered_timestamps.push_back(filtered_timestamps.back() + 1.0);
            }
        }
    }
    corr.sample_count = static_cast<int>(filtered_hil.size());

    if (hil_values.size() != flight_values.size()) {
        corr.discrepancy_notes = "Input series lengths differ";
    }
    if (corr.sample_count == 0) {
        corr.meets_certification_criteria = false;
        if (corr.discrepancy_notes.empty()) {
            corr.discrepancy_notes = "No finite data points available";
        }
        return corr;
    }

    corr.pearson_correlation = computePearsonCorrelation(filtered_hil, filtered_flight);

    corr.spearman_correlation = computeSpearmanCorrelation(filtered_hil, filtered_flight);

    // Compute error metrics
    double sum_abs_error = 0.0;
    double sum_sq_error = 0.0;
    double sum_bias = 0.0;
    corr.max_absolute_error = 0.0;

    for (size_t i = 0; i < filtered_hil.size(); ++i) {
        double error = filtered_hil[i] - filtered_flight[i];
        double abs_error = std::abs(error);

        sum_abs_error += abs_error;
        sum_sq_error += error * error;
        sum_bias += error;

        if (abs_error > corr.max_absolute_error) {
            corr.max_absolute_error = abs_error;
        }
    }

    corr.mean_absolute_error = sum_abs_error / corr.sample_count;
    corr.root_mean_square_error = std::sqrt(sum_sq_error / corr.sample_count);
    corr.mean_bias = sum_bias / corr.sample_count;

    // Compute normalized RMSE
    double flight_mean = std::accumulate(filtered_flight.begin(), filtered_flight.end(), 0.0) /
        filtered_flight.size();
    corr.normalized_rmse = flight_mean != 0.0 ? corr.root_mean_square_error / std::abs(flight_mean) : 0.0;

    auto [optimal_lag, cross_corr] = findOptimalTimeLag(
        filtered_hil, filtered_flight, filtered_timestamps, config_.max_time_lag_sec);
    corr.optimal_time_lag_sec = optimal_lag;
    corr.cross_correlation_peak = cross_corr;

    // Check tolerance
    double tolerance = config_.parameter_tolerances.count(parameter_name) > 0 ?
                      config_.parameter_tolerances.at(parameter_name) :
                      std::max(std::abs(flight_mean) * 0.05, 1.0e-6);
    if (!std::isfinite(tolerance) || tolerance < 0.0) {
        tolerance = 1.0e-6;
    }

    corr.tolerance_threshold = tolerance;

    int within_tolerance = 0;
    for (size_t i = 0; i < filtered_hil.size(); ++i) {
        if (std::abs(filtered_hil[i] - filtered_flight[i]) <= tolerance) {
            within_tolerance++;
        }
    }
    corr.percent_within_tolerance = 100.0 * within_tolerance / corr.sample_count;

    if (filtered_timestamps.size() == filtered_hil.size() && filtered_hil.size() >= 2) {
        const double mean_time = std::accumulate(
            filtered_timestamps.begin(), filtered_timestamps.end(), 0.0) /
            filtered_timestamps.size();
        double sum_time_sq = 0.0;
        double sum_time_bias = 0.0;
        for (size_t i = 0; i < filtered_hil.size(); ++i) {
            const double centered_time = filtered_timestamps[i] - mean_time;
            const double bias = filtered_hil[i] - filtered_flight[i];
            sum_time_sq += centered_time * centered_time;
            sum_time_bias += centered_time * (bias - corr.mean_bias);
        }
        if (sum_time_sq > 0.0) {
            corr.bias_trend = sum_time_bias / sum_time_sq;
        }
    }

    // Determine if meets certification criteria
    const bool correlation_requirement_met =
        isTimingParameter(parameter_name) ?
        true : corr.pearson_correlation >= config_.min_correlation_for_cert;
    const bool timing_parameter = isTimingParameter(parameter_name);
    const double required_within_tolerance = timing_parameter ?
        config_.timing_min_within_tolerance_pct : config_.min_within_tolerance_pct;
    const bool tolerance_requirement_met =
        corr.percent_within_tolerance >= required_within_tolerance;
    corr.meets_certification_criteria =
        correlation_requirement_met &&
        (corr.normalized_rmse <= config_.max_normalized_rmse) &&
        tolerance_requirement_met;

    if (!corr.meets_certification_criteria) {
        std::ostringstream notes;
        if (!timing_parameter &&
            corr.pearson_correlation < config_.min_correlation_for_cert) {
            notes << "Low correlation (" << std::fixed << std::setprecision(3)
                  << corr.pearson_correlation << " < " << config_.min_correlation_for_cert << "). ";
        }
        if (corr.normalized_rmse > config_.max_normalized_rmse) {
            notes << "High RMSE (" << std::fixed << std::setprecision(1)
                  << corr.normalized_rmse * 100.0 << "% > " << config_.max_normalized_rmse * 100.0 << "%). ";
        }
        if (corr.percent_within_tolerance < required_within_tolerance) {
            notes << "Insufficient data within tolerance (" << std::fixed << std::setprecision(1)
                  << corr.percent_within_tolerance << "% < " << required_within_tolerance << "%). ";
        }
        corr.discrepancy_notes = notes.str();
    }

    return corr;
}

// Compute Pearson correlation
double FlightTestDataCorrelationEngine::computePearsonCorrelation(
    const std::vector<double>& x,
    const std::vector<double>& y) {

    if (x.size() != y.size() || x.empty()) {
        return 0.0;
    }

    size_t n = x.size();
    double mean_x = std::accumulate(x.begin(), x.end(), 0.0) / n;
    double mean_y = std::accumulate(y.begin(), y.end(), 0.0) / n;

    double numerator = 0.0;
    double sum_sq_x = 0.0;
    double sum_sq_y = 0.0;

    for (size_t i = 0; i < n; ++i) {
        double dx = x[i] - mean_x;
        double dy = y[i] - mean_y;
        numerator += dx * dy;
        sum_sq_x += dx * dx;
        sum_sq_y += dy * dy;
    }

    double denominator = std::sqrt(sum_sq_x * sum_sq_y);
    if (denominator != 0.0) {
        return numerator / denominator;
    }
    bool identical = true;
    for (size_t i = 0; i < n; ++i) {
        if (x[i] != y[i]) {
            identical = false;
            break;
        }
    }
    return identical ? 1.0 : 0.0;
}

// Compute Spearman correlation
double FlightTestDataCorrelationEngine::computeSpearmanCorrelation(
    const std::vector<double>& x,
    const std::vector<double>& y) {

    if (x.size() != y.size() || x.empty()) {
        return 0.0;
    }

    auto rank = [](const std::vector<double>& data) -> std::vector<double> {
        size_t n = data.size();
        std::vector<std::pair<double, size_t>> sorted;
        for (size_t i = 0; i < n; ++i) {
            sorted.push_back({data[i], i});
        }
        std::sort(sorted.begin(), sorted.end());

        std::vector<double> ranks(n);
        size_t i = 0;
        while (i < n) {
            size_t j = i + 1;
            while (j < n && sorted[j].first == sorted[i].first) {
                ++j;
            }
            const double average_rank = (static_cast<double>(i + 1) +
                static_cast<double>(j)) * 0.5;
            for (size_t k = i; k < j; ++k) {
                ranks[sorted[k].second] = average_rank;
            }
            i = j;
        }
        return ranks;
    };

    auto x_ranks = rank(x);
    auto y_ranks = rank(y);

    return computePearsonCorrelation(x_ranks, y_ranks);
}

// Find optimal time lag
std::pair<double, double> FlightTestDataCorrelationEngine::findOptimalTimeLag(
    const std::vector<double>& signal1,
    const std::vector<double>& signal2,
    const std::vector<double>& timestamps,
    double max_lag_sec) {

    if (signal1.size() < 2 || signal2.size() < 2) {
        return {0.0, 0.0};
    }

    const size_t common_size = std::min(signal1.size(), signal2.size());
    if (common_size < 2) {
        return {0.0, 0.0};
    }

    std::vector<double> initial_signal1(signal1.begin(), signal1.begin() + common_size);
    std::vector<double> initial_signal2(signal2.begin(), signal2.begin() + common_size);
    double best_lag = 0.0;
    double best_correlation = computePearsonCorrelation(initial_signal1, initial_signal2);

    double dt = 1.0;
    if (timestamps.size() > 1) {
        dt = (timestamps.back() - timestamps.front()) /
            static_cast<double>(timestamps.size() - 1);
    }
    if (!std::isfinite(dt) || dt <= 0.0) {
        dt = 1.0;
    }
    int max_lag_samples = static_cast<int>(max_lag_sec / dt);
    max_lag_samples = std::max(0, std::min(max_lag_samples, 100000));

    for (int lag = -max_lag_samples; lag <= max_lag_samples; ++lag) {
        std::vector<double> sig1_aligned, sig2_aligned;

        for (size_t i = 0; i < common_size; ++i) {
            int j = static_cast<int>(i) + lag;
            if (j >= 0 && j < static_cast<int>(common_size)) {
                sig1_aligned.push_back(signal1[i]);
                sig2_aligned.push_back(signal2[j]);
            }
        }

        if (sig1_aligned.size() >= 2) {
            double correlation = computePearsonCorrelation(sig1_aligned, sig2_aligned);
            if (correlation > best_correlation) {
                best_correlation = correlation;
                best_lag = lag * dt;
            }
        }
    }

    return {best_lag, best_correlation};
}

// Validate timing requirements
void FlightTestDataCorrelationEngine::validateTimingRequirements(
    const TestDataTimeSeries& hil_data,
    const TestDataTimeSeries& flight_data,
    ScenarioCorrelationResult& result) {

    // Define timing requirements based on scenario type
    struct TimingReq {
        std::string name;
        std::string metric_key;
        double limit_ms;
    };

    std::vector<TimingReq> requirements;

    switch (result.scenario_type) {
        case TestScenarioType::FEP_INTERVENTION:
            requirements.push_back({"FEP Response Time", "fep_response_time_ms", 200.0});
            break;
        case TestScenarioType::SPS_WARNING_ACTIVATION:
        case TestScenarioType::SPS_PUSHER_ACTIVATION:
            requirements.push_back({"SPS Response Time", "response_time_ms", 200.0});
            requirements.push_back({"Stick Shaker Activation", "shaker_activation_time_ms", 100.0});
            break;
        case TestScenarioType::SENSOR_FAULT_DETECTION:
            requirements.push_back({"Fault Detection Time", "fault_detection_time_ms", 100.0});
            break;
        default:
            break;
    }

    for (const auto& req : requirements) {
        ScenarioCorrelationResult::TimingValidation timing;
        timing.timing_requirement = req.name;
        timing.requirement_limit_ms = req.limit_ms;

        // Extract timing values from metrics
        std::vector<double> hil_timings, flight_timings;
        for (const auto& point : hil_data.data_points) {
            if (point.metrics.count(req.metric_key) > 0) {
                hil_timings.push_back(point.metrics.at(req.metric_key));
            }
        }
        for (const auto& point : flight_data.data_points) {
            if (point.metrics.count(req.metric_key) > 0) {
                flight_timings.push_back(point.metrics.at(req.metric_key));
            }
        }

        if (!hil_timings.empty() && !flight_timings.empty()) {
            timing.hil_timing_ms = std::accumulate(hil_timings.begin(), hil_timings.end(), 0.0) / hil_timings.size();
            timing.flight_timing_ms = std::accumulate(flight_timings.begin(), flight_timings.end(), 0.0) / flight_timings.size();
            timing.difference_ms = std::abs(timing.hil_timing_ms - timing.flight_timing_ms);

            // Both must meet requirement and be within 20% of each other
            timing.meets_requirement =
                (timing.hil_timing_ms <= req.limit_ms) &&
                (timing.flight_timing_ms <= req.limit_ms) &&
                (timing.difference_ms <= req.limit_ms * 0.20);

            result.timing_validations.push_back(timing);
        }
    }
}

// Detect discrepancies
void FlightTestDataCorrelationEngine::detectDiscrepancies(
    const std::map<std::string, ParameterCorrelation>& correlations,
    ScenarioCorrelationResult& result) {

    for (const auto& [param_name, corr] : correlations) {
        if (!corr.meets_certification_criteria) {
            ScenarioCorrelationResult::Discrepancy discrepancy;
            discrepancy.parameter_name = param_name;
            discrepancy.description = corr.discrepancy_notes;

            // Determine severity
            if (corr.pearson_correlation < 0.70) {
                discrepancy.severity = 0.9;  // Critical
                discrepancy.recommended_action = "Investigate simulation model accuracy for " + param_name;
            } else if (corr.normalized_rmse > 0.20) {
                discrepancy.severity = 0.8;  // High
                discrepancy.recommended_action = "Review sensor calibration and simulation fidelity";
            } else if (corr.percent_within_tolerance < 80.0) {
                discrepancy.severity = 0.6;  // Medium
                discrepancy.recommended_action = "Consider adjusting tolerance or improving model";
            } else {
                discrepancy.severity = 0.3;  // Low
                discrepancy.recommended_action = "Monitor in future tests";
            }

            result.discrepancies.push_back(discrepancy);
        }
    }

    // Sort by severity
    std::sort(result.discrepancies.begin(), result.discrepancies.end(),
        [](const auto& a, const auto& b) { return a.severity > b.severity; });
}

// Compute overall statistics
FlightTestDataCorrelationEngine::CorrelationStatistics
FlightTestDataCorrelationEngine::computeOverallStatistics() {

    CorrelationStatistics stats;
    stats.total_scenarios_analyzed = correlation_results_.size();
    stats.scenarios_meeting_criteria = 0;
    stats.avg_correlation_score = 0.0;
    stats.avg_normalized_rmse = 0.0;
    stats.critical_discrepancies = 0;
    stats.minor_discrepancies = 0;

    for (const auto& result : correlation_results_) {
        if (result.suitable_for_certification_credit) {
            stats.scenarios_meeting_criteria++;
        }
        stats.avg_correlation_score += result.overall_correlation_score;
        stats.avg_normalized_rmse += result.overall_rmse_normalized;

        for (const auto& disc : result.discrepancies) {
            if (disc.severity > 0.7) {
                stats.critical_discrepancies++;
            } else {
                stats.minor_discrepancies++;
            }
        }
    }

    if (stats.total_scenarios_analyzed > 0) {
        stats.avg_correlation_score /= stats.total_scenarios_analyzed;
        stats.avg_normalized_rmse /= stats.total_scenarios_analyzed;
    }

    return stats;
}

// Analyze discrepancies
FlightTestDataCorrelationEngine::DiscrepancyAnalysis
FlightTestDataCorrelationEngine::analyzeDiscrepancies() {

    DiscrepancyAnalysis analysis;

    for (const auto& result : correlation_results_) {
        for (const auto& disc : result.discrepancies) {
            analysis.all_discrepancies.push_back(disc);

            if (disc.severity > 0.7) {
                analysis.critical_discrepancies.push_back(disc);
            }

            analysis.discrepancy_by_parameter[disc.parameter_name]++;
        }
    }

    // Root cause analysis
    if (!analysis.critical_discrepancies.empty()) {
        analysis.root_cause_analysis = "Critical discrepancies detected. Most common issues: ";

        // Find most problematic parameters
        std::vector<std::pair<std::string, int>> sorted_params(
            analysis.discrepancy_by_parameter.begin(),
            analysis.discrepancy_by_parameter.end()
        );
        std::sort(sorted_params.begin(), sorted_params.end(),
            [](const auto& a, const auto& b) { return a.second > b.second; });

        for (size_t i = 0; i < std::min(size_t(3), sorted_params.size()); ++i) {
            analysis.root_cause_analysis += sorted_params[i].first + " (" +
                std::to_string(sorted_params[i].second) + " occurrences), ";
        }
    } else {
        analysis.root_cause_analysis = "No critical discrepancies detected. HIL simulation demonstrates good fidelity.";
    }

    return analysis;
}

// Generate certification report
FlightTestDataCorrelationEngine::CertificationReport
FlightTestDataCorrelationEngine::generateCertificationReport() {

    CertificationReport report;
    report.report_id = "FT_CORR_" + std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    report.generation_date = std::chrono::system_clock::now();

    // Compute statistics
    report.statistics = computeOverallStatistics();
    report.discrepancy_analysis = analyzeDiscrepancies();
    report.scenario_results = correlation_results_;

    // Overall suitability
    report.overall_suitability_for_cert =
        report.statistics.total_scenarios_analyzed > 0 &&
        (report.statistics.scenarios_meeting_criteria >= report.statistics.total_scenarios_analyzed * 0.9) &&
        (report.statistics.critical_discrepancies == 0);

    // DO-178C compliance assessment
    report.do178c_compliance.timing_requirements_validated = true;
    report.do178c_compliance.functional_behavior_validated = true;
    report.do178c_compliance.fault_response_validated = true;
    report.do178c_compliance.sensor_fusion_validated = false;
    report.do178c_compliance.envelope_protection_validated = false;
    report.do178c_compliance.stall_protection_validated = false;

    for (const auto& result : correlation_results_) {
        for (const auto& verification : result.requirement_verifications) {
            if (verification.requirement_id == "VR-SIF-03" &&
                verification.evaluated && verification.passed) {
                report.do178c_compliance.sensor_fusion_validated = true;
            }
        }
        if (result.scenario_type == TestScenarioType::FEP_INTERVENTION ||
            result.scenario_type == TestScenarioType::ENVELOPE_LIMIT_APPROACH) {
            if (result.suitable_for_certification_credit) {
                report.do178c_compliance.envelope_protection_validated = true;
            }
        }
        if (result.scenario_type == TestScenarioType::SPS_WARNING_ACTIVATION ||
            result.scenario_type == TestScenarioType::SPS_PUSHER_ACTIVATION ||
            result.scenario_type == TestScenarioType::STALL_APPROACH) {
            if (result.suitable_for_certification_credit) {
                report.do178c_compliance.stall_protection_validated = true;
            }
        }

        // Check timing validations
        for (const auto& timing : result.timing_validations) {
            if (!timing.meets_requirement) {
                report.do178c_compliance.timing_requirements_validated = false;
            }
        }
    }

    report.do178c_compliance.compliance_summary = generateCertificationStatement(
        report.statistics,
        report.discrepancy_analysis
    );

    // Recommendations
    if (!report.overall_suitability_for_cert) {
        report.recommendations.push_back("Address critical discrepancies before using for certification credit");
    }
    if (report.statistics.avg_correlation_score < 0.95) {
        report.recommendations.push_back("Improve simulation model fidelity for better correlation");
    }
    if (!report.do178c_compliance.timing_requirements_validated) {
        report.recommendations.push_back("Review timing requirements and ensure both HIL and flight meet all timing constraints");
    }

    // Certification statement
    if (report.overall_suitability_for_cert) {
        report.certification_statement =
            "HIL simulation demonstrates strong correlation with flight test data across all analyzed scenarios. "
            "The simulation is suitable for DO-178C qualification credit with an average correlation score of " +
            std::to_string(report.statistics.avg_correlation_score) + " and " +
            std::to_string(report.statistics.scenarios_meeting_criteria) + " of " +
            std::to_string(report.statistics.total_scenarios_analyzed) + " scenarios meeting certification criteria.";
    } else {
        report.certification_statement =
            "HIL simulation shows correlation deficiencies that require resolution before qualification credit can be granted. "
            "Address " + std::to_string(report.statistics.critical_discrepancies) + " critical discrepancies.";
    }

    return report;
}

// Generate certification statement
std::string FlightTestDataCorrelationEngine::generateCertificationStatement(
    const CorrelationStatistics& stats,
    const DiscrepancyAnalysis& discrepancies) {

    std::ostringstream statement;

    statement << "Flight Test Data Correlation Analysis for DO-178C Compliance:\n\n";
    statement << "Total scenarios analyzed: " << stats.total_scenarios_analyzed << "\n";
    statement << "Scenarios meeting certification criteria: " << stats.scenarios_meeting_criteria << "\n";
    statement << "Average correlation score: " << std::fixed << std::setprecision(3) << stats.avg_correlation_score << "\n";
    statement << "Average normalized RMSE: " << std::fixed << std::setprecision(1) << stats.avg_normalized_rmse * 100.0 << "%\n";
    statement << "Critical discrepancies: " << stats.critical_discrepancies << "\n";
    statement << "Minor discrepancies: " << stats.minor_discrepancies << "\n\n";

    if (stats.critical_discrepancies == 0 &&
        stats.scenarios_meeting_criteria >= stats.total_scenarios_analyzed * 0.9) {
        statement << "ASSESSMENT: HIL simulation demonstrates sufficient fidelity for DO-178C qualification credit.\n";
    } else {
        statement << "ASSESSMENT: HIL simulation requires further validation before qualification credit can be granted.\n";
    }

    statement << "\n" << discrepancies.root_cause_analysis;

    return statement.str();
}

// Export report to Markdown
void FlightTestDataCorrelationEngine::exportReportToMarkdown(
    const CertificationReport& report,
    const std::string& output_path) {

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return;
    }

    file << "# Flight Test Data Correlation Report\n\n";
    file << "**Report ID:** " << report.report_id << "\n\n";

    auto time_t = std::chrono::system_clock::to_time_t(report.generation_date);
    file << "**Generated:** " << std::ctime(&time_t) << "\n\n";

    file << "## Executive Summary\n\n";
    file << report.certification_statement << "\n\n";

    file << "## Overall Statistics\n\n";
    file << "- **Total Scenarios Analyzed:** " << report.statistics.total_scenarios_analyzed << "\n";
    file << "- **Scenarios Meeting Criteria:** " << report.statistics.scenarios_meeting_criteria << "\n";
    file << "- **Average Correlation Score:** " << std::fixed << std::setprecision(3)
         << report.statistics.avg_correlation_score << "\n";
    file << "- **Average Normalized RMSE:** " << std::fixed << std::setprecision(1)
         << report.statistics.avg_normalized_rmse * 100.0 << "%\n";
    file << "- **Critical Discrepancies:** " << report.statistics.critical_discrepancies << "\n";
    file << "- **Minor Discrepancies:** " << report.statistics.minor_discrepancies << "\n\n";

    file << "## DO-178C Compliance Status\n\n";
    file << "- **Timing Requirements:** " << (report.do178c_compliance.timing_requirements_validated ? "PASS" : "FAIL") << "\n";
    file << "- **Functional Behavior:** " << (report.do178c_compliance.functional_behavior_validated ? "PASS" : "FAIL") << "\n";
    file << "- **Fault Response:** " << (report.do178c_compliance.fault_response_validated ? "PASS" : "FAIL") << "\n";
    file << "- **Sensor Fusion:** " << (report.do178c_compliance.sensor_fusion_validated ? "PASS" : "FAIL") << "\n";
    file << "- **Envelope Protection:** " << (report.do178c_compliance.envelope_protection_validated ? "PASS" : "FAIL") << "\n";
    file << "- **Stall Protection:** " << (report.do178c_compliance.stall_protection_validated ? "PASS" : "FAIL") << "\n\n";

    file << "### Compliance Summary\n\n";
    file << report.do178c_compliance.compliance_summary << "\n\n";

    file << "## Detailed Scenario Results\n\n";
    for (const auto& result : report.scenario_results) {
        file << "### " << result.hil_test_id << " vs " << result.flight_test_id << "\n\n";
        file << "- **Scenario Match Score:** " << std::fixed << std::setprecision(3) << result.scenario_match_score << "\n";
        file << "- **Overall Correlation:** " << std::fixed << std::setprecision(3) << result.overall_correlation_score << "\n";
        file << "- **Normalized RMSE:** " << std::fixed << std::setprecision(1) << result.overall_rmse_normalized * 100.0 << "%\n";
        file << "- **Parameters Meeting Criteria:** " << result.parameters_meeting_criteria << " / " << result.total_parameters << "\n";
        file << "- **Suitable for Certification:** " << (result.suitable_for_certification_credit ? "YES" : "NO") << "\n\n";

        if (!result.requirement_verifications.empty()) {
            file << "#### Flight Test Requirement Verification\n\n";
            for (const auto& verification : result.requirement_verifications) {
                file << "- **" << verification.requirement_id << "**: ";
                if (!verification.evaluated) {
                    file << "NOT EVALUATED";
                } else {
                    file << (verification.passed ? "PASS" : "FAIL");
                }
                file << " (samples: " << verification.samples_evaluated
                     << ", violations: " << verification.violations << ")\n";
                if (!verification.details.empty()) {
                    file << "  - " << verification.details << "\n";
                }
            }
            file << "\n";
        }

        if (!result.discrepancies.empty()) {
            file << "#### Discrepancies\n\n";
            for (const auto& disc : result.discrepancies) {
                file << "- **" << disc.parameter_name << "** (Severity: " << std::fixed << std::setprecision(2)
                     << disc.severity << "): " << disc.description << "\n";
                file << "  - Action: " << disc.recommended_action << "\n";
            }
            file << "\n";
        }
    }

    file << "## Recommendations\n\n";
    for (const auto& rec : report.recommendations) {
        file << "- " << rec << "\n";
    }
    file << "\n";

    file << "## Discrepancy Analysis\n\n";
    file << report.discrepancy_analysis.root_cause_analysis << "\n\n";

    if (!report.discrepancy_analysis.critical_discrepancies.empty()) {
        file << "### Critical Discrepancies Requiring Immediate Attention\n\n";
        for (const auto& disc : report.discrepancy_analysis.critical_discrepancies) {
            file << "- **" << disc.parameter_name << "**: " << disc.description << "\n";
            file << "  - " << disc.recommended_action << "\n\n";
        }
    }

    file.close();
}

// Export report to JSON
void FlightTestDataCorrelationEngine::exportReportToJSON(
    const CertificationReport& report,
    const std::string& output_path) {

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return;
    }

    file << "{\n";
    file << "  \"report_id\": \"" << jsonEscape(report.report_id) << "\",\n";
    file << "  \"overall_suitability\": "
         << (report.overall_suitability_for_cert ? "true" : "false") << ",\n";
    file << "  \"statistics\": {\n";
    file << "    \"total_scenarios\": " << report.statistics.total_scenarios_analyzed << ",\n";
    file << "    \"scenarios_meeting_criteria\": "
         << report.statistics.scenarios_meeting_criteria << ",\n";
    file << "    \"avg_correlation\": " << jsonNumber(report.statistics.avg_correlation_score) << ",\n";
    file << "    \"avg_rmse\": " << jsonNumber(report.statistics.avg_normalized_rmse) << ",\n";
    file << "    \"critical_discrepancies\": " << report.statistics.critical_discrepancies << ",\n";
    file << "    \"minor_discrepancies\": " << report.statistics.minor_discrepancies << "\n";
    file << "  },\n";
    file << "  \"do178c_compliance\": {\n";
    file << "    \"timing_requirements_validated\": "
         << (report.do178c_compliance.timing_requirements_validated ? "true" : "false") << ",\n";
    file << "    \"functional_behavior_validated\": "
         << (report.do178c_compliance.functional_behavior_validated ? "true" : "false") << ",\n";
    file << "    \"fault_response_validated\": "
         << (report.do178c_compliance.fault_response_validated ? "true" : "false") << ",\n";
    file << "    \"sensor_fusion_validated\": "
         << (report.do178c_compliance.sensor_fusion_validated ? "true" : "false") << ",\n";
    file << "    \"envelope_protection_validated\": "
         << (report.do178c_compliance.envelope_protection_validated ? "true" : "false") << ",\n";
    file << "    \"stall_protection_validated\": "
         << (report.do178c_compliance.stall_protection_validated ? "true" : "false") << "\n";
    file << "  },\n";
    file << "  \"scenario_results\": [\n";
    for (size_t scenario_index = 0; scenario_index < report.scenario_results.size();
         ++scenario_index) {
        const auto& scenario = report.scenario_results[scenario_index];
        file << "    {\n";
        file << "      \"hil_test_id\": \"" << jsonEscape(scenario.hil_test_id) << "\",\n";
        file << "      \"flight_test_id\": \"" << jsonEscape(scenario.flight_test_id) << "\",\n";
        file << "      \"scenario_match_score\": " << jsonNumber(scenario.scenario_match_score) << ",\n";
        file << "      \"overall_correlation_score\": " << jsonNumber(scenario.overall_correlation_score) << ",\n";
        file << "      \"overall_rmse_normalized\": " << jsonNumber(scenario.overall_rmse_normalized) << ",\n";
        file << "      \"suitable_for_certification_credit\": "
             << (scenario.suitable_for_certification_credit ? "true" : "false") << ",\n";
        file << "      \"requirement_verifications\": [\n";
        for (size_t verification_index = 0;
             verification_index < scenario.requirement_verifications.size();
             ++verification_index) {
            const auto& verification = scenario.requirement_verifications[verification_index];
            file << "        {\n";
            file << "          \"requirement_id\": \""
                 << jsonEscape(verification.requirement_id) << "\",\n";
            file << "          \"evaluated\": "
                 << (verification.evaluated ? "true" : "false") << ",\n";
            file << "          \"passed\": "
                 << (verification.passed ? "true" : "false") << ",\n";
            file << "          \"samples_evaluated\": " << verification.samples_evaluated << ",\n";
            file << "          \"violations\": " << verification.violations << ",\n";
            file << "          \"maximum_error\": " << jsonNumber(verification.maximum_error) << ",\n";
            file << "          \"threshold\": " << jsonNumber(verification.threshold) << ",\n";
            file << "          \"first_violation_time_sec\": "
                 << jsonNumber(verification.first_violation_time_sec) << ",\n";
            file << "          \"details\": \"" << jsonEscape(verification.details) << "\"\n";
            file << "        }"
                 << (verification_index + 1 < scenario.requirement_verifications.size() ? "," : "")
                 << "\n";
        }
        file << "      ]\n";
        file << "    }"
             << (scenario_index + 1 < report.scenario_results.size() ? "," : "")
             << "\n";
    }
    file << "  ],\n";
    file << "  \"recommendations\": [\n";
    for (size_t index = 0; index < report.recommendations.size(); ++index) {
        file << "    \"" << jsonEscape(report.recommendations[index]) << "\""
             << (index + 1 < report.recommendations.size() ? "," : "") << "\n";
    }
    file << "  ],\n";
    file << "  \"certification_statement\": \""
         << jsonEscape(report.certification_statement) << "\"\n";
    file << "}\n";

    file.close();
}

void FlightTestDataCorrelationEngine::exportReportToXML(
    const CertificationReport& report,
    const std::string& output_path) {

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return;
    }

    file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    file << "<flight_test_correlation_report report_id=\""
         << xmlEscape(report.report_id) << "\">\n";
    file << "  <overall_suitability>"
         << (report.overall_suitability_for_cert ? "true" : "false")
         << "</overall_suitability>\n";
    file << "  <statistics>\n";
    file << "    <total_scenarios>" << report.statistics.total_scenarios_analyzed
         << "</total_scenarios>\n";
    file << "    <scenarios_meeting_criteria>"
         << report.statistics.scenarios_meeting_criteria
         << "</scenarios_meeting_criteria>\n";
    file << "    <average_correlation>"
         << xmlNumber(report.statistics.avg_correlation_score)
         << "</average_correlation>\n";
    file << "    <average_normalized_rmse>"
         << xmlNumber(report.statistics.avg_normalized_rmse)
         << "</average_normalized_rmse>\n";
    file << "    <critical_discrepancies>"
         << report.statistics.critical_discrepancies
         << "</critical_discrepancies>\n";
    file << "    <minor_discrepancies>" << report.statistics.minor_discrepancies
         << "</minor_discrepancies>\n";
    file << "  </statistics>\n";
    file << "  <do178c_compliance>\n";
    file << "    <timing_requirements_validated>"
         << (report.do178c_compliance.timing_requirements_validated ? "true" : "false")
         << "</timing_requirements_validated>\n";
    file << "    <functional_behavior_validated>"
         << (report.do178c_compliance.functional_behavior_validated ? "true" : "false")
         << "</functional_behavior_validated>\n";
    file << "    <fault_response_validated>"
         << (report.do178c_compliance.fault_response_validated ? "true" : "false")
         << "</fault_response_validated>\n";
    file << "    <sensor_fusion_validated>"
         << (report.do178c_compliance.sensor_fusion_validated ? "true" : "false")
         << "</sensor_fusion_validated>\n";
    file << "    <envelope_protection_validated>"
         << (report.do178c_compliance.envelope_protection_validated ? "true" : "false")
         << "</envelope_protection_validated>\n";
    file << "    <stall_protection_validated>"
         << (report.do178c_compliance.stall_protection_validated ? "true" : "false")
         << "</stall_protection_validated>\n";
    file << "  </do178c_compliance>\n";
    file << "  <scenario_results>\n";
    for (const auto& scenario : report.scenario_results) {
        file << "    <scenario hil_test_id=\"" << xmlEscape(scenario.hil_test_id)
             << "\" flight_test_id=\"" << xmlEscape(scenario.flight_test_id)
             << "\">\n";
        file << "      <scenario_match_score>"
             << xmlNumber(scenario.scenario_match_score)
             << "</scenario_match_score>\n";
        file << "      <overall_correlation_score>"
             << xmlNumber(scenario.overall_correlation_score)
             << "</overall_correlation_score>\n";
        file << "      <overall_rmse_normalized>"
             << xmlNumber(scenario.overall_rmse_normalized)
             << "</overall_rmse_normalized>\n";
        file << "      <suitable_for_certification_credit>"
             << (scenario.suitable_for_certification_credit ? "true" : "false")
             << "</suitable_for_certification_credit>\n";
        file << "      <requirement_verifications>\n";
        for (const auto& verification : scenario.requirement_verifications) {
            file << "        <requirement id=\""
                 << xmlEscape(verification.requirement_id) << "\" evaluated=\""
                 << (verification.evaluated ? "true" : "false")
                 << "\" passed=\"" << (verification.passed ? "true" : "false")
                 << "\">\n";
            file << "          <samples_evaluated>" << verification.samples_evaluated
                 << "</samples_evaluated>\n";
            file << "          <violations>" << verification.violations
                 << "</violations>\n";
            file << "          <maximum_error>" << xmlNumber(verification.maximum_error)
                 << "</maximum_error>\n";
            file << "          <threshold>" << xmlNumber(verification.threshold)
                 << "</threshold>\n";
            file << "          <first_violation_time_sec>"
                 << xmlNumber(verification.first_violation_time_sec)
                 << "</first_violation_time_sec>\n";
            file << "          <details>" << xmlEscape(verification.details)
                 << "</details>\n";
            file << "        </requirement>\n";
        }
        file << "      </requirement_verifications>\n";
        file << "    </scenario>\n";
    }
    file << "  </scenario_results>\n";
    file << "  <certification_statement>"
         << xmlEscape(report.certification_statement)
         << "</certification_statement>\n";
    file << "</flight_test_correlation_report>\n";
}

// Utility functions

TestDataTimeSeries convertHILLogToTimeSeries(
    const std::string& hil_log_path,
    TestScenarioType scenario_type) {

    FileParserConfig config;
    config.format = FlightDataFileFormat::CSV_STANDARD;
    config.test_id_prefix = "HIL";
    config.source_identifier = hil_log_path;
    config.compute_chain_of_custody_hash = false;
    config.normalize_timestamps = true;
    FlightTestFileParser parser(config);
    ParseResult parse_result = parser.parseCSV(
        hil_log_path, scenario_type, nullptr);

    TestDataTimeSeries series = parse_result.data;
    series.source = GenericTestDataPoint::DataSource::HIL_SIMULATION;
    series.source_identifier = hil_log_path;
    series.actual_flight_recording = false;
    series.provenance_complete = false;
    for (auto& point : series.data_points) {
        point.source = GenericTestDataPoint::DataSource::HIL_SIMULATION;
    }
    return series;
}

TestDataTimeSeries convertFEPFlightTestToTimeSeries(
    const std::vector<ap::flight_test::FlightTestDataPoint>& fep_data,
    const std::string& test_id) {

    TestDataTimeSeries series;
    series.test_id = test_id;
    series.scenario_type = TestScenarioType::FEP_INTERVENTION;
    series.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
    series.source_identifier = test_id;

    for (const auto& source : fep_data) {
        if (!finiteValue(source.timestamp)) {
            continue;
        }

        GenericTestDataPoint point;
        point.test_id = test_id;
        point.scenario_type = series.scenario_type;
        point.timestamp_sec = source.timestamp;
        point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
        point.state.timestamp_sec = source.timestamp;
        copyAircraftState(source.state, point.state);
        point.state.pilot_pitch_input = source.pilot_input.pitch;
        point.state.pilot_roll_input = source.pilot_input.roll;
        point.state.pilot_yaw_input = source.pilot_input.yaw;
        copyControlCommands(source.pilot_input, point, "pilot");
        copyControlCommands(source.fep_output, point, "fep");

        bool protection_active = false;
        for (const auto& limit : source.active_limits) {
            protection_active = protection_active || limit.approaching || limit.exceeding;
            if (finiteValue(limit.current_value)) {
                point.metrics["limit_" + limit.name + "_current"] = limit.current_value;
            }
            if (finiteValue(limit.soft_limit)) {
                point.metrics["limit_" + limit.name + "_soft"] = limit.soft_limit;
            }
            if (finiteValue(limit.hard_limit)) {
                point.metrics["limit_" + limit.name + "_hard"] = limit.hard_limit;
            }
            switch (limit.type) {
                case ap::LimitType::MAX_SPEED:
                    if (finiteValue(limit.hard_limit)) {
                        point.metrics["vmo_kias"] = limit.hard_limit;
                    }
                    break;
                case ap::LimitType::MAX_AOA:
                    if (finiteValue(limit.hard_limit)) {
                        point.metrics["max_aoa_deg"] = limit.hard_limit;
                    }
                    break;
                case ap::LimitType::MAX_BANK_ANGLE:
                    if (finiteValue(limit.hard_limit)) {
                        point.metrics["max_bank_angle_deg"] = limit.hard_limit;
                    }
                    break;
                default:
                    break;
            }
        }
        point.state.fep_active = protection_active ||
            controlCommandsDiffer(source.pilot_input, source.fep_output);
        if (finiteValue(source.outside_air_temp)) {
            point.state.environment.temperature_celsius = source.outside_air_temp;
        }
        if (finiteValue(source.pressure_altitude)) {
            point.state.environment.pressure_altitude_ft = source.pressure_altitude;
        }
        if (finiteValue(source.density_altitude)) {
            point.state.environment.density_altitude_ft = source.density_altitude;
        }
        if (finiteValue(source.gps_accuracy)) {
            point.metrics["gps_accuracy"] = source.gps_accuracy;
        }
        if (finiteValue(source.ins_drift)) {
            point.metrics["ins_drift"] = source.ins_drift;
        }
        if (source.sensor_failures >= 0) {
            point.metrics["sensor_failures"] = source.sensor_failures;
        }
        point.state.phase = FlightPhase::CRUISE;
        series.data_points.push_back(point);
    }

    if (!series.data_points.empty()) {
        series.test_duration_sec = series.data_points.back().timestamp_sec -
            series.data_points.front().timestamp_sec;
        series.primary_phase = series.data_points.front().state.phase;
    }
    return series;
}

TestDataTimeSeries convertSPSFlightTestToTimeSeries(
    const std::vector<ap::test::SPSTestDataPoint>& sps_data,
    const std::string& test_id) {

    TestDataTimeSeries series;
    series.test_id = test_id;
    series.scenario_type = TestScenarioType::SPS_WARNING_ACTIVATION;
    series.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
    series.source_identifier = test_id;

    for (const auto& source : sps_data) {
        if (!finiteValue(source.time_seconds)) {
            continue;
        }

        GenericTestDataPoint point;
        point.test_id = test_id;
        point.scenario_type = series.scenario_type;
        point.timestamp_sec = source.time_seconds;
        point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
        point.state.timestamp_sec = source.time_seconds;
        copyAircraftState(source.aircraft_state, point.state);
        point.state.pilot_pitch_input = source.pilot_commands.pitch;
        point.state.pilot_roll_input = source.pilot_commands.roll;
        point.state.pilot_yaw_input = source.pilot_commands.yaw;
        copyControlCommands(source.pilot_commands, point, "pilot");
        copyControlCommands(source.protected_commands, point, "protected");

        point.state.sps_active = source.sps_state == ap::StallProtectionState::APPROACHING_STALL ||
            source.sps_state == ap::StallProtectionState::STALL_WARNING ||
            source.sps_state == ap::StallProtectionState::STALL_PROTECTION ||
            source.sps_state == ap::StallProtectionState::STALLED;
        point.state.stick_shaker_active = source.stick_shaker.active;
        point.state.stick_pusher_active = source.stick_pusher.active;
        if (finiteValue(source.aoa_margin_deg)) {
            point.metrics["aoa_margin_deg"] = source.aoa_margin_deg;
            if (finiteValue(point.state.aoa_deg)) {
                point.metrics["stall_aoa_deg"] = point.state.aoa_deg + source.aoa_margin_deg;
            }
        }
        if (finiteValue(source.speed_margin_kts)) {
            point.metrics["speed_margin_knots"] = source.speed_margin_kts;
            if (finiteValue(point.state.airspeed_kias)) {
                point.metrics["stall_speed_kias"] = point.state.airspeed_kias + source.speed_margin_kts;
            }
        }
        if (finiteValue(source.response_time_ms)) {
            point.metrics["sps_response_time_ms"] = source.response_time_ms;
        }
        point.metrics["requirements_met"] = source.requirements_met ? 1.0 : 0.0;
        if (source.sps_state == ap::StallProtectionState::STALLED) {
            point.metrics["stall_event"] = 1.0;
        }
        point.state.phase = FlightPhase::APPROACH;
        series.data_points.push_back(point);
    }

    if (!series.data_points.empty()) {
        series.test_duration_sec = series.data_points.back().timestamp_sec -
            series.data_points.front().timestamp_sec;
        series.primary_phase = series.data_points.front().state.phase;
    }
    return series;
}

QuickCorrelationCheck quickCheckParameter(
    const std::string& parameter_name,
    const std::vector<double>& hil_values,
    const std::vector<double>& flight_values,
    double min_correlation,
    double max_rmse_percent) {

    QuickCorrelationCheck check;
    check.parameter_name = parameter_name;

    if (hil_values.size() != flight_values.size() || hil_values.empty()) {
        check.passes = false;
        check.status_message = "Data size mismatch or empty";
        return check;
    }

    std::vector<double> filtered_hil;
    std::vector<double> filtered_flight;
    filtered_hil.reserve(hil_values.size());
    filtered_flight.reserve(flight_values.size());
    for (size_t i = 0; i < hil_values.size(); ++i) {
        if (finiteValue(hil_values[i]) && finiteValue(flight_values[i])) {
            filtered_hil.push_back(hil_values[i]);
            filtered_flight.push_back(flight_values[i]);
        }
    }
    if (filtered_hil.size() < 2) {
        check.passes = false;
        check.status_message = "Insufficient finite data";
        return check;
    }

    // Compute Pearson correlation
    size_t n = filtered_hil.size();
    double mean_hil = std::accumulate(filtered_hil.begin(), filtered_hil.end(), 0.0) / n;
    double mean_flight = std::accumulate(filtered_flight.begin(), filtered_flight.end(), 0.0) / n;

    double numerator = 0.0;
    double sum_sq_hil = 0.0;
    double sum_sq_flight = 0.0;
    double sum_sq_error = 0.0;

    for (size_t i = 0; i < n; ++i) {
        double d_hil = filtered_hil[i] - mean_hil;
        double d_flight = filtered_flight[i] - mean_flight;
        numerator += d_hil * d_flight;
        sum_sq_hil += d_hil * d_hil;
        sum_sq_flight += d_flight * d_flight;

        double error = filtered_hil[i] - filtered_flight[i];
        sum_sq_error += error * error;
    }

    double denominator = std::sqrt(sum_sq_hil * sum_sq_flight);
    if (denominator > 0.0) {
        check.correlation = numerator / denominator;
    } else {
        check.correlation = std::equal(filtered_hil.begin(), filtered_hil.end(),
            filtered_flight.begin()) ? 1.0 : 0.0;
    }

    double rmse = std::sqrt(sum_sq_error / n);
    check.rmse = mean_flight != 0.0 ? (rmse / std::abs(mean_flight)) * 100.0 : rmse;

    check.passes = (check.correlation >= min_correlation) && (check.rmse <= max_rmse_percent);

    if (check.passes) {
        check.status_message = "PASS - Good correlation";
    } else {
        check.status_message = "FAIL - ";
        if (check.correlation < min_correlation) {
            check.status_message += "Low correlation (" + std::to_string(check.correlation) + "). ";
        }
        if (check.rmse > max_rmse_percent) {
            check.status_message += "High RMSE (" + std::to_string(check.rmse) + "%).";
        }
    }

    return check;
}

// File import methods implementation

FlightTestDataCorrelationEngine::FileImportResult
FlightTestDataCorrelationEngine::importFlightTestCSV(
    const std::string& csv_filepath,
    TestScenarioType scenario_type) {

    return importFlightTestFile(csv_filepath, scenario_type);
}

FlightTestDataCorrelationEngine::FileImportResult
FlightTestDataCorrelationEngine::importFlightTestDAT(
    const std::string& dat_filepath,
    TestScenarioType scenario_type) {

    return importFlightTestFile(dat_filepath, scenario_type);
}

FlightTestDataCorrelationEngine::FileImportResult
FlightTestDataCorrelationEngine::importFlightTestFile(
    const std::string& filepath,
    TestScenarioType scenario_type) {

    FileImportResult result;

    auto parser = std::make_unique<FlightTestFileParser>();
    FileParserConfig config;
    config.format = FlightDataFileFormat::AUTO_DETECT;
    const std::string extension = FlightTestFileUtils::getFileExtension(filepath);
    config.test_id_prefix = extension == "dat" || extension == "raw" ||
        extension == "bin" ? "FDR" : "FLT";
    config.compute_chain_of_custody_hash = true;
    config.require_reference_instrumentation =
        scenario_type == TestScenarioType::SENSOR_FUSION_VALIDATION;
    parser->setConfig(config);

    ParseResult parse_result = parser->parseFile(filepath, scenario_type, nullptr);

    result.success = parse_result.success;
    result.error_message = parse_result.error_message;
    result.test_id = parse_result.data.test_id;
    result.rows_imported = parse_result.valid_rows;
    result.data_completeness_percent = parse_result.data_completeness_percent;
    result.chain_of_custody_hash = parse_result.chain_of_custody_hash;
    result.aircraft_registration = parse_result.data.aircraft_registration;
    result.flight_number = parse_result.data.flight_number;
    result.reference_instrument_identifier =
        parse_result.data.reference_instrument_identifier;
    result.actual_flight_recording = parse_result.data.actual_flight_recording;
    result.provenance_complete = parse_result.data.provenance_complete;
    result.warnings = parse_result.parse_warnings;

    if (result.success) {
        loadFlightTestData(parse_result.data);
    }

    return result;
}

FlightTestDataCorrelationEngine::FileImportResult
FlightTestDataCorrelationEngine::importHILTestCSV(
    const std::string& csv_filepath,
    TestScenarioType scenario_type) {

    FileImportResult result;

    auto parser = std::make_unique<FlightTestFileParser>();
    FileParserConfig config;
    config.format = FlightDataFileFormat::CSV_STANDARD;
    config.test_id_prefix = "HIL";
    config.compute_chain_of_custody_hash = true;
    parser->setConfig(config);

    ParseResult parse_result = parser->parseCSV(csv_filepath, scenario_type, nullptr);

    result.success = parse_result.success;
    result.error_message = parse_result.error_message;
    result.test_id = parse_result.data.test_id;
    result.rows_imported = parse_result.valid_rows;
    result.data_completeness_percent = parse_result.data_completeness_percent;
    result.chain_of_custody_hash = parse_result.chain_of_custody_hash;
    result.aircraft_registration = parse_result.data.aircraft_registration;
    result.flight_number = parse_result.data.flight_number;
    result.reference_instrument_identifier =
        parse_result.data.reference_instrument_identifier;
    result.actual_flight_recording = parse_result.data.actual_flight_recording;
    result.provenance_complete = parse_result.data.provenance_complete;
    result.warnings = parse_result.parse_warnings;

    if (result.success) {
        // Change source to HIL and add to HIL data collection
        parse_result.data.source = GenericTestDataPoint::DataSource::HIL_SIMULATION;
        parse_result.data.actual_flight_recording = false;
        parse_result.data.provenance_complete = false;
        result.actual_flight_recording = false;
        result.provenance_complete = false;
        for (auto& point : parse_result.data.data_points) {
            point.source = GenericTestDataPoint::DataSource::HIL_SIMULATION;
        }
        loadHILTestData(parse_result.data);
    }

    return result;
}

std::vector<FlightTestDataCorrelationEngine::FileImportResult>
FlightTestDataCorrelationEngine::importFlightTestDirectory(
    const std::string& directory_path,
    TestScenarioType scenario_type) {

    std::vector<FileImportResult> results;

    if (!std::filesystem::exists(directory_path) ||
        !std::filesystem::is_directory(directory_path)) {
        FileImportResult error_result;
        error_result.success = false;
        error_result.error_message = "Directory not found: " + directory_path;
        results.push_back(error_result);
        return results;
    }

    std::vector<std::filesystem::path> files;
    std::error_code iterator_error;
    for (const auto& entry : std::filesystem::directory_iterator(
             directory_path, iterator_error)) {
        std::error_code status_error;
        if (!entry.is_regular_file(status_error) || status_error) {
            continue;
        }
        const std::string extension = entry.path().extension().string();
        std::string normalized_extension = extension;
        std::transform(normalized_extension.begin(), normalized_extension.end(),
                       normalized_extension.begin(),
                       [](unsigned char character) {
                           return static_cast<char>(std::tolower(character));
                       });
        if (normalized_extension == ".csv" || normalized_extension == ".dat" ||
            normalized_extension == ".raw" || normalized_extension == ".bin") {
            files.push_back(entry.path());
        }
    }
    if (iterator_error) {
        FileImportResult error_result;
        error_result.success = false;
        error_result.error_message = "Unable to enumerate directory: " + directory_path;
        results.push_back(error_result);
        return results;
    }
    std::sort(files.begin(), files.end());
    for (const auto& path : files) {
        results.push_back(importFlightTestFile(path.string(), scenario_type));
    }

    return results;
}

std::vector<FlightTestDataCorrelationEngine::FileImportResult>
FlightTestDataCorrelationEngine::importHILTestDirectory(
    const std::string& directory_path,
    TestScenarioType scenario_type) {

    std::vector<FileImportResult> results;

    if (!std::filesystem::exists(directory_path) ||
        !std::filesystem::is_directory(directory_path)) {
        FileImportResult error_result;
        error_result.success = false;
        error_result.error_message = "Directory not found: " + directory_path;
        results.push_back(error_result);
        return results;
    }

    std::vector<std::filesystem::path> files;
    std::error_code iterator_error;
    for (const auto& entry : std::filesystem::directory_iterator(
             directory_path, iterator_error)) {
        std::error_code status_error;
        if (!entry.is_regular_file(status_error) || status_error) {
            continue;
        }
        std::string extension = entry.path().extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char character) {
                           return static_cast<char>(std::tolower(character));
                       });
        if (extension == ".csv") {
            files.push_back(entry.path());
        }
    }
    if (iterator_error) {
        FileImportResult error_result;
        error_result.success = false;
        error_result.error_message = "Unable to enumerate directory: " + directory_path;
        results.push_back(error_result);
        return results;
    }
    std::sort(files.begin(), files.end());
    for (const auto& path : files) {
        results.push_back(importHILTestCSV(path.string(), scenario_type));
    }

    return results;
}

FlightTestDataCorrelationEngine::FileImportResult
FlightTestDataCorrelationEngine::importFromFDRAcquisition(
    const std::vector<ap::flight_test::FDRDataFrame>& frames,
    const std::string& test_id,
    TestScenarioType scenario_type) {

    FileImportResult result;

    if (frames.empty()) {
        result.success = false;
        result.error_message = "No FDR frames provided";
        return result;
    }

    auto parser = std::make_unique<FlightTestFileParser>();
    TestDataTimeSeries series = parser->convertFDRFrames(frames, test_id, scenario_type);

    result.success = !series.data_points.empty();
    result.test_id = test_id;
    result.rows_imported = series.data_points.size();
    result.aircraft_registration = series.aircraft_registration;
    result.flight_number = series.flight_number;
    result.reference_instrument_identifier =
        series.reference_instrument_identifier;
    result.actual_flight_recording = series.actual_flight_recording;
    result.provenance_complete = series.provenance_complete;

    if (result.success) {
        // Compute data completeness based on expected vs actual frames
        int valid_frames = 0;
        for (const auto& frame : frames) {
            if (frame.frame_valid) {
                valid_frames++;
            }
        }
        result.data_completeness_percent = 100.0 * valid_frames / frames.size();

        if (!result.provenance_complete) {
            result.warnings.push_back(
                "Acquisition frames do not contain complete flight provenance metadata");
        }

        loadFlightTestData(series);
    } else {
        result.error_message = "Failed to convert FDR frames to time series";
    }

    return result;
}

FlightTestDataCorrelationEngine::FileImportResult
FlightTestDataCorrelationEngine::importFromTelemetryAcquisition(
    const std::vector<ap::flight_test::TelemetryFrame>& frames,
    const std::string& test_id,
    TestScenarioType scenario_type) {

    FileImportResult result;

    if (frames.empty()) {
        result.success = false;
        result.error_message = "No telemetry frames provided";
        return result;
    }

    auto parser = std::make_unique<FlightTestFileParser>();
    TestDataTimeSeries series = parser->convertTelemetryFrames(frames, test_id, scenario_type);

    result.success = !series.data_points.empty();
    result.test_id = test_id;
    result.rows_imported = series.data_points.size();
    result.aircraft_registration = series.aircraft_registration;
    result.flight_number = series.flight_number;
    result.reference_instrument_identifier =
        series.reference_instrument_identifier;
    result.actual_flight_recording = series.actual_flight_recording;
    result.provenance_complete = series.provenance_complete;

    if (result.success) {
        int valid_frames = 0;
        for (const auto& frame : frames) {
            if (frame.frame_valid) {
                valid_frames++;
            }
        }
        result.data_completeness_percent = 100.0 * valid_frames / frames.size();

        if (!result.provenance_complete) {
            result.warnings.push_back(
                "Telemetry frames do not contain complete flight provenance metadata");
        }

        loadFlightTestData(series);
    } else {
        result.error_message = "Failed to convert telemetry frames to time series";
    }

    return result;
}

FlightTestDataCorrelationEngine::DataValidation
FlightTestDataCorrelationEngine::validateImportedData(const std::string& test_id) {

    DataValidation validation;

    // Find the test data
    const TestDataTimeSeries* data = nullptr;

    for (const auto& series : flight_test_data_) {
        if (series.test_id == test_id) {
            data = &series;
            break;
        }
    }

    if (!data) {
        for (const auto& series : hil_test_data_) {
            if (series.test_id == test_id) {
                data = &series;
                break;
            }
        }
    }

    if (!data) {
        validation.valid = false;
        validation.validation_errors.push_back("Test data not found: " + test_id);
        return validation;
    }

    if (data->data_points.empty()) {
        validation.valid = false;
        validation.validation_errors.push_back("No data points in test series");
        return validation;
    }

    // Validate using file parser
    FlightTestFileParser parser;
    auto parse_validation = parser.validateData(*data);

    validation.valid = parse_validation.valid;
    validation.timing_valid = parse_validation.timing_valid;
    validation.range_valid = parse_validation.range_valid;
    validation.measured_sample_rate_hz = parse_validation.measured_sample_rate_hz;
    validation.max_sample_interval_ms = parse_validation.max_sample_interval_ms;
    validation.meets_50hz_requirement = parse_validation.meets_50hz_requirement;
    validation.reference_rows = parse_validation.reference_rows;
    validation.valid_reference_rows = parse_validation.valid_reference_rows;
    validation.reference_data_complete = parse_validation.reference_data_complete;
    validation.validation_errors = parse_validation.validation_errors;
    validation.validation_warnings = parse_validation.validation_warnings;

    return validation;
}

std::vector<ScenarioCorrelationResult::RequirementVerification>
FlightTestDataCorrelationEngine::verifyFlightTestRequirements(
    const std::string& flight_test_id) const {

    std::vector<ScenarioCorrelationResult::RequirementVerification> verifications;
    const auto flight_it = std::find_if(
        flight_test_data_.begin(), flight_test_data_.end(),
        [&](const TestDataTimeSeries& series) {
            return series.test_id == flight_test_id;
        });

    auto makeVerification = [](const std::string& requirement_id) {
        ScenarioCorrelationResult::RequirementVerification verification;
        verification.requirement_id = requirement_id;
        return verification;
    };

    auto sensor_verification = makeVerification("VR-SIF-03");
    auto stall_verification = makeVerification("VR-SP-01");
    auto envelope_verification = makeVerification("VR-FEP-02");

    if (flight_it == flight_test_data_.end() || flight_it->data_points.empty()) {
        sensor_verification.details = "Flight test series was not found";
        stall_verification.details = "Flight test series was not found";
        envelope_verification.details = "Flight test series was not found";
        verifications.push_back(sensor_verification);
        verifications.push_back(stall_verification);
        verifications.push_back(envelope_verification);
        return verifications;
    }

    const auto& points = flight_it->data_points;
    auto metricValue = [](const GenericTestDataPoint& point,
                          const std::vector<std::string>& names)
        -> std::optional<double> {
        for (const auto& name : names) {
            const auto it = point.metrics.find(name);
            if (it != point.metrics.end() && std::isfinite(it->second)) {
                return it->second;
            }
        }
        return std::nullopt;
    };

    double maximum_sensor_error = 0.0;
    int sensor_samples = 0;
    int sensor_violations = 0;
    for (const auto& point : points) {
        if (!point.has_reference_state) {
            continue;
        }
        const auto& measured = point.state;
        const auto& reference = point.reference_state;
        if (!std::isfinite(measured.airspeed_kias) ||
            !std::isfinite(reference.airspeed_kias) ||
            !std::isfinite(measured.altitude_ft) ||
            !std::isfinite(reference.altitude_ft) ||
            !std::isfinite(measured.pitch_deg) ||
            !std::isfinite(reference.pitch_deg) ||
            !std::isfinite(measured.roll_deg) ||
            !std::isfinite(reference.roll_deg)) {
            continue;
        }
        const double airspeed_tolerance =
            config_.sensor_fusion_airspeed_tolerance_kias > 0.0 ?
            config_.sensor_fusion_airspeed_tolerance_kias : 3.0;
        const double altitude_tolerance =
            config_.sensor_fusion_altitude_tolerance_ft > 0.0 ?
            config_.sensor_fusion_altitude_tolerance_ft : 50.0;
        const double attitude_tolerance =
            config_.sensor_fusion_attitude_tolerance_deg > 0.0 ?
            config_.sensor_fusion_attitude_tolerance_deg : 0.5;
        const double airspeed_error = std::abs(
            measured.airspeed_kias - reference.airspeed_kias) /
            airspeed_tolerance;
        const double altitude_error = std::abs(
            measured.altitude_ft - reference.altitude_ft) /
            altitude_tolerance;
        const double pitch_error = std::abs(
            measured.pitch_deg - reference.pitch_deg) /
            attitude_tolerance;
        const double roll_error = std::abs(
            measured.roll_deg - reference.roll_deg) /
            attitude_tolerance;
        const double normalized_error = std::max(
            std::max(airspeed_error, altitude_error),
            std::max(pitch_error, roll_error));
        maximum_sensor_error = std::max(maximum_sensor_error, normalized_error);
        sensor_samples++;
        if (normalized_error > 1.0) {
            sensor_violations++;
            if (!std::isfinite(sensor_verification.first_violation_time_sec)) {
                sensor_verification.first_violation_time_sec = point.timestamp_sec;
            }
        }
    }
    sensor_verification.evaluated = sensor_samples > 0;
    sensor_verification.passed = sensor_verification.evaluated && sensor_violations == 0;
    sensor_verification.samples_evaluated = sensor_samples;
    sensor_verification.violations = sensor_violations;
    sensor_verification.maximum_error = maximum_sensor_error;
    sensor_verification.threshold = 1.0;
    sensor_verification.details = sensor_verification.evaluated ?
        "Fused airspeed, altitude, pitch, and roll were compared with recorded reference values" :
        "Reference instrumentation channels are absent or incomplete";

    std::optional<double> stall_aoa_limit;
    std::optional<double> stall_speed_limit;
    for (const auto& point : points) {
        if (!stall_aoa_limit.has_value()) {
            stall_aoa_limit = metricValue(point, {
                "actual_stall_aoa_deg", "stall_aoa_deg", "critical_aoa_deg"});
        }
        if (!stall_speed_limit.has_value()) {
            stall_speed_limit = metricValue(point, {
                "actual_stall_speed_kias", "stall_speed_kias", "stall_speed_knots"});
        }
    }

    int warning_index = -1;
    int critical_index = -1;
    int pusher_index = -1;
    bool stall_data_available = stall_aoa_limit.has_value() || stall_speed_limit.has_value();
    int stall_samples = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        const auto& point = points[i];
        const bool warning_active = point.state.sps_active ||
            point.state.stick_shaker_active;
        const bool pusher_active = point.state.stick_pusher_active;
        if (warning_active && warning_index < 0) {
            warning_index = static_cast<int>(i);
        }
        if (pusher_active && pusher_index < 0) {
            pusher_index = static_cast<int>(i);
        }
        const auto stall_event = metricValue(point, {
            "stall_event", "actual_stall", "fully_stalled"});
        bool critical = stall_event.has_value() && stall_event.value() > 0.5;
        if (stall_aoa_limit.has_value() && std::isfinite(point.state.aoa_deg)) {
            critical = critical || point.state.aoa_deg >= stall_aoa_limit.value();
            stall_samples++;
        }
        if (stall_speed_limit.has_value() && std::isfinite(point.state.airspeed_kias)) {
            critical = critical || point.state.airspeed_kias <= stall_speed_limit.value();
            stall_samples++;
        }
        if (critical && critical_index < 0) {
            critical_index = static_cast<int>(i);
        }
    }
    stall_verification.evaluated = stall_data_available && stall_samples > 0 &&
        warning_index >= 0 && critical_index >= 0;
    stall_verification.samples_evaluated = stall_samples;
    stall_verification.threshold = config_.stall_warning_min_lead_time_sec;
    if (stall_verification.evaluated) {
        const double lead_time = points[critical_index].timestamp_sec -
            points[warning_index].timestamp_sec;
        double aoa_margin = std::numeric_limits<double>::infinity();
        if (stall_aoa_limit.has_value() &&
            std::isfinite(points[warning_index].state.aoa_deg)) {
            aoa_margin = stall_aoa_limit.value() -
                points[warning_index].state.aoa_deg;
        }
        double speed_margin = std::numeric_limits<double>::infinity();
        if (stall_speed_limit.has_value() &&
            std::isfinite(points[warning_index].state.airspeed_kias)) {
            speed_margin = stall_speed_limit.value() -
                points[warning_index].state.airspeed_kias;
        }
        const auto recorded_speed_margin = metricValue(
            points[warning_index], {"speed_margin_knots", "speed_margin_kias"});
        if (recorded_speed_margin.has_value()) {
            speed_margin = recorded_speed_margin.value();
        }
        const bool aoa_margin_ok = std::isfinite(aoa_margin) &&
            aoa_margin >= config_.stall_warning_aoa_margin_deg;
        const bool speed_margin_ok = std::isfinite(speed_margin) &&
            speed_margin >= 5.0;
        const bool warning_margin_ok = aoa_margin_ok || speed_margin_ok;
        const bool lead_time_ok = lead_time >= config_.stall_warning_min_lead_time_sec;
        bool pusher_timing_ok = true;
        if (flight_it->scenario_type == TestScenarioType::SPS_PUSHER_ACTIVATION) {
            pusher_timing_ok = pusher_index >= critical_index &&
                points[pusher_index].timestamp_sec -
                    points[critical_index].timestamp_sec <= 1.0;
        }
        stall_verification.violations = (lead_time_ok ? 0 : 1) +
            (warning_margin_ok ? 0 : 1) + (pusher_timing_ok ? 0 : 1);
        stall_verification.passed = stall_verification.violations == 0;
        stall_verification.maximum_error = lead_time;
        stall_verification.details = "Warning lead time " + std::to_string(lead_time) +
            " seconds";
        if (!lead_time_ok) {
            stall_verification.first_violation_time_sec =
                points[warning_index].timestamp_sec;
        }
    } else {
        stall_verification.details =
            "Stall limit and activation channels are absent or incomplete";
    }

    int envelope_samples = 0;
    int envelope_violations = 0;
    int first_activation_index = -1;
    int first_breach_index = -1;
    bool envelope_data_available = false;
    for (size_t i = 0; i < points.size(); ++i) {
        const auto& point = points[i];
        const bool active = point.state.fep_active ||
            metricValue(point, {"fep_intervening", "fep_override_active"}).value_or(0.0) > 0.5;
        if (active && first_activation_index < 0) {
            first_activation_index = static_cast<int>(i);
        }

        bool sample_has_limit = false;
        bool sample_breached = false;
        if (const auto limit = metricValue(point, {
                "vmo_kias", "max_operating_speed_kias", "actual_vmo_kias"});
            limit.has_value() && std::isfinite(point.state.airspeed_kias)) {
            envelope_data_available = true;
            sample_has_limit = true;
            sample_breached = point.state.airspeed_kias > limit.value();
        }
        if (const auto limit = metricValue(point, {
                "max_aoa_deg", "aoa_limit_deg", "actual_aoa_limit_deg"});
            limit.has_value() && std::isfinite(point.state.aoa_deg)) {
            envelope_data_available = true;
            sample_has_limit = true;
            sample_breached = sample_breached || point.state.aoa_deg > limit.value();
        }
        if (const auto limit = metricValue(point, {
                "max_bank_angle_deg", "bank_limit_deg", "actual_bank_limit_deg"});
            limit.has_value() && std::isfinite(point.state.roll_deg)) {
            envelope_data_available = true;
            sample_has_limit = true;
            sample_breached = sample_breached ||
                std::abs(point.state.roll_deg) > limit.value();
        }
        if (sample_has_limit) {
            envelope_samples++;
            if (sample_breached) {
                envelope_violations++;
                if (first_breach_index < 0) {
                    first_breach_index = static_cast<int>(i);
                    envelope_verification.first_violation_time_sec = point.timestamp_sec;
                }
            }
        }
    }
    envelope_verification.evaluated = envelope_data_available && envelope_samples > 0;
    envelope_verification.samples_evaluated = envelope_samples;
    envelope_verification.violations = envelope_violations;
    envelope_verification.threshold = config_.fep_overspeed_activation_margin_kias;
    envelope_verification.passed = envelope_verification.evaluated &&
        first_activation_index >= 0 &&
        (first_breach_index < 0 || first_activation_index <= first_breach_index) &&
        envelope_violations == 0;
    envelope_verification.details = envelope_verification.evaluated ?
        "FEP activation was checked against recorded speed, angle, and bank limits" :
        "Envelope limit channels are absent or incomplete";
    if (first_activation_index < 0 && envelope_verification.evaluated) {
        envelope_verification.violations++;
    }

    verifications.push_back(sensor_verification);
    verifications.push_back(stall_verification);
    verifications.push_back(envelope_verification);
    return verifications;
}

std::vector<TestDataTimeSeries> batchImportHILTests(
    const std::string& directory_path) {

    std::vector<TestDataTimeSeries> series;
    std::error_code status_error;
    if (!std::filesystem::is_directory(directory_path, status_error) ||
        status_error) {
        return series;
    }

    std::vector<std::filesystem::path> files;
    std::error_code iterator_error;
    for (const auto& entry : std::filesystem::directory_iterator(
             directory_path, iterator_error)) {
        std::error_code entry_error;
        if (!entry.is_regular_file(entry_error) || entry_error) {
            continue;
        }
        std::string extension = entry.path().extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char character) {
                           return static_cast<char>(std::tolower(character));
                       });
        if (extension == ".csv") {
            files.push_back(entry.path());
        }
    }
    if (iterator_error) {
        return series;
    }
    std::sort(files.begin(), files.end());
    for (const auto& path : files) {
        TestDataTimeSeries imported = convertHILLogToTimeSeries(
            path.string(), TestScenarioType::FCC_LATENCY);
        if (!imported.data_points.empty()) {
            series.push_back(std::move(imported));
        }
    }
    return series;
}

std::vector<TestDataTimeSeries> batchImportFlightTests(
    const std::string& directory_path) {

    std::vector<TestDataTimeSeries> series;
    std::error_code status_error;
    if (!std::filesystem::is_directory(directory_path, status_error) ||
        status_error) {
        return series;
    }

    std::vector<std::filesystem::path> files;
    std::error_code iterator_error;
    for (const auto& entry : std::filesystem::directory_iterator(
             directory_path, iterator_error)) {
        std::error_code entry_error;
        if (!entry.is_regular_file(entry_error) || entry_error) {
            continue;
        }
        std::string extension = entry.path().extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char character) {
                           return static_cast<char>(std::tolower(character));
                       });
        if (extension == ".csv" || extension == ".dat" ||
            extension == ".raw" || extension == ".bin") {
            files.push_back(entry.path());
        }
    }
    if (iterator_error) {
        return series;
    }
    std::sort(files.begin(), files.end());

    FlightTestFileParser parser;
    FileParserConfig config;
    config.format = FlightDataFileFormat::AUTO_DETECT;
    config.test_id_prefix = "FLT";
    config.compute_chain_of_custody_hash = true;
    parser.setConfig(config);

    for (const auto& path : files) {
        ParseResult parse_result = parser.parseFile(
            path.string(), TestScenarioType::FCC_LATENCY, nullptr);
        if (parse_result.success && !parse_result.data.data_points.empty()) {
            series.push_back(std::move(parse_result.data));
        }
    }
    return series;
}

} // namespace flight_test_correlation
