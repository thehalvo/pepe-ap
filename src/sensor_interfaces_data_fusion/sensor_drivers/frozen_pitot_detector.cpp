#include "../../../include/sensors/frozen_pitot_detector.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <sstream>

namespace autopilot {
namespace sensors {

FrozenPitotDetector::FrozenPitotDetector(const Configuration& config)
    : config_(config) {
    last_update_time_ = std::chrono::steady_clock::now();
    correlation_.last_calculation = last_update_time_;
}

FrozenPitotDetector::DetectionResult FrozenPitotDetector::detect(
    const AirDataMeasurements& air_data,
    const AircraftState& aircraft_state,
    const std::vector<PitotProbeStatus>& probe_status) {

    auto now = std::chrono::steady_clock::now();

    // Create historical sample
    HistoricalSample current_sample;
    current_sample.timestamp = now;
    current_sample.ias_kts = air_data.indicated_airspeed_kts;
    current_sample.altitude_ft = air_data.pressure_altitude_ft;
    current_sample.vertical_speed_ft_min = air_data.filtered_vs_ft_min;
    current_sample.static_pressure_pa = air_data.static_pressure_pa;
    current_sample.temperature_c = air_data.static_air_temperature_c;
    current_sample.tas_kts = air_data.true_airspeed_kts;
    current_sample.groundspeed_kts = aircraft_state.ground_speed_kts;
    current_sample.mach_number = air_data.mach_number;

    // Add to history
    addHistoricalSample(current_sample);

    // Initialize result
    DetectionResult result;
    result.detection_time = now;
    result.affected_probe_id = air_data.active_pitot_probe;

    // Need sufficient history for analysis
    if (history_.size() < 10) {
        result.status = DetectionStatus::NORMAL;
        result.diagnostic_info = "Insufficient data for analysis";
        return result;
    }

    // 1. Check for inverse IAS-altitude correlation
    float correlation = calculateIasAltitudeCorrelation();
    result.indicators.inverse_ias_altitude_correlation =
        (correlation < config_.correlation_threshold) &&
        (std::abs(current_sample.vertical_speed_ft_min) > 100);

    // 2. Validate IAS/TAS relationship
    result.indicators.abnormal_ias_vs_tas_relationship =
        !validateIasTasRelationship(current_sample.ias_kts,
                                   current_sample.tas_kts,
                                   current_sample.altitude_ft,
                                   current_sample.temperature_c);

    // 3. Check static pressure is changing normally (not frozen)
    if (history_.size() >= 2) {
        const auto& prev = history_[history_.size() - 2];
        float static_change = std::abs(current_sample.static_pressure_pa - prev.static_pressure_pa);
        float altitude_change = std::abs(current_sample.altitude_ft - prev.altitude_ft);

        // Static should change ~1 hPa per 30ft
        float expected_pressure_change = altitude_change * 0.0333f * 100.0f; // Pa
        result.indicators.static_pressure_normal =
            (static_change > expected_pressure_change * 0.5f) ||
            (altitude_change < 10.0f);
    }

    // 4. Temperature analysis
    result.indicators.temperature_conducive =
        analyzeTemperatureConditions(air_data.static_air_temperature_c,
                                   air_data.total_air_temperature_c,
                                   probe_status);

    // 5. Cross-sensor validation
    result.indicators.cross_sensor_disagreement =
        !performCrossSensorValidation(air_data, aircraft_state);

    // 6. Physics-based validation
    result.indicators.physics_violation =
        !checkPhysicsConstraints(aircraft_state, current_sample.ias_kts);

    // Calculate confidence score
    result.indicators.confidence_score = calculateConfidenceScore(result.indicators);

    // Update detection state
    updateDetectionState(result.indicators, result.indicators.confidence_score);
    result.status = current_status_;

    // Calculate time to detect if just confirmed
    if (current_status_ == DetectionStatus::CONFIRMED &&
        suspicion_counter_ == config_.confirmation_samples) {
        result.time_to_detect_ms = std::chrono::duration<float, std::milli>(
            now - first_suspicion_time_).count();
    }

    // Generate diagnostic info
    result.diagnostic_info = generateDiagnosticInfo(result.indicators, current_sample);

    // Add to history
    detection_history_.push_back(result);
    if (detection_history_.size() > MAX_HISTORY_ENTRIES) {
        detection_history_.erase(detection_history_.begin());
    }

    last_update_time_ = now;

    return result;
}

void FrozenPitotDetector::reset() {
    history_.clear();
    current_status_ = DetectionStatus::NORMAL;
    suspicion_counter_ = 0;
    correlation_ = CorrelationData{};
    detection_history_.clear();
}

float FrozenPitotDetector::calculateIasAltitudeCorrelation() {
    if (history_.size() < 10) return 0.0f;

    // Use Pearson correlation coefficient
    std::vector<float> ias_values;
    std::vector<float> altitude_values;

    // Get last 20 samples or available
    size_t samples = std::min(size_t(20), history_.size());
    for (size_t i = history_.size() - samples; i < history_.size(); ++i) {
        ias_values.push_back(history_[i].ias_kts);
        altitude_values.push_back(history_[i].altitude_ft);
    }

    // Calculate means
    float mean_ias = std::accumulate(ias_values.begin(), ias_values.end(), 0.0f) / samples;
    float mean_alt = std::accumulate(altitude_values.begin(), altitude_values.end(), 0.0f) / samples;

    // Calculate correlation
    float numerator = 0.0f;
    float denom_ias = 0.0f;
    float denom_alt = 0.0f;

    for (size_t i = 0; i < samples; ++i) {
        float ias_diff = ias_values[i] - mean_ias;
        float alt_diff = altitude_values[i] - mean_alt;

        numerator += ias_diff * alt_diff;
        denom_ias += ias_diff * ias_diff;
        denom_alt += alt_diff * alt_diff;
    }

    if (denom_ias < 0.0001f || denom_alt < 0.0001f) {
        return 0.0f; // No variance, can't calculate correlation
    }

    float correlation = numerator / (std::sqrt(denom_ias) * std::sqrt(denom_alt));

    correlation_.ias_altitude_correlation = correlation;
    correlation_.sample_count = samples;
    correlation_.last_calculation = std::chrono::steady_clock::now();

    return correlation;
}

bool FrozenPitotDetector::checkInverseRelationship(const HistoricalSample& current,
                                                   const HistoricalSample& previous) {
    float altitude_change = current.altitude_ft - previous.altitude_ft;
    float ias_change = current.ias_kts - previous.ias_kts;

    // Check if changes are significant
    if (std::abs(altitude_change) < 50.0f) {
        return false; // Not enough altitude change
    }

    // Normal behavior: IAS decreases with altitude (in climb)
    // Frozen pitot: IAS increases with altitude (in climb)

    // Climbing
    if (altitude_change > 0) {
        // Expected: IAS should decrease or stay same
        // Frozen: IAS increases
        return ias_change > config_.ias_altitude_sensitivity * (altitude_change / 100.0f);
    }
    // Descending
    else {
        // Expected: IAS should increase or stay same
        // Frozen: IAS decreases
        return ias_change < -config_.ias_altitude_sensitivity * (std::abs(altitude_change) / 100.0f);
    }
}

bool FrozenPitotDetector::validateIasTasRelationship(float ias_kts, float tas_kts,
                                                     float altitude_ft, float temperature_c) {
    // TAS = IAS * sqrt(rho0/rho)
    // Where rho is actual air density, rho0 is sea level standard

    // Calculate expected density ratio
    float temperature_k = temperature_c + 273.15f;
    float pressure_ratio = std::pow(1.0f - 0.0065f * altitude_ft * 0.3048f / 288.15f, 5.256f);
    float density_ratio = pressure_ratio * 288.15f / temperature_k;

    // Calculate expected TAS from IAS
    float expected_tas = ias_kts / std::sqrt(density_ratio);

    // Check deviation
    float deviation_percent = std::abs(tas_kts - expected_tas) / expected_tas * 100.0f;

    return deviation_percent <= config_.max_ias_tas_deviation_percent;
}

bool FrozenPitotDetector::performCrossSensorValidation(const AirDataMeasurements& air_data,
                                                       const AircraftState& aircraft_state) {
    // Compare airspeed with ground speed + wind
    // In calm winds, TAS should approximately equal ground speed

    // Get wind estimate (would come from FMS or weather data)
    // For now, assume max reasonable wind
    const float MAX_WIND_COMPONENT = 100.0f; // knots

    float tas_kts = air_data.true_airspeed_kts;
    float groundspeed_kts = aircraft_state.ground_speed_kts;

    // Check if difference could be explained by wind
    float speed_difference = std::abs(tas_kts - groundspeed_kts);

    if (speed_difference > config_.max_groundspeed_deviation_kts + MAX_WIND_COMPONENT) {
        return false; // Too large to be explained by wind
    }

    // Compare with INS velocity if available
    if (aircraft_state.has_ins_data) {
        // Convert INS velocity to airspeed magnitude
        float ins_velocity_ms = std::sqrt(
            aircraft_state.velocity_n_ms * aircraft_state.velocity_n_ms +
            aircraft_state.velocity_e_ms * aircraft_state.velocity_e_ms +
            aircraft_state.velocity_d_ms * aircraft_state.velocity_d_ms
        );
        float ins_velocity_kts = ins_velocity_ms * 1.94384f;

        float ins_difference = std::abs(tas_kts - ins_velocity_kts);
        if (ins_difference > config_.max_inertial_deviation_kts + MAX_WIND_COMPONENT) {
            return false;
        }
    }

    return true;
}

bool FrozenPitotDetector::checkPhysicsConstraints(const AircraftState& aircraft_state,
                                                  float indicated_airspeed_kts) {
    // Basic lift equation check
    // Lift = 0.5 * rho * V^2 * S * CL
    // In level flight, Lift = Weight

    // Check if aircraft is in relatively stable flight
    if (std::abs(aircraft_state.roll_angle_deg) > 30.0f ||
        std::abs(aircraft_state.vertical_speed_ft_min) > 1000.0f) {
        return true; // Can't validate in maneuvering flight
    }

    // Simplified check: verify IAS is reasonable for current weight and altitude
    // This would need aircraft-specific parameters in production

    // For now, just check if IAS is in reasonable range
    float min_ias_for_flight = 60.0f; // Typical stall speed
    float max_ias_for_altitude = 350.0f - aircraft_state.altitude_ft / 1000.0f * 10.0f;

    return (indicated_airspeed_kts >= min_ias_for_flight &&
            indicated_airspeed_kts <= max_ias_for_altitude);
}

bool FrozenPitotDetector::analyzeTemperatureConditions(float static_air_temp_c,
                                                       float total_air_temp_c,
                                                       const std::vector<PitotProbeStatus>& probe_status) {
    // Check if conditions are conducive to pitot icing
    bool temperature_range = (static_air_temp_c < config_.temperature_threshold_c &&
                             static_air_temp_c > -40.0f);

    // Check probe heating status
    bool heater_issues = false;
    for (const auto& probe : probe_status) {
        if (probe.heater_fault || !probe.heater_on) {
            heater_issues = true;
            break;
        }
    }

    // TAT vs SAT can indicate icing conditions
    // In icing, TAT might not recover fully due to ice accretion
    float expected_tat_rise = 0.2f * history_.back().mach_number * history_.back().mach_number *
                             (static_air_temp_c + 273.15f);
    float actual_tat_rise = total_air_temp_c - static_air_temp_c;

    bool tat_anomaly = std::abs(actual_tat_rise - expected_tat_rise) > 5.0f;

    return temperature_range && (heater_issues || tat_anomaly);
}

float FrozenPitotDetector::calculateConfidenceScore(const FrozenPitotIndicators& indicators) {
    float score = 0.0f;
    float weight_sum = 0.0f;

    // Weighted scoring of indicators
    struct IndicatorWeight {
        bool value;
        float weight;
    };

    std::vector<IndicatorWeight> weighted_indicators = {
        {indicators.inverse_ias_altitude_correlation, 0.35f},  // Primary indicator
        {indicators.abnormal_ias_vs_tas_relationship, 0.20f},
        {indicators.cross_sensor_disagreement, 0.20f},
        {indicators.physics_violation, 0.10f},
        {indicators.temperature_conducive, 0.10f},
        {!indicators.static_pressure_normal, 0.05f}  // Inverted - abnormal is bad
    };

    for (const auto& ind : weighted_indicators) {
        if (ind.value) {
            score += ind.weight;
        }
        weight_sum += ind.weight;
    }

    // Normalize to 0-1
    return score / weight_sum;
}

void FrozenPitotDetector::updateDetectionState(const FrozenPitotIndicators& indicators,
                                              float confidence_score) {
    auto now = std::chrono::steady_clock::now();

    // State machine logic
    switch (current_status_) {
        case DetectionStatus::NORMAL:
            if (confidence_score > config_.confidence_threshold * 0.6f) { // Lower threshold for suspicion
                current_status_ = DetectionStatus::SUSPECTED;
                suspicion_counter_ = 1;
                first_suspicion_time_ = now;
            }
            break;

        case DetectionStatus::SUSPECTED:
            if (confidence_score > config_.confidence_threshold) {
                suspicion_counter_++;

                if (suspicion_counter_ >= config_.confirmation_samples) {
                    // Check DO-178C timing requirement
                    auto elapsed_ms = std::chrono::duration<float, std::milli>(
                        now - first_suspicion_time_).count();

                    if (elapsed_ms <= config_.max_detection_time_ms) {
                        current_status_ = DetectionStatus::CONFIRMED;
                    } else {
                        // Took too long, but still frozen
                        current_status_ = DetectionStatus::CRITICAL;
                    }
                }
            } else if (confidence_score < config_.confidence_threshold * 0.4f) {
                // Clear suspicion if confidence drops significantly
                current_status_ = DetectionStatus::NORMAL;
                suspicion_counter_ = 0;
            }
            break;

        case DetectionStatus::CONFIRMED:
        case DetectionStatus::CRITICAL:
            // Remain in confirmed state until reset or confidence drops very low
            if (confidence_score < config_.confidence_threshold * 0.3f) {
                current_status_ = DetectionStatus::SUSPECTED;
                suspicion_counter_ = 1;
            }
            break;
    }
}

std::string FrozenPitotDetector::generateDiagnosticInfo(const FrozenPitotIndicators& indicators,
                                                        const HistoricalSample& current) {
    std::stringstream ss;

    ss << "Frozen Pitot Detection Status: " << static_cast<int>(current_status_) << "\n";
    ss << "Confidence: " << indicators.confidence_score << "\n";
    ss << "IAS: " << current.ias_kts << " kts, ";
    ss << "ALT: " << current.altitude_ft << " ft, ";
    ss << "VS: " << current.vertical_speed_ft_min << " fpm\n";
    ss << "Correlation: " << correlation_.ias_altitude_correlation << "\n";

    ss << "Indicators: ";
    if (indicators.inverse_ias_altitude_correlation) ss << "INVERSE_CORR ";
    if (indicators.abnormal_ias_vs_tas_relationship) ss << "IAS/TAS_ABNORMAL ";
    if (!indicators.static_pressure_normal) ss << "STATIC_ABNORMAL ";
    if (indicators.temperature_conducive) ss << "ICING_TEMP ";
    if (indicators.cross_sensor_disagreement) ss << "SENSOR_DISAGREE ";
    if (indicators.physics_violation) ss << "PHYSICS_VIOLATION ";

    return ss.str();
}

void FrozenPitotDetector::addHistoricalSample(const HistoricalSample& sample) {
    history_.push_back(sample);

    // Maintain size limit
    if (history_.size() > MAX_HISTORY_SIZE) {
        history_.pop_front();
    }
}

template<typename Getter>
float FrozenPitotDetector::calculateRateOfChange(Getter getter, size_t samples) {
    if (history_.size() < samples) return 0.0f;

    float sum_x = 0, sum_y = 0, sum_xy = 0, sum_xx = 0;
    size_t n = samples;

    for (size_t i = history_.size() - samples; i < history_.size(); ++i) {
        float x = i - (history_.size() - samples); // Time index
        float y = getter(history_[i]);

        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_xx += x * x;
    }

    // Linear regression slope
    float slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);

    // Convert to rate per second (assuming 50Hz sampling)
    return slope * 50.0f;
}

// SystemFrozenPitotDetector implementation

SystemFrozenPitotDetector::SystemFrozenPitotDetector() {
    // Will create detectors as needed
}

SystemFrozenPitotDetector::SystemDetectionResult SystemFrozenPitotDetector::detectSystemWide(
    const std::vector<AirDataMeasurements>& probe_measurements,
    const AircraftState& aircraft_state,
    const std::vector<PitotProbeStatus>& probe_status) {

    SystemDetectionResult result;

    // Ensure we have detectors for all probes
    while (probe_detectors_.size() < probe_measurements.size()) {
        probe_detectors_.push_back(std::make_unique<FrozenPitotDetector>());
    }

    // Run detection on each probe
    for (size_t i = 0; i < probe_measurements.size(); ++i) {
        auto detection = probe_detectors_[i]->detect(
            probe_measurements[i], aircraft_state, probe_status);

        result.probe_results.push_back(detection);

        if (detection.status == FrozenPitotDetector::DetectionStatus::CONFIRMED ||
            detection.status == FrozenPitotDetector::DetectionStatus::CRITICAL) {
            result.num_affected_probes++;
        }
    }

    // Check for common-mode failure
    result.system_wide_frozen = analyzeCommonModeFailure(result.probe_results);

    // Calculate system confidence
    float total_confidence = 0.0f;
    for (const auto& probe_result : result.probe_results) {
        total_confidence += probe_result.indicators.confidence_score;
    }
    result.system_confidence = total_confidence / probe_results.size();

    // Recommend failure mode
    if (result.system_wide_frozen || result.num_affected_probes > 1) {
        result.recommended_failure_mode = PitotStaticFailureMode::PITOT_BLOCKAGE;
    } else if (result.num_affected_probes == 1) {
        // Single probe affected - might be probe-specific
        result.recommended_failure_mode = PitotStaticFailureMode::PROBE_SPECIFIC_FAULT;
    }

    return result;
}

void SystemFrozenPitotDetector::resetAll() {
    for (auto& detector : probe_detectors_) {
        detector->reset();
    }
}

bool SystemFrozenPitotDetector::analyzeCommonModeFailure(
    const std::vector<FrozenPitotDetector::DetectionResult>& results) {

    if (results.size() < 2) return false;

    // Count confirmed detections
    int confirmed_count = 0;
    for (const auto& result : results) {
        if (result.status == FrozenPitotDetector::DetectionStatus::CONFIRMED ||
            result.status == FrozenPitotDetector::DetectionStatus::CRITICAL) {
            confirmed_count++;
        }
    }

    // Common-mode if more than half are affected
    return confirmed_count > static_cast<int>(results.size() / 2);
}

} // namespace sensors
} // namespace autopilot