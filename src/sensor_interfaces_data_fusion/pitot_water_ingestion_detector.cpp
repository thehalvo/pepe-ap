#include "sensors/pitot_water_ingestion_detector.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>

namespace autopilot {
namespace sensors {

PitotWaterIngestionDetector::PitotWaterIngestionDetector(
    const WaterIngestionDetectorConfig& config)
    : config_(config)
    , accumulation_state_{}
    , compliance_metrics_{} {
    accumulation_state_.phase = MoistureAccumulationState::MoisturePhase::DRY;
    accumulation_state_.previous_phase = MoistureAccumulationState::MoisturePhase::DRY;
    compliance_metrics_.meets_timing_requirements = true;
}

WaterIngestionDetectionResult PitotWaterIngestionDetector::detect(
    const std::vector<MoistureSensorReading>& moisture_readings,
    const std::vector<DrainLineStatus>& drain_status,
    const AirDataMeasurements& air_data,
    const std::vector<PitotProbeStatus>& probe_status,
    float environmental_temp_c,
    float dew_point_c) {

    auto detection_start = std::chrono::steady_clock::now();
    WaterIngestionDetectionResult result;
    result.water_ingestion_detected = false;
    result.confidence_score = 0.0f;
    result.severity = WaterIngestionDetectionResult::Severity::NONE;
    result.sources = {};

    auto validated_readings = validateMoistureReadings(moisture_readings);
    float aggregate_moisture = calculateAggregateMoistureLevel(validated_readings);

    bool moisture_triggered = aggregate_moisture >= config_.moisture_detection_threshold;
    result.sources.moisture_sensor_triggered = moisture_triggered;

    bool drain_anomaly = analyzedrainFlowPatterns(drain_status);
    result.sources.drain_flow_anomaly = drain_anomaly;

    bool accumulation_exceeded =
        accumulation_state_.time_weighted_accumulation >= config_.time_weighted_accumulation_limit ||
        accumulation_state_.accumulation_rate_per_second >= config_.accumulation_rate_threshold;
    result.sources.accumulation_threshold_exceeded = accumulation_exceeded;

    float temp_correlation = correlateMoistureWithTemperature(
        aggregate_moisture, environmental_temp_c, dew_point_c);
    result.sources.temperature_moisture_correlation = temp_correlation > 0.5f;

    bool cross_probe_anomaly = detectCrossProbeAnomaly(validated_readings, probe_status);
    result.sources.cross_probe_disagreement = cross_probe_anomaly;

    bool pressure_anomaly = false;
    if (air_data.data_valid) {
        float expected_dynamic_pressure = air_data.dynamic_pressure_pa;
        float static_pressure = air_data.static_pressure_pa;
        if (static_pressure > 0 && expected_dynamic_pressure > 0) {
            float pressure_ratio = expected_dynamic_pressure / static_pressure;
            pressure_anomaly = pressure_ratio < 0.001f && air_data.indicated_airspeed_kts > 50.0f;
        }
    }
    result.sources.pressure_anomaly_detected = pressure_anomaly;

    int detection_sources = 0;
    float weighted_confidence = 0.0f;

    if (moisture_triggered) {
        detection_sources++;
        float moisture_confidence = std::min(1.0f, aggregate_moisture / config_.moisture_critical_threshold);
        weighted_confidence += moisture_confidence * 0.35f;
    }

    if (drain_anomaly) {
        detection_sources++;
        weighted_confidence += 0.25f;
    }

    if (accumulation_exceeded) {
        detection_sources++;
        weighted_confidence += 0.15f;
    }

    if (result.sources.temperature_moisture_correlation) {
        detection_sources++;
        weighted_confidence += temp_correlation * 0.10f;
    }

    if (cross_probe_anomaly) {
        detection_sources++;
        weighted_confidence += 0.10f;
    }

    if (pressure_anomaly) {
        detection_sources++;
        weighted_confidence += 0.05f;
    }

    result.confidence_score = std::min(1.0f, weighted_confidence);

    if (detection_sources >= 2 && result.confidence_score >= 0.4f) {
        confirmation_counter_++;
        if (confirmation_counter_ >= config_.confirmation_sample_count) {
            result.water_ingestion_detected = true;
            if (!water_ingestion_active_) {
                water_ingestion_active_ = true;
                first_detection_time_ = detection_start;
            }
        }
    } else {
        confirmation_counter_ = std::max(0u, confirmation_counter_ - 1);
        if (confirmation_counter_ == 0) {
            water_ingestion_active_ = false;
        }
    }

    bool any_drain_blocked = false;
    for (const auto& drain : drain_status) {
        if (drain.blockage_detected) {
            any_drain_blocked = true;
            result.drain_system_affected = true;
            break;
        }
    }

    result.severity = determineSeverity(
        aggregate_moisture, any_drain_blocked, accumulation_state_.accumulation_rate_per_second);

    result.pitot_tube_affected = accumulation_state_.pitot_tube_accumulation >
        config_.moisture_detection_threshold;
    result.static_port_affected = accumulation_state_.static_port_accumulation >
        config_.moisture_detection_threshold;

    for (const auto& reading : validated_readings) {
        if (reading.moisture_level >= config_.moisture_warning_threshold) {
            result.affected_probe_id = reading.sensor_id;
            break;
        }
    }

    auto detection_end = std::chrono::steady_clock::now();
    result.detection_latency_ms = std::chrono::duration<float, std::milli>(
        detection_end - detection_start).count();
    result.detection_time = detection_end;

    generateRecommendedActions(result);

    result.diagnostic_evidence = generateDiagnosticEvidence(
        validated_readings, drain_status, result);

    HistoricalSample sample;
    sample.timestamp = detection_end;
    sample.average_moisture_level = aggregate_moisture;
    sample.max_moisture_level = 0.0f;
    for (const auto& r : validated_readings) {
        sample.max_moisture_level = std::max(sample.max_moisture_level, r.moisture_level);
    }
    sample.drain_flow_rate = drain_status.empty() ? 0.0f : drain_status[0].flow_rate_ml_per_min;
    sample.ambient_temp_c = environmental_temp_c;
    sample.dew_point_c = dew_point_c;
    sample.water_detected = result.water_ingestion_detected;
    addHistoricalSample(sample);

    updateComplianceMetrics(result, result.detection_latency_ms);

    if (result.water_ingestion_detected ||
        result.severity >= WaterIngestionDetectionResult::Severity::MODERATE) {
        detection_history_.push_back(result);
        if (detection_history_.size() > MAX_DETECTION_HISTORY) {
            detection_history_.pop_front();
        }
    }

    last_detection_time_ = detection_end;
    return result;
}

void PitotWaterIngestionDetector::updateAccumulationModel(
    const std::vector<MoistureSensorReading>& moisture_readings,
    const std::vector<DrainLineStatus>& drain_status,
    double dt) {

    if (dt <= 0.0 || dt > 1.0) {
        return;
    }

    auto validated = validateMoistureReadings(moisture_readings);
    float current_moisture = calculateAggregateMoistureLevel(validated);

    float total_drain_rate = 0.0f;
    for (const auto& drain : drain_status) {
        if (drain.drain_functional && !drain.blockage_detected) {
            total_drain_rate += drain.flow_rate_ml_per_min / 60.0f;
        }
    }

    float normalized_drain_rate = total_drain_rate * 0.01f;

    float previous_accumulation = accumulation_state_.pitot_tube_accumulation;

    float moisture_inflow = current_moisture * 0.1f * static_cast<float>(dt);
    float moisture_outflow = normalized_drain_rate * static_cast<float>(dt);

    accumulation_state_.pitot_tube_accumulation = std::clamp(
        previous_accumulation + moisture_inflow - moisture_outflow, 0.0f, 1.0f);

    accumulation_state_.static_port_accumulation = std::clamp(
        accumulation_state_.static_port_accumulation +
        (current_moisture * 0.05f - normalized_drain_rate * 0.5f) * static_cast<float>(dt),
        0.0f, 1.0f);

    accumulation_state_.drain_line_accumulation = std::clamp(
        accumulation_state_.drain_line_accumulation +
        (moisture_inflow * 0.3f - moisture_outflow * 1.5f),
        0.0f, 1.0f);

    accumulation_state_.probe_housing_accumulation = std::clamp(
        accumulation_state_.probe_housing_accumulation +
        (current_moisture * 0.02f - normalized_drain_rate * 0.2f) * static_cast<float>(dt),
        0.0f, 1.0f);

    accumulation_state_.accumulation_rate_per_second =
        (accumulation_state_.pitot_tube_accumulation - previous_accumulation) / static_cast<float>(dt);
    accumulation_state_.drainage_rate_per_second = normalized_drain_rate;
    accumulation_state_.net_accumulation_rate =
        accumulation_state_.accumulation_rate_per_second - accumulation_state_.drainage_rate_per_second;

    accumulation_state_.time_weighted_accumulation += current_moisture * static_cast<float>(dt);
    accumulation_state_.total_exposure_time += std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::duration<double>(dt));

    updateAccumulationPhase(accumulation_state_.pitot_tube_accumulation);
    calculateTimeToThreshold();
}

bool PitotWaterIngestionDetector::checkDrainLineHealth(
    const std::vector<DrainLineStatus>& drain_status) const {

    if (drain_status.empty()) {
        return false;
    }

    for (const auto& drain : drain_status) {
        if (!drain.drain_functional || drain.blockage_detected) {
            return false;
        }
    }
    return true;
}

bool PitotWaterIngestionDetector::detectDrainBlockage(const DrainLineStatus& drain_status) const {
    if (drain_status.blockage_detected) {
        return true;
    }

    if (drain_status.pressure_differential_pa > config_.max_pressure_differential_pa) {
        return true;
    }

    if (drain_status.flow_rate_ml_per_min < config_.min_drain_flow_rate_ml_per_min &&
        drain_status.time_since_last_flow > config_.max_time_without_flow) {
        return true;
    }

    if (drain_status.partial_blockage &&
        drain_status.flow_rate_ml_per_min < config_.min_drain_flow_rate_ml_per_min * 2.0f) {
        return true;
    }

    return false;
}

float PitotWaterIngestionDetector::calculateCondensationRisk(
    float ambient_temp_c,
    float dew_point_c,
    std::optional<float> surface_temp_c) const {

    float reference_temp = surface_temp_c.value_or(ambient_temp_c);

    float temp_margin = reference_temp - dew_point_c;

    if (temp_margin <= 0.0f) {
        return 1.0f;
    }

    if (temp_margin >= config_.condensation_risk_margin_c * 2.0f) {
        return 0.0f;
    }

    float risk = 1.0f - (temp_margin / (config_.condensation_risk_margin_c * 2.0f));

    if (ambient_temp_c >= config_.icing_min_temp_c &&
        ambient_temp_c <= config_.icing_max_temp_c) {
        risk = std::min(1.0f, risk + 0.2f);
    }

    return std::clamp(risk, 0.0f, 1.0f);
}

bool PitotWaterIngestionDetector::shouldActivateHeater(
    float ambient_temp_c,
    float moisture_level,
    bool in_precipitation) const {

    if (ambient_temp_c <= config_.icing_max_temp_c &&
        ambient_temp_c >= config_.icing_min_temp_c - 5.0f) {
        return true;
    }

    if (moisture_level >= config_.moisture_warning_threshold) {
        return true;
    }

    if (in_precipitation && ambient_temp_c <= 10.0f) {
        return true;
    }

    if (accumulation_state_.phase >= MoistureAccumulationState::MoisturePhase::MODERATE_MOISTURE) {
        return true;
    }

    return false;
}

void PitotWaterIngestionDetector::reset() {
    accumulation_state_ = MoistureAccumulationState{};
    accumulation_state_.phase = MoistureAccumulationState::MoisturePhase::DRY;
    accumulation_state_.previous_phase = MoistureAccumulationState::MoisturePhase::DRY;

    history_.clear();
    detection_history_.clear();

    water_ingestion_active_ = false;
    confirmation_counter_ = 0;
}

std::vector<WaterIngestionDetectionResult> PitotWaterIngestionDetector::getDetectionHistory() const {
    return std::vector<WaterIngestionDetectionResult>(
        detection_history_.begin(), detection_history_.end());
}

bool PitotWaterIngestionDetector::performBuiltInTest() {
    bool bit_passed = true;

    MoistureSensorReading test_reading;
    test_reading.sensor_id = 0xFF;
    test_reading.sensor_type = MoistureSensorType::CAPACITIVE;
    test_reading.moisture_level = 0.0f;
    test_reading.sensor_valid = true;
    test_reading.calibration_valid = true;
    test_reading.signal_to_noise_ratio = 20.0f;
    test_reading.consecutive_valid_samples = 10;

    std::vector<MoistureSensorReading> dry_readings = {test_reading};
    auto validated = validateMoistureReadings(dry_readings);
    if (validated.empty()) {
        bit_passed = false;
    }

    float aggregate = calculateAggregateMoistureLevel(validated);
    if (aggregate < 0.0f || aggregate > 1.0f) {
        bit_passed = false;
    }

    test_reading.moisture_level = 0.8f;
    dry_readings = {test_reading};
    validated = validateMoistureReadings(dry_readings);
    aggregate = calculateAggregateMoistureLevel(validated);
    if (aggregate < config_.moisture_critical_threshold) {
        bit_passed = false;
    }

    DrainLineStatus test_drain;
    test_drain.drain_id = 0xFF;
    test_drain.drain_functional = true;
    test_drain.blockage_detected = false;
    test_drain.flow_rate_ml_per_min = 1.0f;
    test_drain.pressure_differential_pa = 100.0f;

    if (detectDrainBlockage(test_drain)) {
        bit_passed = false;
    }

    test_drain.blockage_detected = true;
    if (!detectDrainBlockage(test_drain)) {
        bit_passed = false;
    }

    float risk = calculateCondensationRisk(10.0f, 15.0f, std::nullopt);
    if (risk < 0.5f) {
        bit_passed = false;
    }

    risk = calculateCondensationRisk(25.0f, 5.0f, std::nullopt);
    if (risk > 0.1f) {
        bit_passed = false;
    }

    compliance_metrics_.last_bit_time = std::chrono::steady_clock::now();
    compliance_metrics_.last_bit_passed = bit_passed;

    return bit_passed;
}

void PitotWaterIngestionDetector::updateConfig(const WaterIngestionDetectorConfig& config) {
    config_ = config;
}

PitotWaterIngestionDetector::ComplianceMetrics
PitotWaterIngestionDetector::getComplianceMetrics() const {
    return compliance_metrics_;
}

std::vector<MoistureSensorReading> PitotWaterIngestionDetector::validateMoistureReadings(
    const std::vector<MoistureSensorReading>& readings) const {

    std::vector<MoistureSensorReading> validated;
    validated.reserve(readings.size());

    for (const auto& reading : readings) {
        if (!reading.sensor_valid) {
            continue;
        }

        if (!reading.calibration_valid) {
            continue;
        }

        if (reading.signal_to_noise_ratio < config_.min_sensor_snr) {
            continue;
        }

        if (reading.consecutive_valid_samples < config_.min_consecutive_valid_samples) {
            continue;
        }

        if (reading.moisture_level < 0.0f || reading.moisture_level > 1.0f) {
            continue;
        }

        validated.push_back(reading);
    }

    return validated;
}

float PitotWaterIngestionDetector::calculateAggregateMoistureLevel(
    const std::vector<MoistureSensorReading>& readings) const {

    if (readings.empty()) {
        return 0.0f;
    }

    if (readings.size() == 1) {
        return readings[0].moisture_level;
    }

    std::vector<float> levels;
    levels.reserve(readings.size());
    for (const auto& r : readings) {
        levels.push_back(r.moisture_level);
    }

    std::sort(levels.begin(), levels.end());

    if (levels.size() >= 3) {
        float sum = 0.0f;
        size_t count = 0;
        for (size_t i = 1; i < levels.size() - 1; ++i) {
            sum += levels[i];
            count++;
        }
        if (count > 0) {
            return sum / static_cast<float>(count);
        }
    }

    float sum = std::accumulate(levels.begin(), levels.end(), 0.0f);
    return sum / static_cast<float>(levels.size());
}

bool PitotWaterIngestionDetector::detectCrossProbeAnomaly(
    const std::vector<MoistureSensorReading>& readings,
    const std::vector<PitotProbeStatus>& probe_status) const {

    if (readings.size() < 2) {
        return false;
    }

    float max_level = 0.0f;
    float min_level = 1.0f;

    for (const auto& reading : readings) {
        max_level = std::max(max_level, reading.moisture_level);
        min_level = std::min(min_level, reading.moisture_level);
    }

    float disagreement = max_level - min_level;

    if (disagreement > config_.cross_probe_moisture_disagreement_threshold) {
        return true;
    }

    for (const auto& probe : probe_status) {
        if (probe.is_valid) {
            for (const auto& reading : readings) {
                if (reading.sensor_id == probe.probe_id) {
                    if (reading.moisture_level > config_.moisture_warning_threshold &&
                        probe.heater_on && probe.probe_temperature_c > 30.0f) {
                        return true;
                    }
                }
            }
        }
    }

    return false;
}

float PitotWaterIngestionDetector::correlateMoistureWithTemperature(
    float moisture_level,
    float temp_c,
    float dew_point_c) const {

    float temp_margin = temp_c - dew_point_c;

    if (temp_margin <= 0.0f && moisture_level > config_.moisture_detection_threshold) {
        return 1.0f;
    }

    if (temp_margin > config_.condensation_risk_margin_c * 2.0f &&
        moisture_level > config_.moisture_warning_threshold) {
        return 0.2f;
    }

    float expected_moisture_risk = calculateCondensationRisk(temp_c, dew_point_c, std::nullopt);

    float correlation = 0.0f;
    if (expected_moisture_risk > 0.3f && moisture_level > config_.moisture_detection_threshold) {
        correlation = std::min(expected_moisture_risk, moisture_level);
    } else if (expected_moisture_risk < 0.1f && moisture_level > config_.moisture_warning_threshold) {
        correlation = 0.3f;
    }

    return std::clamp(correlation, 0.0f, 1.0f);
}

bool PitotWaterIngestionDetector::analyzedrainFlowPatterns(
    const std::vector<DrainLineStatus>& drain_status) const {

    if (drain_status.empty()) {
        return false;
    }

    for (const auto& drain : drain_status) {
        if (detectDrainBlockage(drain)) {
            return true;
        }

        if (drain.accumulated_volume_ml > 50.0f &&
            drain.flow_rate_ml_per_min < config_.min_drain_flow_rate_ml_per_min) {
            return true;
        }

        if (drain.heater_equipped && drain.heater_active &&
            drain.heater_effectiveness < 0.5f) {
            return true;
        }
    }

    if (drain_status.size() >= 2) {
        float max_flow = 0.0f;
        float min_flow = std::numeric_limits<float>::max();
        for (const auto& drain : drain_status) {
            max_flow = std::max(max_flow, drain.flow_rate_ml_per_min);
            min_flow = std::min(min_flow, drain.flow_rate_ml_per_min);
        }
        if (max_flow > 0.0f && (max_flow - min_flow) / max_flow > 0.7f) {
            return true;
        }
    }

    return false;
}

void PitotWaterIngestionDetector::updateAccumulationPhase(float aggregate_moisture) {
    accumulation_state_.previous_phase = accumulation_state_.phase;

    if (aggregate_moisture >= config_.moisture_saturation_threshold) {
        accumulation_state_.phase = MoistureAccumulationState::MoisturePhase::SATURATION;
    } else if (aggregate_moisture >= config_.moisture_critical_threshold) {
        accumulation_state_.phase = MoistureAccumulationState::MoisturePhase::HEAVY_MOISTURE;
    } else if (aggregate_moisture >= config_.moisture_warning_threshold) {
        accumulation_state_.phase = MoistureAccumulationState::MoisturePhase::MODERATE_MOISTURE;
    } else if (aggregate_moisture >= config_.moisture_detection_threshold) {
        accumulation_state_.phase = MoistureAccumulationState::MoisturePhase::LIGHT_MOISTURE;
    } else if (aggregate_moisture > 0.05f) {
        accumulation_state_.phase = MoistureAccumulationState::MoisturePhase::CONDENSATION;
    } else {
        accumulation_state_.phase = MoistureAccumulationState::MoisturePhase::DRY;
    }

    if (accumulation_state_.phase != accumulation_state_.previous_phase) {
        accumulation_state_.phase_transition_time = std::chrono::steady_clock::now();
        accumulation_state_.phase_transitions_count++;
    }
}

void PitotWaterIngestionDetector::calculateTimeToThreshold() {
    float current = accumulation_state_.pitot_tube_accumulation;
    float rate = accumulation_state_.net_accumulation_rate;

    if (rate > 0.001f) {
        float time_to_sat = (config_.moisture_saturation_threshold - current) / rate;
        accumulation_state_.estimated_time_to_saturation =
            std::chrono::seconds(static_cast<int64_t>(std::max(0.0f, time_to_sat)));
    } else {
        accumulation_state_.estimated_time_to_saturation = std::chrono::seconds::max();
    }

    if (rate < -0.001f) {
        float time_to_dry = current / (-rate);
        accumulation_state_.estimated_time_to_dry =
            std::chrono::seconds(static_cast<int64_t>(std::max(0.0f, time_to_dry)));
    } else {
        accumulation_state_.estimated_time_to_dry = std::chrono::seconds::max();
    }
}

WaterIngestionDetectionResult::Severity PitotWaterIngestionDetector::determineSeverity(
    float moisture_level,
    bool drain_blocked,
    float accumulation_rate) const {

    if (moisture_level >= config_.moisture_saturation_threshold ||
        (moisture_level >= config_.moisture_critical_threshold && drain_blocked)) {
        return WaterIngestionDetectionResult::Severity::CRITICAL;
    }

    if (moisture_level >= config_.moisture_critical_threshold ||
        (moisture_level >= config_.moisture_warning_threshold && drain_blocked)) {
        return WaterIngestionDetectionResult::Severity::SEVERE;
    }

    if (moisture_level >= config_.moisture_warning_threshold ||
        accumulation_rate >= config_.accumulation_rate_threshold) {
        return WaterIngestionDetectionResult::Severity::MODERATE;
    }

    if (moisture_level >= config_.moisture_detection_threshold) {
        return WaterIngestionDetectionResult::Severity::MINOR;
    }

    return WaterIngestionDetectionResult::Severity::NONE;
}

void PitotWaterIngestionDetector::generateRecommendedActions(
    WaterIngestionDetectionResult& result) const {

    result.recommended_actions.clear();

    switch (result.severity) {
        case WaterIngestionDetectionResult::Severity::CRITICAL:
            result.recommended_actions.push_back("IMMEDIATE: Switch to alternate air data source");
            result.recommended_actions.push_back("IMMEDIATE: Consider emergency descent to warmer air");
            result.recommended_actions.push_back("Activate all available pitot heat");
            result.recommended_actions.push_back("Notify ATC of degraded air data");
            result.recommended_actions.push_back("Consider alternate airport if conditions persist");
            break;

        case WaterIngestionDetectionResult::Severity::SEVERE:
            result.recommended_actions.push_back("Activate pitot heat to maximum");
            result.recommended_actions.push_back("Monitor alternate air data sources");
            result.recommended_actions.push_back("Consider altitude change to exit icing conditions");
            result.recommended_actions.push_back("Prepare for potential airspeed unreliability");
            break;

        case WaterIngestionDetectionResult::Severity::MODERATE:
            result.recommended_actions.push_back("Verify pitot heat is active");
            result.recommended_actions.push_back("Cross check airspeed with GPS ground speed");
            result.recommended_actions.push_back("Monitor moisture trend");
            result.recommended_actions.push_back("Consider climb or descent to exit moisture conditions");
            break;

        case WaterIngestionDetectionResult::Severity::MINOR:
            result.recommended_actions.push_back("Ensure pitot heat is on");
            result.recommended_actions.push_back("Monitor for increasing moisture");
            break;

        case WaterIngestionDetectionResult::Severity::NONE:
            break;
    }

    if (result.drain_system_affected) {
        result.recommended_actions.push_back("Drain system anomaly detected, maintenance required");
    }
}

std::string PitotWaterIngestionDetector::generateDiagnosticEvidence(
    const std::vector<MoistureSensorReading>& readings,
    const std::vector<DrainLineStatus>& drain_status,
    const WaterIngestionDetectionResult& result) const {

    std::ostringstream oss;
    oss << "Water Ingestion Detection Evidence:\n";
    oss << "  Detected: " << (result.water_ingestion_detected ? "YES" : "NO") << "\n";
    oss << "  Confidence: " << (result.confidence_score * 100.0f) << "%\n";
    oss << "  Severity: " << static_cast<int>(result.severity) << "\n";
    oss << "  Detection Latency: " << result.detection_latency_ms << "ms\n";

    oss << "  Sources:\n";
    oss << "    Moisture Sensor: " << (result.sources.moisture_sensor_triggered ? "TRIGGERED" : "OK") << "\n";
    oss << "    Drain Flow: " << (result.sources.drain_flow_anomaly ? "ANOMALY" : "OK") << "\n";
    oss << "    Accumulation: " << (result.sources.accumulation_threshold_exceeded ? "EXCEEDED" : "OK") << "\n";
    oss << "    Temp Correlation: " << (result.sources.temperature_moisture_correlation ? "YES" : "NO") << "\n";
    oss << "    Cross Probe: " << (result.sources.cross_probe_disagreement ? "DISAGREEMENT" : "OK") << "\n";
    oss << "    Pressure: " << (result.sources.pressure_anomaly_detected ? "ANOMALY" : "OK") << "\n";

    oss << "  Sensor Readings (" << readings.size() << " sensors):\n";
    for (const auto& r : readings) {
        oss << "    ID:" << static_cast<int>(r.sensor_id)
            << " Level:" << r.moisture_level
            << " Valid:" << r.sensor_valid << "\n";
    }

    oss << "  Drain Status (" << drain_status.size() << " drains):\n";
    for (const auto& d : drain_status) {
        oss << "    ID:" << static_cast<int>(d.drain_id)
            << " Flow:" << d.flow_rate_ml_per_min << "ml/min"
            << " Blocked:" << d.blockage_detected << "\n";
    }

    oss << "  Accumulation State:\n";
    oss << "    Pitot: " << accumulation_state_.pitot_tube_accumulation << "\n";
    oss << "    Static: " << accumulation_state_.static_port_accumulation << "\n";
    oss << "    Phase: " << static_cast<int>(accumulation_state_.phase) << "\n";
    oss << "    Rate: " << accumulation_state_.net_accumulation_rate << "/s\n";

    return oss.str();
}

void PitotWaterIngestionDetector::addHistoricalSample(const HistoricalSample& sample) {
    history_.push_back(sample);
    if (history_.size() > MAX_HISTORY_SIZE) {
        history_.pop_front();
    }
}

void PitotWaterIngestionDetector::updateComplianceMetrics(
    const WaterIngestionDetectionResult& result,
    float latency_ms) {

    compliance_metrics_.total_detections++;

    if (result.water_ingestion_detected) {
        compliance_metrics_.confirmed_detections++;
    }

    float n = static_cast<float>(compliance_metrics_.total_detections);
    compliance_metrics_.average_detection_latency_ms =
        ((n - 1.0f) * compliance_metrics_.average_detection_latency_ms + latency_ms) / n;

    compliance_metrics_.max_detection_latency_ms =
        std::max(compliance_metrics_.max_detection_latency_ms, latency_ms);

    compliance_metrics_.meets_timing_requirements =
        compliance_metrics_.max_detection_latency_ms <=
        static_cast<float>(config_.max_detection_latency.count());

    if (compliance_metrics_.total_detections > 0) {
        compliance_metrics_.detection_reliability =
            static_cast<float>(compliance_metrics_.confirmed_detections) /
            static_cast<float>(compliance_metrics_.total_detections);
    }
}

CapacitiveMoistureSensor::CapacitiveMoistureSensor(uint8_t sensor_id)
    : sensor_id_(sensor_id) {
}

bool CapacitiveMoistureSensor::initialize() {
    dry_baseline_ = 0.0f;
    wet_reference_ = 1.0f;
    initialized_ = true;
    last_calibration_time_ = std::chrono::steady_clock::now();
    return true;
}

MoistureSensorReading CapacitiveMoistureSensor::read() {
    MoistureSensorReading reading;
    reading.sensor_id = sensor_id_;
    reading.sensor_type = MoistureSensorType::CAPACITIVE;
    reading.moisture_level = 0.0f;
    reading.raw_value = 0.0f;
    reading.temperature_c = 20.0f;
    reading.sensor_valid = initialized_;
    reading.calibration_valid = initialized_;
    reading.timestamp = std::chrono::steady_clock::now();
    reading.signal_to_noise_ratio = 25.0f;
    reading.drift_from_baseline = 0.0f;
    reading.consecutive_valid_samples = initialized_ ? 10 : 0;
    return reading;
}

bool CapacitiveMoistureSensor::calibrate(float dry_reference, float wet_reference) {
    if (wet_reference <= dry_reference) {
        return false;
    }
    dry_baseline_ = dry_reference;
    wet_reference_ = wet_reference;
    last_calibration_time_ = std::chrono::steady_clock::now();
    return true;
}

bool CapacitiveMoistureSensor::selfTest() {
    return initialized_;
}

IntegratedWaterIngestionSystem::IntegratedWaterIngestionSystem()
    : detector_() {
}

void IntegratedWaterIngestionSystem::addMoistureSensor(
    std::unique_ptr<MoistureSensorHAL> sensor) {
    moisture_sensors_.push_back(std::move(sensor));
}

void IntegratedWaterIngestionSystem::addDrainSensor(
    std::unique_ptr<DrainLineSensor> sensor) {
    drain_sensors_.push_back(std::move(sensor));
}

bool IntegratedWaterIngestionSystem::initialize() {
    bool success = true;

    for (auto& sensor : moisture_sensors_) {
        if (!sensor->initialize()) {
            success = false;
        }
    }

    for (auto& sensor : drain_sensors_) {
        if (!sensor->initialize()) {
            success = false;
        }
    }

    initialized_ = success;
    return success;
}

WaterIngestionDetectionResult IntegratedWaterIngestionSystem::processCycle(
    const AirDataMeasurements& air_data,
    const std::vector<PitotProbeStatus>& probe_status,
    float environmental_temp_c,
    float dew_point_c) {

    auto moisture_readings = readAllMoistureSensors();
    auto drain_statuses = getAllDrainStatuses();

    return detector_.detect(
        moisture_readings,
        drain_statuses,
        air_data,
        probe_status,
        environmental_temp_c,
        dew_point_c);
}

PitotStaticFailureMode IntegratedWaterIngestionSystem::getRecommendedFailureMode(
    const WaterIngestionDetectionResult& result) const {

    if (!result.water_ingestion_detected) {
        if (result.drain_system_affected) {
            return PitotStaticFailureMode::DRAIN_HOLE_BLOCKAGE;
        }
        return PitotStaticFailureMode::NONE;
    }

    switch (result.severity) {
        case WaterIngestionDetectionResult::Severity::CRITICAL:
        case WaterIngestionDetectionResult::Severity::SEVERE:
            return PitotStaticFailureMode::WATER_INGESTION;

        case WaterIngestionDetectionResult::Severity::MODERATE:
            if (result.drain_system_affected) {
                return PitotStaticFailureMode::DRAIN_HOLE_BLOCKAGE;
            }
            return PitotStaticFailureMode::WATER_INGESTION;

        case WaterIngestionDetectionResult::Severity::MINOR:
            if (result.sources.drain_flow_anomaly) {
                return PitotStaticFailureMode::DRAIN_HOLE_BLOCKAGE;
            }
            return PitotStaticFailureMode::NONE;

        default:
            return PitotStaticFailureMode::NONE;
    }
}

bool IntegratedWaterIngestionSystem::performSystemBIT() {
    bool all_passed = true;

    for (auto& sensor : moisture_sensors_) {
        if (!sensor->selfTest()) {
            all_passed = false;
        }
    }

    for (auto& sensor : drain_sensors_) {
        if (!sensor->checkBlockage()) {
        }
    }

    if (!detector_.performBuiltInTest()) {
        all_passed = false;
    }

    return all_passed;
}

std::vector<MoistureSensorReading> IntegratedWaterIngestionSystem::readAllMoistureSensors() {
    std::vector<MoistureSensorReading> readings;
    readings.reserve(moisture_sensors_.size());

    for (auto& sensor : moisture_sensors_) {
        readings.push_back(sensor->read());
    }

    return readings;
}

std::vector<DrainLineStatus> IntegratedWaterIngestionSystem::getAllDrainStatuses() {
    std::vector<DrainLineStatus> statuses;
    statuses.reserve(drain_sensors_.size());

    for (auto& sensor : drain_sensors_) {
        statuses.push_back(sensor->getStatus());
    }

    return statuses;
}

} // namespace sensors
} // namespace autopilot
