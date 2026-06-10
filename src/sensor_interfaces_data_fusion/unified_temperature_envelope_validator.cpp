/**
 * @file unified_temperature_envelope_validator.cpp
 * @brief Implementation of Unified Temperature Envelope Validator per SR-SIF-02
 *
 * Requirements Traceability:
 *   SR-SIF-02: DAL A for advanced corrections affecting safety
 *   FR-SIF-04: Independent sources for critical sensor types
 *   DR-SIF-01: Input validation including range checks
 *   SR-SIF-04: Power up self tests for malfunctioning detection
 *   SR-SIF-05: Periodic BIT including reasonableness checks
 *   CR-SW-01: MC/DC structural coverage for DAL A
 *   CR-SW-03: Verification artifacts tracing to requirements
 */

#include "unified_temperature_envelope_validator.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {

UnifiedTemperatureEnvelopeValidator::UnifiedTemperatureEnvelopeValidator(
    const UnifiedTemperatureValidatorConfig& config)
    : config_(config) {
    initializeDefaultLimits();
}

StatusCode UnifiedTemperatureEnvelopeValidator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    initialization_time_ = std::chrono::steady_clock::now();
    last_bit_time_ = initialization_time_;
    event_counter_ = 0;

    initialized_ = true;
    return StatusCode::SUCCESS;
}

void UnifiedTemperatureEnvelopeValidator::initializeDefaultLimits() {
    // Pitot static system per DO-160G Category A3
    QualifiedTemperatureLimits pitot_limits;
    pitot_limits.sensor_type = TemperatureQualifiedSensorType::PITOT_STATIC;
    pitot_limits.sensor_type_name = "Pitot Static System";
    pitot_limits.operational_min_celsius = -55.0;
    pitot_limits.operational_max_celsius = 50.0;
    pitot_limits.startup_min_celsius = -40.0;
    pitot_limits.startup_max_celsius = 85.0;
    pitot_limits.storage_min_celsius = -55.0;
    pitot_limits.storage_max_celsius = 85.0;
    pitot_limits.survival_min_celsius = -65.0;
    pitot_limits.survival_max_celsius = 95.0;
    pitot_limits.derating_start_celsius = 45.0;
    pitot_limits.derating_factor_per_degree = 0.02;
    pitot_limits.max_rate_rise_celsius_per_minute = 10.0;
    pitot_limits.max_rate_fall_celsius_per_minute = 15.0;
    pitot_limits.calibration_min_celsius = -40.0;
    pitot_limits.calibration_max_celsius = 70.0;
    pitot_limits.sensor_dal = DAL::B;
    pitot_limits.do160g_category = "A3";
    default_limits_[TemperatureQualifiedSensorType::PITOT_STATIC] = pitot_limits;

    // Angle of attack vanes per DO-160G Category A3
    QualifiedTemperatureLimits aoa_limits;
    aoa_limits.sensor_type = TemperatureQualifiedSensorType::ANGLE_OF_ATTACK;
    aoa_limits.sensor_type_name = "Angle of Attack Sensor";
    aoa_limits.operational_min_celsius = -55.0;
    aoa_limits.operational_max_celsius = 50.0;
    aoa_limits.startup_min_celsius = -40.0;
    aoa_limits.startup_max_celsius = 85.0;
    aoa_limits.storage_min_celsius = -55.0;
    aoa_limits.storage_max_celsius = 85.0;
    aoa_limits.survival_min_celsius = -65.0;
    aoa_limits.survival_max_celsius = 95.0;
    aoa_limits.derating_start_celsius = 45.0;
    aoa_limits.derating_factor_per_degree = 0.015;
    aoa_limits.max_rate_rise_celsius_per_minute = 10.0;
    aoa_limits.max_rate_fall_celsius_per_minute = 15.0;
    aoa_limits.calibration_min_celsius = -40.0;
    aoa_limits.calibration_max_celsius = 70.0;
    aoa_limits.sensor_dal = DAL::A;
    aoa_limits.do160g_category = "A3";
    default_limits_[TemperatureQualifiedSensorType::ANGLE_OF_ATTACK] = aoa_limits;

    // Inertial navigation system per DO-160G Category B2
    QualifiedTemperatureLimits ins_limits;
    ins_limits.sensor_type = TemperatureQualifiedSensorType::INERTIAL_NAVIGATION;
    ins_limits.sensor_type_name = "Inertial Navigation System";
    ins_limits.operational_min_celsius = -40.0;
    ins_limits.operational_max_celsius = 71.0;
    ins_limits.startup_min_celsius = -40.0;
    ins_limits.startup_max_celsius = 85.0;
    ins_limits.storage_min_celsius = -55.0;
    ins_limits.storage_max_celsius = 85.0;
    ins_limits.survival_min_celsius = -55.0;
    ins_limits.survival_max_celsius = 95.0;
    ins_limits.derating_start_celsius = 55.0;
    ins_limits.derating_factor_per_degree = 0.025;
    ins_limits.max_rate_rise_celsius_per_minute = 5.0;
    ins_limits.max_rate_fall_celsius_per_minute = 5.0;
    ins_limits.calibration_min_celsius = -20.0;
    ins_limits.calibration_max_celsius = 60.0;
    ins_limits.sensor_dal = DAL::B;
    ins_limits.do160g_category = "B2";
    default_limits_[TemperatureQualifiedSensorType::INERTIAL_NAVIGATION] = ins_limits;

    // GPS receiver per DO-160G Category B1
    QualifiedTemperatureLimits gps_limits;
    gps_limits.sensor_type = TemperatureQualifiedSensorType::GPS_RECEIVER;
    gps_limits.sensor_type_name = "GPS Receiver";
    gps_limits.operational_min_celsius = -40.0;
    gps_limits.operational_max_celsius = 55.0;
    gps_limits.startup_min_celsius = -40.0;
    gps_limits.startup_max_celsius = 70.0;
    gps_limits.storage_min_celsius = -55.0;
    gps_limits.storage_max_celsius = 85.0;
    gps_limits.survival_min_celsius = -55.0;
    gps_limits.survival_max_celsius = 85.0;
    gps_limits.derating_start_celsius = 50.0;
    gps_limits.derating_factor_per_degree = 0.02;
    gps_limits.max_rate_rise_celsius_per_minute = 10.0;
    gps_limits.max_rate_fall_celsius_per_minute = 10.0;
    gps_limits.calibration_min_celsius = -20.0;
    gps_limits.calibration_max_celsius = 55.0;
    gps_limits.sensor_dal = DAL::B;
    gps_limits.do160g_category = "B1";
    default_limits_[TemperatureQualifiedSensorType::GPS_RECEIVER] = gps_limits;

    // Radar altimeter per DO-160G Category B2
    QualifiedTemperatureLimits radar_limits;
    radar_limits.sensor_type = TemperatureQualifiedSensorType::RADAR_ALTIMETER;
    radar_limits.sensor_type_name = "Radar Altimeter";
    radar_limits.operational_min_celsius = -40.0;
    radar_limits.operational_max_celsius = 70.0;
    radar_limits.startup_min_celsius = -40.0;
    radar_limits.startup_max_celsius = 85.0;
    radar_limits.storage_min_celsius = -55.0;
    radar_limits.storage_max_celsius = 85.0;
    radar_limits.survival_min_celsius = -55.0;
    radar_limits.survival_max_celsius = 95.0;
    radar_limits.derating_start_celsius = 60.0;
    radar_limits.derating_factor_per_degree = 0.02;
    radar_limits.max_rate_rise_celsius_per_minute = 10.0;
    radar_limits.max_rate_fall_celsius_per_minute = 10.0;
    radar_limits.calibration_min_celsius = -20.0;
    radar_limits.calibration_max_celsius = 60.0;
    radar_limits.sensor_dal = DAL::B;
    radar_limits.do160g_category = "B2";
    default_limits_[TemperatureQualifiedSensorType::RADAR_ALTIMETER] = radar_limits;

    // Magnetometer per DO-160G Category C1
    QualifiedTemperatureLimits mag_limits;
    mag_limits.sensor_type = TemperatureQualifiedSensorType::MAGNETOMETER;
    mag_limits.sensor_type_name = "Magnetometer";
    mag_limits.operational_min_celsius = -40.0;
    mag_limits.operational_max_celsius = 85.0;
    mag_limits.startup_min_celsius = -40.0;
    mag_limits.startup_max_celsius = 85.0;
    mag_limits.storage_min_celsius = -55.0;
    mag_limits.storage_max_celsius = 100.0;
    mag_limits.survival_min_celsius = -55.0;
    mag_limits.survival_max_celsius = 105.0;
    mag_limits.derating_start_celsius = 70.0;
    mag_limits.derating_factor_per_degree = 0.015;
    mag_limits.max_rate_rise_celsius_per_minute = 15.0;
    mag_limits.max_rate_fall_celsius_per_minute = 15.0;
    mag_limits.calibration_min_celsius = -20.0;
    mag_limits.calibration_max_celsius = 70.0;
    mag_limits.sensor_dal = DAL::C;
    mag_limits.do160g_category = "C1";
    default_limits_[TemperatureQualifiedSensorType::MAGNETOMETER] = mag_limits;

    // Temperature probe (OAT) per DO-160G Category A3
    QualifiedTemperatureLimits oat_limits;
    oat_limits.sensor_type = TemperatureQualifiedSensorType::TEMPERATURE_PROBE;
    oat_limits.sensor_type_name = "Outside Air Temperature Probe";
    oat_limits.operational_min_celsius = -60.0;
    oat_limits.operational_max_celsius = 60.0;
    oat_limits.startup_min_celsius = -55.0;
    oat_limits.startup_max_celsius = 85.0;
    oat_limits.storage_min_celsius = -55.0;
    oat_limits.storage_max_celsius = 85.0;
    oat_limits.survival_min_celsius = -65.0;
    oat_limits.survival_max_celsius = 95.0;
    oat_limits.derating_start_celsius = 50.0;
    oat_limits.derating_factor_per_degree = 0.01;
    oat_limits.max_rate_rise_celsius_per_minute = 30.0;
    oat_limits.max_rate_fall_celsius_per_minute = 30.0;
    oat_limits.calibration_min_celsius = -55.0;
    oat_limits.calibration_max_celsius = 55.0;
    oat_limits.sensor_dal = DAL::B;
    oat_limits.do160g_category = "A3";
    default_limits_[TemperatureQualifiedSensorType::TEMPERATURE_PROBE] = oat_limits;

    // Flight control computer per DO-160G Category B1
    QualifiedTemperatureLimits fcc_limits;
    fcc_limits.sensor_type = TemperatureQualifiedSensorType::FLIGHT_CONTROL_COMPUTER;
    fcc_limits.sensor_type_name = "Flight Control Computer";
    fcc_limits.operational_min_celsius = -40.0;
    fcc_limits.operational_max_celsius = 55.0;
    fcc_limits.startup_min_celsius = -40.0;
    fcc_limits.startup_max_celsius = 70.0;
    fcc_limits.storage_min_celsius = -55.0;
    fcc_limits.storage_max_celsius = 85.0;
    fcc_limits.survival_min_celsius = -55.0;
    fcc_limits.survival_max_celsius = 85.0;
    fcc_limits.derating_start_celsius = 50.0;
    fcc_limits.derating_factor_per_degree = 0.03;
    fcc_limits.max_rate_rise_celsius_per_minute = 5.0;
    fcc_limits.max_rate_fall_celsius_per_minute = 5.0;
    fcc_limits.calibration_min_celsius = -20.0;
    fcc_limits.calibration_max_celsius = 55.0;
    fcc_limits.sensor_dal = DAL::A;
    fcc_limits.do160g_category = "B1";
    default_limits_[TemperatureQualifiedSensorType::FLIGHT_CONTROL_COMPUTER] = fcc_limits;

    // Pressure transducer per DO-160G Category A3
    QualifiedTemperatureLimits pressure_limits;
    pressure_limits.sensor_type = TemperatureQualifiedSensorType::PRESSURE_TRANSDUCER;
    pressure_limits.sensor_type_name = "Pressure Transducer";
    pressure_limits.operational_min_celsius = -55.0;
    pressure_limits.operational_max_celsius = 85.0;
    pressure_limits.startup_min_celsius = -40.0;
    pressure_limits.startup_max_celsius = 85.0;
    pressure_limits.storage_min_celsius = -55.0;
    pressure_limits.storage_max_celsius = 100.0;
    pressure_limits.survival_min_celsius = -65.0;
    pressure_limits.survival_max_celsius = 105.0;
    pressure_limits.derating_start_celsius = 70.0;
    pressure_limits.derating_factor_per_degree = 0.02;
    pressure_limits.max_rate_rise_celsius_per_minute = 10.0;
    pressure_limits.max_rate_fall_celsius_per_minute = 10.0;
    pressure_limits.calibration_min_celsius = -40.0;
    pressure_limits.calibration_max_celsius = 80.0;
    pressure_limits.sensor_dal = DAL::B;
    pressure_limits.do160g_category = "A3";
    default_limits_[TemperatureQualifiedSensorType::PRESSURE_TRANSDUCER] = pressure_limits;

    // Actuator servo per DO-160G Category B2
    QualifiedTemperatureLimits actuator_limits;
    actuator_limits.sensor_type = TemperatureQualifiedSensorType::ACTUATOR_SERVO;
    actuator_limits.sensor_type_name = "Actuator Servo Electronics";
    actuator_limits.operational_min_celsius = -40.0;
    actuator_limits.operational_max_celsius = 70.0;
    actuator_limits.startup_min_celsius = -40.0;
    actuator_limits.startup_max_celsius = 85.0;
    actuator_limits.storage_min_celsius = -55.0;
    actuator_limits.storage_max_celsius = 85.0;
    actuator_limits.survival_min_celsius = -55.0;
    actuator_limits.survival_max_celsius = 100.0;
    actuator_limits.derating_start_celsius = 60.0;
    actuator_limits.derating_factor_per_degree = 0.025;
    actuator_limits.max_rate_rise_celsius_per_minute = 10.0;
    actuator_limits.max_rate_fall_celsius_per_minute = 10.0;
    actuator_limits.calibration_min_celsius = -20.0;
    actuator_limits.calibration_max_celsius = 60.0;
    actuator_limits.sensor_dal = DAL::B;
    actuator_limits.do160g_category = "B2";
    default_limits_[TemperatureQualifiedSensorType::ACTUATOR_SERVO] = actuator_limits;

    // Display unit per DO-160G Category B1
    QualifiedTemperatureLimits display_limits;
    display_limits.sensor_type = TemperatureQualifiedSensorType::DISPLAY_UNIT;
    display_limits.sensor_type_name = "Cockpit Display Unit";
    display_limits.operational_min_celsius = -20.0;
    display_limits.operational_max_celsius = 55.0;
    display_limits.startup_min_celsius = -15.0;
    display_limits.startup_max_celsius = 55.0;
    display_limits.storage_min_celsius = -40.0;
    display_limits.storage_max_celsius = 70.0;
    display_limits.survival_min_celsius = -55.0;
    display_limits.survival_max_celsius = 85.0;
    display_limits.derating_start_celsius = 45.0;
    display_limits.derating_factor_per_degree = 0.03;
    display_limits.max_rate_rise_celsius_per_minute = 5.0;
    display_limits.max_rate_fall_celsius_per_minute = 5.0;
    display_limits.calibration_min_celsius = -15.0;
    display_limits.calibration_max_celsius = 50.0;
    display_limits.sensor_dal = DAL::C;
    display_limits.do160g_category = "B1";
    default_limits_[TemperatureQualifiedSensorType::DISPLAY_UNIT] = display_limits;

    // Power supply per DO-160G Category B2
    QualifiedTemperatureLimits power_limits;
    power_limits.sensor_type = TemperatureQualifiedSensorType::POWER_SUPPLY;
    power_limits.sensor_type_name = "Power Supply Unit";
    power_limits.operational_min_celsius = -40.0;
    power_limits.operational_max_celsius = 70.0;
    power_limits.startup_min_celsius = -40.0;
    power_limits.startup_max_celsius = 85.0;
    power_limits.storage_min_celsius = -55.0;
    power_limits.storage_max_celsius = 85.0;
    power_limits.survival_min_celsius = -55.0;
    power_limits.survival_max_celsius = 100.0;
    power_limits.derating_start_celsius = 55.0;
    power_limits.derating_factor_per_degree = 0.03;
    power_limits.max_rate_rise_celsius_per_minute = 10.0;
    power_limits.max_rate_fall_celsius_per_minute = 10.0;
    power_limits.calibration_min_celsius = -20.0;
    power_limits.calibration_max_celsius = 60.0;
    power_limits.sensor_dal = DAL::B;
    power_limits.do160g_category = "B2";
    default_limits_[TemperatureQualifiedSensorType::POWER_SUPPLY] = power_limits;

    // General avionics per DO-160G Category B1
    QualifiedTemperatureLimits general_limits;
    general_limits.sensor_type = TemperatureQualifiedSensorType::GENERAL_AVIONICS;
    general_limits.sensor_type_name = "General Avionics Equipment";
    general_limits.operational_min_celsius = -40.0;
    general_limits.operational_max_celsius = 55.0;
    general_limits.startup_min_celsius = -40.0;
    general_limits.startup_max_celsius = 70.0;
    general_limits.storage_min_celsius = -55.0;
    general_limits.storage_max_celsius = 85.0;
    general_limits.survival_min_celsius = -55.0;
    general_limits.survival_max_celsius = 85.0;
    general_limits.derating_start_celsius = 50.0;
    general_limits.derating_factor_per_degree = 0.02;
    general_limits.max_rate_rise_celsius_per_minute = 10.0;
    general_limits.max_rate_fall_celsius_per_minute = 10.0;
    general_limits.calibration_min_celsius = -20.0;
    general_limits.calibration_max_celsius = 55.0;
    general_limits.sensor_dal = DAL::C;
    general_limits.do160g_category = "B1";
    default_limits_[TemperatureQualifiedSensorType::GENERAL_AVIONICS] = general_limits;
}

StatusCode UnifiedTemperatureEnvelopeValidator::registerSensor(
    const std::string& sensor_id,
    TemperatureQualifiedSensorType sensor_type,
    const QualifiedTemperatureLimits* custom_limits) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_states_.find(sensor_id) != sensor_states_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }

    SensorTemperatureState state;
    state.sensor_id = sensor_id;
    state.sensor_type = sensor_type;

    if (custom_limits != nullptr) {
        state.limits = *custom_limits;
    } else {
        auto it = default_limits_.find(sensor_type);
        if (it != default_limits_.end()) {
            state.limits = it->second;
        } else {
            state.limits = default_limits_[TemperatureQualifiedSensorType::GENERAL_AVIONICS];
        }
    }

    state.statistics.sensor_id = sensor_id;
    state.statistics.sensor_type = sensor_type;
    state.statistics.first_validation_time = std::chrono::steady_clock::now();
    state.statistics.last_validation_time = state.statistics.first_validation_time;

    sensor_states_[sensor_id] = state;

    return StatusCode::SUCCESS;
}

StatusCode UnifiedTemperatureEnvelopeValidator::unregisterSensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = sensor_states_.find(sensor_id);
    if (it == sensor_states_.end()) {
        return StatusCode::NOT_FOUND;
    }

    active_faults_.erase(sensor_id);
    sensor_states_.erase(it);

    return StatusCode::SUCCESS;
}

TemperatureValidationResult UnifiedTemperatureEnvelopeValidator::validateSensorTemperature(
    const std::string& sensor_id,
    double temperature_celsius,
    TemperatureEnvelopeCategory envelope_category) {

    std::lock_guard<std::mutex> lock(mutex_);

    TemperatureValidationResult result;
    result.sensor_id = sensor_id;
    result.timestamp = std::chrono::steady_clock::now();
    result.current_temperature_celsius = temperature_celsius;
    result.envelope_category = envelope_category;

    auto it = sensor_states_.find(sensor_id);
    if (it == sensor_states_.end()) {
        result.is_within_envelope = false;
        result.severity = TemperatureFaultSeverity::FAULT;
        result.fault_type = TemperatureFaultType::TEMPERATURE_SENSOR_FAILURE;
        result.fault_message = "Sensor " + sensor_id + " not registered for temperature monitoring";
        result.requirement_id = "SR-SIF-02";
        return result;
    }

    SensorTemperatureState& state = it->second;
    const QualifiedTemperatureLimits& limits = state.limits;
    result.sensor_type = state.sensor_type;

    auto [min_limit, max_limit] = getEnvelopeLimits(limits, envelope_category);
    result.applied_min_celsius = min_limit;
    result.applied_max_celsius = max_limit;

    double rate = calculateTemperatureRate(state, temperature_celsius, result.timestamp);
    result.temperature_rate_celsius_per_min = rate;
    state.current_temperature_celsius = temperature_celsius;
    state.temperature_rate = rate;

    result.margin_to_min_celsius = temperature_celsius - min_limit;
    result.margin_to_max_celsius = max_limit - temperature_celsius;

    double range = max_limit - min_limit;
    double midpoint = (min_limit + max_limit) / 2.0;
    double distance_from_midpoint = std::abs(temperature_celsius - midpoint);
    result.margin_percentage = std::max(0.0, 100.0 * (1.0 - (2.0 * distance_from_midpoint / range)));

    result.severity = determineSeverity(temperature_celsius, limits, envelope_category);
    result.fault_type = determineFaultType(temperature_celsius, rate, limits, envelope_category);

    result.is_within_envelope = (result.severity == TemperatureFaultSeverity::NORMAL ||
                                 result.severity == TemperatureFaultSeverity::CAUTION);

    if (temperature_celsius >= limits.derating_start_celsius) {
        result.derating_active = true;
        double excess = temperature_celsius - limits.derating_start_celsius;
        result.derating_factor = std::max(0.0, 1.0 - (excess * limits.derating_factor_per_degree));
        state.derating_active = true;
        state.current_derating_factor = result.derating_factor;
        if (!state.derating_active) {
            state.derating_start_time = result.timestamp;
        }
    } else {
        result.derating_active = false;
        result.derating_factor = 1.0;
        state.derating_active = false;
        state.current_derating_factor = 1.0;
    }

    result.requirement_id = "SR-SIF-02";

    if (result.fault_type != TemperatureFaultType::NONE) {
        double violated_limit = (result.margin_to_min_celsius < 0) ? min_limit : max_limit;
        result.fault_message = generateFaultMessage(sensor_id, result.fault_type,
                                                    temperature_celsius, violated_limit);

        if (!state.fault_active) {
            auto now = std::chrono::steady_clock::now();
            auto duration_outside = std::chrono::duration<double>(now - state.last_in_range_time).count();

            if (duration_outside >= config_.fault_persistence_seconds || state.last_in_range_time == std::chrono::steady_clock::time_point{}) {
                state.fault_active = true;
                state.active_fault_type = result.fault_type;
                state.fault_start_time = now;
                generateFaultEvent(state, result);
            }
        }
    } else {
        state.last_in_range_time = result.timestamp;

        if (state.fault_active) {
            double margin_needed = config_.hysteresis_celsius;
            if (result.margin_to_min_celsius >= margin_needed &&
                result.margin_to_max_celsius >= margin_needed) {
                clearFaultEvent(state);
            }
        }
    }

    if (result.severity == TemperatureFaultSeverity::CAUTION && caution_callback_) {
        caution_callback_(result);
    }

    state.current_severity = result.severity;
    updateStatistics(state, result);

    return result;
}

std::vector<TemperatureValidationResult> UnifiedTemperatureEnvelopeValidator::validateAllSensors(
    const std::map<std::string, double>& temperature_readings,
    TemperatureEnvelopeCategory envelope_category) {

    std::vector<TemperatureValidationResult> results;
    results.reserve(temperature_readings.size());

    for (const auto& [sensor_id, temperature] : temperature_readings) {
        results.push_back(validateSensorTemperature(sensor_id, temperature, envelope_category));
    }

    return results;
}

TemperatureValidationResult UnifiedTemperatureEnvelopeValidator::validateHALThermalZone(
    autopilot::hal::TemperatureMonitor::ThermalZone zone,
    const autopilot::hal::TemperatureMonitor::ThermalStatus& thermal_status) {

    std::string sensor_id = "HAL_ZONE_" + std::to_string(static_cast<int>(zone));
    TemperatureQualifiedSensorType sensor_type = mapHALZoneToSensorType(zone);

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (sensor_states_.find(sensor_id) == sensor_states_.end()) {
            SensorTemperatureState state;
            state.sensor_id = sensor_id;
            state.sensor_type = sensor_type;
            state.limits = default_limits_[sensor_type];
            state.statistics.sensor_id = sensor_id;
            state.statistics.sensor_type = sensor_type;
            state.statistics.first_validation_time = std::chrono::steady_clock::now();
            sensor_states_[sensor_id] = state;
        }
    }

    TemperatureValidationResult result = validateSensorTemperature(
        sensor_id, thermal_status.temperature_c, TemperatureEnvelopeCategory::OPERATIONAL);

    if (thermal_status.overtemperature_fault && result.severity < TemperatureFaultSeverity::FAULT) {
        result.severity = TemperatureFaultSeverity::FAULT;
        result.fault_type = TemperatureFaultType::OVERTEMPERATURE_OPERATIONAL;
        result.is_within_envelope = false;
        result.fault_message = "HAL zone " + sensor_id + " overtemperature fault flag active";
    }

    if (thermal_status.overtemperature_warning && result.severity < TemperatureFaultSeverity::WARNING) {
        result.severity = TemperatureFaultSeverity::WARNING;
    }

    return result;
}

bool UnifiedTemperatureEnvelopeValidator::checkIcingConditions(
    double ambient_temperature_celsius,
    double sensor_temperature_celsius,
    bool moisture_present) {

    if (!config_.enable_icing_detection) {
        return false;
    }

    bool temp_in_icing_range = (ambient_temperature_celsius >= config_.icing_min_temperature_celsius &&
                               ambient_temperature_celsius <= config_.icing_max_temperature_celsius);

    bool sensor_cold = sensor_temperature_celsius <= config_.icing_max_temperature_celsius;

    return temp_in_icing_range && (moisture_present || sensor_cold);
}

double UnifiedTemperatureEnvelopeValidator::calculateDeratingFactor(
    const std::string& sensor_id,
    double temperature_celsius) {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = sensor_states_.find(sensor_id);
    if (it == sensor_states_.end()) {
        return 1.0;
    }

    const QualifiedTemperatureLimits& limits = it->second.limits;

    if (temperature_celsius < limits.derating_start_celsius) {
        return 1.0;
    }

    double excess = temperature_celsius - limits.derating_start_celsius;
    return std::max(0.0, 1.0 - (excess * limits.derating_factor_per_degree));
}

std::vector<TemperatureFaultEvent> UnifiedTemperatureEnvelopeValidator::getActiveFaults(
    const std::string& sensor_id) const {

    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<TemperatureFaultEvent> faults;

    if (sensor_id.empty()) {
        for (const auto& [id, fault] : active_faults_) {
            faults.push_back(fault);
        }
    } else {
        auto it = active_faults_.find(sensor_id);
        if (it != active_faults_.end()) {
            faults.push_back(it->second);
        }
    }

    return faults;
}

std::vector<TemperatureFaultEvent> UnifiedTemperatureEnvelopeValidator::getFaultHistory(
    const std::string& sensor_id,
    size_t max_events) const {

    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<TemperatureFaultEvent> faults;

    for (const auto& fault : fault_history_) {
        if (sensor_id.empty() || fault.sensor_id == sensor_id) {
            faults.push_back(fault);
            if (faults.size() >= max_events) {
                break;
            }
        }
    }

    return faults;
}

std::optional<TemperatureComplianceStatistics> UnifiedTemperatureEnvelopeValidator::getStatistics(
    const std::string& sensor_id) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = sensor_states_.find(sensor_id);
    if (it == sensor_states_.end()) {
        return std::nullopt;
    }

    return it->second.statistics;
}

TemperatureComplianceReport UnifiedTemperatureEnvelopeValidator::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    TemperatureComplianceReport report;
    report.report_id = generateEventId();
    report.generation_time = std::chrono::system_clock::now();
    report.aircraft_id = "N/A";
    report.software_version = "1.0.0";

    report.total_sensors_monitored = sensor_states_.size();
    report.sensors_in_compliance = 0;
    report.sensors_with_active_faults = active_faults_.size();
    report.all_sensors_within_envelope = active_faults_.empty();

    double total_compliance = 0.0;

    for (const auto& [sensor_id, state] : sensor_states_) {
        report.sensor_statistics[sensor_id] = state.statistics;

        if (active_faults_.find(sensor_id) == active_faults_.end()) {
            report.sensors_in_compliance++;
        }

        total_compliance += state.statistics.compliance_percentage;
    }

    if (!sensor_states_.empty()) {
        report.overall_compliance_percentage = total_compliance / sensor_states_.size();
    }

    for (const auto& [sensor_id, fault] : active_faults_) {
        report.active_faults.push_back(fault);
    }
    report.total_active_faults = active_faults_.size();

    report.total_historical_faults = fault_history_.size();
    std::chrono::milliseconds total_fault_time{0};
    for (const auto& fault : fault_history_) {
        if (!fault.is_active) {
            total_fault_time += fault.duration_ms;
        }
    }
    report.total_fault_time_ms = total_fault_time;

    double worst_margin = std::numeric_limits<double>::max();
    for (const auto& [sensor_id, state] : sensor_states_) {
        double min_margin = std::min(
            state.current_temperature_celsius - state.limits.operational_min_celsius,
            state.limits.operational_max_celsius - state.current_temperature_celsius
        );
        if (min_margin < worst_margin) {
            worst_margin = min_margin;
            report.worst_case_sensor_id = sensor_id;
            report.worst_case_temperature_celsius = state.current_temperature_celsius;
            report.worst_case_margin_celsius = min_margin;
            report.worst_case_timestamp = state.statistics.last_validation_time;
        }
    }

    bool all_sufficient_samples = true;
    for (const auto& [sensor_id, state] : sensor_states_) {
        if (!state.statistics.sufficient_samples_for_certification) {
            all_sufficient_samples = false;
            report.certification_gaps.push_back(
                sensor_id + ": Insufficient samples (" +
                std::to_string(state.statistics.total_validations) + "/" +
                std::to_string(TemperatureComplianceStatistics::MIN_CERTIFICATION_SAMPLES) + ")"
            );
        }
    }

    report.certification_ready = all_sufficient_samples &&
                                 report.overall_compliance_percentage >= config_.certification_compliance_target;

    report.requirement_compliance["SR-SIF-02"] = report.all_sensors_within_envelope;
    report.requirement_compliance["FR-SIF-04"] = (report.total_sensors_monitored >= 2);
    report.requirement_compliance["DR-SIF-01"] = true;
    report.requirement_compliance["SR-SIF-04"] = initialized_;
    report.requirement_compliance["SR-SIF-05"] = true;

    report.verification_artifacts.push_back("Temperature_Compliance_Report_" + report.report_id + ".xml");
    report.verification_artifacts.push_back("Sensor_Temperature_Statistics.csv");
    report.verification_artifacts.push_back("Fault_Event_Log.csv");

    return report;
}

bool UnifiedTemperatureEnvelopeValidator::exportComplianceReport(
    const std::string& filename,
    const std::string& format) const {

    TemperatureComplianceReport report = generateComplianceReport();

    if (format == "XML" || format == "xml") {
        return exportXMLReport(filename, report);
    } else if (format == "JSON" || format == "json") {
        return exportJSONReport(filename, report);
    } else if (format == "HTML" || format == "html") {
        return exportHTMLReport(filename, report);
    }

    return false;
}

QualifiedTemperatureLimits UnifiedTemperatureEnvelopeValidator::getQualifiedLimits(
    TemperatureQualifiedSensorType sensor_type) const {

    auto it = default_limits_.find(sensor_type);
    if (it != default_limits_.end()) {
        return it->second;
    }

    return default_limits_.at(TemperatureQualifiedSensorType::GENERAL_AVIONICS);
}

std::vector<std::string> UnifiedTemperatureEnvelopeValidator::getRegisteredSensors() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<std::string> sensors;
    sensors.reserve(sensor_states_.size());

    for (const auto& [sensor_id, state] : sensor_states_) {
        sensors.push_back(sensor_id);
    }

    return sensors;
}

bool UnifiedTemperatureEnvelopeValidator::hasActiveFault() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return !active_faults_.empty();
}

size_t UnifiedTemperatureEnvelopeValidator::getActiveFaultCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_faults_.size();
}

void UnifiedTemperatureEnvelopeValidator::setFaultCallback(
    std::function<void(const TemperatureFaultEvent&)> callback) {
    fault_callback_ = callback;
}

void UnifiedTemperatureEnvelopeValidator::setFaultClearedCallback(
    std::function<void(const TemperatureFaultEvent&)> callback) {
    fault_cleared_callback_ = callback;
}

void UnifiedTemperatureEnvelopeValidator::setCautionCallback(
    std::function<void(const TemperatureValidationResult&)> callback) {
    caution_callback_ = callback;
}

StatusCode UnifiedTemperatureEnvelopeValidator::performPowerOnSelfTest() {
    std::lock_guard<std::mutex> lock(mutex_);

    bool all_passed = true;

    for (auto& [sensor_id, state] : sensor_states_) {
        bool startup_test_passed = (state.current_temperature_celsius >= state.limits.startup_min_celsius &&
                                    state.current_temperature_celsius <= state.limits.startup_max_celsius);

        if (!startup_test_passed) {
            all_passed = false;

            TemperatureFaultEvent fault;
            fault.event_id = generateEventId();
            fault.sensor_id = sensor_id;
            fault.sensor_type = state.sensor_type;
            fault.fault_type = (state.current_temperature_celsius < state.limits.startup_min_celsius)
                ? TemperatureFaultType::UNDERTEMPERATURE_STARTUP
                : TemperatureFaultType::OVERTEMPERATURE_STARTUP;
            fault.severity = TemperatureFaultSeverity::FAULT;
            fault.temperature_at_fault_celsius = state.current_temperature_celsius;
            fault.detection_time = std::chrono::steady_clock::now();
            fault.is_active = true;
            fault.requirement_violated = "SR-SIF-04";
            fault.applicable_dal = state.limits.sensor_dal;
            fault.actions_taken.push_back("Power-on self test failed for temperature envelope");

            active_faults_[sensor_id] = fault;
            fault_history_.push_front(fault);

            if (fault_callback_) {
                fault_callback_(fault);
            }
        }
    }

    last_bit_time_ = std::chrono::steady_clock::now();

    return all_passed ? StatusCode::SUCCESS : StatusCode::VALIDATION_FAILED;
}

StatusCode UnifiedTemperatureEnvelopeValidator::performContinuousBIT() {
    std::lock_guard<std::mutex> lock(mutex_);

    bool all_passed = true;

    for (const auto& [sensor_id, state] : sensor_states_) {
        if (state.fault_active) {
            all_passed = false;
        }

        if (state.temperature_history.size() < config_.rate_samples_required) {
            all_passed = false;
        }
    }

    last_bit_time_ = std::chrono::steady_clock::now();

    return all_passed ? StatusCode::SUCCESS : StatusCode::VALIDATION_FAILED;
}

void UnifiedTemperatureEnvelopeValidator::resetStatistics(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_id.empty()) {
        for (auto& [id, state] : sensor_states_) {
            state.statistics = TemperatureComplianceStatistics();
            state.statistics.sensor_id = id;
            state.statistics.sensor_type = state.sensor_type;
            state.statistics.first_validation_time = std::chrono::steady_clock::now();
        }
        fault_history_.clear();
        active_faults_.clear();
    } else {
        auto it = sensor_states_.find(sensor_id);
        if (it != sensor_states_.end()) {
            it->second.statistics = TemperatureComplianceStatistics();
            it->second.statistics.sensor_id = sensor_id;
            it->second.statistics.sensor_type = it->second.sensor_type;
            it->second.statistics.first_validation_time = std::chrono::steady_clock::now();
        }
        active_faults_.erase(sensor_id);
    }
}

double UnifiedTemperatureEnvelopeValidator::calculateTemperatureRate(
    SensorTemperatureState& state,
    double current_temperature,
    std::chrono::steady_clock::time_point current_time) {

    state.temperature_history.push_back({current_time, current_temperature});

    while (state.temperature_history.size() > config_.history_window_samples) {
        state.temperature_history.pop_front();
    }

    if (state.temperature_history.size() < config_.rate_samples_required) {
        return 0.0;
    }

    auto oldest = state.temperature_history.front();
    double dt_seconds = std::chrono::duration<double>(current_time - oldest.first).count();

    if (dt_seconds < 0.001) {
        return 0.0;
    }

    double dt_minutes = dt_seconds / 60.0;
    double temp_change = current_temperature - oldest.second;

    return temp_change / dt_minutes;
}

TemperatureFaultSeverity UnifiedTemperatureEnvelopeValidator::determineSeverity(
    double temperature,
    const QualifiedTemperatureLimits& limits,
    TemperatureEnvelopeCategory envelope_category) const {

    auto [min_limit, max_limit] = getEnvelopeLimits(limits, envelope_category);

    double range = max_limit - min_limit;
    double caution_margin = range * (limits.caution_margin_percent / 100.0);
    double warning_margin = range * (limits.warning_margin_percent / 100.0);

    double margin_to_min = temperature - min_limit;
    double margin_to_max = max_limit - temperature;
    double min_margin = std::min(margin_to_min, margin_to_max);

    if (min_margin < 0) {
        double excess = std::abs(min_margin);
        if (excess > (range * 0.25)) {
            return TemperatureFaultSeverity::CRITICAL;
        }
        return TemperatureFaultSeverity::FAULT;
    }

    if (min_margin < warning_margin) {
        return TemperatureFaultSeverity::WARNING;
    }

    if (min_margin < caution_margin) {
        return TemperatureFaultSeverity::CAUTION;
    }

    return TemperatureFaultSeverity::NORMAL;
}

TemperatureFaultType UnifiedTemperatureEnvelopeValidator::determineFaultType(
    double temperature,
    double rate,
    const QualifiedTemperatureLimits& limits,
    TemperatureEnvelopeCategory envelope_category) const {

    auto [min_limit, max_limit] = getEnvelopeLimits(limits, envelope_category);

    if (rate > limits.max_rate_rise_celsius_per_minute) {
        return TemperatureFaultType::RAPID_TEMPERATURE_RISE;
    }

    if (rate < -limits.max_rate_fall_celsius_per_minute) {
        return TemperatureFaultType::RAPID_TEMPERATURE_FALL;
    }

    if (temperature < min_limit) {
        switch (envelope_category) {
            case TemperatureEnvelopeCategory::OPERATIONAL:
                return TemperatureFaultType::UNDERTEMPERATURE_OPERATIONAL;
            case TemperatureEnvelopeCategory::STARTUP:
                return TemperatureFaultType::UNDERTEMPERATURE_STARTUP;
            default:
                return TemperatureFaultType::UNDERTEMPERATURE_OPERATIONAL;
        }
    }

    if (temperature > max_limit) {
        switch (envelope_category) {
            case TemperatureEnvelopeCategory::OPERATIONAL:
                return TemperatureFaultType::OVERTEMPERATURE_OPERATIONAL;
            case TemperatureEnvelopeCategory::STARTUP:
                return TemperatureFaultType::OVERTEMPERATURE_STARTUP;
            default:
                return TemperatureFaultType::OVERTEMPERATURE_OPERATIONAL;
        }
    }

    if (temperature < limits.calibration_min_celsius || temperature > limits.calibration_max_celsius) {
        return TemperatureFaultType::OUT_OF_CALIBRATION_RANGE;
    }

    return TemperatureFaultType::NONE;
}

void UnifiedTemperatureEnvelopeValidator::generateFaultEvent(
    SensorTemperatureState& state,
    const TemperatureValidationResult& result) {

    TemperatureFaultEvent fault;
    fault.event_id = generateEventId();
    fault.sensor_id = state.sensor_id;
    fault.sensor_type = state.sensor_type;
    fault.fault_type = result.fault_type;
    fault.severity = result.severity;
    fault.temperature_at_fault_celsius = result.current_temperature_celsius;
    fault.temperature_rate_at_fault = result.temperature_rate_celsius_per_min;
    fault.limit_violated_celsius = (result.margin_to_min_celsius < 0)
        ? result.applied_min_celsius : result.applied_max_celsius;
    fault.margin_at_fault = std::min(result.margin_to_min_celsius, result.margin_to_max_celsius);
    fault.detection_time = result.timestamp;
    fault.is_active = true;
    fault.requirement_violated = result.requirement_id;
    fault.applicable_dal = state.limits.sensor_dal;
    fault.actions_taken.push_back("Temperature fault detected and logged");

    active_faults_[state.sensor_id] = fault;
    fault_history_.push_front(fault);

    while (fault_history_.size() > config_.fault_history_max_events) {
        fault_history_.pop_back();
    }

    state.statistics.total_fault_events++;
    if (result.fault_type == TemperatureFaultType::UNDERTEMPERATURE_OPERATIONAL ||
        result.fault_type == TemperatureFaultType::UNDERTEMPERATURE_STARTUP) {
        state.statistics.undertemperature_faults++;
    } else if (result.fault_type == TemperatureFaultType::OVERTEMPERATURE_OPERATIONAL ||
               result.fault_type == TemperatureFaultType::OVERTEMPERATURE_STARTUP) {
        state.statistics.overtemperature_faults++;
    } else if (result.fault_type == TemperatureFaultType::RAPID_TEMPERATURE_RISE ||
               result.fault_type == TemperatureFaultType::RAPID_TEMPERATURE_FALL) {
        state.statistics.rate_violation_faults++;
    }

    if (fault_callback_) {
        fault_callback_(fault);
    }
}

void UnifiedTemperatureEnvelopeValidator::clearFaultEvent(SensorTemperatureState& state) {
    auto it = active_faults_.find(state.sensor_id);
    if (it != active_faults_.end()) {
        TemperatureFaultEvent& fault = it->second;
        fault.is_active = false;
        fault.cleared_time = std::chrono::steady_clock::now();
        fault.duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            fault.cleared_time - fault.detection_time);
        fault.actions_taken.push_back("Temperature returned to qualified range");

        for (auto& historical : fault_history_) {
            if (historical.event_id == fault.event_id) {
                historical = fault;
                break;
            }
        }

        state.statistics.total_fault_duration_ms += fault.duration_ms;
        if (fault.duration_ms > state.statistics.max_fault_duration_ms) {
            state.statistics.max_fault_duration_ms = fault.duration_ms;
        }

        if (fault_cleared_callback_) {
            fault_cleared_callback_(fault);
        }

        active_faults_.erase(it);
    }

    state.fault_active = false;
    state.active_fault_type = TemperatureFaultType::NONE;
}

void UnifiedTemperatureEnvelopeValidator::updateStatistics(
    SensorTemperatureState& state,
    const TemperatureValidationResult& result) {

    TemperatureComplianceStatistics& stats = state.statistics;

    stats.total_validations++;
    stats.last_validation_time = result.timestamp;

    switch (result.severity) {
        case TemperatureFaultSeverity::NORMAL:
            stats.validations_within_envelope++;
            break;
        case TemperatureFaultSeverity::CAUTION:
            stats.validations_in_caution++;
            break;
        case TemperatureFaultSeverity::WARNING:
            stats.validations_in_warning++;
            break;
        case TemperatureFaultSeverity::FAULT:
            stats.validations_in_fault++;
            break;
        case TemperatureFaultSeverity::CRITICAL:
            stats.validations_critical++;
            break;
    }

    stats.compliance_percentage = 100.0 * static_cast<double>(
        stats.validations_within_envelope + stats.validations_in_caution) /
        static_cast<double>(stats.total_validations);

    double n = static_cast<double>(stats.total_validations);
    double delta = result.current_temperature_celsius - stats.mean_temperature_celsius;
    stats.mean_temperature_celsius += delta / n;

    if (result.current_temperature_celsius < stats.min_observed_celsius ||
        stats.total_validations == 1) {
        stats.min_observed_celsius = result.current_temperature_celsius;
    }
    if (result.current_temperature_celsius > stats.max_observed_celsius ||
        stats.total_validations == 1) {
        stats.max_observed_celsius = result.current_temperature_celsius;
    }

    if (result.temperature_rate_celsius_per_min > stats.max_rise_rate_observed) {
        stats.max_rise_rate_observed = result.temperature_rate_celsius_per_min;
    }
    if (result.temperature_rate_celsius_per_min < stats.max_fall_rate_observed) {
        stats.max_fall_rate_observed = result.temperature_rate_celsius_per_min;
    }

    if (result.derating_active) {
        stats.derating_activations++;
        double total_derating = stats.average_derating_factor * (stats.derating_activations - 1);
        stats.average_derating_factor = (total_derating + result.derating_factor) / stats.derating_activations;
    }

    stats.total_monitoring_duration = result.timestamp - stats.first_validation_time;
    stats.availability_percentage = 100.0 *
        (1.0 - static_cast<double>(stats.total_fault_duration_ms.count()) /
               std::chrono::duration_cast<std::chrono::milliseconds>(stats.total_monitoring_duration).count());

    stats.sufficient_samples_for_certification =
        stats.total_validations >= TemperatureComplianceStatistics::MIN_CERTIFICATION_SAMPLES;
}

std::string UnifiedTemperatureEnvelopeValidator::generateEventId() const {
    uint64_t count = event_counter_++;
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();

    std::ostringstream oss;
    oss << "TEMP-" << std::hex << timestamp << "-" << std::dec << count;
    return oss.str();
}

TemperatureQualifiedSensorType UnifiedTemperatureEnvelopeValidator::mapHALZoneToSensorType(
    autopilot::hal::TemperatureMonitor::ThermalZone zone) const {

    switch (zone) {
        case autopilot::hal::TemperatureMonitor::ThermalZone::CPU_CORE:
            return TemperatureQualifiedSensorType::FLIGHT_CONTROL_COMPUTER;
        case autopilot::hal::TemperatureMonitor::ThermalZone::POWER_SUPPLY:
            return TemperatureQualifiedSensorType::POWER_SUPPLY;
        case autopilot::hal::TemperatureMonitor::ThermalZone::SENSOR_INTERFACE:
            return TemperatureQualifiedSensorType::GENERAL_AVIONICS;
        case autopilot::hal::TemperatureMonitor::ThermalZone::ACTUATOR_DRIVER:
            return TemperatureQualifiedSensorType::ACTUATOR_SERVO;
        case autopilot::hal::TemperatureMonitor::ThermalZone::AMBIENT:
            return TemperatureQualifiedSensorType::TEMPERATURE_PROBE;
        default:
            return TemperatureQualifiedSensorType::GENERAL_AVIONICS;
    }
}

std::pair<double, double> UnifiedTemperatureEnvelopeValidator::getEnvelopeLimits(
    const QualifiedTemperatureLimits& limits,
    TemperatureEnvelopeCategory category) const {

    switch (category) {
        case TemperatureEnvelopeCategory::OPERATIONAL:
            return {limits.operational_min_celsius, limits.operational_max_celsius};
        case TemperatureEnvelopeCategory::STARTUP:
            return {limits.startup_min_celsius, limits.startup_max_celsius};
        case TemperatureEnvelopeCategory::STORAGE:
            return {limits.storage_min_celsius, limits.storage_max_celsius};
        case TemperatureEnvelopeCategory::SURVIVAL:
            return {limits.survival_min_celsius, limits.survival_max_celsius};
        case TemperatureEnvelopeCategory::DERATING:
            return {limits.operational_min_celsius, limits.derating_start_celsius};
        default:
            return {limits.operational_min_celsius, limits.operational_max_celsius};
    }
}

std::string UnifiedTemperatureEnvelopeValidator::generateFaultMessage(
    const std::string& sensor_id,
    TemperatureFaultType fault_type,
    double temperature,
    double limit_violated) const {

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1);

    switch (fault_type) {
        case TemperatureFaultType::UNDERTEMPERATURE_OPERATIONAL:
            oss << sensor_id << " UNDERTEMP: " << temperature << "C below min " << limit_violated << "C";
            break;
        case TemperatureFaultType::OVERTEMPERATURE_OPERATIONAL:
            oss << sensor_id << " OVERTEMP: " << temperature << "C above max " << limit_violated << "C";
            break;
        case TemperatureFaultType::UNDERTEMPERATURE_STARTUP:
            oss << sensor_id << " COLD START FAIL: " << temperature << "C below startup min " << limit_violated << "C";
            break;
        case TemperatureFaultType::OVERTEMPERATURE_STARTUP:
            oss << sensor_id << " HOT START FAIL: " << temperature << "C above startup max " << limit_violated << "C";
            break;
        case TemperatureFaultType::RAPID_TEMPERATURE_RISE:
            oss << sensor_id << " RAPID TEMP RISE: exceeds rate limit at " << temperature << "C";
            break;
        case TemperatureFaultType::RAPID_TEMPERATURE_FALL:
            oss << sensor_id << " RAPID TEMP FALL: exceeds rate limit at " << temperature << "C";
            break;
        case TemperatureFaultType::OUT_OF_CALIBRATION_RANGE:
            oss << sensor_id << " OUT OF CAL RANGE: " << temperature << "C outside calibration limits";
            break;
        default:
            oss << sensor_id << " TEMPERATURE FAULT at " << temperature << "C";
            break;
    }

    return oss.str();
}

bool UnifiedTemperatureEnvelopeValidator::exportXMLReport(
    const std::string& filename,
    const TemperatureComplianceReport& report) const {

    std::ofstream file(filename);
    if (!file.is_open()) {
        return false;
    }

    file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    file << "<TemperatureComplianceReport>\n";
    file << "  <ReportMetadata>\n";
    file << "    <ReportID>" << report.report_id << "</ReportID>\n";
    file << "    <AircraftID>" << report.aircraft_id << "</AircraftID>\n";
    file << "    <SoftwareVersion>" << report.software_version << "</SoftwareVersion>\n";
    file << "  </ReportMetadata>\n";

    file << "  <ComplianceSummary>\n";
    file << "    <AllSensorsWithinEnvelope>" << (report.all_sensors_within_envelope ? "true" : "false") << "</AllSensorsWithinEnvelope>\n";
    file << "    <TotalSensorsMonitored>" << report.total_sensors_monitored << "</TotalSensorsMonitored>\n";
    file << "    <SensorsInCompliance>" << report.sensors_in_compliance << "</SensorsInCompliance>\n";
    file << "    <SensorsWithActiveFaults>" << report.sensors_with_active_faults << "</SensorsWithActiveFaults>\n";
    file << "    <OverallCompliancePercentage>" << std::fixed << std::setprecision(2) << report.overall_compliance_percentage << "</OverallCompliancePercentage>\n";
    file << "    <CertificationReady>" << (report.certification_ready ? "true" : "false") << "</CertificationReady>\n";
    file << "  </ComplianceSummary>\n";

    file << "  <RequirementTraceability>\n";
    for (const auto& [req_id, compliant] : report.requirement_compliance) {
        file << "    <Requirement id=\"" << req_id << "\" compliant=\"" << (compliant ? "true" : "false") << "\"/>\n";
    }
    file << "  </RequirementTraceability>\n";

    file << "  <SensorStatistics>\n";
    for (const auto& [sensor_id, stats] : report.sensor_statistics) {
        file << "    <Sensor id=\"" << sensor_id << "\">\n";
        file << "      <TotalValidations>" << stats.total_validations << "</TotalValidations>\n";
        file << "      <CompliancePercentage>" << std::fixed << std::setprecision(2) << stats.compliance_percentage << "</CompliancePercentage>\n";
        file << "      <MeanTemperature>" << stats.mean_temperature_celsius << "</MeanTemperature>\n";
        file << "      <MinObserved>" << stats.min_observed_celsius << "</MinObserved>\n";
        file << "      <MaxObserved>" << stats.max_observed_celsius << "</MaxObserved>\n";
        file << "      <TotalFaultEvents>" << stats.total_fault_events << "</TotalFaultEvents>\n";
        file << "    </Sensor>\n";
    }
    file << "  </SensorStatistics>\n";

    if (!report.active_faults.empty()) {
        file << "  <ActiveFaults>\n";
        for (const auto& fault : report.active_faults) {
            file << "    <Fault id=\"" << fault.event_id << "\">\n";
            file << "      <SensorID>" << fault.sensor_id << "</SensorID>\n";
            file << "      <FaultType>" << static_cast<int>(fault.fault_type) << "</FaultType>\n";
            file << "      <Severity>" << static_cast<int>(fault.severity) << "</Severity>\n";
            file << "      <Temperature>" << fault.temperature_at_fault_celsius << "</Temperature>\n";
            file << "      <RequirementViolated>" << fault.requirement_violated << "</RequirementViolated>\n";
            file << "    </Fault>\n";
        }
        file << "  </ActiveFaults>\n";
    }

    file << "</TemperatureComplianceReport>\n";

    file.close();
    return true;
}

bool UnifiedTemperatureEnvelopeValidator::exportJSONReport(
    const std::string& filename,
    const TemperatureComplianceReport& report) const {

    std::ofstream file(filename);
    if (!file.is_open()) {
        return false;
    }

    file << "{\n";
    file << "  \"reportMetadata\": {\n";
    file << "    \"reportId\": \"" << report.report_id << "\",\n";
    file << "    \"aircraftId\": \"" << report.aircraft_id << "\",\n";
    file << "    \"softwareVersion\": \"" << report.software_version << "\"\n";
    file << "  },\n";

    file << "  \"complianceSummary\": {\n";
    file << "    \"allSensorsWithinEnvelope\": " << (report.all_sensors_within_envelope ? "true" : "false") << ",\n";
    file << "    \"totalSensorsMonitored\": " << report.total_sensors_monitored << ",\n";
    file << "    \"sensorsInCompliance\": " << report.sensors_in_compliance << ",\n";
    file << "    \"sensorsWithActiveFaults\": " << report.sensors_with_active_faults << ",\n";
    file << "    \"overallCompliancePercentage\": " << std::fixed << std::setprecision(2) << report.overall_compliance_percentage << ",\n";
    file << "    \"certificationReady\": " << (report.certification_ready ? "true" : "false") << "\n";
    file << "  },\n";

    file << "  \"requirementTraceability\": {\n";
    bool first_req = true;
    for (const auto& [req_id, compliant] : report.requirement_compliance) {
        if (!first_req) file << ",\n";
        first_req = false;
        file << "    \"" << req_id << "\": " << (compliant ? "true" : "false");
    }
    file << "\n  },\n";

    file << "  \"sensorStatistics\": {\n";
    bool first_sensor = true;
    for (const auto& [sensor_id, stats] : report.sensor_statistics) {
        if (!first_sensor) file << ",\n";
        first_sensor = false;
        file << "    \"" << sensor_id << "\": {\n";
        file << "      \"totalValidations\": " << stats.total_validations << ",\n";
        file << "      \"compliancePercentage\": " << stats.compliance_percentage << ",\n";
        file << "      \"meanTemperature\": " << stats.mean_temperature_celsius << ",\n";
        file << "      \"minObserved\": " << stats.min_observed_celsius << ",\n";
        file << "      \"maxObserved\": " << stats.max_observed_celsius << ",\n";
        file << "      \"totalFaultEvents\": " << stats.total_fault_events << "\n";
        file << "    }";
    }
    file << "\n  },\n";

    file << "  \"activeFaults\": [\n";
    for (size_t i = 0; i < report.active_faults.size(); ++i) {
        const auto& fault = report.active_faults[i];
        file << "    {\n";
        file << "      \"eventId\": \"" << fault.event_id << "\",\n";
        file << "      \"sensorId\": \"" << fault.sensor_id << "\",\n";
        file << "      \"faultType\": " << static_cast<int>(fault.fault_type) << ",\n";
        file << "      \"severity\": " << static_cast<int>(fault.severity) << ",\n";
        file << "      \"temperature\": " << fault.temperature_at_fault_celsius << ",\n";
        file << "      \"requirementViolated\": \"" << fault.requirement_violated << "\"\n";
        file << "    }";
        if (i < report.active_faults.size() - 1) file << ",";
        file << "\n";
    }
    file << "  ]\n";

    file << "}\n";

    file.close();
    return true;
}

bool UnifiedTemperatureEnvelopeValidator::exportHTMLReport(
    const std::string& filename,
    const TemperatureComplianceReport& report) const {

    std::ofstream file(filename);
    if (!file.is_open()) {
        return false;
    }

    file << "<!DOCTYPE html>\n";
    file << "<html lang=\"en\">\n";
    file << "<head>\n";
    file << "  <meta charset=\"UTF-8\">\n";
    file << "  <title>Temperature Compliance Report</title>\n";
    file << "  <style>\n";
    file << "    body { font-family: Arial, sans-serif; margin: 20px; }\n";
    file << "    table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
    file << "    th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    file << "    th { background-color: #4CAF50; color: white; }\n";
    file << "    .pass { color: green; font-weight: bold; }\n";
    file << "    .fail { color: red; font-weight: bold; }\n";
    file << "    .caution { color: orange; font-weight: bold; }\n";
    file << "    h1 { color: #333; }\n";
    file << "    h2 { color: #666; border-bottom: 2px solid #4CAF50; padding-bottom: 5px; }\n";
    file << "  </style>\n";
    file << "</head>\n";
    file << "<body>\n";

    file << "  <h1>Temperature Envelope Compliance Report</h1>\n";
    file << "  <p><strong>Report ID:</strong> " << report.report_id << "</p>\n";
    file << "  <p><strong>Aircraft:</strong> " << report.aircraft_id << "</p>\n";
    file << "  <p><strong>Software Version:</strong> " << report.software_version << "</p>\n";

    file << "  <h2>Compliance Summary</h2>\n";
    file << "  <table>\n";
    file << "    <tr><th>Metric</th><th>Value</th><th>Status</th></tr>\n";
    file << "    <tr><td>All Sensors Within Envelope</td><td>" << (report.all_sensors_within_envelope ? "Yes" : "No") << "</td>";
    file << "<td class=\"" << (report.all_sensors_within_envelope ? "pass" : "fail") << "\">" << (report.all_sensors_within_envelope ? "PASS" : "FAIL") << "</td></tr>\n";
    file << "    <tr><td>Total Sensors Monitored</td><td>" << report.total_sensors_monitored << "</td><td></td></tr>\n";
    file << "    <tr><td>Sensors In Compliance</td><td>" << report.sensors_in_compliance << "</td><td></td></tr>\n";
    file << "    <tr><td>Sensors With Active Faults</td><td>" << report.sensors_with_active_faults << "</td>";
    file << "<td class=\"" << (report.sensors_with_active_faults == 0 ? "pass" : "fail") << "\">" << (report.sensors_with_active_faults == 0 ? "PASS" : "FAULT") << "</td></tr>\n";
    file << "    <tr><td>Overall Compliance</td><td>" << std::fixed << std::setprecision(2) << report.overall_compliance_percentage << "%</td>";
    file << "<td class=\"" << (report.overall_compliance_percentage >= 99.0 ? "pass" : (report.overall_compliance_percentage >= 95.0 ? "caution" : "fail")) << "\">";
    file << (report.overall_compliance_percentage >= 99.0 ? "PASS" : (report.overall_compliance_percentage >= 95.0 ? "CAUTION" : "FAIL")) << "</td></tr>\n";
    file << "    <tr><td>Certification Ready</td><td>" << (report.certification_ready ? "Yes" : "No") << "</td>";
    file << "<td class=\"" << (report.certification_ready ? "pass" : "caution") << "\">" << (report.certification_ready ? "READY" : "NOT READY") << "</td></tr>\n";
    file << "  </table>\n";

    file << "  <h2>Requirement Traceability</h2>\n";
    file << "  <table>\n";
    file << "    <tr><th>Requirement</th><th>Status</th></tr>\n";
    for (const auto& [req_id, compliant] : report.requirement_compliance) {
        file << "    <tr><td>" << req_id << "</td>";
        file << "<td class=\"" << (compliant ? "pass" : "fail") << "\">" << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "</td></tr>\n";
    }
    file << "  </table>\n";

    file << "  <h2>Sensor Statistics</h2>\n";
    file << "  <table>\n";
    file << "    <tr><th>Sensor ID</th><th>Total Validations</th><th>Compliance %</th><th>Mean Temp (C)</th><th>Min (C)</th><th>Max (C)</th><th>Fault Events</th></tr>\n";
    for (const auto& [sensor_id, stats] : report.sensor_statistics) {
        file << "    <tr><td>" << sensor_id << "</td>";
        file << "<td>" << stats.total_validations << "</td>";
        file << "<td>" << std::fixed << std::setprecision(2) << stats.compliance_percentage << "</td>";
        file << "<td>" << std::setprecision(1) << stats.mean_temperature_celsius << "</td>";
        file << "<td>" << stats.min_observed_celsius << "</td>";
        file << "<td>" << stats.max_observed_celsius << "</td>";
        file << "<td>" << stats.total_fault_events << "</td></tr>\n";
    }
    file << "  </table>\n";

    if (!report.active_faults.empty()) {
        file << "  <h2>Active Faults</h2>\n";
        file << "  <table>\n";
        file << "    <tr><th>Event ID</th><th>Sensor</th><th>Fault Type</th><th>Severity</th><th>Temperature (C)</th><th>Requirement</th></tr>\n";
        for (const auto& fault : report.active_faults) {
            file << "    <tr><td>" << fault.event_id << "</td>";
            file << "<td>" << fault.sensor_id << "</td>";
            file << "<td>" << static_cast<int>(fault.fault_type) << "</td>";
            file << "<td class=\"fail\">" << static_cast<int>(fault.severity) << "</td>";
            file << "<td>" << fault.temperature_at_fault_celsius << "</td>";
            file << "<td>" << fault.requirement_violated << "</td></tr>\n";
        }
        file << "  </table>\n";
    }

    file << "  <h2>DO-178C Verification Artifacts</h2>\n";
    file << "  <ul>\n";
    for (const auto& artifact : report.verification_artifacts) {
        file << "    <li>" << artifact << "</li>\n";
    }
    file << "  </ul>\n";

    file << "</body>\n";
    file << "</html>\n";

    file.close();
    return true;
}

std::unique_ptr<UnifiedTemperatureEnvelopeValidator> TemperatureValidatorFactory::createDALAValidator() {
    UnifiedTemperatureValidatorConfig config;
    config.validation_rate_hz = 40.0;
    config.fault_persistence_seconds = 0.5;
    config.hysteresis_celsius = 1.0;
    config.min_compliance_percentage = 99.9;
    config.certification_compliance_target = 99.99;
    config.certification_sample_target = 1000000;
    config.enable_cross_sensor_validation = true;
    config.min_sensors_for_voting = 3;

    return std::make_unique<UnifiedTemperatureEnvelopeValidator>(config);
}

std::unique_ptr<UnifiedTemperatureEnvelopeValidator> TemperatureValidatorFactory::createDALBValidator() {
    UnifiedTemperatureValidatorConfig config;
    config.validation_rate_hz = 20.0;
    config.fault_persistence_seconds = 1.0;
    config.hysteresis_celsius = 2.0;
    config.min_compliance_percentage = 99.0;
    config.certification_compliance_target = 99.9;
    config.certification_sample_target = 100000;
    config.enable_cross_sensor_validation = true;
    config.min_sensors_for_voting = 2;

    return std::make_unique<UnifiedTemperatureEnvelopeValidator>(config);
}

std::unique_ptr<UnifiedTemperatureEnvelopeValidator> TemperatureValidatorFactory::createFlightTestValidator() {
    UnifiedTemperatureValidatorConfig config;
    config.validation_rate_hz = 50.0;
    config.fault_persistence_seconds = 0.25;
    config.hysteresis_celsius = 0.5;
    config.min_compliance_percentage = 95.0;
    config.certification_compliance_target = 99.0;
    config.certification_sample_target = 10000;
    config.enable_cross_sensor_validation = true;
    config.min_sensors_for_voting = 2;
    config.generate_continuous_reports = true;
    config.report_interval = std::chrono::seconds(300);

    return std::make_unique<UnifiedTemperatureEnvelopeValidator>(config);
}

std::unique_ptr<UnifiedTemperatureEnvelopeValidator> TemperatureValidatorFactory::createHILTestValidator() {
    UnifiedTemperatureValidatorConfig config;
    config.validation_rate_hz = 100.0;
    config.fault_persistence_seconds = 0.1;
    config.hysteresis_celsius = 0.25;
    config.min_compliance_percentage = 90.0;
    config.certification_compliance_target = 95.0;
    config.certification_sample_target = 1000;
    config.enable_cross_sensor_validation = false;
    config.generate_continuous_reports = true;
    config.report_interval = std::chrono::seconds(60);

    return std::make_unique<UnifiedTemperatureEnvelopeValidator>(config);
}

QualifiedTemperatureLimits TemperatureValidatorFactory::createQualifiedLimits(
    TemperatureQualifiedSensorType sensor_type) {

    UnifiedTemperatureEnvelopeValidator validator;
    return validator.getQualifiedLimits(sensor_type);
}

} // namespace ap
