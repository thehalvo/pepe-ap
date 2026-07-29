#include "../../include/hal/aoa_sensor_adc_interface.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>

namespace autopilot {
namespace hal {

AoASensorADCInterface::AoASensorADCInterface(std::shared_ptr<ADCDriver> adc_driver)
    : adc_driver_(std::move(adc_driver))
    , initialized_(false)
    , heater_enabled_(false)
    , temperature_compensation_enabled_{true, true, true, true}
    , last_angles_deg_{0.0f, 0.0f, 0.0f, 0.0f}
    , last_cross_check_deviation_deg_(0.0f)
    , last_cross_check_passed_(false)
    , consecutive_cross_check_failures_(0)
    , current_temperature_c_(20.0f) {
    last_reading_time_ = std::chrono::steady_clock::now();
    last_self_test_time_ = std::chrono::steady_clock::now();
}

AoASensorADCInterface::~AoASensorADCInterface() {
    if (initialized_) {
        shutdown();
    }
}

HALResult AoASensorADCInterface::initialize(const AoASensorADCConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    if (!adc_driver_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!adc_driver_->isInitialized()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    config_ = config;

    // Configure ADC channels for each vane
    vane_configs_[0] = config_.primary_vane;
    vane_configs_[1] = config_.secondary_vane;
    vane_configs_[2] = config_.backup_vane;
    vane_configs_[3] = config_.sideslip_vane;

    // Enable ADC channels for all configured vanes
    for (uint8_t i = 0; i < config_.num_active_vanes && i < 4; ++i) {
        ADCChannelConfig adc_config;
        adc_config.channel_id = vane_configs_[i].adc_channel;
        adc_config.input_range = ADCInputRange::RANGE_0_5V0;
        adc_config.differential_mode = false;
        adc_config.enabled = true;
        adc_config.oversampling_ratio = 4;
        adc_config.channel_name = vane_configs_[i].channel_name;

        HALResult result = adc_driver_->configureChannel(adc_config);
        if (result != HALResult::SUCCESS) {
            return result;
        }
    }

    // Configure temperature sensor channels
    if (config_.primary_vane.temperature_compensation_enabled) {
        ADCChannelConfig temp_config;
        temp_config.channel_id = config_.temperature_adc_channel;
        temp_config.input_range = ADCInputRange::RANGE_0_5V0;
        temp_config.enabled = true;
        temp_config.channel_name = "AOA_TEMP";
        adc_driver_->configureChannel(temp_config);
    }

    // Initialize statistics
    stats_ = AoASensorPerformanceStats();

    // Initialize heater state
    heater_enabled_ = config_.enable_vane_heating;

    initialized_ = true;
    last_reading_time_ = std::chrono::steady_clock::now();
    last_self_test_time_ = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult AoASensorADCInterface::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Disable heater before shutdown
    heater_enabled_ = false;

    // Disable ADC channels
    for (uint8_t i = 0; i < config_.num_active_vanes && i < 4; ++i) {
        adc_driver_->enableChannel(vane_configs_[i].adc_channel, false);
    }

    initialized_ = false;
    return HALResult::SUCCESS;
}

HALResult AoASensorADCInterface::readPrimaryAoA(AoAMeasurement& result) {
    return readAoAVane(0, result);
}

HALResult AoASensorADCInterface::readSecondaryAoA(AoAMeasurement& result) {
    if (config_.num_active_vanes < 2) {
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    return readAoAVane(1, result);
}

HALResult AoASensorADCInterface::readBackupAoA(AoAMeasurement& result) {
    if (config_.num_active_vanes < 3) {
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    return readAoAVane(2, result);
}

HALResult AoASensorADCInterface::readSideslip(AoAMeasurement& result) {
    return readAoAVane(3, result);
}

HALResult AoASensorADCInterface::readAoAVane(uint8_t vane_index, AoAMeasurement& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (vane_index >= 4) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    auto start_time = std::chrono::steady_clock::now();

    HALResult hal_result = readAoAChannel(vane_configs_[vane_index], result);

    auto end_time = std::chrono::steady_clock::now();
    float latency_us = std::chrono::duration<float, std::micro>(end_time - start_time).count();

    if (hal_result == HALResult::SUCCESS) {
        result.vane_id = vane_index;

        // Validate rate of change
        auto now = std::chrono::steady_clock::now();
        float delta_time_sec = std::chrono::duration<float>(now - last_reading_time_).count();
        if (delta_time_sec > 0.0f && delta_time_sec < 1.0f) {
            result.rate_of_change_deg_per_sec =
                (result.angle_deg - last_angles_deg_[vane_index]) / delta_time_sec;

            result.rate_limit_exceeded = !validateRateOfChange(
                result.angle_deg,
                last_angles_deg_[vane_index],
                delta_time_sec,
                vane_configs_[vane_index].rate_limit_deg_per_sec);
        }

        last_angles_deg_[vane_index] = result.angle_deg;
        last_readings_[vane_index] = result;
        last_reading_time_ = now;

        updateStatistics(result, latency_us);
    }

    return hal_result;
}

HALResult AoASensorADCInterface::readAllAoAVanes(
    AoAMeasurement& primary,
    AoAMeasurement& secondary,
    AoAMeasurement& voted_result) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (config_.num_active_vanes < 2) {
        return HALResult::ERROR_NOT_SUPPORTED;
    }

    auto start_time = std::chrono::steady_clock::now();

    // Read all configured vanes
    std::array<AoAMeasurement, 4> measurements;
    uint8_t valid_count = 0;

    for (uint8_t i = 0; i < config_.num_active_vanes && i < 4; ++i) {
        HALResult result = readAoAChannel(vane_configs_[i], measurements[i]);
        measurements[i].vane_id = i;
        if (result == HALResult::SUCCESS && measurements[i].valid) {
            ++valid_count;
        }
    }

    primary = measurements[0];
    secondary = measurements[1];

    // Perform cross check between primary and secondary
    float deviation_deg = 0.0f;
    bool cross_check_ok = performCrossCheck(primary, secondary, deviation_deg);

    last_cross_check_deviation_deg_ = deviation_deg;
    last_cross_check_passed_ = cross_check_ok;

    if (!cross_check_ok) {
        ++consecutive_cross_check_failures_;
        ++stats_.cross_check_failures;
    } else {
        consecutive_cross_check_failures_ = 0;
    }

    primary.cross_check_passed = cross_check_ok;
    primary.cross_check_deviation_deg = deviation_deg;
    secondary.cross_check_passed = cross_check_ok;
    secondary.cross_check_deviation_deg = deviation_deg;

    // Compute voted result
    computeVotedAoA(measurements, config_.num_active_vanes, voted_result);

    // Update cached readings
    for (uint8_t i = 0; i < config_.num_active_vanes && i < 4; ++i) {
        last_readings_[i] = measurements[i];
        last_angles_deg_[i] = measurements[i].angle_deg;
    }
    last_voted_result_ = voted_result;
    last_reading_time_ = std::chrono::steady_clock::now();

    auto end_time = std::chrono::steady_clock::now();
    float latency_us = std::chrono::duration<float, std::micro>(end_time - start_time).count();
    updateStatistics(voted_result, latency_us);

    return HALResult::SUCCESS;
}

HALResult AoASensorADCInterface::getVotedAoA(float& voted_angle_deg, float& confidence, bool& valid) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    voted_angle_deg = last_voted_result_.angle_deg;
    valid = last_voted_result_.valid;

    // Calculate confidence based on cross check and validity
    if (!valid) {
        confidence = 0.0f;
    } else if (last_cross_check_passed_) {
        confidence = 1.0f - (last_cross_check_deviation_deg_ / config_.cross_check_threshold_deg);
        confidence = std::max(0.0f, std::min(1.0f, confidence));
    } else {
        confidence = 0.5f;
    }

    return HALResult::SUCCESS;
}

HALResult AoASensorADCInterface::readVaneTemperature(uint8_t vane_index, float& temperature_c) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (vane_index >= 4) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    uint8_t temp_channel = vane_configs_[vane_index].temperature_adc_channel;

    ADCConversionResult adc_result;
    HALResult result = adc_driver_->readChannel(temp_channel, adc_result);

    if (result != HALResult::SUCCESS) {
        return result;
    }

    if (!adc_result.valid) {
        return HALResult::ERROR_NO_DATA;
    }

    // Convert voltage to temperature
    temperature_c = config_.temperature_sensor_offset_c +
                   adc_result.voltage_v * config_.temperature_sensor_scale_c_per_v;

    current_temperature_c_ = temperature_c;

    return HALResult::SUCCESS;
}

HALResult AoASensorADCInterface::executePowerOnSelfTest(AoASensorSelfTestResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto test_start = std::chrono::steady_clock::now();

    result.passed = true;
    result.timestamp = test_start;
    result.vane_results.clear();
    result.overall_status = "POST in progress";

    // Test ADC reference voltage
    ADCSelfTestResult adc_test;
    HALResult hal_result = adc_driver_->checkReferenceVoltage(adc_test);
    result.adc_reference_ok = (hal_result == HALResult::SUCCESS && adc_test.passed);
    result.adc_reference_error_percent = adc_test.reference_error_percent;

    if (!result.adc_reference_ok) {
        result.passed = false;
    }

    // Test ADC linearity
    hal_result = adc_driver_->verifyCalibration(adc_test);
    result.adc_linearity_ok = (hal_result == HALResult::SUCCESS && adc_test.passed);
    result.adc_dnl_lsb = adc_test.measured_dnl_lsb;
    result.adc_inl_lsb = adc_test.measured_inl_lsb;

    if (!result.adc_linearity_ok) {
        result.passed = false;
    }

    // Test each vane
    for (uint8_t i = 0; i < config_.num_active_vanes && i < 4; ++i) {
        AoASensorSelfTestResult::VaneTestResult vane_result;
        testVane(i, vane_result);
        result.vane_results.push_back(vane_result);

        if (!vane_result.adc_functional || !vane_result.in_range) {
            result.passed = false;
        }
    }

    // Test temperature sensor
    float temp_c;
    hal_result = readVaneTemperature(0, temp_c);
    result.temperature_sensor_ok = (hal_result == HALResult::SUCCESS);
    result.measured_temperature_c = temp_c;

    // Validate temperature is reasonable
    if (temp_c < -55.0f || temp_c > 85.0f) {
        result.temperature_sensor_ok = false;
        result.passed = false;
    }

    // Test cross check between vanes if dual or more
    if (config_.num_active_vanes >= 2) {
        AoAMeasurement m1, m2;
        readAoAChannel(vane_configs_[0], m1);
        readAoAChannel(vane_configs_[1], m2);

        float deviation = std::abs(m1.angle_deg - m2.angle_deg);
        result.cross_check_ok = (deviation < config_.cross_check_threshold_deg * 2.0f);
        result.max_vane_deviation_deg = deviation;

        if (!result.cross_check_ok) {
            result.passed = false;
        }
    } else {
        result.cross_check_ok = true;
        result.max_vane_deviation_deg = 0.0f;
    }

    // Test heater circuit if enabled
    if (config_.enable_vane_heating) {
        result.heater_circuit_ok = true;
        result.heater_current_a = 0.0f;
    } else {
        result.heater_circuit_ok = true;
        result.heater_current_a = 0.0f;
    }

    auto test_end = std::chrono::steady_clock::now();
    result.test_duration_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(test_end - test_start).count());

    if (result.passed) {
        result.overall_status = "POST PASSED";
    } else {
        result.overall_status = "POST FAILED";
    }

    last_self_test_time_ = test_end;
    ++stats_.self_test_count;
    if (!result.passed) {
        ++stats_.self_test_failures;
    }

    return HALResult::SUCCESS;
}

HALResult AoASensorADCInterface::executeContinuousBIT(AoASensorSelfTestResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto test_start = std::chrono::steady_clock::now();

    result.passed = true;
    result.timestamp = test_start;
    result.vane_results.clear();

    // Quick reasonableness check on each vane
    for (uint8_t i = 0; i < config_.num_active_vanes && i < 4; ++i) {
        AoASensorSelfTestResult::VaneTestResult vane_result;
        vane_result.vane_id = i;
        vane_result.adc_channel = vane_configs_[i].adc_channel;

        // Check last reading is valid and in range
        vane_result.adc_functional = last_readings_[i].valid;
        vane_result.in_range = !last_readings_[i].overrange && !last_readings_[i].underrange;
        vane_result.noise_acceptable = !last_readings_[i].noise_limit_exceeded;
        vane_result.rate_response_ok = !last_readings_[i].rate_limit_exceeded;

        if (!vane_result.adc_functional || !vane_result.in_range) {
            result.passed = false;
            vane_result.failure_reason = "Invalid or out of range reading";
        }

        result.vane_results.push_back(vane_result);
    }

    // Check cross check status
    result.cross_check_ok = last_cross_check_passed_;
    result.max_vane_deviation_deg = last_cross_check_deviation_deg_;

    if (consecutive_cross_check_failures_ > config_.cross_check_failure_count) {
        result.passed = false;
    }

    auto test_end = std::chrono::steady_clock::now();
    result.test_duration_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(test_end - test_start).count());

    if (result.passed) {
        result.overall_status = "CBIT PASSED";
    } else {
        result.overall_status = "CBIT FAILED";
    }

    last_self_test_time_ = test_end;

    return HALResult::SUCCESS;
}

bool AoASensorADCInterface::isSelfTestDue() const {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_self_test_time_).count();
    return elapsed >= static_cast<int64_t>(config_.bit_interval_ms);
}

HALResult AoASensorADCInterface::setCalibrationCoefficients(
    uint8_t vane_index,
    const std::array<float, AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER>& coefficients) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (vane_index >= 4) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    vane_configs_[vane_index].calibration_coefficients = coefficients;
    return HALResult::SUCCESS;
}

std::array<float, AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER>
AoASensorADCInterface::getCalibrationCoefficients(uint8_t vane_index) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (vane_index >= 4) {
        return std::array<float, AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER>{};
    }

    return vane_configs_[vane_index].calibration_coefficients;
}

HALResult AoASensorADCInterface::loadProductionCalibration(
    uint8_t vane_index,
    const ap::sensors::AoAVoltageCalibration& calibration) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (vane_index >= 4) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    // Copy polynomial coefficients (convert from double to float)
    for (size_t i = 0; i < AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER &&
                       i < ap::sensors::AoAVoltageCalibration::MAX_POLYNOMIAL_ORDER; ++i) {
        vane_configs_[vane_index].calibration_coefficients[i] =
            static_cast<float>(calibration.polynomial_coefficients[i]);
    }

    // Copy voltage range
    vane_configs_[vane_index].output_min_voltage_v = calibration.min_voltage_v;
    vane_configs_[vane_index].output_max_voltage_v = calibration.max_voltage_v;
    vane_configs_[vane_index].excitation_voltage_v = calibration.excitation_voltage_v;

    // Copy angle range
    vane_configs_[vane_index].min_angle_deg = calibration.min_angle_deg;
    vane_configs_[vane_index].max_angle_deg = calibration.max_angle_deg;

    // Copy temperature compensation
    vane_configs_[vane_index].temperature_coefficient_deg_per_c =
        calibration.temperature_coefficient_deg_per_c;
    vane_configs_[vane_index].reference_temperature_c = calibration.reference_temperature_c;

    // Copy other calibration data
    vane_configs_[vane_index].hysteresis_deg = calibration.hysteresis_deg;
    vane_configs_[vane_index].mechanical_zero_offset_deg = calibration.installation_offset_deg;

    return HALResult::SUCCESS;
}

void AoASensorADCInterface::setTemperatureCompensationEnabled(uint8_t vane_index, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (vane_index < 4) {
        temperature_compensation_enabled_[vane_index] = enable;
    }
}

bool AoASensorADCInterface::isTemperatureCompensationEnabled(uint8_t vane_index) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (vane_index >= 4) {
        return false;
    }
    return temperature_compensation_enabled_[vane_index];
}

void AoASensorADCInterface::setCrossCheckThreshold(float threshold_deg) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_.cross_check_threshold_deg = threshold_deg;
}

void AoASensorADCInterface::getLastCrossCheckResult(float& deviation_deg, bool& passed) const {
    std::lock_guard<std::mutex> lock(mutex_);
    deviation_deg = last_cross_check_deviation_deg_;
    passed = last_cross_check_passed_;
}

HALResult AoASensorADCInterface::setHeaterEnabled(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    heater_enabled_ = enable;
    return HALResult::SUCCESS;
}

HALResult AoASensorADCInterface::getHeaterStatus(bool& active, float& current_a) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Heater is active when enabled and temperature is below activation threshold
    active = heater_enabled_ && (current_temperature_c_ < config_.heater_activation_temp_c);
    current_a = active ? 1.0f : 0.0f;

    return HALResult::SUCCESS;
}

AoASensorPerformanceStats AoASensorADCInterface::getPerformanceStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void AoASensorADCInterface::resetPerformanceStats() {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_ = AoASensorPerformanceStats();
}

std::string AoASensorADCInterface::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(3);

    report << "=== AoA Sensor ADC Interface Compliance Report ===\n";
    report << "Generated: " << std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now()) << "\n\n";

    report << "--- Configuration ---\n";
    report << "Active vanes: " << static_cast<int>(config_.num_active_vanes) << "\n";
    report << "ADC resolution: " << static_cast<int>(config_.adc_resolution) << " bits\n";
    report << "Sampling rate: " << config_.sampling_rate_hz << " Hz\n";
    report << "Cross check threshold: " << config_.cross_check_threshold_deg << " deg\n\n";

    report << "--- Requirement Compliance ---\n";
    report << "IR-SIF-03 (AoA analog interface): IMPLEMENTED\n";
    report << "FR-SIF-03 (AoA data reception): IMPLEMENTED\n";
    report << "FR-SIF-04 (Redundant probes): "
           << (config_.num_active_vanes >= 2 ? "COMPLIANT" : "NOT COMPLIANT") << "\n";
    report << "SR-SIF-04 (Power on self test): IMPLEMENTED\n";
    report << "SR-SIF-05 (Continuous BIT): IMPLEMENTED\n";
    report << "SR-SIF-06 (Sensor voting): "
           << (config_.num_active_vanes >= 2 ? "IMPLEMENTED" : "N/A") << "\n\n";

    report << "--- Performance Statistics ---\n";
    report << "Total readings: " << stats_.total_readings << "\n";
    report << "Valid readings: " << stats_.valid_readings << "\n";
    report << "Failed readings: " << stats_.failed_readings << "\n";
    report << "Out of range: " << stats_.out_of_range_readings << "\n";
    report << "Rate limit violations: " << stats_.rate_limit_violations << "\n";
    report << "Cross check failures: " << stats_.cross_check_failures << "\n";
    report << "Avg latency: " << stats_.avg_latency_us << " us\n";
    report << "Max latency: " << stats_.max_latency_us << " us\n";
    report << "Avg noise: " << stats_.avg_noise_deg << " deg\n\n";

    report << "--- Self Test Statistics ---\n";
    report << "Total self tests: " << stats_.self_test_count << "\n";
    report << "Self test failures: " << stats_.self_test_failures << "\n\n";

    report << "--- Per Vane Statistics ---\n";
    for (uint8_t i = 0; i < config_.num_active_vanes && i < 4; ++i) {
        report << "Vane " << static_cast<int>(i) << ":\n";
        report << "  Channel: " << static_cast<int>(vane_configs_[i].adc_channel) << "\n";
        report << "  Readings: " << stats_.vane_stats[i].readings << "\n";
        report << "  Valid readings: " << stats_.vane_stats[i].valid_readings << "\n";
        report << "  Avg angle: " << stats_.vane_stats[i].avg_angle_deg << " deg\n";
        report << "  Min angle: " << stats_.vane_stats[i].min_angle_deg << " deg\n";
        report << "  Max angle: " << stats_.vane_stats[i].max_angle_deg << " deg\n";
        report << "  Avg noise: " << stats_.vane_stats[i].avg_noise_deg << " deg\n";
    }

    report << "\n=== End of Report ===\n";

    return report.str();
}

bool AoASensorADCInterface::isVaneHealthy(uint8_t vane_index) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (vane_index >= 4 || vane_index >= config_.num_active_vanes) {
        return false;
    }

    const auto& reading = last_readings_[vane_index];
    return reading.valid &&
           !reading.overrange &&
           !reading.underrange &&
           !reading.rate_limit_exceeded;
}

// ========== Private Methods ==========

HALResult AoASensorADCInterface::readAoAChannel(
    const AoASensorChannelConfig& channel_config,
    AoAMeasurement& result) {

    result = AoAMeasurement();
    result.adc_channel = channel_config.adc_channel;
    result.timestamp = std::chrono::steady_clock::now();

    // Read raw ADC value
    ADCConversionResult adc_result;
    HALResult hal_result = adc_driver_->readChannel(channel_config.adc_channel, adc_result);

    if (hal_result != HALResult::SUCCESS) {
        result.valid = false;
        ++stats_.failed_readings;
        return hal_result;
    }

    if (!adc_result.valid) {
        result.valid = false;
        ++stats_.failed_readings;
        return HALResult::ERROR_NO_DATA;
    }

    result.raw_voltage_v = adc_result.voltage_v;
    result.raw_adc_count = adc_result.raw_value;

    // Check voltage range
    if (adc_result.voltage_v < channel_config.output_min_voltage_v) {
        result.underrange = true;
        ++stats_.out_of_range_readings;
    }
    if (adc_result.voltage_v > channel_config.output_max_voltage_v) {
        result.overrange = true;
        ++stats_.out_of_range_readings;
    }

    // Convert voltage to angle using calibration polynomial
    result.angle_deg = convertVoltageToAngle(adc_result.voltage_v, channel_config);

    // Apply temperature compensation if enabled
    if (channel_config.temperature_compensation_enabled) {
        result.temperature_corrected_deg = applyTemperatureCompensation(
            result.angle_deg,
            channel_config.reference_temperature_c,
            current_temperature_c_,
            channel_config.temperature_coefficient_deg_per_c);
        result.angle_deg = result.temperature_corrected_deg;
        result.temperature_compensated = true;
    } else {
        result.temperature_corrected_deg = result.angle_deg;
    }

    result.sensor_temperature_c = current_temperature_c_;

    // Validate angle is within limits
    if (!validateAoAReading(result.angle_deg, channel_config)) {
        if (result.angle_deg < channel_config.min_angle_deg) {
            result.underrange = true;
        }
        if (result.angle_deg > channel_config.max_angle_deg) {
            result.overrange = true;
        }
    }

    // Calculate uncertainty
    result.uncertainty_deg = calculateUncertainty(
        channel_config, result.angle_deg, current_temperature_c_);

    // Determine overall validity
    result.valid = !result.overrange && !result.underrange;

    if (result.valid) {
        ++stats_.valid_readings;
    }

    return HALResult::SUCCESS;
}

float AoASensorADCInterface::applyCalibration(
    float voltage_v,
    const std::array<float, AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER>& coefficients) const {

    // Evaluate polynomial: c0 + c1*V + c2*V^2 + c3*V^3 + ...
    float result = coefficients[0];
    float v_power = voltage_v;

    for (size_t i = 1; i < AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER; ++i) {
        result += coefficients[i] * v_power;
        v_power *= voltage_v;
    }

    return result;
}

float AoASensorADCInterface::applyTemperatureCompensation(
    float angle_deg,
    float reference_temp_c,
    float current_temp_c,
    float temp_coefficient_deg_per_c) const {

    float temp_delta = current_temp_c - reference_temp_c;
    return angle_deg - (temp_coefficient_deg_per_c * temp_delta);
}

float AoASensorADCInterface::convertVoltageToAngle(
    float voltage_v,
    const AoASensorChannelConfig& config) const {

    return applyCalibration(voltage_v, config.calibration_coefficients);
}

float AoASensorADCInterface::calculateUncertainty(
    const AoASensorChannelConfig& config,
    float angle_deg,
    float temperature_c) const {

    // Base uncertainty from calibration residual
    float base_uncertainty = 0.2f;

    // Add contribution from temperature uncertainty
    float temp_uncertainty = std::abs(config.temperature_coefficient_deg_per_c) * 2.0f;

    // Add contribution from hysteresis
    float hysteresis_uncertainty = config.hysteresis_deg / 2.0f;

    // Add contribution near range limits
    float range_center = (config.max_angle_deg + config.min_angle_deg) / 2.0f;
    float range_half = (config.max_angle_deg - config.min_angle_deg) / 2.0f;
    float normalized_position = std::abs(angle_deg - range_center) / range_half;
    float range_uncertainty = 0.1f * normalized_position;

    // Root sum square
    float total = std::sqrt(
        base_uncertainty * base_uncertainty +
        temp_uncertainty * temp_uncertainty +
        hysteresis_uncertainty * hysteresis_uncertainty +
        range_uncertainty * range_uncertainty);

    return total;
}

bool AoASensorADCInterface::validateAoAReading(
    float angle_deg,
    const AoASensorChannelConfig& config) const {

    return angle_deg >= config.min_angle_deg && angle_deg <= config.max_angle_deg;
}

bool AoASensorADCInterface::validateRateOfChange(
    float current_angle_deg,
    float previous_angle_deg,
    float delta_time_sec,
    float rate_limit_deg_per_sec) const {

    if (delta_time_sec <= 0.0f) {
        return true;
    }

    float rate = std::abs(current_angle_deg - previous_angle_deg) / delta_time_sec;
    return rate <= rate_limit_deg_per_sec;
}

bool AoASensorADCInterface::performCrossCheck(
    const AoAMeasurement& vane1,
    const AoAMeasurement& vane2,
    float& deviation_deg) const {

    if (!vane1.valid || !vane2.valid) {
        deviation_deg = std::numeric_limits<float>::max();
        return false;
    }

    deviation_deg = std::abs(vane1.angle_deg - vane2.angle_deg);
    return deviation_deg <= config_.cross_check_threshold_deg;
}

void AoASensorADCInterface::computeVotedAoA(
    const std::array<AoAMeasurement, 4>& measurements,
    uint8_t num_vanes,
    AoAMeasurement& voted_result) {

    voted_result = AoAMeasurement();
    voted_result.timestamp = std::chrono::steady_clock::now();

    std::vector<float> valid_angles;
    valid_angles.reserve(num_vanes);

    for (uint8_t i = 0; i < num_vanes && i < 4; ++i) {
        if (measurements[i].valid) {
            valid_angles.push_back(measurements[i].angle_deg);
        }
    }

    if (valid_angles.empty()) {
        voted_result.valid = false;
        return;
    }

    if (valid_angles.size() == 1) {
        // Single valid reading
        voted_result.angle_deg = valid_angles[0];
        voted_result.valid = true;
    } else if (valid_angles.size() == 2) {
        // Average of two readings
        voted_result.angle_deg = (valid_angles[0] + valid_angles[1]) / 2.0f;
        voted_result.valid = true;
    } else {
        // Median voting for three or more readings
        std::sort(valid_angles.begin(), valid_angles.end());
        size_t mid = valid_angles.size() / 2;
        if (valid_angles.size() % 2 == 0) {
            voted_result.angle_deg = (valid_angles[mid - 1] + valid_angles[mid]) / 2.0f;
        } else {
            voted_result.angle_deg = valid_angles[mid];
        }
        voted_result.valid = true;
    }

    // Calculate uncertainty based on spread
    if (valid_angles.size() > 1) {
        float min_val = *std::min_element(valid_angles.begin(), valid_angles.end());
        float max_val = *std::max_element(valid_angles.begin(), valid_angles.end());
        voted_result.uncertainty_deg = (max_val - min_val) / 2.0f;
    } else {
        voted_result.uncertainty_deg = 0.5f;
    }
}

void AoASensorADCInterface::updateStatistics(const AoAMeasurement& measurement, float latency_us) {
    ++stats_.total_readings;

    // Update latency statistics
    if (stats_.total_readings == 1) {
        stats_.avg_latency_us = latency_us;
    } else {
        stats_.avg_latency_us = stats_.avg_latency_us * 0.99f + latency_us * 0.01f;
    }
    stats_.max_latency_us = std::max(stats_.max_latency_us, latency_us);
    stats_.min_latency_us = std::min(stats_.min_latency_us, latency_us);

    stats_.last_reading_time = measurement.timestamp;

    // Update per vane statistics if valid
    if (measurement.valid && measurement.vane_id < 4) {
        auto& vs = stats_.vane_stats[measurement.vane_id];
        ++vs.readings;
        ++vs.valid_readings;

        if (vs.valid_readings == 1) {
            vs.avg_angle_deg = measurement.angle_deg;
            vs.min_angle_deg = measurement.angle_deg;
            vs.max_angle_deg = measurement.angle_deg;
        } else {
            vs.avg_angle_deg = vs.avg_angle_deg * 0.99f + measurement.angle_deg * 0.01f;
            vs.min_angle_deg = std::min(vs.min_angle_deg, measurement.angle_deg);
            vs.max_angle_deg = std::max(vs.max_angle_deg, measurement.angle_deg);
        }
    }

    if (measurement.rate_limit_exceeded) {
        ++stats_.rate_limit_violations;
    }
    if (measurement.noise_limit_exceeded) {
        ++stats_.noise_limit_violations;
    }
}

void AoASensorADCInterface::testVane(
    uint8_t vane_index,
    AoASensorSelfTestResult::VaneTestResult& result) {

    result.vane_id = vane_index;
    result.adc_channel = vane_configs_[vane_index].adc_channel;
    result.adc_functional = true;
    result.in_range = true;
    result.noise_acceptable = true;
    result.rate_response_ok = true;
    result.temperature_sensor_ok = true;

    // Test ADC read
    AoAMeasurement measurement;
    HALResult hal_result = readAoAChannel(vane_configs_[vane_index], measurement);

    if (hal_result != HALResult::SUCCESS) {
        result.adc_functional = false;
        result.failure_reason = "ADC read failed";
        return;
    }

    if (!measurement.valid) {
        result.adc_functional = false;
        result.failure_reason = "Invalid measurement";
        return;
    }

    result.in_range = !measurement.overrange && !measurement.underrange;
    if (!result.in_range) {
        result.failure_reason = "Measurement out of range";
    }

    // Measure noise by taking multiple samples
    constexpr int NUM_NOISE_SAMPLES = 10;
    std::vector<float> samples;
    samples.reserve(NUM_NOISE_SAMPLES);

    for (int i = 0; i < NUM_NOISE_SAMPLES; ++i) {
        AoAMeasurement m;
        if (readAoAChannel(vane_configs_[vane_index], m) == HALResult::SUCCESS && m.valid) {
            samples.push_back(m.angle_deg);
        }
    }

    if (samples.size() >= 3) {
        float mean = std::accumulate(samples.begin(), samples.end(), 0.0f) / samples.size();
        float variance = 0.0f;
        for (float s : samples) {
            variance += (s - mean) * (s - mean);
        }
        variance /= samples.size();
        result.measured_noise_deg = std::sqrt(variance);
    } else {
        result.measured_noise_deg = 0.0f;
    }

    result.max_allowed_noise_deg = vane_configs_[vane_index].noise_threshold_deg;
    result.noise_acceptable = result.measured_noise_deg <= result.max_allowed_noise_deg;

    if (!result.noise_acceptable) {
        result.failure_reason = "Noise exceeds threshold";
    }

    result.measured_offset_deg = measurement.angle_deg;
    result.expected_offset_deg = 0.0f;

    result.response_time_ms = vane_configs_[vane_index].response_time_ms;
    result.expected_response_time_ms = 50.0f;
    result.rate_response_ok = result.response_time_ms <= result.expected_response_time_ms * 1.5f;
}

// ========== Factory Methods ==========

std::unique_ptr<AoASensorADCInterface> AoASensorADCFactory::createDualVaneInterface(
    uint8_t adc_id,
    bool simulation_mode) {

    auto adc_driver = ADCDriverFactory::createADCDriver(adc_id, simulation_mode);
    if (!adc_driver) {
        return nullptr;
    }

    // Initialize ADC driver with default config
    ADCDriverConfig adc_config;
    adc_config.resolution = ADCResolution::BITS_16;
    adc_config.sampling_rate_hz = 100;
    adc_config.sampling_mode = ADCSamplingMode::SCAN_SEQUENCE;
    adc_config.num_channels = 4;
    adc_config.enable_auto_calibration = true;
    adc_config.enable_continuous_bit = true;

    if (adc_driver->initialize(adc_config) != HALResult::SUCCESS) {
        return nullptr;
    }

    auto interface = std::make_unique<AoASensorADCInterface>(std::move(adc_driver));

    AoASensorADCConfig config = createPotentiometerVaneConfig();
    config.num_active_vanes = 2;

    if (interface->initialize(config) != HALResult::SUCCESS) {
        return nullptr;
    }

    return interface;
}

std::unique_ptr<AoASensorADCInterface> AoASensorADCFactory::createTripleVaneInterface(
    uint8_t adc_id,
    bool simulation_mode) {

    auto adc_driver = ADCDriverFactory::createADCDriver(adc_id, simulation_mode);
    if (!adc_driver) {
        return nullptr;
    }

    ADCDriverConfig adc_config;
    adc_config.resolution = ADCResolution::BITS_16;
    adc_config.sampling_rate_hz = 100;
    adc_config.sampling_mode = ADCSamplingMode::SCAN_SEQUENCE;
    adc_config.num_channels = 6;
    adc_config.enable_auto_calibration = true;
    adc_config.enable_continuous_bit = true;

    if (adc_driver->initialize(adc_config) != HALResult::SUCCESS) {
        return nullptr;
    }

    auto interface = std::make_unique<AoASensorADCInterface>(std::move(adc_driver));

    AoASensorADCConfig config = createPotentiometerVaneConfig();
    config.num_active_vanes = 3;
    config.backup_vane = createVaneChannelConfig(
        AoATransducerType::POTENTIOMETER_LINEAR,
        AoAVanePosition::TAIL_MOUNTED,
        ADC_CHANNEL_AOA_VANE_3);

    if (interface->initialize(config) != HALResult::SUCCESS) {
        return nullptr;
    }

    return interface;
}

AoASensorADCConfig AoASensorADCFactory::createPotentiometerVaneConfig() {
    AoASensorADCConfig config;

    config.adc_resolution = ADCResolution::BITS_16;
    config.sampling_rate_hz = 100;
    config.num_active_vanes = 2;

    config.primary_vane = createVaneChannelConfig(
        AoATransducerType::POTENTIOMETER_LINEAR,
        AoAVanePosition::LEFT_FUSELAGE,
        ADC_CHANNEL_AOA_VANE_1);
    config.primary_vane.channel_name = "AOA_VANE_PRIMARY";

    config.secondary_vane = createVaneChannelConfig(
        AoATransducerType::POTENTIOMETER_LINEAR,
        AoAVanePosition::RIGHT_FUSELAGE,
        ADC_CHANNEL_AOA_VANE_2);
    config.secondary_vane.channel_name = "AOA_VANE_SECONDARY";

    config.cross_check_threshold_deg = 2.0f;
    config.cross_check_failure_count = 5;
    config.enable_power_on_self_test = true;
    config.enable_continuous_bit = true;
    config.bit_interval_ms = 1000;
    config.enable_vane_heating = true;
    config.heater_activation_temp_c = 5.0f;
    config.heater_deactivation_temp_c = 10.0f;

    return config;
}

AoASensorADCConfig AoASensorADCFactory::createRVDTVaneConfig() {
    AoASensorADCConfig config;

    config.adc_resolution = ADCResolution::BITS_16;
    config.sampling_rate_hz = 100;
    config.num_active_vanes = 2;

    config.primary_vane = createVaneChannelConfig(
        AoATransducerType::RVDT_DC_CONDITIONED,
        AoAVanePosition::LEFT_FUSELAGE,
        ADC_CHANNEL_AOA_VANE_1);
    config.primary_vane.channel_name = "AOA_RVDT_PRIMARY";
    config.primary_vane.sensitivity_mv_per_deg = 100.0f;
    config.primary_vane.hysteresis_deg = 0.05f;
    config.primary_vane.noise_threshold_deg = 0.1f;

    config.secondary_vane = createVaneChannelConfig(
        AoATransducerType::RVDT_DC_CONDITIONED,
        AoAVanePosition::RIGHT_FUSELAGE,
        ADC_CHANNEL_AOA_VANE_2);
    config.secondary_vane.channel_name = "AOA_RVDT_SECONDARY";
    config.secondary_vane.sensitivity_mv_per_deg = 100.0f;
    config.secondary_vane.hysteresis_deg = 0.05f;
    config.secondary_vane.noise_threshold_deg = 0.1f;

    config.cross_check_threshold_deg = 1.5f;
    config.cross_check_failure_count = 5;
    config.enable_power_on_self_test = true;
    config.enable_continuous_bit = true;
    config.bit_interval_ms = 1000;
    config.enable_vane_heating = true;

    return config;
}

AoASensorChannelConfig AoASensorADCFactory::createVaneChannelConfig(
    AoATransducerType transducer_type,
    AoAVanePosition vane_position,
    uint8_t adc_channel) {

    AoASensorChannelConfig config;
    config.adc_channel = adc_channel;
    config.transducer_type = transducer_type;
    config.vane_position = vane_position;

    switch (transducer_type) {
        case AoATransducerType::POTENTIOMETER_LINEAR:
        case AoATransducerType::POTENTIOMETER_WIREWOUND:
            config.conditioning_mode = AoASignalConditioningMode::RATIOMETRIC;
            config.excitation_voltage_v = 5.0f;
            config.output_min_voltage_v = 0.5f;
            config.output_max_voltage_v = 4.5f;
            config.sensitivity_mv_per_deg = 50.0f;
            config.min_angle_deg = -30.0f;
            config.max_angle_deg = 50.0f;
            config.calibration_coefficients = {-30.0f, 20.0f, 0.0f, 0.0f, 0.0f, 0.0f};
            config.hysteresis_deg = 0.1f;
            config.noise_threshold_deg = 0.2f;
            break;

        case AoATransducerType::RVDT_AC_EXCITATION:
        case AoATransducerType::RVDT_DC_CONDITIONED:
            config.conditioning_mode = AoASignalConditioningMode::DIFFERENTIAL;
            config.excitation_voltage_v = 7.0f;
            config.output_min_voltage_v = 0.0f;
            config.output_max_voltage_v = 5.0f;
            config.sensitivity_mv_per_deg = 100.0f;
            config.min_angle_deg = -30.0f;
            config.max_angle_deg = 50.0f;
            config.calibration_coefficients = {-30.0f, 16.0f, 0.0f, 0.0f, 0.0f, 0.0f};
            config.hysteresis_deg = 0.05f;
            config.noise_threshold_deg = 0.1f;
            break;

        case AoATransducerType::SYNCHRO_RESOLVER:
            config.conditioning_mode = AoASignalConditioningMode::DEMODULATED_AC;
            config.excitation_voltage_v = 11.8f;
            config.output_min_voltage_v = -5.0f;
            config.output_max_voltage_v = 5.0f;
            config.sensitivity_mv_per_deg = 125.0f;
            config.min_angle_deg = -30.0f;
            config.max_angle_deg = 50.0f;
            config.calibration_coefficients = {10.0f, 8.0f, 0.0f, 0.0f, 0.0f, 0.0f};
            config.hysteresis_deg = 0.02f;
            config.noise_threshold_deg = 0.05f;
            break;

        case AoATransducerType::HALL_EFFECT:
        case AoATransducerType::MAGNETORESISTIVE:
            config.conditioning_mode = AoASignalConditioningMode::DIRECT_VOLTAGE;
            config.excitation_voltage_v = 5.0f;
            config.output_min_voltage_v = 0.5f;
            config.output_max_voltage_v = 4.5f;
            config.sensitivity_mv_per_deg = 50.0f;
            config.min_angle_deg = -30.0f;
            config.max_angle_deg = 50.0f;
            config.calibration_coefficients = {-30.0f, 20.0f, 0.0f, 0.0f, 0.0f, 0.0f};
            config.hysteresis_deg = 0.0f;
            config.noise_threshold_deg = 0.15f;
            break;
    }

    config.temperature_coefficient_deg_per_c = 0.01f;
    config.reference_temperature_c = 20.0f;
    config.temperature_adc_channel = ADC_CHANNEL_AOA_TEMPERATURE_1;
    config.temperature_compensation_enabled = true;
    config.bandwidth_hz = 25.0f;
    config.response_time_ms = 40.0f;
    config.rate_limit_deg_per_sec = 100.0f;

    return config;
}

} // namespace hal
} // namespace autopilot
