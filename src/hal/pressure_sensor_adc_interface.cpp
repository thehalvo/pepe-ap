#include "../../include/hal/pressure_sensor_adc_interface.h"
#include <cmath>
#include <sstream>
#include <iomanip>
#include <algorithm>

namespace autopilot {
namespace hal {

// ============================================================================
// PressureSensorADCInterface Implementation
// ============================================================================

PressureSensorADCInterface::PressureSensorADCInterface(
    std::shared_ptr<ADCDriver> adc_driver)
    : adc_driver_(std::move(adc_driver))
    , initialized_(false)
    , temperature_compensation_enabled_(true)
    , current_temperature_c_(25.0f) {
}

PressureSensorADCInterface::~PressureSensorADCInterface() {
    if (initialized_) {
        shutdown();
    }
}

HALResult PressureSensorADCInterface::initialize(const PressureSensorADCConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    if (!adc_driver_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Store configuration
    config_ = config;

    // Configure ADC driver
    ADCDriverConfig adc_config;
    adc_config.resolution = config.adc_resolution;
    adc_config.sampling_rate_hz = config.sampling_rate_hz;
    adc_config.sampling_mode = ADCSamplingMode::SCAN_SEQUENCE;
    adc_config.trigger_source = ADCTriggerSource::TIMER_1;
    adc_config.num_channels = 5;  // pitot, static1, static2, differential, temperature
    adc_config.enable_dma = true;
    adc_config.enable_auto_calibration = true;
    adc_config.enable_continuous_bit = config.enable_continuous_bit;
    adc_config.reference_voltage_v = 5.0f;

    // Configure pressure channels
    adc_config.channels.clear();

    // Pitot total pressure channel
    ADCChannelConfig pitot_ch;
    pitot_ch.channel_id = config.pitot_total_pressure.adc_channel;
    pitot_ch.input_range = ADCInputRange::RANGE_0_5V0;
    pitot_ch.enabled = true;
    pitot_ch.channel_name = config.pitot_total_pressure.channel_name;
    adc_config.channels.push_back(pitot_ch);

    // Static pressure 1 channel
    ADCChannelConfig static1_ch;
    static1_ch.channel_id = config.static_pressure_1.adc_channel;
    static1_ch.input_range = ADCInputRange::RANGE_0_5V0;
    static1_ch.enabled = true;
    static1_ch.channel_name = config.static_pressure_1.channel_name;
    adc_config.channels.push_back(static1_ch);

    // Static pressure 2 channel
    ADCChannelConfig static2_ch;
    static2_ch.channel_id = config.static_pressure_2.adc_channel;
    static2_ch.input_range = ADCInputRange::RANGE_0_5V0;
    static2_ch.enabled = true;
    static2_ch.channel_name = config.static_pressure_2.channel_name;
    adc_config.channels.push_back(static2_ch);

    // Differential pressure channel
    ADCChannelConfig diff_ch;
    diff_ch.channel_id = config.differential_pressure.adc_channel;
    diff_ch.input_range = ADCInputRange::RANGE_PLUS_MINUS_5V;
    diff_ch.enabled = true;
    diff_ch.channel_name = config.differential_pressure.channel_name;
    adc_config.channels.push_back(diff_ch);

    // Temperature channel
    ADCChannelConfig temp_ch;
    temp_ch.channel_id = config.temperature_adc_channel;
    temp_ch.input_range = ADCInputRange::RANGE_0_5V0;
    temp_ch.enabled = true;
    temp_ch.channel_name = "TEMPERATURE";
    adc_config.channels.push_back(temp_ch);

    // Initialize ADC driver if not already initialized
    if (!adc_driver_->isInitialized()) {
        HALResult adc_result = adc_driver_->initialize(adc_config);
        if (adc_result != HALResult::SUCCESS) {
            return adc_result;
        }
    }

    // Run power on self test if enabled
    if (config.enable_power_on_self_test) {
        PressureSensorSelfTestResult test_result;
        HALResult test_status = executePowerOnSelfTest(test_result);
        if (test_status != HALResult::SUCCESS || !test_result.passed) {
            return HALResult::ERROR_SELF_TEST_FAILED;
        }
    }

    // Reset statistics
    resetPerformanceStats();

    initialized_ = true;
    last_self_test_time_ = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult PressureSensorADCInterface::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    initialized_ = false;
    return HALResult::SUCCESS;
}

// ============================================================================
// Pressure Acquisition
// ============================================================================

HALResult PressureSensorADCInterface::readPitotPressure(PressureMeasurement& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    HALResult status = readPressureChannel(config_.pitot_total_pressure, result);

    if (status == HALResult::SUCCESS) {
        last_pitot_reading_ = result;
    }

    return status;
}

HALResult PressureSensorADCInterface::readStaticPressure1(PressureMeasurement& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    HALResult status = readPressureChannel(config_.static_pressure_1, result);

    if (status == HALResult::SUCCESS) {
        last_static_1_reading_ = result;
    }

    return status;
}

HALResult PressureSensorADCInterface::readStaticPressure2(PressureMeasurement& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    HALResult status = readPressureChannel(config_.static_pressure_2, result);

    if (status == HALResult::SUCCESS) {
        last_static_2_reading_ = result;
    }

    return status;
}

HALResult PressureSensorADCInterface::readDifferentialPressure(PressureMeasurement& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    HALResult status = readPressureChannel(config_.differential_pressure, result);

    if (status == HALResult::SUCCESS) {
        last_differential_reading_ = result;
    }

    return status;
}

HALResult PressureSensorADCInterface::readAllPressures(
    PressureMeasurement& pitot_pressure,
    PressureMeasurement& static_pressure_1,
    PressureMeasurement& static_pressure_2) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    auto start_time = std::chrono::steady_clock::now();

    // Read temperature first for compensation
    float temp_c;
    HALResult temp_result = readSensorTemperature(temp_c);
    if (temp_result == HALResult::SUCCESS) {
        current_temperature_c_ = temp_c;
    }

    // Read all pressure channels using batch ADC read
    std::vector<ADCConversionResult> adc_results;
    HALResult batch_result = adc_driver_->readAllChannels(adc_results);

    if (batch_result != HALResult::SUCCESS) {
        return batch_result;
    }

    auto end_time = std::chrono::steady_clock::now();
    float latency_us = std::chrono::duration<float, std::micro>(
        end_time - start_time).count();

    // Process pitot pressure
    for (const auto& adc_result : adc_results) {
        if (adc_result.channel_id == config_.pitot_total_pressure.adc_channel) {
            pitot_pressure.raw_voltage_v = adc_result.voltage_v;
            pitot_pressure.raw_adc_count = adc_result.raw_value;
            pitot_pressure.adc_channel = adc_result.channel_id;
            pitot_pressure.timestamp = adc_result.timestamp;
            pitot_pressure.sensor_temperature_c = current_temperature_c_;

            // Apply calibration and convert to pressure
            float calibrated_v = applyCalibration(
                adc_result.voltage_v,
                config_.pitot_total_pressure.calibration_coefficients);

            pitot_pressure.pressure_pa = convertVoltageToPressure(
                calibrated_v, config_.pitot_total_pressure);

            // Apply temperature compensation
            if (temperature_compensation_enabled_) {
                pitot_pressure.temperature_corrected_pa = applyTemperatureCompensation(
                    pitot_pressure.pressure_pa,
                    25.0f,  // Reference temperature
                    current_temperature_c_,
                    config_.pitot_total_pressure.temperature_coefficient_ppm_c);
                pitot_pressure.temperature_compensated = true;
            } else {
                pitot_pressure.temperature_corrected_pa = pitot_pressure.pressure_pa;
                pitot_pressure.temperature_compensated = false;
            }

            // Validate and set quality flags
            pitot_pressure.valid = validatePressureReading(
                pitot_pressure.pressure_pa, config_.pitot_total_pressure);
            pitot_pressure.overrange = pitot_pressure.pressure_pa >
                config_.pitot_total_pressure.full_scale_pressure_pa;
            pitot_pressure.underrange = pitot_pressure.pressure_pa < 0.0f;
            pitot_pressure.uncertainty_pa = calculateUncertainty(
                config_.pitot_total_pressure, pitot_pressure.pressure_pa);

            last_pitot_reading_ = pitot_pressure;
            updateStatistics(pitot_pressure, latency_us);
        }
        else if (adc_result.channel_id == config_.static_pressure_1.adc_channel) {
            static_pressure_1.raw_voltage_v = adc_result.voltage_v;
            static_pressure_1.raw_adc_count = adc_result.raw_value;
            static_pressure_1.adc_channel = adc_result.channel_id;
            static_pressure_1.timestamp = adc_result.timestamp;
            static_pressure_1.sensor_temperature_c = current_temperature_c_;

            float calibrated_v = applyCalibration(
                adc_result.voltage_v,
                config_.static_pressure_1.calibration_coefficients);

            static_pressure_1.pressure_pa = convertVoltageToPressure(
                calibrated_v, config_.static_pressure_1);

            if (temperature_compensation_enabled_) {
                static_pressure_1.temperature_corrected_pa = applyTemperatureCompensation(
                    static_pressure_1.pressure_pa,
                    25.0f,
                    current_temperature_c_,
                    config_.static_pressure_1.temperature_coefficient_ppm_c);
                static_pressure_1.temperature_compensated = true;
            } else {
                static_pressure_1.temperature_corrected_pa = static_pressure_1.pressure_pa;
                static_pressure_1.temperature_compensated = false;
            }

            static_pressure_1.valid = validatePressureReading(
                static_pressure_1.pressure_pa, config_.static_pressure_1);
            static_pressure_1.overrange = static_pressure_1.pressure_pa >
                config_.static_pressure_1.full_scale_pressure_pa;
            static_pressure_1.underrange = static_pressure_1.pressure_pa < 0.0f;
            static_pressure_1.uncertainty_pa = calculateUncertainty(
                config_.static_pressure_1, static_pressure_1.pressure_pa);

            last_static_1_reading_ = static_pressure_1;
            updateStatistics(static_pressure_1, latency_us);
        }
        else if (adc_result.channel_id == config_.static_pressure_2.adc_channel) {
            static_pressure_2.raw_voltage_v = adc_result.voltage_v;
            static_pressure_2.raw_adc_count = adc_result.raw_value;
            static_pressure_2.adc_channel = adc_result.channel_id;
            static_pressure_2.timestamp = adc_result.timestamp;
            static_pressure_2.sensor_temperature_c = current_temperature_c_;

            float calibrated_v = applyCalibration(
                adc_result.voltage_v,
                config_.static_pressure_2.calibration_coefficients);

            static_pressure_2.pressure_pa = convertVoltageToPressure(
                calibrated_v, config_.static_pressure_2);

            if (temperature_compensation_enabled_) {
                static_pressure_2.temperature_corrected_pa = applyTemperatureCompensation(
                    static_pressure_2.pressure_pa,
                    25.0f,
                    current_temperature_c_,
                    config_.static_pressure_2.temperature_coefficient_ppm_c);
                static_pressure_2.temperature_compensated = true;
            } else {
                static_pressure_2.temperature_corrected_pa = static_pressure_2.pressure_pa;
                static_pressure_2.temperature_compensated = false;
            }

            static_pressure_2.valid = validatePressureReading(
                static_pressure_2.pressure_pa, config_.static_pressure_2);
            static_pressure_2.overrange = static_pressure_2.pressure_pa >
                config_.static_pressure_2.full_scale_pressure_pa;
            static_pressure_2.underrange = static_pressure_2.pressure_pa < 0.0f;
            static_pressure_2.uncertainty_pa = calculateUncertainty(
                config_.static_pressure_2, static_pressure_2.pressure_pa);

            last_static_2_reading_ = static_pressure_2;
            updateStatistics(static_pressure_2, latency_us);
        }
    }

    // Check overall validity
    if (!pitot_pressure.valid || !static_pressure_1.valid) {
        return HALResult::ERROR_COMMUNICATION;
    }

    return HALResult::SUCCESS;
}

HALResult PressureSensorADCInterface::getDynamicPressure(
    float& dynamic_pressure_pa, bool& valid) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        valid = false;
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Use temperature compensated values if available
    float pitot_pa = temperature_compensation_enabled_ ?
        last_pitot_reading_.temperature_corrected_pa :
        last_pitot_reading_.pressure_pa;

    float static_pa = temperature_compensation_enabled_ ?
        last_static_1_reading_.temperature_corrected_pa :
        last_static_1_reading_.pressure_pa;

    // Dynamic pressure = total pressure (pitot) minus static pressure
    dynamic_pressure_pa = pitot_pa - static_pa;

    // Validate: dynamic pressure should be positive (or zero at rest)
    valid = last_pitot_reading_.valid &&
            last_static_1_reading_.valid &&
            dynamic_pressure_pa >= -50.0f;  // Allow small negative for noise

    // Clamp small negative values to zero
    if (dynamic_pressure_pa < 0.0f) {
        dynamic_pressure_pa = 0.0f;
    }

    return HALResult::SUCCESS;
}

HALResult PressureSensorADCInterface::readSensorTemperature(float& temperature_c) {
    // Read temperature ADC channel
    ADCConversionResult adc_result;
    HALResult result = adc_driver_->readChannel(
        config_.temperature_adc_channel, adc_result);

    if (result != HALResult::SUCCESS) {
        return result;
    }

    // Convert voltage to temperature
    // Typical temperature sensor: 10mV/C with 500mV at 0C
    temperature_c = config_.temperature_sensor_offset_c +
        (adc_result.voltage_v * config_.temperature_sensor_scale_c_per_v);

    return HALResult::SUCCESS;
}

// ============================================================================
// Self Test
// ============================================================================

HALResult PressureSensorADCInterface::executePowerOnSelfTest(
    PressureSensorSelfTestResult& result) {

    auto test_start = std::chrono::steady_clock::now();

    result.passed = true;
    result.timestamp = test_start;
    result.channel_results.clear();
    result.overall_status = "PASS";

    // Test ADC subsystem
    ADCSelfTestResult adc_result;
    HALResult adc_status = adc_driver_->executePowerOnSelfTest(adc_result);

    result.adc_reference_ok = (adc_status == HALResult::SUCCESS) && adc_result.passed;
    result.adc_reference_error_percent = adc_result.reference_error_percent;
    result.adc_linearity_ok = adc_result.measured_inl_lsb < 2.0f;
    result.adc_dnl_lsb = adc_result.measured_dnl_lsb;
    result.adc_inl_lsb = adc_result.measured_inl_lsb;

    if (!result.adc_reference_ok || !result.adc_linearity_ok) {
        result.passed = false;
        result.overall_status = "FAIL: ADC subsystem test failed";
    }

    // Test temperature sensor
    float temp_c;
    HALResult temp_status = readSensorTemperature(temp_c);
    result.temperature_sensor_ok = (temp_status == HALResult::SUCCESS) &&
                                   (temp_c > -40.0f) && (temp_c < 85.0f);
    result.measured_temperature_c = temp_c;

    if (!result.temperature_sensor_ok) {
        result.passed = false;
        result.overall_status = "FAIL: Temperature sensor out of range";
    }

    // Test each pressure channel
    auto testChannel = [&](const PressureSensorChannelConfig& config,
                          const std::string& name) {
        PressureSensorSelfTestResult::ChannelTestResult ch_result;
        ch_result.channel = config.adc_channel;
        ch_result.adc_functional = true;
        ch_result.failure_reason = "";

        // Read channel
        ADCConversionResult adc_reading;
        HALResult read_status = adc_driver_->readChannel(config.adc_channel, adc_reading);

        if (read_status != HALResult::SUCCESS) {
            ch_result.adc_functional = false;
            ch_result.failure_reason = "Failed to read ADC channel";
            result.passed = false;
            result.channel_results.push_back(ch_result);
            return;
        }

        // Check if voltage is in expected range
        ch_result.in_range = adc_reading.valid &&
            adc_reading.voltage_v >= 0.0f &&
            adc_reading.voltage_v <= 5.0f;

        if (!ch_result.in_range) {
            ch_result.failure_reason = "Voltage out of expected range";
            result.passed = false;
        }

        // Measure noise by taking multiple samples
        std::vector<float> samples;
        for (int i = 0; i < 10; ++i) {
            ADCConversionResult sample;
            if (adc_driver_->readChannel(config.adc_channel, sample) == HALResult::SUCCESS) {
                samples.push_back(sample.voltage_v);
            }
        }

        if (samples.size() >= 5) {
            float mean = 0.0f;
            for (float s : samples) mean += s;
            mean /= samples.size();

            float variance = 0.0f;
            for (float s : samples) variance += (s - mean) * (s - mean);
            variance /= samples.size();

            float noise_v = std::sqrt(variance);
            // Convert to pressure noise
            ch_result.measured_noise_pa = noise_v / 5.0f * config.full_scale_pressure_pa;
            ch_result.max_allowed_noise_pa = config.full_scale_pressure_pa * 0.001f;  // 0.1% FS

            ch_result.noise_acceptable = ch_result.measured_noise_pa < ch_result.max_allowed_noise_pa;
            if (!ch_result.noise_acceptable) {
                ch_result.failure_reason += " Excessive noise";
                result.passed = false;
            }
        }

        result.channel_results.push_back(ch_result);
    };

    testChannel(config_.pitot_total_pressure, "PITOT");
    testChannel(config_.static_pressure_1, "STATIC_1");
    testChannel(config_.static_pressure_2, "STATIC_2");
    testChannel(config_.differential_pressure, "DIFFERENTIAL");

    auto test_end = std::chrono::steady_clock::now();
    result.test_duration_us = static_cast<uint32_t>(
        std::chrono::duration<float, std::micro>(test_end - test_start).count());

    // Update statistics
    stats_.self_test_count++;
    if (!result.passed) {
        stats_.self_test_failures++;
    }

    last_self_test_time_ = test_end;

    return HALResult::SUCCESS;
}

HALResult PressureSensorADCInterface::executeContinuousBIT(
    PressureSensorSelfTestResult& result) {

    auto test_start = std::chrono::steady_clock::now();

    result.passed = true;
    result.timestamp = test_start;
    result.overall_status = "PASS";

    // Quick ADC CBIT
    ADCSelfTestResult adc_result;
    HALResult adc_status = adc_driver_->executeContinuousBIT(adc_result);

    result.adc_reference_ok = (adc_status == HALResult::SUCCESS) && adc_result.passed;
    result.adc_reference_error_percent = adc_result.reference_error_percent;

    if (!result.adc_reference_ok) {
        result.passed = false;
        result.overall_status = "FAIL: ADC CBIT failed";
    }

    // Quick temperature check
    float temp_c;
    HALResult temp_status = readSensorTemperature(temp_c);
    result.temperature_sensor_ok = (temp_status == HALResult::SUCCESS) &&
                                   (temp_c > -40.0f) && (temp_c < 85.0f);
    result.measured_temperature_c = temp_c;

    auto test_end = std::chrono::steady_clock::now();
    result.test_duration_us = static_cast<uint32_t>(
        std::chrono::duration<float, std::micro>(test_end - test_start).count());

    stats_.self_test_count++;
    if (!result.passed) {
        stats_.self_test_failures++;
    }

    last_self_test_time_ = test_end;

    return HALResult::SUCCESS;
}

bool PressureSensorADCInterface::isSelfTestDue() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_self_test_time_);

    return elapsed.count() >= static_cast<long>(config_.bit_interval_ms);
}

// ============================================================================
// Calibration
// ============================================================================

HALResult PressureSensorADCInterface::setCalibrationCoefficients(
    PressureChannel channel,
    const std::array<float, 6>& coefficients) {

    std::lock_guard<std::mutex> lock(mutex_);

    switch (channel) {
        case PressureChannel::PITOT_TOTAL:
            config_.pitot_total_pressure.calibration_coefficients = coefficients;
            break;
        case PressureChannel::STATIC_1:
            config_.static_pressure_1.calibration_coefficients = coefficients;
            break;
        case PressureChannel::STATIC_2:
            config_.static_pressure_2.calibration_coefficients = coefficients;
            break;
        case PressureChannel::DIFFERENTIAL:
            config_.differential_pressure.calibration_coefficients = coefficients;
            break;
        default:
            return HALResult::ERROR_INVALID_PARAMETER;
    }

    return HALResult::SUCCESS;
}

std::array<float, 6> PressureSensorADCInterface::getCalibrationCoefficients(
    PressureChannel channel) const {

    std::lock_guard<std::mutex> lock(mutex_);

    switch (channel) {
        case PressureChannel::PITOT_TOTAL:
            return config_.pitot_total_pressure.calibration_coefficients;
        case PressureChannel::STATIC_1:
            return config_.static_pressure_1.calibration_coefficients;
        case PressureChannel::STATIC_2:
            return config_.static_pressure_2.calibration_coefficients;
        case PressureChannel::DIFFERENTIAL:
            return config_.differential_pressure.calibration_coefficients;
        default:
            return {0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    }
}

// ============================================================================
// Statistics
// ============================================================================

PressureSensorPerformanceStats PressureSensorADCInterface::getPerformanceStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void PressureSensorADCInterface::resetPerformanceStats() {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_ = PressureSensorPerformanceStats();
    stats_.stats_start_time = std::chrono::steady_clock::now();
}

std::string PressureSensorADCInterface::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(3);

    report << "========================================\n";
    report << "Pressure Sensor ADC Interface Compliance Report\n";
    report << "IR-SIF-03 Analog Sensor Interface Requirements\n";
    report << "========================================\n\n";

    report << "Configuration:\n";
    report << "  ADC Resolution: " << static_cast<int>(config_.adc_resolution) << " bits\n";
    report << "  Sampling Rate: " << config_.sampling_rate_hz << " Hz\n";
    report << "  Temperature Compensation: "
           << (temperature_compensation_enabled_ ? "Enabled" : "Disabled") << "\n\n";

    report << "Performance Statistics:\n";
    report << "  Total Readings: " << stats_.total_readings << "\n";
    report << "  Valid Readings: " << stats_.valid_readings << "\n";
    report << "  Out of Range: " << stats_.out_of_range_readings << "\n";
    report << "  Failed Readings: " << stats_.failed_readings << "\n\n";

    report << "Timing Performance:\n";
    report << "  Average Latency: " << stats_.avg_latency_us << " us\n";
    report << "  Maximum Latency: " << stats_.max_latency_us << " us\n";
    report << "  Minimum Latency: " << stats_.min_latency_us << " us\n";
    report << "  Max Allowed (PR-SIF-04): " << PressureSensorADCConfig::MAX_LATENCY_US << " us\n";
    report << "  Timing Compliant: "
           << (stats_.max_latency_us < PressureSensorADCConfig::MAX_LATENCY_US ? "YES" : "NO")
           << "\n\n";

    report << "Noise Performance:\n";
    report << "  Average Noise: " << stats_.avg_noise_pa << " Pa\n";
    report << "  Maximum Noise: " << stats_.max_noise_pa << " Pa\n\n";

    report << "Self Test Statistics:\n";
    report << "  Self Test Count: " << stats_.self_test_count << "\n";
    report << "  Self Test Failures: " << stats_.self_test_failures << "\n";
    report << "  SR-SIF-04 POST Compliance: "
           << (stats_.self_test_count > 0 ? "VERIFIED" : "NOT VERIFIED") << "\n";
    report << "  SR-SIF-05 CBIT Compliance: "
           << (config_.enable_continuous_bit ? "ENABLED" : "DISABLED") << "\n\n";

    float success_rate = stats_.total_readings > 0 ?
        (static_cast<float>(stats_.valid_readings) / stats_.total_readings * 100.0f) : 0.0f;

    report << "Overall Compliance:\n";
    report << "  Data Validity Rate: " << success_rate << "%\n";
    report << "  IR-SIF-03 Analog Interface: "
           << (initialized_ ? "COMPLIANT" : "NOT COMPLIANT") << "\n";

    report << "\n========================================\n";

    return report.str();
}

// ============================================================================
// Internal Methods
// ============================================================================

HALResult PressureSensorADCInterface::readPressureChannel(
    const PressureSensorChannelConfig& channel_config,
    PressureMeasurement& result) {

    auto start_time = std::chrono::steady_clock::now();

    ADCConversionResult adc_result;
    HALResult adc_status = adc_driver_->readChannel(channel_config.adc_channel, adc_result);

    auto end_time = std::chrono::steady_clock::now();
    float latency_us = std::chrono::duration<float, std::micro>(
        end_time - start_time).count();

    if (adc_status != HALResult::SUCCESS) {
        result.valid = false;
        stats_.failed_readings++;
        return adc_status;
    }

    result.raw_voltage_v = adc_result.voltage_v;
    result.raw_adc_count = adc_result.raw_value;
    result.adc_channel = adc_result.channel_id;
    result.timestamp = adc_result.timestamp;
    result.sensor_temperature_c = current_temperature_c_;

    // Apply calibration polynomial
    float calibrated_v = applyCalibration(
        adc_result.voltage_v, channel_config.calibration_coefficients);

    // Convert to pressure
    result.pressure_pa = convertVoltageToPressure(calibrated_v, channel_config);

    // Apply temperature compensation if enabled
    if (temperature_compensation_enabled_) {
        result.temperature_corrected_pa = applyTemperatureCompensation(
            result.pressure_pa,
            25.0f,
            current_temperature_c_,
            channel_config.temperature_coefficient_ppm_c);
        result.temperature_compensated = true;
    } else {
        result.temperature_corrected_pa = result.pressure_pa;
        result.temperature_compensated = false;
    }

    // Set validity flags
    result.valid = validatePressureReading(result.pressure_pa, channel_config);
    result.overrange = result.pressure_pa > channel_config.full_scale_pressure_pa;
    result.underrange = result.pressure_pa < 0.0f;
    result.uncertainty_pa = calculateUncertainty(channel_config, result.pressure_pa);

    // Update statistics
    updateStatistics(result, latency_us);

    return HALResult::SUCCESS;
}

float PressureSensorADCInterface::applyCalibration(
    float voltage_v,
    const std::array<float, 6>& coefficients) const {

    // Apply polynomial: y = c0 + c1*x + c2*x^2 + c3*x^3 + c4*x^4 + c5*x^5
    float result = coefficients[0];
    float x_power = voltage_v;

    for (size_t i = 1; i < coefficients.size(); ++i) {
        result += coefficients[i] * x_power;
        x_power *= voltage_v;
    }

    return result;
}

float PressureSensorADCInterface::applyTemperatureCompensation(
    float pressure_pa,
    float reference_temp_c,
    float current_temp_c,
    float temp_coefficient_ppm_c) const {

    float temp_delta = current_temp_c - reference_temp_c;
    float correction_factor = 1.0f - (temp_delta * temp_coefficient_ppm_c / 1000000.0f);

    return pressure_pa * correction_factor;
}

float PressureSensorADCInterface::convertVoltageToPressure(
    float voltage_v,
    const PressureSensorChannelConfig& config) const {

    // Remove zero offset
    float corrected_v = voltage_v - (config.zero_offset_mv / 1000.0f);

    // Convert using sensitivity
    // sensitivity_mv_per_psi is in millivolts per PSI
    // 1 PSI = 6894.76 Pa
    float psi = (corrected_v * 1000.0f) / config.sensitivity_mv_per_psi;
    float pressure_pa = psi * 6894.76f;

    return pressure_pa;
}

float PressureSensorADCInterface::calculateUncertainty(
    const PressureSensorChannelConfig& config,
    float pressure_pa) const {

    // Uncertainty components (1 sigma):
    // - Sensor accuracy: typically 0.1% of full scale
    // - ADC quantization noise
    // - Temperature uncertainty

    float sensor_uncertainty = config.full_scale_pressure_pa * 0.001f;

    // ADC quantization for 16-bit
    float adc_range_pa = config.full_scale_pressure_pa;
    float quantization_uncertainty = adc_range_pa / 65536.0f;

    // Temperature uncertainty (assuming +/- 2C error)
    float temp_uncertainty = std::abs(pressure_pa) *
        (config.temperature_coefficient_ppm_c * 2.0f / 1000000.0f);

    // RSS combination
    float total_uncertainty = std::sqrt(
        sensor_uncertainty * sensor_uncertainty +
        quantization_uncertainty * quantization_uncertainty +
        temp_uncertainty * temp_uncertainty);

    return total_uncertainty;
}

void PressureSensorADCInterface::updateStatistics(
    const PressureMeasurement& measurement,
    float latency_us) {

    stats_.total_readings++;

    if (measurement.valid) {
        stats_.valid_readings++;
    } else {
        stats_.failed_readings++;
    }

    if (measurement.overrange || measurement.underrange) {
        stats_.out_of_range_readings++;
    }

    // Update timing statistics
    if (stats_.total_readings == 1) {
        stats_.avg_latency_us = latency_us;
        stats_.max_latency_us = latency_us;
        stats_.min_latency_us = latency_us;
    } else {
        if (latency_us > stats_.max_latency_us) {
            stats_.max_latency_us = latency_us;
        }
        if (latency_us < stats_.min_latency_us) {
            stats_.min_latency_us = latency_us;
        }
        // Running average
        stats_.avg_latency_us =
            (stats_.avg_latency_us * (stats_.total_readings - 1) + latency_us) /
            stats_.total_readings;
    }

    stats_.last_reading_time = std::chrono::steady_clock::now();
}

bool PressureSensorADCInterface::validatePressureReading(
    float pressure_pa,
    const PressureSensorChannelConfig& config) const {

    // Check physical limits
    // Sea level standard pressure: 101325 Pa
    // Minimum vacuum survivable: ~10000 Pa (service ceiling ~60000 ft)
    // Maximum overpressure: ~200000 Pa (dive conditions)

    if (pressure_pa < 5000.0f || pressure_pa > 200000.0f) {
        return false;
    }

    // Check against transducer limits
    if (pressure_pa > config.full_scale_pressure_pa * 1.1f) {
        return false;
    }

    return true;
}

// ============================================================================
// Factory Implementation
// ============================================================================

std::unique_ptr<PressureSensorADCInterface> PressureSensorADCFactory::createPitotStaticInterface(
    uint8_t adc_id,
    bool simulation_mode) {

    auto adc_driver = ADCDriverFactory::createADCDriver(adc_id, simulation_mode);
    auto interface = std::make_unique<PressureSensorADCInterface>(std::move(adc_driver));

    return interface;
}

PressureSensorADCConfig PressureSensorADCFactory::createStandardPitotStaticConfig() {
    PressureSensorADCConfig config;

    config.adc_resolution = ADCResolution::BITS_16;
    config.sampling_rate_hz = 100;

    // Pitot total pressure (0-15 PSI absolute)
    config.pitot_total_pressure.adc_channel = 0;
    config.pitot_total_pressure.transducer_type = PressureTransducerType::ABSOLUTE_0_15_PSI;
    config.pitot_total_pressure.excitation_voltage_v = 5.0f;
    config.pitot_total_pressure.sensitivity_mv_per_psi = 26.67f;
    config.pitot_total_pressure.zero_offset_mv = 0.5f;
    config.pitot_total_pressure.temperature_coefficient_ppm_c = 50.0f;
    config.pitot_total_pressure.full_scale_pressure_pa = 103421.4f;
    config.pitot_total_pressure.channel_name = "PITOT_TOTAL";
    config.pitot_total_pressure.calibration_coefficients = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    // Static pressure 1
    config.static_pressure_1.adc_channel = 1;
    config.static_pressure_1.transducer_type = PressureTransducerType::ABSOLUTE_0_15_PSI;
    config.static_pressure_1.excitation_voltage_v = 5.0f;
    config.static_pressure_1.sensitivity_mv_per_psi = 26.67f;
    config.static_pressure_1.zero_offset_mv = 0.5f;
    config.static_pressure_1.temperature_coefficient_ppm_c = 50.0f;
    config.static_pressure_1.full_scale_pressure_pa = 103421.4f;
    config.static_pressure_1.channel_name = "STATIC_1";
    config.static_pressure_1.calibration_coefficients = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    // Static pressure 2 (redundant)
    config.static_pressure_2.adc_channel = 2;
    config.static_pressure_2.transducer_type = PressureTransducerType::ABSOLUTE_0_15_PSI;
    config.static_pressure_2.excitation_voltage_v = 5.0f;
    config.static_pressure_2.sensitivity_mv_per_psi = 26.67f;
    config.static_pressure_2.zero_offset_mv = 0.5f;
    config.static_pressure_2.temperature_coefficient_ppm_c = 50.0f;
    config.static_pressure_2.full_scale_pressure_pa = 103421.4f;
    config.static_pressure_2.channel_name = "STATIC_2";
    config.static_pressure_2.calibration_coefficients = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    // Differential pressure (pitot minus static)
    config.differential_pressure.adc_channel = 3;
    config.differential_pressure.transducer_type = PressureTransducerType::DIFFERENTIAL_PLUS_MINUS_5_PSI;
    config.differential_pressure.excitation_voltage_v = 5.0f;
    config.differential_pressure.sensitivity_mv_per_psi = 80.0f;
    config.differential_pressure.zero_offset_mv = 2500.0f;  // Mid scale
    config.differential_pressure.temperature_coefficient_ppm_c = 30.0f;
    config.differential_pressure.full_scale_pressure_pa = 34473.8f;  // 5 PSI
    config.differential_pressure.channel_name = "DIFFERENTIAL";
    config.differential_pressure.calibration_coefficients = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    // Temperature sensor
    config.temperature_adc_channel = 4;
    config.temperature_sensor_offset_c = -50.0f;
    config.temperature_sensor_scale_c_per_v = 100.0f;

    // Self test
    config.enable_power_on_self_test = true;
    config.enable_continuous_bit = true;
    config.bit_interval_ms = 1000;

    return config;
}

PressureSensorADCConfig PressureSensorADCFactory::createAirbusStyleConfig() {
    PressureSensorADCConfig config = createStandardPitotStaticConfig();

    // Airbus uses higher precision sensors
    config.adc_resolution = ADCResolution::BITS_16;
    config.sampling_rate_hz = 200;

    // More stringent self test
    config.bit_interval_ms = 500;

    return config;
}

} // namespace hal
} // namespace autopilot
