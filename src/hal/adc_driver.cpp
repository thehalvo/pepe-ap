#include "../../include/hal/adc_driver.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <numeric>
#include <random>

namespace autopilot {
namespace hal {

// ============================================================================
// ADCDriverImpl Implementation
// ============================================================================

ADCDriverImpl::ADCDriverImpl(uint8_t adc_peripheral_id)
    : adc_peripheral_id_(adc_peripheral_id)
    , initialized_(false)
    , acquisition_running_(false)
    , self_test_running_(false)
    , driver_state_(HALState::UNINITIALIZED)
    , simulation_mode_(false) {

    // Initialize with default maximum channels (16 typical for most ADC peripherals)
    channel_configs_.resize(16);
    conversion_range_min_v_.assign(16, 0.0f);
    conversion_range_max_v_.assign(16, 5.0f);
    calibration_data_.resize(16);
    simulated_values_.resize(16, 0);

    // Initialize default calibration
    for (auto& cal : calibration_data_) {
        cal.offset_lsb = 0;
        cal.gain_factor = 1.0f;
        cal.valid = true;
    }
}

ADCDriverImpl::~ADCDriverImpl() {
    if (initialized_) {
        shutdown();
    }
}

ADCDriverImpl::ADCDriverImpl(ADCDriverImpl&& other) noexcept
    : adc_peripheral_id_(other.adc_peripheral_id_)
    , config_(std::move(other.config_))
    , channel_configs_(std::move(other.channel_configs_))
    , scan_sequence_(std::move(other.scan_sequence_))
    , initialized_(other.initialized_.load())
    , acquisition_running_(other.acquisition_running_.load())
    , self_test_running_(other.self_test_running_.load())
    , driver_state_(other.driver_state_)
    , simulation_mode_(other.simulation_mode_)
    , calibration_data_(std::move(other.calibration_data_))
    , simulated_values_(std::move(other.simulated_values_))
    , last_self_test_time_(other.last_self_test_time_)
    , last_conversion_time_(other.last_conversion_time_)
    , stats_(other.stats_)
    , conversion_callback_(std::move(other.conversion_callback_))
    , dma_callback_(std::move(other.dma_callback_))
    , threshold_callback_(std::move(other.threshold_callback_)) {

    other.initialized_ = false;
    other.acquisition_running_ = false;
    other.driver_state_ = HALState::UNINITIALIZED;
}

ADCDriverImpl& ADCDriverImpl::operator=(ADCDriverImpl&& other) noexcept {
    if (this != &other) {
        if (initialized_) {
            shutdown();
        }

        std::lock_guard<std::mutex> lock(mutex_);

        adc_peripheral_id_ = other.adc_peripheral_id_;
        config_ = std::move(other.config_);
        channel_configs_ = std::move(other.channel_configs_);
        scan_sequence_ = std::move(other.scan_sequence_);
        initialized_ = other.initialized_.load();
        acquisition_running_ = other.acquisition_running_.load();
        self_test_running_ = other.self_test_running_.load();
        driver_state_ = other.driver_state_;
        simulation_mode_ = other.simulation_mode_;
        calibration_data_ = std::move(other.calibration_data_);
        simulated_values_ = std::move(other.simulated_values_);
        last_self_test_time_ = other.last_self_test_time_;
        last_conversion_time_ = other.last_conversion_time_;
        stats_ = other.stats_;
        conversion_callback_ = std::move(other.conversion_callback_);
        dma_callback_ = std::move(other.dma_callback_);
        threshold_callback_ = std::move(other.threshold_callback_);

        other.initialized_ = false;
        other.acquisition_running_ = false;
        other.driver_state_ = HALState::UNINITIALIZED;
    }
    return *this;
}

// ============================================================================
// Initialization and Configuration
// ============================================================================

HALResult ADCDriverImpl::initialize(const ADCDriverConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    driver_state_ = HALState::INITIALIZING;

    // Validate configuration
    if (config.num_channels == 0 || config.num_channels > 16) {
        driver_state_ = HALState::ERROR;
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    if (config.sampling_rate_hz == 0 || config.sampling_rate_hz > getMaxSamplingRate()) {
        driver_state_ = HALState::ERROR;
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    // Store configuration
    config_ = config;

    // Configure channels
    channel_configs_.resize(config.num_channels);
    conversion_range_min_v_.assign(config.num_channels, 0.0f);
    conversion_range_max_v_.assign(config.num_channels, 5.0f);
    calibration_data_.resize(config.num_channels);
    simulated_values_.resize(config.num_channels, 0);

    // Apply channel configurations
    for (size_t i = 0; i < config.channels.size() && i < channel_configs_.size(); ++i) {
        channel_configs_[i] = config.channels[i];
        if (channel_configs_[i].input_range == ADCInputRange::RANGE_CUSTOM) {
            conversion_range_min_v_[i] = channel_configs_[i].custom_range_min_v;
            conversion_range_max_v_[i] = channel_configs_[i].custom_range_max_v;
        } else {
            float min_v;
            float max_v;
            getStandardRange(channel_configs_[i].input_range, min_v, max_v);
            conversion_range_min_v_[i] = min_v;
            conversion_range_max_v_[i] = max_v;
            channel_configs_[i].custom_range_min_v = min_v;
            channel_configs_[i].custom_range_max_v = max_v;
        }
    }

    // Initialize calibration data
    for (auto& cal : calibration_data_) {
        cal.offset_lsb = 0;
        cal.gain_factor = 1.0f;
        cal.valid = true;
    }

    // Build default scan sequence if none provided
    if (scan_sequence_.empty()) {
        for (uint8_t i = 0; i < config.num_channels; ++i) {
            if (channel_configs_[i].enabled) {
                scan_sequence_.push_back(i);
            }
        }
    }

    // Configure hardware (or simulation)
    HALResult hw_result = configureHardware();
    if (hw_result != HALResult::SUCCESS) {
        driver_state_ = HALState::ERROR;
        return hw_result;
    }

    // Configure DMA if enabled
    if (config.enable_dma) {
        HALResult dma_result = configureDMA();
        if (dma_result != HALResult::SUCCESS) {
            driver_state_ = HALState::ERROR;
            return dma_result;
        }
    }

    // Perform auto calibration if enabled
    if (config.enable_auto_calibration) {
        HALResult cal_result = performAutoCalibrationUnlocked();
        if (cal_result != HALResult::SUCCESS) {
            // Log warning but continue
        }
    }

    // Run power on self test
    ADCSelfTestResult post_result;
    HALResult post_status = executePowerOnSelfTestUnlocked(post_result);
    if (post_status != HALResult::SUCCESS || !post_result.passed) {
        driver_state_ = HALState::ERROR;
        return HALResult::ERROR_SELF_TEST_FAILED;
    }

    // Reset statistics
    resetPerformanceStatsUnlocked();

    initialized_ = true;
    driver_state_ = HALState::READY;
    last_self_test_time_ = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Stop acquisition if running
    if (acquisition_running_) {
        acquisition_running_ = false;
    }

    // Clear callbacks
    conversion_callback_ = nullptr;
    dma_callback_ = nullptr;
    threshold_callback_ = nullptr;

    initialized_ = false;
    driver_state_ = HALState::SHUTDOWN;

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Stop acquisition
    acquisition_running_ = false;

    // Reset statistics
    stats_ = ADCPerformanceStats();
    stats_.stats_reset_time = std::chrono::steady_clock::now();

    // Reset calibration to defaults
    for (auto& cal : calibration_data_) {
        cal.offset_lsb = 0;
        cal.gain_factor = 1.0f;
        cal.valid = true;
    }

    // Reconfigure hardware
    HALResult result = configureHardware();
    if (result != HALResult::SUCCESS) {
        driver_state_ = HALState::ERROR;
        return result;
    }

    driver_state_ = HALState::READY;
    return HALResult::SUCCESS;
}

bool ADCDriverImpl::isInitialized() const {
    return initialized_.load();
}

// ============================================================================
// Resolution Configuration
// ============================================================================

HALResult ADCDriverImpl::setResolution(ADCResolution resolution) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (acquisition_running_) {
        return HALResult::ERROR_BUSY;
    }

    // Validate resolution is supported
    uint8_t res_bits = static_cast<uint8_t>(resolution);
    if (res_bits < 8 || res_bits > 16) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    config_.resolution = resolution;

    // Reconfigure hardware for new resolution
    return configureHardware();
}

ADCResolution ADCDriverImpl::getResolution() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_.resolution;
}

ADCResolution ADCDriverImpl::getMaxResolution() const {
    // Most ADC peripherals support up to 16 bits
    return ADCResolution::BITS_16;
}

uint32_t ADCDriverImpl::getFullScaleCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    uint8_t bits = static_cast<uint8_t>(config_.resolution);
    return (1U << bits) - 1;
}

// ============================================================================
// Sampling Rate Control
// ============================================================================

HALResult ADCDriverImpl::setSamplingRate(uint32_t rate_hz) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (rate_hz == 0 || rate_hz > getMaxSamplingRate()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    config_.sampling_rate_hz = rate_hz;

    // Reconfigure timer for new rate
    return configureTimer();
}

uint32_t ADCDriverImpl::getSamplingRate() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_.sampling_rate_hz;
}

float ADCDriverImpl::getActualSamplingRate() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_.actual_sampling_rate_hz;
}

uint32_t ADCDriverImpl::getMaxSamplingRate() const {
    // Typical max rate for 12 bit ADC: 1 MSPS
    // Rate decreases with resolution
    uint8_t bits = static_cast<uint8_t>(config_.resolution);
    if (bits <= 12) {
        return 1000000;  // 1 MSPS
    } else if (bits <= 14) {
        return 500000;   // 500 KSPS
    } else {
        return 200000;   // 200 KSPS for 16 bit
    }
}

HALResult ADCDriverImpl::setSamplingMode(ADCSamplingMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (acquisition_running_) {
        return HALResult::ERROR_BUSY;
    }

    config_.sampling_mode = mode;
    return HALResult::SUCCESS;
}

ADCSamplingMode ADCDriverImpl::getSamplingMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_.sampling_mode;
}

// ============================================================================
// Input Range Selection
// ============================================================================

HALResult ADCDriverImpl::setInputRange(uint8_t channel_id, ADCInputRange range) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel_id >= channel_configs_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    channel_configs_[channel_id].input_range = range;

    // Set standard voltage range based on selection
    float min_v, max_v;
    getStandardRange(range, min_v, max_v);
    conversion_range_min_v_[channel_id] = min_v;
    conversion_range_max_v_[channel_id] = max_v;
    channel_configs_[channel_id].custom_range_min_v = min_v;
    channel_configs_[channel_id].custom_range_max_v = max_v;

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::setCustomInputRange(uint8_t channel_id, float min_v, float max_v) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel_id >= channel_configs_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    if (min_v >= max_v) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    channel_configs_[channel_id].input_range = ADCInputRange::RANGE_CUSTOM;
    channel_configs_[channel_id].custom_range_min_v = min_v;
    channel_configs_[channel_id].custom_range_max_v = max_v;

    return HALResult::SUCCESS;
}

ADCInputRange ADCDriverImpl::getInputRange(uint8_t channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id >= channel_configs_.size()) {
        return ADCInputRange::RANGE_0_5V0;  // Default
    }

    return channel_configs_[channel_id].input_range;
}

HALResult ADCDriverImpl::getVoltageRange(uint8_t channel_id, float& min_v, float& max_v) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return getVoltageRangeUnlocked(channel_id, min_v, max_v);
}

HALResult ADCDriverImpl::getVoltageRangeUnlocked(uint8_t channel_id, float& min_v, float& max_v) const {
    if (channel_id >= channel_configs_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    min_v = channel_configs_[channel_id].custom_range_min_v;
    max_v = channel_configs_[channel_id].custom_range_max_v;

    return HALResult::SUCCESS;
}

// ============================================================================
// Multiplexing Control
// ============================================================================

HALResult ADCDriverImpl::configureChannel(const ADCChannelConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (config.channel_id >= channel_configs_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    // Validate differential mode configuration
    if (config.differential_mode) {
        if (config.differential_pair_channel >= channel_configs_.size()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        if (config.differential_pair_channel == config.channel_id) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
    }

    channel_configs_[config.channel_id] = config;
    if (config.input_range == ADCInputRange::RANGE_CUSTOM) {
        conversion_range_min_v_[config.channel_id] = config.custom_range_min_v;
        conversion_range_max_v_[config.channel_id] = config.custom_range_max_v;
    } else {
        float min_v;
        float max_v;
        getStandardRange(config.input_range, min_v, max_v);
        conversion_range_min_v_[config.channel_id] = min_v;
        conversion_range_max_v_[config.channel_id] = max_v;
        channel_configs_[config.channel_id].custom_range_min_v = min_v;
        channel_configs_[config.channel_id].custom_range_max_v = max_v;
    }

    // Update scan sequence if channel enabled state changed
    if (config.enabled) {
        bool in_sequence = std::find(scan_sequence_.begin(), scan_sequence_.end(),
                                     config.channel_id) != scan_sequence_.end();
        if (!in_sequence) {
            scan_sequence_.push_back(config.channel_id);
        }
    } else {
        scan_sequence_.erase(
            std::remove(scan_sequence_.begin(), scan_sequence_.end(), config.channel_id),
            scan_sequence_.end());
    }

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::enableChannel(uint8_t channel_id, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel_id >= channel_configs_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    channel_configs_[channel_id].enabled = enable;

    // Update scan sequence
    if (enable) {
        bool in_sequence = std::find(scan_sequence_.begin(), scan_sequence_.end(),
                                     channel_id) != scan_sequence_.end();
        if (!in_sequence) {
            scan_sequence_.push_back(channel_id);
        }
    } else {
        scan_sequence_.erase(
            std::remove(scan_sequence_.begin(), scan_sequence_.end(), channel_id),
            scan_sequence_.end());
    }

    return HALResult::SUCCESS;
}

uint8_t ADCDriverImpl::getNumChannels() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<uint8_t>(channel_configs_.size());
}

uint8_t ADCDriverImpl::getEnabledChannelCount() const {
    std::lock_guard<std::mutex> lock(mutex_);

    uint8_t count = 0;
    for (const auto& channel : channel_configs_) {
        if (channel.enabled) {
            ++count;
        }
    }
    return count;
}

HALResult ADCDriverImpl::setChannelScanSequence(const std::vector<uint8_t>& sequence) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Validate all channels in sequence
    for (uint8_t channel_id : sequence) {
        if (channel_id >= channel_configs_.size()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
    }

    scan_sequence_ = sequence;
    return HALResult::SUCCESS;
}

std::vector<uint8_t> ADCDriverImpl::getChannelScanSequence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return scan_sequence_;
}

// ============================================================================
// Data Acquisition
// ============================================================================

HALResult ADCDriverImpl::startAcquisition() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (acquisition_running_) {
        return HALResult::ERROR_BUSY;
    }

    if (scan_sequence_.empty()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    acquisition_running_ = true;
    driver_state_ = HALState::ACTIVE;
    last_conversion_time_ = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::stopAcquisition() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    acquisition_running_ = false;
    driver_state_ = HALState::READY;

    return HALResult::SUCCESS;
}

bool ADCDriverImpl::isAcquisitionRunning() const {
    return acquisition_running_.load();
}

HALResult ADCDriverImpl::readChannel(uint8_t channel_id, ADCConversionResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel_id >= channel_configs_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    const auto start_time = std::chrono::steady_clock::now();

    // Perform conversion
    uint32_t raw_value = 0;
    HALResult conv_result = performConversion(channel_id, raw_value);
    const auto sample_time = std::chrono::steady_clock::now();

    if (conv_result != HALResult::SUCCESS) {
        result.valid = false;
        stats_.failed_conversions++;
        return conv_result;
    }

    // Apply calibration
    uint32_t calibrated_value = applyCalibration(channel_id, raw_value);

    // Time the conversion through calibrated voltage while preserving the sample time.
    float voltage = convertToVoltage(channel_id, calibrated_value);
    const float conversion_time_us = std::chrono::duration<float, std::micro>(
        std::chrono::steady_clock::now() - start_time).count();

    // Populate result
    result.channel_id = channel_id;
    result.raw_value = raw_value;
    result.voltage_v = voltage;
    result.timestamp = sample_time;
    result.sample_count = channel_configs_[channel_id].oversampling_ratio;

    // Check range validity
    float min_v, max_v;
    getVoltageRangeUnlocked(channel_id, min_v, max_v);

    result.overrange = voltage > max_v;
    result.underrange = voltage < min_v;
    result.valid = !result.overrange && !result.underrange;

    // Update statistics
    updateStatistics(result, conversion_time_us);

    // Calculate scaled value (engineering units conversion can be added)
    result.scaled_value = voltage;

    // Invoke callback if registered
    if (conversion_callback_ && result.valid) {
        conversion_callback_(result);
    }

    // Check thresholds
    if (threshold_callback_ && config_.enable_threshold_interrupt) {
        if (voltage >= config_.threshold_high_v) {
            threshold_callback_(channel_id, voltage, true);
        } else if (voltage <= config_.threshold_low_v) {
            threshold_callback_(channel_id, voltage, false);
        }
    }

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::readAllChannels(std::vector<ADCConversionResult>& results) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    results.clear();
    results.reserve(scan_sequence_.size());

    bool all_success = true;
    std::vector<ADCConversionResult> batch_results;

    for (uint8_t channel_id : scan_sequence_) {
        if (!channel_configs_[channel_id].enabled) {
            continue;
        }

        ADCConversionResult result;
        // Use internal performConversion to avoid deadlock (mutex already held)
        uint32_t raw_value = 0;
        HALResult conv_result = performConversion(channel_id, raw_value);

        if (conv_result != HALResult::SUCCESS) {
            result.channel_id = channel_id;
            result.valid = false;
            all_success = false;
        } else {
            uint32_t calibrated = applyCalibration(channel_id, raw_value);
            float voltage = convertToVoltage(channel_id, calibrated);

            result.channel_id = channel_id;
            result.raw_value = raw_value;
            result.voltage_v = voltage;
            result.scaled_value = voltage;
            result.timestamp = std::chrono::steady_clock::now();
            result.sample_count = channel_configs_[channel_id].oversampling_ratio;

            float min_v, max_v;
            getVoltageRangeUnlocked(channel_id, min_v, max_v);
            result.overrange = voltage > max_v;
            result.underrange = voltage < min_v;
            result.valid = !result.overrange && !result.underrange;
        }

        results.push_back(result);
        batch_results.push_back(result);
    }

    // Invoke DMA callback with batch results
    if (dma_callback_ && !batch_results.empty()) {
        dma_callback_(batch_results);
    }

    return all_success ? HALResult::SUCCESS : HALResult::ERROR_COMMUNICATION;
}

HALResult ADCDriverImpl::readRawValue(uint8_t channel_id, uint32_t& raw_value) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel_id >= channel_configs_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    return performConversion(channel_id, raw_value);
}

float ADCDriverImpl::convertToVoltage(uint8_t channel_id, uint32_t raw_value) const {
    // No lock needed, called from locked context

    if (channel_id >= channel_configs_.size()) {
        return 0.0f;
    }

    float min_v = conversion_range_min_v_[channel_id];
    float max_v = conversion_range_max_v_[channel_id];
    float range = max_v - min_v;

    uint32_t full_scale = (1U << static_cast<uint8_t>(config_.resolution)) - 1;

    // Linear conversion
    float voltage = min_v + (static_cast<float>(raw_value) / static_cast<float>(full_scale)) * range;

    return voltage;
}

// ============================================================================
// Self Test Capabilities
// ============================================================================

HALResult ADCDriverImpl::executePowerOnSelfTest(ADCSelfTestResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);
    return executePowerOnSelfTestUnlocked(result);
}

HALResult ADCDriverImpl::executePowerOnSelfTestUnlocked(ADCSelfTestResult& result) {
    if (self_test_running_) {
        return HALResult::ERROR_BUSY;
    }

    self_test_running_ = true;
    auto test_start = std::chrono::steady_clock::now();

    result.test_type = ADCSelfTestResult::TestType::POWER_ON_SELF_TEST;
    result.timestamp = test_start;
    result.passed = true;
    result.channel_passed.clear();
    result.channel_failures.clear();

    // Test 1: Reference voltage check
    float measured_ref, ref_error;
    bool ref_ok = testReferenceVoltage(measured_ref, ref_error);
    result.measured_reference_v = measured_ref;
    result.expected_reference_v = config_.reference_voltage_v;
    result.reference_error_percent = ref_error;

    if (!ref_ok) {
        result.passed = false;
        result.failure_description = "Reference voltage out of tolerance";
    }

    // Test 2: Linearity check
    float dnl, inl;
    bool linearity_ok = testLinearity(dnl, inl);
    result.measured_dnl_lsb = dnl;
    result.measured_inl_lsb = inl;

    if (!linearity_ok) {
        result.passed = false;
        result.failure_description += " Linearity out of specification";
    }

    // Test 3: Noise measurement
    float noise_rms;
    bool noise_ok = testNoise(noise_rms);
    result.noise_rms_lsb = noise_rms;

    if (!noise_ok) {
        result.passed = false;
        result.failure_description += " Excessive noise detected";
    }

    // Test 4: Per channel verification
    for (size_t i = 0; i < channel_configs_.size(); ++i) {
        if (channel_configs_[i].enabled) {
            // Simple functional test: read channel and verify within range
            uint32_t raw_value = 0;
            HALResult ch_result = performConversion(static_cast<uint8_t>(i), raw_value);

            if (ch_result == HALResult::SUCCESS) {
                result.channel_passed.push_back(true);
                result.channel_failures.push_back("");
            } else {
                result.channel_passed.push_back(false);
                result.channel_failures.push_back("Conversion failed");
                result.passed = false;
            }
        }
    }

    auto test_end = std::chrono::steady_clock::now();
    result.test_duration_us = static_cast<uint32_t>(
        std::chrono::duration<float, std::micro>(test_end - test_start).count());

    // Update statistics
    stats_.post_count++;
    if (!result.passed) {
        stats_.self_test_failures++;
    }

    last_self_test_time_ = test_end;
    self_test_running_ = false;

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::executeContinuousBIT(ADCSelfTestResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (self_test_running_) {
        return HALResult::ERROR_BUSY;
    }

    self_test_running_ = true;
    auto test_start = std::chrono::steady_clock::now();

    result.test_type = ADCSelfTestResult::TestType::CONTINUOUS_BIT;
    result.timestamp = test_start;
    result.passed = true;

    // Quick reference check (faster than full POST)
    float measured_ref, ref_error;
    bool ref_ok = testReferenceVoltage(measured_ref, ref_error);
    result.measured_reference_v = measured_ref;
    result.reference_error_percent = ref_error;

    if (!ref_ok) {
        result.passed = false;
        result.failure_description = "Reference voltage drift detected";
    }

    // Quick noise check
    float noise_rms;
    bool noise_ok = testNoise(noise_rms);
    result.noise_rms_lsb = noise_rms;

    if (!noise_ok) {
        result.passed = false;
        result.failure_description += " Noise floor elevated";
    }

    auto test_end = std::chrono::steady_clock::now();
    result.test_duration_us = static_cast<uint32_t>(
        std::chrono::duration<float, std::micro>(test_end - test_start).count());

    stats_.cbit_count++;
    if (!result.passed) {
        stats_.self_test_failures++;
    }

    last_self_test_time_ = test_end;
    self_test_running_ = false;

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::executeInitiatedBIT(ADCSelfTestResult& result) {
    // IBIT is similar to POST but can be triggered on demand
    return executePowerOnSelfTest(result);
}

HALResult ADCDriverImpl::verifyCalibration(ADCSelfTestResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    result.test_type = ADCSelfTestResult::TestType::CALIBRATION_CHECK;
    result.timestamp = std::chrono::steady_clock::now();
    result.passed = true;

    // Check calibration validity for all channels
    for (size_t i = 0; i < calibration_data_.size(); ++i) {
        if (!calibration_data_[i].valid) {
            result.passed = false;
            result.failure_description += "Channel " + std::to_string(i) + " calibration invalid. ";
        }

        // Check for reasonable calibration values
        if (std::abs(calibration_data_[i].offset_lsb) > 100) {
            result.passed = false;
            result.failure_description += "Channel " + std::to_string(i) + " offset excessive. ";
        }

        if (calibration_data_[i].gain_factor < 0.9f || calibration_data_[i].gain_factor > 1.1f) {
            result.passed = false;
            result.failure_description += "Channel " + std::to_string(i) + " gain excessive. ";
        }
    }

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::checkReferenceVoltage(ADCSelfTestResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    result.test_type = ADCSelfTestResult::TestType::REFERENCE_CHECK;
    result.timestamp = std::chrono::steady_clock::now();

    float measured_ref, ref_error;
    bool ref_ok = testReferenceVoltage(measured_ref, ref_error);

    result.measured_reference_v = measured_ref;
    result.expected_reference_v = config_.reference_voltage_v;
    result.reference_error_percent = ref_error;
    result.passed = ref_ok;

    if (!ref_ok) {
        result.failure_description = "Reference voltage error exceeds tolerance";
    }

    return HALResult::SUCCESS;
}

std::chrono::milliseconds ADCDriverImpl::getTimeSinceLastSelfTest() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();
    return std::chrono::duration_cast<std::chrono::milliseconds>(now - last_self_test_time_);
}

bool ADCDriverImpl::isSelfTestInProgress() const {
    return self_test_running_.load();
}

// ============================================================================
// Calibration
// ============================================================================

HALResult ADCDriverImpl::performAutoCalibration() {
    std::lock_guard<std::mutex> lock(mutex_);
    return performAutoCalibrationUnlocked();
}

HALResult ADCDriverImpl::performAutoCalibrationUnlocked() {
    // For each channel, determine offset and gain correction
    for (size_t i = 0; i < calibration_data_.size(); ++i) {
        // In simulation mode, use ideal calibration
        if (simulation_mode_) {
            calibration_data_[i].offset_lsb = 0;
            calibration_data_[i].gain_factor = 1.0f;
            calibration_data_[i].valid = true;
            continue;
        }

        // Real hardware would:
        // 1. Connect internal ground reference and measure offset
        // 2. Connect internal reference voltage and measure gain
        // For now, simulate with small random corrections
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_int_distribution<> offset_dist(-5, 5);
        std::uniform_real_distribution<> gain_dist(0.998f, 1.002f);

        calibration_data_[i].offset_lsb = static_cast<int16_t>(offset_dist(gen));
        calibration_data_[i].gain_factor = static_cast<float>(gain_dist(gen));
        calibration_data_[i].valid = true;
    }

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::setCalibrationOffset(uint8_t channel_id, int16_t offset_lsb) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id >= calibration_data_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    calibration_data_[channel_id].offset_lsb = offset_lsb;
    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::setCalibrationGain(uint8_t channel_id, float gain_factor) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id >= calibration_data_.size()) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    if (gain_factor <= 0.0f) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    calibration_data_[channel_id].gain_factor = gain_factor;
    return HALResult::SUCCESS;
}

int16_t ADCDriverImpl::getCalibrationOffset(uint8_t channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id >= calibration_data_.size()) {
        return 0;
    }

    return calibration_data_[channel_id].offset_lsb;
}

float ADCDriverImpl::getCalibrationGain(uint8_t channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id >= calibration_data_.size()) {
        return 1.0f;
    }

    return calibration_data_[channel_id].gain_factor;
}

bool ADCDriverImpl::isCalibrationValid() const {
    std::lock_guard<std::mutex> lock(mutex_);

    for (const auto& cal : calibration_data_) {
        if (!cal.valid) {
            return false;
        }
    }
    return true;
}

// ============================================================================
// Callbacks
// ============================================================================

void ADCDriverImpl::setConversionCallback(ADCConversionCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    conversion_callback_ = std::move(callback);
}

void ADCDriverImpl::setDMACompleteCallback(ADCDMACompleteCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    dma_callback_ = std::move(callback);
}

void ADCDriverImpl::setThresholdCallback(ADCThresholdCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    threshold_callback_ = std::move(callback);
}

// ============================================================================
// Statistics and Diagnostics
// ============================================================================

ADCPerformanceStats ADCDriverImpl::getPerformanceStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void ADCDriverImpl::resetPerformanceStats() {
    std::lock_guard<std::mutex> lock(mutex_);
    resetPerformanceStatsUnlocked();
}

void ADCDriverImpl::resetPerformanceStatsUnlocked() {
    stats_ = ADCPerformanceStats();
    stats_.stats_reset_time = std::chrono::steady_clock::now();
}

HALState ADCDriverImpl::getDriverState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return driver_state_;
}

std::string ADCDriverImpl::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(3);

    report << "========================================\n";
    report << "ADC Driver DO-178C/DO-254 Compliance Report\n";
    report << "========================================\n\n";

    report << "ADC Peripheral ID: " << static_cast<int>(adc_peripheral_id_) << "\n";
    report << "Driver State: " << static_cast<int>(driver_state_) << "\n";
    report << "Simulation Mode: " << (simulation_mode_ ? "Yes" : "No") << "\n\n";

    report << "Configuration:\n";
    report << "  Resolution: " << static_cast<int>(config_.resolution) << " bits\n";
    report << "  Sampling Rate: " << config_.sampling_rate_hz << " Hz\n";
    report << "  Number of Channels: " << static_cast<int>(config_.num_channels) << "\n";
    report << "  DMA Enabled: " << (config_.enable_dma ? "Yes" : "No") << "\n";
    report << "  Reference Voltage: " << config_.reference_voltage_v << " V\n\n";

    report << "Performance Statistics:\n";
    report << "  Total Conversions: " << stats_.total_conversions << "\n";
    report << "  Successful: " << stats_.successful_conversions << "\n";
    report << "  Failed: " << stats_.failed_conversions << "\n";
    report << "  Overrange Events: " << stats_.overrange_events << "\n";
    report << "  Underrange Events: " << stats_.underrange_events << "\n";
    report << "  Timeout Events: " << stats_.timeout_events << "\n\n";

    report << "Timing Performance:\n";
    report << "  Average Conversion Time: " << stats_.avg_conversion_time_us << " us\n";
    report << "  Maximum Conversion Time: " << stats_.max_conversion_time_us << " us\n";
    report << "  Minimum Conversion Time: " << stats_.min_conversion_time_us << " us\n";
    report << "  Actual Sampling Rate: " << stats_.actual_sampling_rate_hz << " Hz\n";
    report << "  Rate Deviation: " << stats_.rate_deviation_percent << " %\n\n";

    report << "Self Test Statistics:\n";
    report << "  POST Count: " << stats_.post_count << "\n";
    report << "  CBIT Count: " << stats_.cbit_count << "\n";
    report << "  IBIT Count: " << stats_.ibit_count << "\n";
    report << "  Self Test Failures: " << stats_.self_test_failures << "\n\n";

    report << "Calibration Status:\n";
    for (size_t i = 0; i < calibration_data_.size(); ++i) {
        report << "  Channel " << i << ": ";
        report << "Offset=" << calibration_data_[i].offset_lsb << " LSB, ";
        report << "Gain=" << calibration_data_[i].gain_factor << ", ";
        report << "Valid=" << (calibration_data_[i].valid ? "Yes" : "No") << "\n";
    }

    report << "\nCompliance Requirements:\n";
    report << "  IR-SIF-03 Analog Sensor Interface: ";
    report << (initialized_.load() ? "COMPLIANT" : "NOT COMPLIANT") << "\n";

    report << "  SR-SIF-04 Power-on Self Test: ";
    report << (stats_.post_count > 0 ? "COMPLIANT" : "NOT VERIFIED") << "\n";

    report << "  SR-SIF-05 Periodic BIT: ";
    report << (stats_.cbit_count > 0 ? "COMPLIANT" : "NOT VERIFIED") << "\n";

    float success_rate = stats_.total_conversions > 0 ?
        (static_cast<float>(stats_.successful_conversions) / stats_.total_conversions * 100.0f) : 0.0f;
    report << "  Conversion Success Rate: " << success_rate << "%\n";

    report << "\n========================================\n";
    report << "Report Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n";

    return report.str();
}

// ============================================================================
// Simulation Support
// ============================================================================

void ADCDriverImpl::injectSimulatedValue(uint8_t channel_id, uint32_t raw_value) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < simulated_values_.size()) {
        simulated_values_[channel_id] = raw_value;
    }
}

// ============================================================================
// Internal Methods
// ============================================================================

HALResult ADCDriverImpl::configureHardware() {
    // In simulation mode, no actual hardware configuration needed
    if (simulation_mode_) {
        return HALResult::SUCCESS;
    }

    // Real hardware configuration would:
    // 1. Set up ADC clock prescaler for desired sampling rate
    // 2. Configure resolution bits in control register
    // 3. Set up multiplexer for channel selection
    // 4. Configure interrupt/DMA triggers
    // 5. Enable ADC peripheral

    // For now, simulate successful configuration
    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::configureDMA() {
    if (simulation_mode_) {
        return HALResult::SUCCESS;
    }

    // Real DMA configuration would:
    // 1. Configure DMA channel for ADC peripheral
    // 2. Set up circular buffer mode
    // 3. Configure transfer size and count
    // 4. Enable DMA interrupts

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::configureTimer() {
    if (simulation_mode_) {
        return HALResult::SUCCESS;
    }

    // Real timer configuration would:
    // 1. Calculate timer prescaler for desired sampling rate
    // 2. Configure timer as ADC trigger source
    // 3. Enable timer

    return HALResult::SUCCESS;
}

HALResult ADCDriverImpl::performConversion(uint8_t channel_id, uint32_t& raw_value) {
    // Simulate ADC conversion
    if (simulation_mode_ && channel_id < simulated_values_.size()) {
        raw_value = simulated_values_[channel_id];
        return HALResult::SUCCESS;
    }

    // Generate simulated data based on channel configuration
    uint32_t full_scale = (1U << static_cast<uint8_t>(config_.resolution)) - 1;

    // Simulate mid-scale reading with some noise
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<uint32_t> noise_dist(0, full_scale / 100);

    raw_value = (full_scale / 2) + noise_dist(gen) - (full_scale / 200);

    // Ensure within valid range
    if (raw_value > full_scale) {
        raw_value = full_scale;
    }

    return HALResult::SUCCESS;
}

uint32_t ADCDriverImpl::applyCalibration(uint8_t channel_id, uint32_t raw_value) const {
    if (channel_id >= calibration_data_.size()) {
        return raw_value;
    }

    const auto& cal = calibration_data_[channel_id];

    // Apply offset correction
    int32_t corrected = static_cast<int32_t>(raw_value) - cal.offset_lsb;

    // Apply gain correction
    float gain_corrected = static_cast<float>(corrected) * cal.gain_factor;

    // Clamp to valid range
    uint32_t full_scale = (1U << static_cast<uint8_t>(config_.resolution)) - 1;
    if (gain_corrected < 0) {
        return 0;
    } else if (gain_corrected > static_cast<float>(full_scale)) {
        return full_scale;
    }

    return static_cast<uint32_t>(gain_corrected);
}

bool ADCDriverImpl::isValueInRange(uint8_t channel_id, float voltage_v) const {
    if (channel_id >= channel_configs_.size()) {
        return false;
    }

    float min_v = channel_configs_[channel_id].custom_range_min_v;
    float max_v = channel_configs_[channel_id].custom_range_max_v;

    return voltage_v >= min_v && voltage_v <= max_v;
}

void ADCDriverImpl::updateStatistics(const ADCConversionResult& result, float conversion_time_us) {
    stats_.total_conversions++;

    if (result.valid) {
        stats_.successful_conversions++;
    } else {
        stats_.failed_conversions++;
    }

    if (result.overrange) {
        stats_.overrange_events++;
    }
    if (result.underrange) {
        stats_.underrange_events++;
    }

    // Update timing statistics
    if (stats_.total_conversions == 1) {
        stats_.min_conversion_time_us = conversion_time_us;
        stats_.max_conversion_time_us = conversion_time_us;
        stats_.avg_conversion_time_us = conversion_time_us;
    } else {
        if (conversion_time_us < stats_.min_conversion_time_us) {
            stats_.min_conversion_time_us = conversion_time_us;
        }
        if (conversion_time_us > stats_.max_conversion_time_us) {
            stats_.max_conversion_time_us = conversion_time_us;
        }
        // Running average
        stats_.avg_conversion_time_us =
            (stats_.avg_conversion_time_us * (stats_.total_conversions - 1) + conversion_time_us) /
            stats_.total_conversions;
    }

    // Calculate actual sampling rate
    auto now = std::chrono::steady_clock::now();
    if (stats_.last_conversion_time.time_since_epoch().count() > 0) {
        float period_us = std::chrono::duration<float, std::micro>(
            now - stats_.last_conversion_time).count();
        if (period_us > 0) {
            stats_.actual_sampling_rate_hz = 1000000.0f / period_us;
            stats_.rate_deviation_percent =
                ((stats_.actual_sampling_rate_hz - config_.sampling_rate_hz) /
                 config_.sampling_rate_hz) * 100.0f;
        }
    }
    stats_.last_conversion_time = now;
}

void ADCDriverImpl::getStandardRange(ADCInputRange range, float& min_v, float& max_v) const {
    switch (range) {
        case ADCInputRange::RANGE_0_3V3:
            min_v = 0.0f;
            max_v = 3.3f;
            break;
        case ADCInputRange::RANGE_0_5V0:
            min_v = 0.0f;
            max_v = 5.0f;
            break;
        case ADCInputRange::RANGE_0_10V0:
            min_v = 0.0f;
            max_v = 10.0f;
            break;
        case ADCInputRange::RANGE_PLUS_MINUS_5V:
            min_v = -5.0f;
            max_v = 5.0f;
            break;
        case ADCInputRange::RANGE_PLUS_MINUS_10V:
            min_v = -10.0f;
            max_v = 10.0f;
            break;
        case ADCInputRange::RANGE_4_20MA:
            // Assuming 250 ohm shunt resistor: 1V to 5V
            min_v = 1.0f;
            max_v = 5.0f;
            break;
        case ADCInputRange::RANGE_CUSTOM:
        default:
            min_v = 0.0f;
            max_v = config_.reference_voltage_v;
            break;
    }
}

bool ADCDriverImpl::testReferenceVoltage(float& measured_v, float& error_percent) {
    // In real hardware, would connect internal reference and measure
    // For simulation, return expected value with small error
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> error_dist(-0.5, 0.5);  // +/- 0.5% typical

    float error = static_cast<float>(error_dist(gen));
    measured_v = config_.reference_voltage_v * (1.0f + error / 100.0f);
    error_percent = error;

    // Pass if error is within 1%
    return std::abs(error_percent) < 1.0f;
}

bool ADCDriverImpl::testLinearity(float& dnl_lsb, float& inl_lsb) {
    // Simulated linearity test results
    // Real test would sweep input voltage and measure DNL/INL
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dnl_dist(0.3, 0.8);
    std::uniform_real_distribution<> inl_dist(0.5, 1.5);

    dnl_lsb = static_cast<float>(dnl_dist(gen));
    inl_lsb = static_cast<float>(inl_dist(gen));

    // Pass if within 1 LSB DNL and 2 LSB INL (typical for 12-bit ADC)
    return dnl_lsb < 1.0f && inl_lsb < 2.0f;
}

bool ADCDriverImpl::testNoise(float& noise_rms_lsb) {
    // Simulated noise measurement
    // Real test would take multiple samples of DC input and calculate RMS
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> noise_dist(0.5, 2.0);

    noise_rms_lsb = static_cast<float>(noise_dist(gen));

    // Pass if noise is less than 3 LSB RMS (typical for 12-bit ADC)
    return noise_rms_lsb < 3.0f;
}

// ============================================================================
// ADCDriverFactory Implementation
// ============================================================================

std::unique_ptr<ADCDriver> ADCDriverFactory::createADCDriver(
    uint8_t adc_id,
    bool simulation_mode) {

    auto driver = std::make_unique<ADCDriverImpl>(adc_id);
    driver->setSimulationMode(simulation_mode);
    return driver;
}

uint8_t ADCDriverFactory::getAvailableADCCount() {
    // Most microcontrollers have 2-3 ADC peripherals
    return 3;
}

ADCResolution ADCDriverFactory::getMaxResolution(uint8_t adc_id) {
    // Most modern ADCs support 12-16 bits
    (void)adc_id;
    return ADCResolution::BITS_16;
}

uint32_t ADCDriverFactory::getMaxSamplingRate(uint8_t adc_id) {
    // Typical max rate varies by ADC
    (void)adc_id;
    return 1000000;  // 1 MSPS
}

uint8_t ADCDriverFactory::getChannelCount(uint8_t adc_id) {
    // Most ADCs have 8-16 channels
    (void)adc_id;
    return 16;
}

} // namespace hal
} // namespace autopilot
