#pragma once

#include "hal_types.h"
#include "board_support_package.h"
#include <cstdint>
#include <chrono>
#include <vector>
#include <array>
#include <functional>
#include <memory>
#include <mutex>
#include <atomic>

namespace autopilot {
namespace hal {

/**
 * @brief ADC Resolution configuration options
 *
 * Per IR-SIF-03 analog sensor interface requirements and DO-254 hardware compliance.
 * Higher resolution provides finer measurement granularity at cost of conversion time.
 */
enum class ADCResolution : uint8_t {
    BITS_8 = 8,      // 256 levels, fastest conversion
    BITS_10 = 10,    // 1024 levels
    BITS_12 = 12,    // 4096 levels, typical for aerospace
    BITS_14 = 14,    // 16384 levels
    BITS_16 = 16     // 65536 levels, highest precision
};

/**
 * @brief ADC Input voltage range selection
 *
 * Defines the input voltage range for analog to digital conversion.
 * Selection affects measurement precision and signal conditioning requirements.
 */
enum class ADCInputRange : uint8_t {
    RANGE_0_3V3 = 0,     // 0 to 3.3V (CMOS logic levels)
    RANGE_0_5V0 = 1,     // 0 to 5.0V (TTL/industrial)
    RANGE_0_10V0 = 2,    // 0 to 10.0V (industrial standard)
    RANGE_PLUS_MINUS_5V = 3,   // Bipolar input for differential sensors
    RANGE_PLUS_MINUS_10V = 4,  // Bipolar industrial range
    RANGE_4_20MA = 5,    // 4 to 20mA current loop (with shunt)
    RANGE_CUSTOM = 6     // User defined range
};

/**
 * @brief ADC Sampling mode configuration
 *
 * Determines how the ADC performs conversions across multiple channels.
 */
enum class ADCSamplingMode : uint8_t {
    SINGLE_SHOT = 0,     // Single conversion on trigger
    CONTINUOUS = 1,      // Free running continuous conversion
    SCAN_SEQUENCE = 2,   // Sequential scan of configured channels
    TRIGGERED = 3,       // Hardware/software triggered conversion
    DMA_CIRCULAR = 4     // DMA circular buffer mode for high throughput
};

/**
 * @brief ADC Trigger source for conversion timing
 */
enum class ADCTriggerSource : uint8_t {
    SOFTWARE = 0,        // Software initiated conversion
    TIMER_1 = 1,         // Hardware timer 1 trigger
    TIMER_2 = 2,         // Hardware timer 2 trigger
    TIMER_3 = 3,         // Hardware timer 3 trigger
    EXTERNAL_PIN = 4,    // External trigger input pin
    PWM_SYNC = 5         // PWM synchronization trigger
};

/**
 * @brief ADC Channel configuration for multiplexing
 */
struct ADCChannelConfig {
    uint8_t channel_id;                    // Physical ADC channel number (0 to max_channels)
    ADCInputRange input_range;             // Voltage range for this channel
    bool differential_mode;                // true for differential, false for single ended
    uint8_t differential_pair_channel;     // Paired channel for differential mode
    bool enabled;                          // Channel enabled for scanning
    float custom_range_min_v;              // Custom range minimum voltage
    float custom_range_max_v;              // Custom range maximum voltage
    uint16_t oversampling_ratio;           // Number of samples to average (1=disabled)
    std::string channel_name;              // Descriptive name for logging

    ADCChannelConfig()
        : channel_id(0)
        , input_range(ADCInputRange::RANGE_0_5V0)
        , differential_mode(false)
        , differential_pair_channel(0)
        , enabled(false)
        , custom_range_min_v(0.0f)
        , custom_range_max_v(5.0f)
        , oversampling_ratio(1)
        , channel_name("") {}
};

/**
 * @brief ADC Driver configuration structure
 *
 * Complete configuration for ADC hardware initialization per IR-SIF-03.
 */
struct ADCDriverConfig {
    // Resolution and precision settings
    ADCResolution resolution;
    uint32_t sampling_rate_hz;             // Target sampling rate per channel
    ADCSamplingMode sampling_mode;
    ADCTriggerSource trigger_source;

    // Channel configuration
    uint8_t num_channels;                  // Number of channels to configure
    std::vector<ADCChannelConfig> channels;

    // Timing requirements per PR-SIF-01 (40Hz minimum sensor rate)
    uint32_t conversion_timeout_us;        // Maximum conversion wait time
    uint32_t inter_channel_delay_us;       // Delay between channel conversions

    // DMA configuration for high speed acquisition
    bool enable_dma;
    DMAChannel dma_channel;
    uint16_t dma_buffer_size;              // Number of samples in DMA buffer

    // Calibration and self test
    bool enable_auto_calibration;          // Auto calibration at startup
    bool enable_continuous_bit;            // Continuous built in test
    uint32_t self_test_interval_ms;        // Interval for periodic self tests

    // Reference voltage configuration
    float reference_voltage_v;             // ADC reference voltage
    bool use_internal_reference;           // Use internal voltage reference

    // Interrupt configuration
    InterruptPriority interrupt_priority;
    bool enable_threshold_interrupt;       // Interrupt on threshold crossing
    float threshold_low_v;                 // Low threshold voltage
    float threshold_high_v;                // High threshold voltage

    ADCDriverConfig()
        : resolution(ADCResolution::BITS_12)
        , sampling_rate_hz(1000)
        , sampling_mode(ADCSamplingMode::CONTINUOUS)
        , trigger_source(ADCTriggerSource::TIMER_1)
        , num_channels(1)
        , conversion_timeout_us(100)
        , inter_channel_delay_us(10)
        , enable_dma(true)
        , dma_channel(DMAChannel::CHANNEL_0)
        , dma_buffer_size(64)
        , enable_auto_calibration(true)
        , enable_continuous_bit(true)
        , self_test_interval_ms(1000)
        , reference_voltage_v(3.3f)
        , use_internal_reference(true)
        , interrupt_priority(InterruptPriority::HIGH)
        , enable_threshold_interrupt(false)
        , threshold_low_v(0.0f)
        , threshold_high_v(3.3f) {}
};

/**
 * @brief ADC Conversion result for a single sample
 */
struct ADCConversionResult {
    uint8_t channel_id;                    // Channel that was sampled
    uint32_t raw_value;                    // Raw ADC count
    float voltage_v;                       // Converted voltage value
    float scaled_value;                    // User scaled engineering value
    std::chrono::steady_clock::time_point timestamp;  // Sample timestamp
    bool valid;                            // Conversion validity flag
    bool overrange;                        // Input exceeded range
    bool underrange;                       // Input below range
    uint16_t sample_count;                 // Number of samples averaged
};

/**
 * @brief ADC Self test result structure
 *
 * Per SR-SIF-04 and SR-SIF-05 built in test requirements.
 */
struct ADCSelfTestResult {
    enum class TestType {
        POWER_ON_SELF_TEST,    // POST at power up
        CONTINUOUS_BIT,        // CBIT during operation
        INITIATED_BIT,         // IBIT on demand
        CALIBRATION_CHECK,     // Calibration verification
        REFERENCE_CHECK,       // Reference voltage check
        LINEARITY_CHECK,       // ADC linearity verification
        NOISE_CHECK           // Noise floor measurement
    };

    TestType test_type;
    bool passed;
    std::chrono::steady_clock::time_point timestamp;

    // Detailed test results
    float measured_reference_v;            // Measured reference voltage
    float expected_reference_v;            // Expected reference voltage
    float reference_error_percent;         // Reference error percentage

    float measured_offset_lsb;             // Offset error in LSB
    float measured_gain_error_percent;     // Gain error percentage
    float measured_dnl_lsb;                // Differential nonlinearity
    float measured_inl_lsb;                // Integral nonlinearity
    float noise_rms_lsb;                   // RMS noise in LSB

    uint32_t test_duration_us;             // Time to complete test
    std::string failure_description;       // Description if failed

    // Per channel results for multi channel tests
    std::vector<bool> channel_passed;
    std::vector<std::string> channel_failures;
};

/**
 * @brief ADC Performance statistics for certification compliance
 */
struct ADCPerformanceStats {
    uint64_t total_conversions;            // Total conversions performed
    uint64_t successful_conversions;       // Successful conversions
    uint64_t failed_conversions;           // Failed or invalid conversions
    uint64_t overrange_events;             // Overrange detections
    uint64_t underrange_events;            // Underrange detections
    uint64_t timeout_events;               // Conversion timeout events

    float avg_conversion_time_us;          // Average conversion time
    float max_conversion_time_us;          // Maximum conversion time
    float min_conversion_time_us;          // Minimum conversion time

    float actual_sampling_rate_hz;         // Measured actual sampling rate
    float rate_deviation_percent;          // Deviation from target rate

    std::chrono::steady_clock::time_point last_conversion_time;
    std::chrono::steady_clock::time_point stats_reset_time;

    // Self test statistics
    uint32_t post_count;                   // Number of POST executed
    uint32_t cbit_count;                   // Number of CBIT executed
    uint32_t ibit_count;                   // Number of IBIT executed
    uint32_t self_test_failures;           // Total self test failures

    ADCPerformanceStats()
        : total_conversions(0)
        , successful_conversions(0)
        , failed_conversions(0)
        , overrange_events(0)
        , underrange_events(0)
        , timeout_events(0)
        , avg_conversion_time_us(0.0f)
        , max_conversion_time_us(0.0f)
        , min_conversion_time_us(std::numeric_limits<float>::max())
        , actual_sampling_rate_hz(0.0f)
        , rate_deviation_percent(0.0f)
        , post_count(0)
        , cbit_count(0)
        , ibit_count(0)
        , self_test_failures(0) {
        stats_reset_time = std::chrono::steady_clock::now();
    }
};

/**
 * @brief Callback type for ADC conversion completion
 */
using ADCConversionCallback = std::function<void(const ADCConversionResult&)>;

/**
 * @brief Callback type for DMA buffer completion
 */
using ADCDMACompleteCallback = std::function<void(const std::vector<ADCConversionResult>&)>;

/**
 * @brief Callback type for threshold crossing notification
 */
using ADCThresholdCallback = std::function<void(uint8_t channel_id, float voltage_v, bool high_threshold)>;

/**
 * @brief ADC Driver interface for analog sensor acquisition
 *
 * Provides hardware abstraction for ADC peripherals bridging raw analog inputs
 * to digital values for sensor processing. Implements IR-SIF-03 requirements
 * for analog sensor interfaces with DO-254 hardware compliance.
 *
 * Features:
 * - Configurable resolution (8 to 16 bits)
 * - Programmable sampling rates up to hardware limits
 * - Multi channel multiplexing with per channel configuration
 * - DMA support for high throughput acquisition
 * - Built in self test (POST, CBIT, IBIT) per SR-SIF-04/05
 * - Calibration management for accuracy compliance
 *
 * DAL: B (hazardous failure condition for sensor interfaces)
 */
class ADCDriver {
public:
    virtual ~ADCDriver() = default;

    // ========== Initialization and Configuration ==========

    /**
     * @brief Initialize the ADC driver with specified configuration
     * @param config ADC configuration parameters
     * @return HALResult::SUCCESS on successful initialization
     */
    virtual HALResult initialize(const ADCDriverConfig& config) = 0;

    /**
     * @brief Shutdown the ADC driver and release resources
     * @return HALResult::SUCCESS on successful shutdown
     */
    virtual HALResult shutdown() = 0;

    /**
     * @brief Reset the ADC driver to initial state
     * @return HALResult::SUCCESS on successful reset
     */
    virtual HALResult reset() = 0;

    /**
     * @brief Check if driver is initialized and ready
     * @return true if initialized and operational
     */
    virtual bool isInitialized() const = 0;

    // ========== Resolution Configuration ==========

    /**
     * @brief Set the ADC resolution
     * @param resolution Desired resolution in bits
     * @return HALResult::SUCCESS if resolution is supported and set
     */
    virtual HALResult setResolution(ADCResolution resolution) = 0;

    /**
     * @brief Get the current ADC resolution
     * @return Current resolution setting
     */
    virtual ADCResolution getResolution() const = 0;

    /**
     * @brief Get maximum supported resolution
     * @return Maximum resolution in bits
     */
    virtual ADCResolution getMaxResolution() const = 0;

    /**
     * @brief Get full scale count for current resolution
     * @return Maximum ADC count value
     */
    virtual uint32_t getFullScaleCount() const = 0;

    // ========== Sampling Rate Control ==========

    /**
     * @brief Set the sampling rate for continuous acquisition
     * @param rate_hz Target sampling rate in Hz
     * @return HALResult::SUCCESS if rate is achievable
     */
    virtual HALResult setSamplingRate(uint32_t rate_hz) = 0;

    /**
     * @brief Get the current configured sampling rate
     * @return Configured sampling rate in Hz
     */
    virtual uint32_t getSamplingRate() const = 0;

    /**
     * @brief Get the actual measured sampling rate
     * @return Measured sampling rate in Hz
     */
    virtual float getActualSamplingRate() const = 0;

    /**
     * @brief Get the maximum supported sampling rate
     * @return Maximum achievable sampling rate in Hz
     */
    virtual uint32_t getMaxSamplingRate() const = 0;

    /**
     * @brief Set the sampling mode (continuous, single, triggered)
     * @param mode Desired sampling mode
     * @return HALResult::SUCCESS if mode is supported
     */
    virtual HALResult setSamplingMode(ADCSamplingMode mode) = 0;

    /**
     * @brief Get the current sampling mode
     * @return Current sampling mode
     */
    virtual ADCSamplingMode getSamplingMode() const = 0;

    // ========== Input Range Selection ==========

    /**
     * @brief Set the input range for a specific channel
     * @param channel_id Channel to configure
     * @param range Input voltage range
     * @return HALResult::SUCCESS if range is set
     */
    virtual HALResult setInputRange(uint8_t channel_id, ADCInputRange range) = 0;

    /**
     * @brief Set custom input range for a channel
     * @param channel_id Channel to configure
     * @param min_v Minimum input voltage
     * @param max_v Maximum input voltage
     * @return HALResult::SUCCESS if range is valid and set
     */
    virtual HALResult setCustomInputRange(uint8_t channel_id, float min_v, float max_v) = 0;

    /**
     * @brief Get the input range for a channel
     * @param channel_id Channel to query
     * @return Current input range setting
     */
    virtual ADCInputRange getInputRange(uint8_t channel_id) const = 0;

    /**
     * @brief Get the voltage range limits for a channel
     * @param channel_id Channel to query
     * @param min_v Output minimum voltage
     * @param max_v Output maximum voltage
     * @return HALResult::SUCCESS if channel is valid
     */
    virtual HALResult getVoltageRange(uint8_t channel_id, float& min_v, float& max_v) const = 0;

    // ========== Multiplexing Control ==========

    /**
     * @brief Configure a specific ADC channel
     * @param config Channel configuration
     * @return HALResult::SUCCESS if configuration is valid
     */
    virtual HALResult configureChannel(const ADCChannelConfig& config) = 0;

    /**
     * @brief Enable a channel for scanning
     * @param channel_id Channel to enable
     * @param enable true to enable, false to disable
     * @return HALResult::SUCCESS if channel is valid
     */
    virtual HALResult enableChannel(uint8_t channel_id, bool enable) = 0;

    /**
     * @brief Get the number of available channels
     * @return Total number of ADC channels
     */
    virtual uint8_t getNumChannels() const = 0;

    /**
     * @brief Get number of enabled channels
     * @return Count of currently enabled channels
     */
    virtual uint8_t getEnabledChannelCount() const = 0;

    /**
     * @brief Set the channel scan sequence
     * @param sequence Vector of channel IDs in scan order
     * @return HALResult::SUCCESS if sequence is valid
     */
    virtual HALResult setChannelScanSequence(const std::vector<uint8_t>& sequence) = 0;

    /**
     * @brief Get the current channel scan sequence
     * @return Vector of channel IDs in scan order
     */
    virtual std::vector<uint8_t> getChannelScanSequence() const = 0;

    // ========== Data Acquisition ==========

    /**
     * @brief Start continuous data acquisition
     * @return HALResult::SUCCESS if acquisition started
     */
    virtual HALResult startAcquisition() = 0;

    /**
     * @brief Stop data acquisition
     * @return HALResult::SUCCESS if acquisition stopped
     */
    virtual HALResult stopAcquisition() = 0;

    /**
     * @brief Check if acquisition is running
     * @return true if actively acquiring
     */
    virtual bool isAcquisitionRunning() const = 0;

    /**
     * @brief Perform a single conversion on specified channel
     * @param channel_id Channel to convert
     * @param result Output conversion result
     * @return HALResult::SUCCESS if conversion completed
     */
    virtual HALResult readChannel(uint8_t channel_id, ADCConversionResult& result) = 0;

    /**
     * @brief Read all enabled channels
     * @param results Output vector of conversion results
     * @return HALResult::SUCCESS if all channels read
     */
    virtual HALResult readAllChannels(std::vector<ADCConversionResult>& results) = 0;

    /**
     * @brief Read raw ADC value from channel
     * @param channel_id Channel to read
     * @param raw_value Output raw ADC count
     * @return HALResult::SUCCESS if read successful
     */
    virtual HALResult readRawValue(uint8_t channel_id, uint32_t& raw_value) = 0;

    /**
     * @brief Convert raw ADC count to voltage
     * @param channel_id Channel for calibration lookup
     * @param raw_value Raw ADC count
     * @return Converted voltage value
     */
    virtual float convertToVoltage(uint8_t channel_id, uint32_t raw_value) const = 0;

    // ========== Self Test Capabilities ==========

    /**
     * @brief Execute power on self test
     *
     * Per SR-SIF-04 requirement for built in self tests at power up.
     * Tests include reference voltage check, linearity, offset, and noise.
     *
     * @param result Output self test result
     * @return HALResult::SUCCESS if POST completed (check result.passed for status)
     */
    virtual HALResult executePowerOnSelfTest(ADCSelfTestResult& result) = 0;

    /**
     * @brief Execute continuous built in test
     *
     * Per SR-SIF-05 requirement for periodic built in tests including
     * reasonableness checks during operation.
     *
     * @param result Output self test result
     * @return HALResult::SUCCESS if CBIT completed
     */
    virtual HALResult executeContinuousBIT(ADCSelfTestResult& result) = 0;

    /**
     * @brief Execute initiated built in test on demand
     * @param result Output self test result
     * @return HALResult::SUCCESS if IBIT completed
     */
    virtual HALResult executeInitiatedBIT(ADCSelfTestResult& result) = 0;

    /**
     * @brief Verify calibration accuracy
     * @param result Output test result with calibration measurements
     * @return HALResult::SUCCESS if check completed
     */
    virtual HALResult verifyCalibration(ADCSelfTestResult& result) = 0;

    /**
     * @brief Check reference voltage accuracy
     * @param result Output test result
     * @return HALResult::SUCCESS if check completed
     */
    virtual HALResult checkReferenceVoltage(ADCSelfTestResult& result) = 0;

    /**
     * @brief Get time since last successful self test
     * @return Duration since last test
     */
    virtual std::chrono::milliseconds getTimeSinceLastSelfTest() const = 0;

    /**
     * @brief Check if self test is currently in progress
     * @return true if test is running
     */
    virtual bool isSelfTestInProgress() const = 0;

    // ========== Calibration ==========

    /**
     * @brief Perform automatic calibration
     * @return HALResult::SUCCESS if calibration completed
     */
    virtual HALResult performAutoCalibration() = 0;

    /**
     * @brief Set calibration offset for a channel
     * @param channel_id Channel to calibrate
     * @param offset_lsb Offset in LSB counts
     * @return HALResult::SUCCESS if set
     */
    virtual HALResult setCalibrationOffset(uint8_t channel_id, int16_t offset_lsb) = 0;

    /**
     * @brief Set calibration gain for a channel
     * @param channel_id Channel to calibrate
     * @param gain_factor Gain correction factor (1.0 = no correction)
     * @return HALResult::SUCCESS if set
     */
    virtual HALResult setCalibrationGain(uint8_t channel_id, float gain_factor) = 0;

    /**
     * @brief Get calibration offset for a channel
     * @param channel_id Channel to query
     * @return Offset in LSB counts
     */
    virtual int16_t getCalibrationOffset(uint8_t channel_id) const = 0;

    /**
     * @brief Get calibration gain for a channel
     * @param channel_id Channel to query
     * @return Gain correction factor
     */
    virtual float getCalibrationGain(uint8_t channel_id) const = 0;

    /**
     * @brief Check if calibration is valid
     * @return true if calibration is within limits
     */
    virtual bool isCalibrationValid() const = 0;

    // ========== Callbacks ==========

    /**
     * @brief Register callback for conversion completion
     * @param callback Function to call on each conversion
     */
    virtual void setConversionCallback(ADCConversionCallback callback) = 0;

    /**
     * @brief Register callback for DMA buffer completion
     * @param callback Function to call when DMA buffer is ready
     */
    virtual void setDMACompleteCallback(ADCDMACompleteCallback callback) = 0;

    /**
     * @brief Register callback for threshold crossing
     * @param callback Function to call on threshold event
     */
    virtual void setThresholdCallback(ADCThresholdCallback callback) = 0;

    // ========== Statistics and Diagnostics ==========

    /**
     * @brief Get performance statistics
     * @return Current performance statistics
     */
    virtual ADCPerformanceStats getPerformanceStats() const = 0;

    /**
     * @brief Reset performance statistics
     */
    virtual void resetPerformanceStats() = 0;

    /**
     * @brief Get detailed driver status
     * @return Current driver state
     */
    virtual HALState getDriverState() const = 0;

    /**
     * @brief Generate certification compliance report
     * @return Report text for DO-178C/DO-254 compliance evidence
     */
    virtual std::string generateComplianceReport() const = 0;
};

/**
 * @brief Concrete implementation of ADC Driver
 *
 * Platform adaptable implementation supporting simulation and real hardware.
 * Implements all ADC driver interface requirements per IR-SIF-03.
 */
class ADCDriverImpl : public ADCDriver {
public:
    /**
     * @brief Construct ADC driver for specified hardware peripheral
     * @param adc_peripheral_id Hardware ADC peripheral identifier (0, 1, 2, etc.)
     */
    explicit ADCDriverImpl(uint8_t adc_peripheral_id = 0);

    ~ADCDriverImpl() override;

    // Prevent copying
    ADCDriverImpl(const ADCDriverImpl&) = delete;
    ADCDriverImpl& operator=(const ADCDriverImpl&) = delete;

    // Allow moving
    ADCDriverImpl(ADCDriverImpl&&) noexcept;
    ADCDriverImpl& operator=(ADCDriverImpl&&) noexcept;

    // ========== ADCDriver Interface Implementation ==========

    HALResult initialize(const ADCDriverConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;
    bool isInitialized() const override;

    HALResult setResolution(ADCResolution resolution) override;
    ADCResolution getResolution() const override;
    ADCResolution getMaxResolution() const override;
    uint32_t getFullScaleCount() const override;

    HALResult setSamplingRate(uint32_t rate_hz) override;
    uint32_t getSamplingRate() const override;
    float getActualSamplingRate() const override;
    uint32_t getMaxSamplingRate() const override;
    HALResult setSamplingMode(ADCSamplingMode mode) override;
    ADCSamplingMode getSamplingMode() const override;

    HALResult setInputRange(uint8_t channel_id, ADCInputRange range) override;
    HALResult setCustomInputRange(uint8_t channel_id, float min_v, float max_v) override;
    ADCInputRange getInputRange(uint8_t channel_id) const override;
    HALResult getVoltageRange(uint8_t channel_id, float& min_v, float& max_v) const override;

    HALResult configureChannel(const ADCChannelConfig& config) override;
    HALResult enableChannel(uint8_t channel_id, bool enable) override;
    uint8_t getNumChannels() const override;
    uint8_t getEnabledChannelCount() const override;
    HALResult setChannelScanSequence(const std::vector<uint8_t>& sequence) override;
    std::vector<uint8_t> getChannelScanSequence() const override;

    HALResult startAcquisition() override;
    HALResult stopAcquisition() override;
    bool isAcquisitionRunning() const override;
    HALResult readChannel(uint8_t channel_id, ADCConversionResult& result) override;
    HALResult readAllChannels(std::vector<ADCConversionResult>& results) override;
    HALResult readRawValue(uint8_t channel_id, uint32_t& raw_value) override;
    float convertToVoltage(uint8_t channel_id, uint32_t raw_value) const override;

    HALResult executePowerOnSelfTest(ADCSelfTestResult& result) override;
    HALResult executeContinuousBIT(ADCSelfTestResult& result) override;
    HALResult executeInitiatedBIT(ADCSelfTestResult& result) override;
    HALResult verifyCalibration(ADCSelfTestResult& result) override;
    HALResult checkReferenceVoltage(ADCSelfTestResult& result) override;
    std::chrono::milliseconds getTimeSinceLastSelfTest() const override;
    bool isSelfTestInProgress() const override;

    HALResult performAutoCalibration() override;
    HALResult setCalibrationOffset(uint8_t channel_id, int16_t offset_lsb) override;
    HALResult setCalibrationGain(uint8_t channel_id, float gain_factor) override;
    int16_t getCalibrationOffset(uint8_t channel_id) const override;
    float getCalibrationGain(uint8_t channel_id) const override;
    bool isCalibrationValid() const override;

    void setConversionCallback(ADCConversionCallback callback) override;
    void setDMACompleteCallback(ADCDMACompleteCallback callback) override;
    void setThresholdCallback(ADCThresholdCallback callback) override;

    ADCPerformanceStats getPerformanceStats() const override;
    void resetPerformanceStats() override;
    HALState getDriverState() const override;
    std::string generateComplianceReport() const override;

    // ========== Additional Implementation Methods ==========

    /**
     * @brief Get the hardware peripheral ID
     * @return ADC peripheral identifier
     */
    uint8_t getPeripheralId() const { return adc_peripheral_id_; }

    /**
     * @brief Set simulation mode for testing
     * @param simulate true to enable simulation mode
     */
    void setSimulationMode(bool simulate) { simulation_mode_ = simulate; }

    /**
     * @brief Check if in simulation mode
     * @return true if simulating
     */
    bool isSimulationMode() const { return simulation_mode_; }

    /**
     * @brief Inject simulated ADC values for testing
     * @param channel_id Channel to inject
     * @param raw_value Raw ADC value to inject
     */
    void injectSimulatedValue(uint8_t channel_id, uint32_t raw_value);

private:
    // Hardware peripheral identifier
    uint8_t adc_peripheral_id_;

    // Configuration
    ADCDriverConfig config_;
    std::vector<ADCChannelConfig> channel_configs_;
    std::vector<float> conversion_range_min_v_;
    std::vector<float> conversion_range_max_v_;
    std::vector<uint8_t> scan_sequence_;

    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> acquisition_running_{false};
    std::atomic<bool> self_test_running_{false};
    HALState driver_state_{HALState::UNINITIALIZED};
    bool simulation_mode_{false};

    // Calibration data per channel
    struct ChannelCalibration {
        int16_t offset_lsb{0};
        float gain_factor{1.0f};
        bool valid{false};
    };
    std::vector<ChannelCalibration> calibration_data_;

    // Simulated values for testing
    std::vector<uint32_t> simulated_values_;

    // Timing
    std::chrono::steady_clock::time_point last_self_test_time_;
    std::chrono::steady_clock::time_point last_conversion_time_;

    // Statistics
    ADCPerformanceStats stats_;

    // Callbacks
    ADCConversionCallback conversion_callback_;
    ADCDMACompleteCallback dma_callback_;
    ADCThresholdCallback threshold_callback_;

    // Thread safety
    mutable std::mutex mutex_;

    // ========== Internal Methods ==========

    /**
     * @brief Configure hardware registers (platform specific)
     */
    HALResult configureHardware();

    /**
     * @brief Setup DMA for continuous acquisition
     */
    HALResult configureDMA();

    /**
     * @brief Setup timer for triggered acquisition
     */
    HALResult configureTimer();

    /**
     * @brief Perform single hardware conversion
     */
    HALResult performConversion(uint8_t channel_id, uint32_t& raw_value);

    /**
     * @brief Apply calibration to raw value
     */
    uint32_t applyCalibration(uint8_t channel_id, uint32_t raw_value) const;

    /**
     * @brief Check if value is within expected range
     */
    bool isValueInRange(uint8_t channel_id, float voltage_v) const;

    /**
     * @brief Update statistics with conversion result
     */
    void updateStatistics(const ADCConversionResult& result, float conversion_time_us);

    /**
     * @brief Get voltage range for standard input range
     */
    void getStandardRange(ADCInputRange range, float& min_v, float& max_v) const;

    /**
     * @brief Execute internal reference voltage test
     */
    bool testReferenceVoltage(float& measured_v, float& error_percent);

    /**
     * @brief Execute linearity test
     */
    bool testLinearity(float& dnl_lsb, float& inl_lsb);

    /**
     * @brief Execute noise measurement test
     */
    bool testNoise(float& noise_rms_lsb);

    HALResult getVoltageRangeUnlocked(uint8_t channel_id, float& min_v, float& max_v) const;
    HALResult executePowerOnSelfTestUnlocked(ADCSelfTestResult& result);
    HALResult performAutoCalibrationUnlocked();
    void resetPerformanceStatsUnlocked();
};

/**
 * @brief Factory for creating ADC drivers
 */
class ADCDriverFactory {
public:
    /**
     * @brief Create an ADC driver for the specified peripheral
     * @param adc_id ADC peripheral identifier
     * @param simulation_mode true to create simulation mode driver
     * @return Unique pointer to ADC driver
     */
    static std::unique_ptr<ADCDriver> createADCDriver(
        uint8_t adc_id = 0,
        bool simulation_mode = false);

    /**
     * @brief Get the number of available ADC peripherals
     * @return Number of ADC units
     */
    static uint8_t getAvailableADCCount();

    /**
     * @brief Get capabilities of specified ADC peripheral
     * @param adc_id ADC peripheral identifier
     * @return Maximum resolution supported
     */
    static ADCResolution getMaxResolution(uint8_t adc_id);

    /**
     * @brief Get maximum sampling rate for ADC peripheral
     * @param adc_id ADC peripheral identifier
     * @return Maximum sampling rate in Hz
     */
    static uint32_t getMaxSamplingRate(uint8_t adc_id);

    /**
     * @brief Get number of channels for ADC peripheral
     * @param adc_id ADC peripheral identifier
     * @return Number of input channels
     */
    static uint8_t getChannelCount(uint8_t adc_id);
};

} // namespace hal
} // namespace autopilot
