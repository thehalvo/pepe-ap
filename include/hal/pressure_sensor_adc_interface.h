#pragma once

#include "adc_driver.h"
#include "sensor_hal_interface.h"
#include "../sensors/pitot_static_interface.h"
#include <memory>
#include <chrono>
#include <array>

namespace autopilot {
namespace hal {

/**
 * @brief Pressure transducer type identifiers
 *
 * Different pressure sensor types require different signal conditioning
 * and scaling based on their output characteristics.
 */
enum class PressureTransducerType : uint8_t {
    ABSOLUTE_0_15_PSI = 0,       // 0 to 15 PSI absolute (vacuum to sea level)
    ABSOLUTE_0_30_PSI = 1,       // 0 to 30 PSI absolute (extended range)
    DIFFERENTIAL_PLUS_MINUS_1_PSI = 2,  // Differential for low speed
    DIFFERENTIAL_PLUS_MINUS_5_PSI = 3,  // Differential for normal cruise
    DIFFERENTIAL_PLUS_MINUS_15_PSI = 4, // Differential for high speed
    GAUGE_0_100_INHG = 5,        // Gauge pressure in inches of mercury
    MILLIBAR_0_1100 = 6          // Direct millibar output
};

/**
 * @brief Pressure sensor channel configuration
 *
 * Maps ADC channels to pressure measurement functions with
 * appropriate scaling and calibration.
 */
struct PressureSensorChannelConfig {
    uint8_t adc_channel;                   // Physical ADC channel
    PressureTransducerType transducer_type;
    float excitation_voltage_v;            // Sensor excitation voltage
    float sensitivity_mv_per_psi;          // Output sensitivity
    float zero_offset_mv;                  // Zero pressure offset
    float temperature_coefficient_ppm_c;   // Temperature drift coefficient
    float full_scale_pressure_pa;          // Full scale output in Pascals
    std::string channel_name;              // Descriptive name

    // Calibration polynomial coefficients (up to 5th order)
    std::array<float, 6> calibration_coefficients;

    PressureSensorChannelConfig()
        : adc_channel(0)
        , transducer_type(PressureTransducerType::ABSOLUTE_0_15_PSI)
        , excitation_voltage_v(5.0f)
        , sensitivity_mv_per_psi(26.67f)  // Typical for 0-15 PSI sensor
        , zero_offset_mv(0.5f)
        , temperature_coefficient_ppm_c(50.0f)
        , full_scale_pressure_pa(103421.4f)  // 15 PSI in Pascals
        , channel_name("PRESSURE")
        , calibration_coefficients{0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f} {}
};

/**
 * @brief Pressure measurement result with quality indicators
 */
struct PressureMeasurement {
    float pressure_pa;                     // Pressure in Pascals
    float raw_voltage_v;                   // Raw ADC voltage
    float temperature_corrected_pa;        // Temperature compensated pressure
    std::chrono::steady_clock::time_point timestamp;

    // Quality indicators
    bool valid;
    bool overrange;
    bool underrange;
    bool temperature_compensated;

    // Uncertainty estimate
    float uncertainty_pa;                  // 1 sigma uncertainty

    // Diagnostic data
    uint32_t raw_adc_count;
    uint8_t adc_channel;
    float sensor_temperature_c;

    PressureMeasurement()
        : pressure_pa(0.0f)
        , raw_voltage_v(0.0f)
        , temperature_corrected_pa(0.0f)
        , valid(false)
        , overrange(false)
        , underrange(false)
        , temperature_compensated(false)
        , uncertainty_pa(0.0f)
        , raw_adc_count(0)
        , adc_channel(0)
        , sensor_temperature_c(25.0f) {}
};

/**
 * @brief Pressure sensor ADC interface configuration
 */
struct PressureSensorADCConfig {
    // ADC configuration
    ADCResolution adc_resolution;
    uint32_t sampling_rate_hz;

    // Channels for pitot static system
    PressureSensorChannelConfig pitot_total_pressure;
    PressureSensorChannelConfig static_pressure_1;
    PressureSensorChannelConfig static_pressure_2;
    PressureSensorChannelConfig differential_pressure;  // Optional direct differential

    // Temperature compensation channel
    uint8_t temperature_adc_channel;
    float temperature_sensor_offset_c;
    float temperature_sensor_scale_c_per_v;

    // Timing requirements per PR-SIF-01 (40Hz minimum)
    static constexpr uint32_t MIN_UPDATE_RATE_HZ = 40;
    static constexpr uint32_t MAX_LATENCY_US = 25000;  // 25ms max per PR-SIF-04

    // Self test requirements
    bool enable_power_on_self_test;
    bool enable_continuous_bit;
    uint32_t bit_interval_ms;

    PressureSensorADCConfig()
        : adc_resolution(ADCResolution::BITS_16)
        , sampling_rate_hz(100)  // 100 Hz for oversampling
        , temperature_adc_channel(15)
        , temperature_sensor_offset_c(0.0f)
        , temperature_sensor_scale_c_per_v(100.0f)
        , enable_power_on_self_test(true)
        , enable_continuous_bit(true)
        , bit_interval_ms(1000) {}
};

/**
 * @brief Pressure sensor self test result
 */
struct PressureSensorSelfTestResult {
    bool passed;
    std::chrono::steady_clock::time_point timestamp;

    // Per channel results
    struct ChannelTestResult {
        uint8_t channel;
        bool adc_functional;
        bool in_range;
        bool noise_acceptable;
        float measured_noise_pa;
        float max_allowed_noise_pa;
        float measured_zero_offset_pa;
        float expected_zero_offset_pa;
        std::string failure_reason;
    };

    std::vector<ChannelTestResult> channel_results;

    // ADC subsystem results
    bool adc_reference_ok;
    float adc_reference_error_percent;
    bool adc_linearity_ok;
    float adc_dnl_lsb;
    float adc_inl_lsb;

    // Temperature sensor results
    bool temperature_sensor_ok;
    float measured_temperature_c;

    uint32_t test_duration_us;
    std::string overall_status;
};

/**
 * @brief Performance statistics for pressure sensor interface
 */
struct PressureSensorPerformanceStats {
    uint64_t total_readings;
    uint64_t valid_readings;
    uint64_t out_of_range_readings;
    uint64_t failed_readings;

    float avg_latency_us;
    float max_latency_us;
    float min_latency_us;

    float avg_noise_pa;
    float max_noise_pa;

    uint32_t self_test_count;
    uint32_t self_test_failures;

    std::chrono::steady_clock::time_point stats_start_time;
    std::chrono::steady_clock::time_point last_reading_time;

    PressureSensorPerformanceStats()
        : total_readings(0)
        , valid_readings(0)
        , out_of_range_readings(0)
        , failed_readings(0)
        , avg_latency_us(0.0f)
        , max_latency_us(0.0f)
        , min_latency_us(std::numeric_limits<float>::max())
        , avg_noise_pa(0.0f)
        , max_noise_pa(0.0f)
        , self_test_count(0)
        , self_test_failures(0) {
        stats_start_time = std::chrono::steady_clock::now();
    }
};

/**
 * @brief Pressure Sensor ADC Interface
 *
 * Provides the bridge between raw ADC hardware and the air data computer
 * for pressure measurements. Implements IR-SIF-03 analog sensor interface
 * requirements with DO-254 compliant hardware abstraction.
 *
 * Features:
 * - Multi channel pressure acquisition (pitot, static, differential)
 * - Temperature compensation
 * - Calibration polynomial application
 * - Built in self test (POST, CBIT) per SR-SIF-04/05
 * - Performance monitoring and certification evidence generation
 *
 * DAL: B (hazardous failure condition for air data interface)
 */
class PressureSensorADCInterface {
public:
    /**
     * @brief Construct pressure sensor ADC interface
     * @param adc_driver ADC driver to use for acquisition
     */
    explicit PressureSensorADCInterface(std::shared_ptr<ADCDriver> adc_driver);

    ~PressureSensorADCInterface();

    // Prevent copying
    PressureSensorADCInterface(const PressureSensorADCInterface&) = delete;
    PressureSensorADCInterface& operator=(const PressureSensorADCInterface&) = delete;

    // ========== Initialization ==========

    /**
     * @brief Initialize the pressure sensor interface
     * @param config Configuration parameters
     * @return HALResult::SUCCESS on successful initialization
     */
    HALResult initialize(const PressureSensorADCConfig& config);

    /**
     * @brief Shutdown the interface and release resources
     * @return HALResult::SUCCESS on successful shutdown
     */
    HALResult shutdown();

    /**
     * @brief Check if interface is initialized
     * @return true if initialized and operational
     */
    bool isInitialized() const { return initialized_; }

    // ========== Pressure Acquisition ==========

    /**
     * @brief Read pitot total pressure
     *
     * Reads the pitot tube total pressure (impact + static).
     *
     * @param result Output pressure measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readPitotPressure(PressureMeasurement& result);

    /**
     * @brief Read static pressure from primary port
     * @param result Output pressure measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readStaticPressure1(PressureMeasurement& result);

    /**
     * @brief Read static pressure from secondary port
     * @param result Output pressure measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readStaticPressure2(PressureMeasurement& result);

    /**
     * @brief Read differential pressure (if available)
     * @param result Output pressure measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readDifferentialPressure(PressureMeasurement& result);

    /**
     * @brief Read all pressure channels simultaneously
     * @param pitot_pressure Output pitot pressure
     * @param static_pressure_1 Output primary static pressure
     * @param static_pressure_2 Output secondary static pressure
     * @return HALResult::SUCCESS if all readings are valid
     */
    HALResult readAllPressures(
        PressureMeasurement& pitot_pressure,
        PressureMeasurement& static_pressure_1,
        PressureMeasurement& static_pressure_2);

    /**
     * @brief Get computed dynamic pressure (pitot minus static)
     *
     * Computes dynamic pressure using the most recent pitot and static
     * readings for airspeed calculation.
     *
     * @param dynamic_pressure_pa Output dynamic pressure in Pascals
     * @param valid Output validity flag
     * @return HALResult::SUCCESS if computation is valid
     */
    HALResult getDynamicPressure(float& dynamic_pressure_pa, bool& valid);

    /**
     * @brief Read current sensor temperature
     * @param temperature_c Output temperature in Celsius
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readSensorTemperature(float& temperature_c);

    // ========== Self Test ==========

    /**
     * @brief Execute power on self test
     *
     * Per SR-SIF-04 requirement for built in self tests at power up.
     *
     * @param result Output self test result
     * @return HALResult::SUCCESS if POST completed
     */
    HALResult executePowerOnSelfTest(PressureSensorSelfTestResult& result);

    /**
     * @brief Execute continuous built in test
     *
     * Per SR-SIF-05 requirement for periodic reasonableness checks.
     *
     * @param result Output self test result
     * @return HALResult::SUCCESS if CBIT completed
     */
    HALResult executeContinuousBIT(PressureSensorSelfTestResult& result);

    /**
     * @brief Check if self test is due based on configured interval
     * @return true if self test should be executed
     */
    bool isSelfTestDue() const;

    // ========== Calibration ==========

    /**
     * @brief Set calibration coefficients for a channel
     * @param channel_type Channel to calibrate
     * @param coefficients Polynomial coefficients (constant, linear, quadratic, etc.)
     * @return HALResult::SUCCESS if coefficients are set
     */
    enum class PressureChannel {
        PITOT_TOTAL,
        STATIC_1,
        STATIC_2,
        DIFFERENTIAL
    };

    HALResult setCalibrationCoefficients(
        PressureChannel channel,
        const std::array<float, 6>& coefficients);

    /**
     * @brief Get current calibration coefficients
     * @param channel Channel to query
     * @return Current calibration coefficients
     */
    std::array<float, 6> getCalibrationCoefficients(PressureChannel channel) const;

    /**
     * @brief Set temperature compensation enable
     * @param enable true to enable temperature compensation
     */
    void setTemperatureCompensationEnabled(bool enable) {
        temperature_compensation_enabled_ = enable;
    }

    /**
     * @brief Check if temperature compensation is enabled
     * @return true if temperature compensation is active
     */
    bool isTemperatureCompensationEnabled() const {
        return temperature_compensation_enabled_;
    }

    // ========== Statistics and Diagnostics ==========

    /**
     * @brief Get performance statistics
     * @return Current performance statistics
     */
    PressureSensorPerformanceStats getPerformanceStats() const;

    /**
     * @brief Reset performance statistics
     */
    void resetPerformanceStats();

    /**
     * @brief Generate DO-178C/DO-254 compliance report
     * @return Report text for certification evidence
     */
    std::string generateComplianceReport() const;

private:
    std::shared_ptr<ADCDriver> adc_driver_;
    PressureSensorADCConfig config_;
    bool initialized_{false};
    bool temperature_compensation_enabled_{true};

    // Cached measurements
    PressureMeasurement last_pitot_reading_;
    PressureMeasurement last_static_1_reading_;
    PressureMeasurement last_static_2_reading_;
    PressureMeasurement last_differential_reading_;
    float current_temperature_c_{25.0f};

    // Self test timing
    std::chrono::steady_clock::time_point last_self_test_time_;

    // Statistics
    PressureSensorPerformanceStats stats_;

    // Mutex for thread safety
    mutable std::mutex mutex_;

    // ========== Internal Methods ==========

    /**
     * @brief Read and convert a pressure channel
     */
    HALResult readPressureChannel(
        const PressureSensorChannelConfig& channel_config,
        PressureMeasurement& result);

    /**
     * @brief Apply calibration polynomial to voltage
     */
    float applyCalibration(
        float voltage_v,
        const std::array<float, 6>& coefficients) const;

    /**
     * @brief Apply temperature compensation to pressure
     */
    float applyTemperatureCompensation(
        float pressure_pa,
        float reference_temp_c,
        float current_temp_c,
        float temp_coefficient_ppm_c) const;

    /**
     * @brief Convert transducer voltage to pressure
     */
    float convertVoltageToPressure(
        float voltage_v,
        const PressureSensorChannelConfig& config) const;

    /**
     * @brief Calculate measurement uncertainty
     */
    float calculateUncertainty(
        const PressureSensorChannelConfig& config,
        float pressure_pa) const;

    /**
     * @brief Update performance statistics
     */
    void updateStatistics(const PressureMeasurement& measurement, float latency_us);

    /**
     * @brief Validate pressure reading is reasonable
     */
    bool validatePressureReading(
        float pressure_pa,
        const PressureSensorChannelConfig& config) const;
};

/**
 * @brief Factory for creating pressure sensor ADC interfaces
 */
class PressureSensorADCFactory {
public:
    /**
     * @brief Create a standard pitot static pressure sensor interface
     * @param adc_id ADC peripheral to use
     * @param simulation_mode true for simulation/testing
     * @return Configured pressure sensor interface
     */
    static std::unique_ptr<PressureSensorADCInterface> createPitotStaticInterface(
        uint8_t adc_id = 0,
        bool simulation_mode = false);

    /**
     * @brief Create a standard configuration for Boeing style pitot static
     * @return Standard pitot static configuration
     */
    static PressureSensorADCConfig createStandardPitotStaticConfig();

    /**
     * @brief Create configuration for Airbus style air data system
     * @return Airbus style configuration
     */
    static PressureSensorADCConfig createAirbusStyleConfig();
};

} // namespace hal
} // namespace autopilot
