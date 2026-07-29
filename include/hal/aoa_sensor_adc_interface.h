#pragma once

#include "adc_driver.h"
#include "sensor_hal_interface.h"
#include "../sensors/aoa_voltage_calibration.h"
#include <memory>
#include <chrono>
#include <array>
#include <mutex>

namespace autopilot {
namespace hal {

/**
 * @brief ADC channel assignments for angle of attack sensors
 *
 * Defines dedicated ADC channels for AoA vane sensors per IR-SIF-03 requirement
 * for dedicated analog interfaces. These channels are separate from pressure
 * sensor channels defined in pitot_static_driver.cpp.
 *
 * Channel allocation:
 *   0-5: Pressure sensors (pitot, static, temperature)
 *   6-9: AoA vane sensors (primary, secondary, backup, sideslip)
 *   10-11: AoA temperature compensation
 *   12-15: Reserved for expansion
 */
constexpr uint8_t ADC_CHANNEL_AOA_VANE_1 = 6;           // Primary AoA vane
constexpr uint8_t ADC_CHANNEL_AOA_VANE_2 = 7;           // Secondary AoA vane
constexpr uint8_t ADC_CHANNEL_AOA_VANE_3 = 8;           // Backup AoA vane (if installed)
constexpr uint8_t ADC_CHANNEL_SIDESLIP_VANE = 9;        // Sideslip (beta) vane
constexpr uint8_t ADC_CHANNEL_AOA_TEMPERATURE_1 = 10;   // AoA vane 1 temperature
constexpr uint8_t ADC_CHANNEL_AOA_TEMPERATURE_2 = 11;   // AoA vane 2 temperature

/**
 * @brief AoA sensor transducer type enumeration
 *
 * Different AoA sensor types require different signal conditioning
 * and calibration based on their output characteristics.
 */
enum class AoATransducerType : uint8_t {
    POTENTIOMETER_LINEAR = 0,        // Linear potentiometer (conductive plastic)
    POTENTIOMETER_WIREWOUND = 1,     // Wirewound potentiometer (higher precision)
    RVDT_AC_EXCITATION = 2,          // RVDT with AC excitation
    RVDT_DC_CONDITIONED = 3,         // RVDT with DC signal conditioning
    SYNCHRO_RESOLVER = 4,            // Synchro resolver based
    HALL_EFFECT = 5,                 // Hall effect position sensor
    MAGNETORESISTIVE = 6             // Magnetoresistive angular sensor
};

/**
 * @brief AoA sensor signal conditioning mode
 *
 * Defines the signal conditioning applied to raw sensor output
 * before ADC sampling.
 */
enum class AoASignalConditioningMode : uint8_t {
    DIRECT_VOLTAGE = 0,              // Direct voltage measurement (0 to 5V typical)
    RATIOMETRIC = 1,                 // Ratiometric output (ratio to excitation)
    CURRENT_LOOP_4_20MA = 2,         // 4 to 20mA current loop
    DIFFERENTIAL = 3,                // Differential measurement
    DEMODULATED_AC = 4               // AC demodulated output
};

/**
 * @brief AoA sensor vane position identifier
 *
 * Identifies the physical location and purpose of each AoA sensor.
 */
enum class AoAVanePosition : uint8_t {
    LEFT_FUSELAGE = 0,               // Left side fuselage mounted
    RIGHT_FUSELAGE = 1,              // Right side fuselage mounted
    NOSE_MOUNTED = 2,                // Nose boom mounted
    TAIL_MOUNTED = 3,                // Tail section mounted
    SMART_PROBE_INTEGRATED = 4       // Integrated with smart probe
};

/**
 * @brief AoA sensor channel configuration
 *
 * Maps ADC channels to AoA measurement functions with
 * appropriate scaling, calibration, and signal conditioning.
 * Per IR-SIF-03 requirement for dedicated analog interfaces.
 */
struct AoASensorChannelConfig {
    uint8_t adc_channel;                       // Physical ADC channel
    AoATransducerType transducer_type;
    AoASignalConditioningMode conditioning_mode;
    AoAVanePosition vane_position;

    // Excitation and signal characteristics
    float excitation_voltage_v;                // Sensor excitation voltage
    float output_min_voltage_v;                // Minimum output voltage
    float output_max_voltage_v;                // Maximum output voltage
    float sensitivity_mv_per_deg;              // Output sensitivity

    // Mechanical range
    float min_angle_deg;                       // Minimum measurable angle
    float max_angle_deg;                       // Maximum measurable angle
    float mechanical_zero_offset_deg;          // Mechanical zero position offset

    // Calibration polynomial coefficients (voltage to angle)
    // angle_deg = c0 + c1*V + c2*V^2 + c3*V^3 + c4*V^4 + c5*V^5
    static constexpr size_t MAX_POLYNOMIAL_ORDER = 6;
    std::array<float, MAX_POLYNOMIAL_ORDER> calibration_coefficients;

    // Temperature compensation
    float temperature_coefficient_deg_per_c;   // Temperature drift coefficient
    float reference_temperature_c;             // Calibration reference temperature
    uint8_t temperature_adc_channel;           // Temperature sensor ADC channel
    bool temperature_compensation_enabled;

    // Hysteresis and dynamic characteristics
    float hysteresis_deg;                      // Mechanical hysteresis
    float bandwidth_hz;                        // Sensor bandwidth
    float response_time_ms;                    // 90% step response time

    // Quality thresholds
    float noise_threshold_deg;                 // Maximum acceptable noise
    float rate_limit_deg_per_sec;              // Maximum valid rate of change

    std::string channel_name;                  // Descriptive name for logging

    AoASensorChannelConfig()
        : adc_channel(ADC_CHANNEL_AOA_VANE_1)
        , transducer_type(AoATransducerType::POTENTIOMETER_LINEAR)
        , conditioning_mode(AoASignalConditioningMode::RATIOMETRIC)
        , vane_position(AoAVanePosition::LEFT_FUSELAGE)
        , excitation_voltage_v(5.0f)
        , output_min_voltage_v(0.5f)
        , output_max_voltage_v(4.5f)
        , sensitivity_mv_per_deg(50.0f)
        , min_angle_deg(-30.0f)
        , max_angle_deg(50.0f)
        , mechanical_zero_offset_deg(0.0f)
        , calibration_coefficients{-30.0f, 20.0f, 0.0f, 0.0f, 0.0f, 0.0f}
        , temperature_coefficient_deg_per_c(0.01f)
        , reference_temperature_c(20.0f)
        , temperature_adc_channel(ADC_CHANNEL_AOA_TEMPERATURE_1)
        , temperature_compensation_enabled(true)
        , hysteresis_deg(0.1f)
        , bandwidth_hz(25.0f)
        , response_time_ms(40.0f)
        , noise_threshold_deg(0.2f)
        , rate_limit_deg_per_sec(100.0f)
        , channel_name("AOA_VANE") {}
};

/**
 * @brief AoA measurement result with quality indicators
 *
 * Contains the converted angle of attack value along with validity
 * flags, uncertainty estimates, and diagnostic data for certification
 * compliance per DO-178C DAL B requirements.
 */
struct AoAMeasurement {
    float angle_deg;                           // Angle of attack in degrees
    float raw_voltage_v;                       // Raw ADC voltage
    float temperature_corrected_deg;           // Temperature compensated angle
    std::chrono::steady_clock::time_point timestamp;

    // Quality indicators per DR-SIF-01 validation requirements
    bool valid;                                // Overall measurement validity
    bool overrange;                            // Angle exceeded maximum
    bool underrange;                           // Angle below minimum
    bool temperature_compensated;              // Temperature correction applied
    bool rate_limit_exceeded;                  // Rate of change too fast
    bool noise_limit_exceeded;                 // Noise above threshold

    // Uncertainty estimate per PR-SIF-06 accuracy requirement
    float uncertainty_deg;                     // 1 sigma uncertainty

    // Diagnostic data for certification evidence
    uint32_t raw_adc_count;
    uint8_t adc_channel;
    float sensor_temperature_c;
    float rate_of_change_deg_per_sec;
    uint8_t vane_id;

    // Cross check data for SR-SIF-06 voting logic
    bool cross_check_passed;
    float cross_check_deviation_deg;

    AoAMeasurement()
        : angle_deg(0.0f)
        , raw_voltage_v(0.0f)
        , temperature_corrected_deg(0.0f)
        , valid(false)
        , overrange(false)
        , underrange(false)
        , temperature_compensated(false)
        , rate_limit_exceeded(false)
        , noise_limit_exceeded(false)
        , uncertainty_deg(0.0f)
        , raw_adc_count(0)
        , adc_channel(0)
        , sensor_temperature_c(20.0f)
        , rate_of_change_deg_per_sec(0.0f)
        , vane_id(0)
        , cross_check_passed(false)
        , cross_check_deviation_deg(0.0f) {}
};

/**
 * @brief AoA sensor ADC interface configuration
 *
 * Complete configuration for AoA sensor hardware initialization
 * per IR-SIF-03 requirements for dedicated analog interfaces.
 */
struct AoASensorADCConfig {
    // ADC configuration
    ADCResolution adc_resolution;
    uint32_t sampling_rate_hz;

    // AoA vane channel configurations
    AoASensorChannelConfig primary_vane;       // Primary AoA vane (required)
    AoASensorChannelConfig secondary_vane;     // Secondary AoA vane (redundancy)
    AoASensorChannelConfig backup_vane;        // Backup AoA vane (optional)
    AoASensorChannelConfig sideslip_vane;      // Sideslip vane (optional)

    // Number of active vanes
    uint8_t num_active_vanes;

    // Temperature sensor configuration
    uint8_t temperature_adc_channel;
    float temperature_sensor_offset_c;
    float temperature_sensor_scale_c_per_v;

    // Timing requirements per PR-SIF-01 (40Hz minimum) and FR-FCC-03 (50Hz control)
    static constexpr uint32_t MIN_UPDATE_RATE_HZ = 50;
    static constexpr uint32_t MAX_LATENCY_US = 20000;  // 20ms max per PR-FCC-01

    // Cross check configuration per SR-SIF-06 voting logic
    float cross_check_threshold_deg;           // Maximum allowed deviation between vanes
    uint32_t cross_check_failure_count;        // Failures before fault declaration

    // Self test requirements per SR-SIF-04 and SR-SIF-05
    bool enable_power_on_self_test;
    bool enable_continuous_bit;
    uint32_t bit_interval_ms;

    // Heater control for icing protection
    bool enable_vane_heating;
    float heater_activation_temp_c;
    float heater_deactivation_temp_c;

    AoASensorADCConfig()
        : adc_resolution(ADCResolution::BITS_16)
        , sampling_rate_hz(100)  // 100Hz for oversampling with 50Hz output
        , num_active_vanes(2)    // Dual redundancy per FR-SIF-04
        , temperature_adc_channel(ADC_CHANNEL_AOA_TEMPERATURE_1)
        , temperature_sensor_offset_c(0.0f)
        , temperature_sensor_scale_c_per_v(100.0f)
        , cross_check_threshold_deg(2.0f)
        , cross_check_failure_count(5)
        , enable_power_on_self_test(true)
        , enable_continuous_bit(true)
        , bit_interval_ms(1000)
        , enable_vane_heating(true)
        , heater_activation_temp_c(5.0f)
        , heater_deactivation_temp_c(10.0f) {}
};

/**
 * @brief AoA sensor self test result
 *
 * Contains results from POST and CBIT operations per SR-SIF-04
 * and SR-SIF-05 requirements for built in tests.
 */
struct AoASensorSelfTestResult {
    bool passed;
    std::chrono::steady_clock::time_point timestamp;

    // Per vane test results
    struct VaneTestResult {
        uint8_t vane_id;
        uint8_t adc_channel;
        bool adc_functional;
        bool in_range;
        bool noise_acceptable;
        bool rate_response_ok;
        bool temperature_sensor_ok;
        float measured_noise_deg;
        float max_allowed_noise_deg;
        float measured_offset_deg;
        float expected_offset_deg;
        float response_time_ms;
        float expected_response_time_ms;
        std::string failure_reason;
    };

    std::vector<VaneTestResult> vane_results;

    // ADC subsystem results
    bool adc_reference_ok;
    float adc_reference_error_percent;
    bool adc_linearity_ok;
    float adc_dnl_lsb;
    float adc_inl_lsb;

    // Temperature sensor results
    bool temperature_sensor_ok;
    float measured_temperature_c;

    // Cross check results
    bool cross_check_ok;
    float max_vane_deviation_deg;

    // Heater circuit results
    bool heater_circuit_ok;
    float heater_current_a;

    uint32_t test_duration_us;
    std::string overall_status;
};

/**
 * @brief Performance statistics for AoA sensor interface
 *
 * Tracks operational statistics for certification compliance
 * evidence generation per DO-178C requirements.
 */
struct AoASensorPerformanceStats {
    uint64_t total_readings;
    uint64_t valid_readings;
    uint64_t out_of_range_readings;
    uint64_t failed_readings;
    uint64_t rate_limit_violations;
    uint64_t noise_limit_violations;
    uint64_t cross_check_failures;

    float avg_latency_us;
    float max_latency_us;
    float min_latency_us;

    float avg_noise_deg;
    float max_noise_deg;

    // Per vane statistics
    struct VaneStats {
        uint64_t readings;
        uint64_t valid_readings;
        float avg_angle_deg;
        float min_angle_deg;
        float max_angle_deg;
        float avg_noise_deg;
    };
    std::array<VaneStats, 4> vane_stats;

    uint32_t self_test_count;
    uint32_t self_test_failures;

    std::chrono::steady_clock::time_point stats_start_time;
    std::chrono::steady_clock::time_point last_reading_time;

    AoASensorPerformanceStats()
        : total_readings(0)
        , valid_readings(0)
        , out_of_range_readings(0)
        , failed_readings(0)
        , rate_limit_violations(0)
        , noise_limit_violations(0)
        , cross_check_failures(0)
        , avg_latency_us(0.0f)
        , max_latency_us(0.0f)
        , min_latency_us(std::numeric_limits<float>::max())
        , avg_noise_deg(0.0f)
        , max_noise_deg(0.0f)
        , vane_stats{}
        , self_test_count(0)
        , self_test_failures(0) {
        stats_start_time = std::chrono::steady_clock::now();
    }
};

/**
 * @brief Angle of Attack Sensor ADC Interface
 *
 * Provides the bridge between raw ADC hardware and the air data computer
 * for AoA measurements. Implements IR-SIF-03 analog sensor interface
 * requirements with DO-254 compliant hardware abstraction.
 *
 * Features:
 * - Multi vane AoA acquisition (primary, secondary, backup)
 * - Sideslip vane support
 * - Temperature compensation
 * - Calibration polynomial application
 * - Cross vane voting per SR-SIF-06
 * - Built in self test (POST, CBIT) per SR-SIF-04/05
 * - Heater control for icing protection
 * - Performance monitoring and certification evidence generation
 *
 * DAL: B (hazardous failure condition for AoA measurement affecting
 *         flight envelope protection and stall warning per FR-FEP-02
 *         and FR-SP-01)
 */
class AoASensorADCInterface {
public:
    /**
     * @brief Construct AoA sensor ADC interface
     * @param adc_driver ADC driver to use for acquisition
     */
    explicit AoASensorADCInterface(std::shared_ptr<ADCDriver> adc_driver);

    ~AoASensorADCInterface();

    // Prevent copying
    AoASensorADCInterface(const AoASensorADCInterface&) = delete;
    AoASensorADCInterface& operator=(const AoASensorADCInterface&) = delete;

    // ========== Initialization ==========

    /**
     * @brief Initialize the AoA sensor interface
     * @param config Configuration parameters
     * @return HALResult::SUCCESS on successful initialization
     */
    HALResult initialize(const AoASensorADCConfig& config);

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

    // ========== AoA Acquisition ==========

    /**
     * @brief Read primary AoA vane
     *
     * Reads the primary angle of attack vane per FR-SIF-03.
     *
     * @param result Output AoA measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readPrimaryAoA(AoAMeasurement& result);

    /**
     * @brief Read secondary AoA vane
     * @param result Output AoA measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readSecondaryAoA(AoAMeasurement& result);

    /**
     * @brief Read backup AoA vane (if installed)
     * @param result Output AoA measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readBackupAoA(AoAMeasurement& result);

    /**
     * @brief Read sideslip vane
     * @param result Output sideslip measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readSideslip(AoAMeasurement& result);

    /**
     * @brief Read all AoA vanes simultaneously
     *
     * Reads all configured AoA vanes and performs cross check
     * voting per SR-SIF-06 redundancy requirements.
     *
     * @param primary Output primary vane measurement
     * @param secondary Output secondary vane measurement
     * @param voted_result Output voted/fused measurement
     * @return HALResult::SUCCESS if all readings are valid
     */
    HALResult readAllAoAVanes(
        AoAMeasurement& primary,
        AoAMeasurement& secondary,
        AoAMeasurement& voted_result);

    /**
     * @brief Read specific AoA vane by index
     * @param vane_index Vane index (0 = primary, 1 = secondary, etc.)
     * @param result Output AoA measurement
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readAoAVane(uint8_t vane_index, AoAMeasurement& result);

    /**
     * @brief Get voted/fused AoA value
     *
     * Returns the best estimate AoA using sensor voting logic
     * per SR-SIF-06 requirements.
     *
     * @param voted_angle_deg Output voted angle in degrees
     * @param confidence Output confidence level (0.0 to 1.0)
     * @param valid Output validity flag
     * @return HALResult::SUCCESS if computation is valid
     */
    HALResult getVotedAoA(float& voted_angle_deg, float& confidence, bool& valid);

    /**
     * @brief Read current vane temperature
     * @param vane_index Vane index
     * @param temperature_c Output temperature in Celsius
     * @return HALResult::SUCCESS if reading is valid
     */
    HALResult readVaneTemperature(uint8_t vane_index, float& temperature_c);

    // ========== Self Test ==========

    /**
     * @brief Execute power on self test
     *
     * Per SR-SIF-04 requirement for built in self tests at power up.
     *
     * @param result Output self test result
     * @return HALResult::SUCCESS if POST completed
     */
    HALResult executePowerOnSelfTest(AoASensorSelfTestResult& result);

    /**
     * @brief Execute continuous built in test
     *
     * Per SR-SIF-05 requirement for periodic reasonableness checks.
     *
     * @param result Output self test result
     * @return HALResult::SUCCESS if CBIT completed
     */
    HALResult executeContinuousBIT(AoASensorSelfTestResult& result);

    /**
     * @brief Check if self test is due based on configured interval
     * @return true if self test should be executed
     */
    bool isSelfTestDue() const;

    // ========== Calibration ==========

    /**
     * @brief Set calibration coefficients for a vane
     * @param vane_index Vane index
     * @param coefficients Polynomial coefficients (constant, linear, quadratic, etc.)
     * @return HALResult::SUCCESS if coefficients are set
     */
    HALResult setCalibrationCoefficients(
        uint8_t vane_index,
        const std::array<float, AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER>& coefficients);

    /**
     * @brief Get current calibration coefficients
     * @param vane_index Vane index
     * @return Current calibration coefficients
     */
    std::array<float, AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER>
        getCalibrationCoefficients(uint8_t vane_index) const;

    /**
     * @brief Load production calibration data
     *
     * Loads calibration data from AoAVoltageCalibration structure
     * for integration with existing calibration system.
     *
     * @param vane_index Vane index
     * @param calibration Production calibration data
     * @return HALResult::SUCCESS if calibration is loaded
     */
    HALResult loadProductionCalibration(
        uint8_t vane_index,
        const ap::sensors::AoAVoltageCalibration& calibration);

    /**
     * @brief Set temperature compensation enable
     * @param vane_index Vane index
     * @param enable true to enable temperature compensation
     */
    void setTemperatureCompensationEnabled(uint8_t vane_index, bool enable);

    /**
     * @brief Check if temperature compensation is enabled
     * @param vane_index Vane index
     * @return true if temperature compensation is active
     */
    bool isTemperatureCompensationEnabled(uint8_t vane_index) const;

    // ========== Cross Check Configuration ==========

    /**
     * @brief Set cross check threshold
     * @param threshold_deg Maximum allowed deviation between vanes
     */
    void setCrossCheckThreshold(float threshold_deg);

    /**
     * @brief Get cross check threshold
     * @return Current cross check threshold in degrees
     */
    float getCrossCheckThreshold() const { return config_.cross_check_threshold_deg; }

    /**
     * @brief Get last cross check result
     * @param deviation_deg Output deviation between vanes
     * @param passed Output cross check result
     */
    void getLastCrossCheckResult(float& deviation_deg, bool& passed) const;

    // ========== Heater Control ==========

    /**
     * @brief Enable or disable vane heating
     * @param enable true to enable heating
     * @return HALResult::SUCCESS if heater state changed
     */
    HALResult setHeaterEnabled(bool enable);

    /**
     * @brief Check if vane heating is enabled
     * @return true if heating is enabled
     */
    bool isHeaterEnabled() const { return heater_enabled_; }

    /**
     * @brief Get heater status
     * @param active Output true if heater is currently active
     * @param current_a Output heater current in amps
     * @return HALResult::SUCCESS if status is available
     */
    HALResult getHeaterStatus(bool& active, float& current_a) const;

    // ========== Statistics and Diagnostics ==========

    /**
     * @brief Get performance statistics
     * @return Current performance statistics
     */
    AoASensorPerformanceStats getPerformanceStats() const;

    /**
     * @brief Reset performance statistics
     */
    void resetPerformanceStats();

    /**
     * @brief Generate DO-178C/DO-254 compliance report
     * @return Report text for certification evidence
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Get number of active vanes
     * @return Number of configured and active vanes
     */
    uint8_t getActiveVaneCount() const { return config_.num_active_vanes; }

    /**
     * @brief Check vane health status
     * @param vane_index Vane index
     * @return true if vane is healthy and providing valid data
     */
    bool isVaneHealthy(uint8_t vane_index) const;

private:
    std::shared_ptr<ADCDriver> adc_driver_;
    AoASensorADCConfig config_;
    bool initialized_{false};
    bool heater_enabled_{false};

    // Vane configurations
    std::array<AoASensorChannelConfig, 4> vane_configs_;
    std::array<bool, 4> temperature_compensation_enabled_;

    // Cached measurements
    std::array<AoAMeasurement, 4> last_readings_;
    AoAMeasurement last_voted_result_;
    float current_temperature_c_{20.0f};

    // Rate of change tracking for validation
    std::array<float, 4> last_angles_deg_;
    std::chrono::steady_clock::time_point last_reading_time_;

    // Cross check state
    float last_cross_check_deviation_deg_{0.0f};
    bool last_cross_check_passed_{false};
    uint32_t consecutive_cross_check_failures_{0};

    // Self test timing
    std::chrono::steady_clock::time_point last_self_test_time_;

    // Statistics
    AoASensorPerformanceStats stats_;

    // Mutex for thread safety
    mutable std::mutex mutex_;

    // ========== Internal Methods ==========

    /**
     * @brief Read and convert an AoA vane channel
     */
    HALResult readAoAChannel(
        const AoASensorChannelConfig& channel_config,
        AoAMeasurement& result);

    /**
     * @brief Apply calibration polynomial to voltage
     */
    float applyCalibration(
        float voltage_v,
        const std::array<float, AoASensorChannelConfig::MAX_POLYNOMIAL_ORDER>& coefficients) const;

    /**
     * @brief Apply temperature compensation to angle
     */
    float applyTemperatureCompensation(
        float angle_deg,
        float reference_temp_c,
        float current_temp_c,
        float temp_coefficient_deg_per_c) const;

    /**
     * @brief Convert transducer voltage to angle
     */
    float convertVoltageToAngle(
        float voltage_v,
        const AoASensorChannelConfig& config) const;

    /**
     * @brief Calculate measurement uncertainty
     */
    float calculateUncertainty(
        const AoASensorChannelConfig& config,
        float angle_deg,
        float temperature_c) const;

    /**
     * @brief Validate AoA reading is reasonable
     */
    bool validateAoAReading(
        float angle_deg,
        const AoASensorChannelConfig& config) const;

    /**
     * @brief Validate rate of change is within limits
     */
    bool validateRateOfChange(
        float current_angle_deg,
        float previous_angle_deg,
        float delta_time_sec,
        float rate_limit_deg_per_sec) const;

    /**
     * @brief Perform cross check between vanes
     */
    bool performCrossCheck(
        const AoAMeasurement& vane1,
        const AoAMeasurement& vane2,
        float& deviation_deg) const;

    /**
     * @brief Compute voted/fused AoA from multiple vanes
     */
    void computeVotedAoA(
        const std::array<AoAMeasurement, 4>& measurements,
        uint8_t num_vanes,
        AoAMeasurement& voted_result);

    /**
     * @brief Update performance statistics
     */
    void updateStatistics(const AoAMeasurement& measurement, float latency_us);

    /**
     * @brief Test individual vane for self test
     */
    void testVane(
        uint8_t vane_index,
        AoASensorSelfTestResult::VaneTestResult& result);
};

/**
 * @brief Factory for creating AoA sensor ADC interfaces
 */
class AoASensorADCFactory {
public:
    /**
     * @brief Create a standard dual vane AoA sensor interface
     *
     * Creates an interface configured for dual redundant AoA vanes
     * per FR-SIF-04 requirement for DAL A applications.
     *
     * @param adc_id ADC peripheral to use
     * @param simulation_mode true for simulation/testing
     * @return Configured AoA sensor interface
     */
    static std::unique_ptr<AoASensorADCInterface> createDualVaneInterface(
        uint8_t adc_id = 0,
        bool simulation_mode = false);

    /**
     * @brief Create a triple redundant AoA sensor interface
     *
     * Creates an interface with three AoA vanes for maximum
     * redundancy and voting capability.
     *
     * @param adc_id ADC peripheral to use
     * @param simulation_mode true for simulation/testing
     * @return Configured AoA sensor interface
     */
    static std::unique_ptr<AoASensorADCInterface> createTripleVaneInterface(
        uint8_t adc_id = 0,
        bool simulation_mode = false);

    /**
     * @brief Create a standard configuration for potentiometer vane sensors
     * @return Standard potentiometer vane configuration
     */
    static AoASensorADCConfig createPotentiometerVaneConfig();

    /**
     * @brief Create a configuration for RVDT vane sensors
     * @return RVDT vane configuration
     */
    static AoASensorADCConfig createRVDTVaneConfig();

    /**
     * @brief Create a vane channel configuration for specific transducer type
     * @param transducer_type Transducer type
     * @param vane_position Physical vane position
     * @param adc_channel ADC channel assignment
     * @return Configured vane channel
     */
    static AoASensorChannelConfig createVaneChannelConfig(
        AoATransducerType transducer_type,
        AoAVanePosition vane_position,
        uint8_t adc_channel);
};

} // namespace hal
} // namespace autopilot
