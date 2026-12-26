#pragma once

#include "hal_types.h"
#include "hal_base.h"
#include "hardware_timer.h"
#include "adc_driver.h"
#include <memory>
#include <chrono>
#include <functional>
#include <atomic>

namespace autopilot {
namespace hal {

/**
 * @brief Motor driver type for stick shaker actuation
 *
 * Different motor types require different drive signals and feedback mechanisms.
 */
enum class StickShakerMotorType : uint8_t {
    ERM_DC_MOTOR = 0,       // Eccentric Rotating Mass DC motor
    LRA_LINEAR = 1,         // Linear Resonant Actuator
    BRUSHLESS_DC = 2,       // Brushless DC motor with encoder
    STEPPER_WITH_ECCENTRIC = 3  // Stepper motor with eccentric mass
};

/**
 * @brief Vibration sensor type for feedback measurement
 */
enum class VibrationSensorType : uint8_t {
    ACCELEROMETER_MEMS = 0,     // MEMS accelerometer
    PIEZOELECTRIC = 1,          // Piezoelectric vibration sensor
    BACK_EMF = 2,               // Motor back EMF sensing
    ENCODER_VELOCITY = 3        // Encoder based velocity sensing
};

/**
 * @brief Motor driver register map for direct hardware access
 *
 * Memory mapped registers for motor controller peripheral.
 * Register offsets are platform specific and configured via BSP.
 */
struct MotorControllerRegisters {
    volatile uint32_t CTRL;             // Control register
    volatile uint32_t STATUS;           // Status register
    volatile uint32_t PWM_PERIOD;       // PWM period register
    volatile uint32_t PWM_DUTY;         // PWM duty cycle register
    volatile uint32_t PWM_DEADTIME;     // PWM dead time for H bridge
    volatile uint32_t CURRENT_LIMIT;    // Current limit threshold
    volatile uint32_t CURRENT_SENSE;    // Current sense ADC value
    volatile uint32_t TEMPERATURE;      // Driver temperature
    volatile uint32_t FAULT_STATUS;     // Fault status flags
    volatile uint32_t FAULT_CLEAR;      // Fault clear register
    volatile uint32_t INTERLOCK;        // Safety interlock status
    volatile uint32_t BRAKE;            // Motor brake control
    volatile uint32_t RESERVED[4];      // Reserved for alignment
};

/**
 * @brief Motor controller control register bit definitions
 */
namespace MotorCtrlBits {
    constexpr uint32_t ENABLE           = (1U << 0);    // Motor driver enable
    constexpr uint32_t DIRECTION        = (1U << 1);    // Motor direction
    constexpr uint32_t PWM_MODE         = (1U << 2);    // PWM mode enable
    constexpr uint32_t BRAKE_ENABLE     = (1U << 3);    // Dynamic brake enable
    constexpr uint32_t CURRENT_LIMIT_EN = (1U << 4);    // Current limit enable
    constexpr uint32_t SOFT_START       = (1U << 5);    // Soft start enable
    constexpr uint32_t INTERLOCK_EN     = (1U << 6);    // Safety interlock enable
    constexpr uint32_t FAULT_RESET      = (1U << 7);    // Fault reset
    constexpr uint32_t TEMP_MONITOR_EN  = (1U << 8);    // Temperature monitoring
}

/**
 * @brief Motor controller status register bit definitions
 */
namespace MotorStatusBits {
    constexpr uint32_t RUNNING          = (1U << 0);    // Motor running
    constexpr uint32_t AT_SPEED         = (1U << 1);    // At target speed
    constexpr uint32_t RAMPING          = (1U << 2);    // Speed ramping active
    constexpr uint32_t OVERCURRENT      = (1U << 3);    // Overcurrent condition
    constexpr uint32_t OVERTEMP         = (1U << 4);    // Over temperature
    constexpr uint32_t INTERLOCK_OPEN   = (1U << 5);    // Safety interlock open
    constexpr uint32_t FAULT_ACTIVE     = (1U << 6);    // Fault condition active
    constexpr uint32_t READY            = (1U << 7);    // Driver ready
}

/**
 * @brief Motor controller fault register bit definitions
 */
namespace MotorFaultBits {
    constexpr uint32_t OVERCURRENT_TRIP = (1U << 0);    // Overcurrent trip latched
    constexpr uint32_t OVERTEMP_TRIP    = (1U << 1);    // Over temperature trip
    constexpr uint32_t SHORT_CIRCUIT    = (1U << 2);    // Short circuit detected
    constexpr uint32_t OPEN_LOAD        = (1U << 3);    // Open load / no motor
    constexpr uint32_t UNDERVOLTAGE     = (1U << 4);    // Supply undervoltage
    constexpr uint32_t OVERVOLTAGE      = (1U << 5);    // Supply overvoltage
    constexpr uint32_t DRIVER_FAULT     = (1U << 6);    // Driver IC internal fault
    constexpr uint32_t COMM_ERROR       = (1U << 7);    // Communication error
}

/**
 * @brief Configuration for stick shaker motor hardware
 */
struct StickShakerMotorConfig {
    StickShakerMotorType motor_type;
    VibrationSensorType sensor_type;

    uintptr_t motor_controller_base_address;
    uintptr_t vibration_sensor_base_address;

    uint32_t pwm_frequency_hz;
    uint32_t max_pwm_duty_permille;
    uint32_t min_pwm_duty_permille;

    uint32_t adc_channel_vibration;
    uint32_t adc_channel_current;
    uint32_t adc_channel_temperature;

    GPIOPin enable_pin;
    GPIOPin direction_pin;
    GPIOPin brake_pin;
    GPIOPin interlock_input_pin;
    GPIOPin fault_output_pin;

    float max_current_amps;
    float max_temperature_celsius;
    float nominal_voltage;

    uint32_t startup_delay_ms;
    uint32_t soft_start_ramp_ms;
    uint32_t soft_stop_ramp_ms;

    InterruptPriority irq_priority;
    DMAChannel dma_channel;
    TimerChannel timer_channel;

    bool enable_redundant_driver;
    uintptr_t redundant_controller_base_address;
};

/**
 * @brief Vibration measurement result from sensor
 */
struct VibrationMeasurement {
    float amplitude;                    // Measured amplitude 0.0 to 1.0
    float frequency_hz;                 // Measured frequency in Hz
    float rms_value;                    // RMS vibration level
    float peak_value;                   // Peak vibration value
    std::chrono::steady_clock::time_point timestamp;
    bool valid;
    uint32_t sample_count;
};

/**
 * @brief Motor driver status information
 */
struct MotorDriverStatus {
    bool enabled;
    bool running;
    bool at_target_speed;
    bool fault_active;
    uint32_t fault_code;
    float current_amps;
    float temperature_celsius;
    float pwm_duty_percent;
    float actual_frequency_hz;
    bool interlock_engaged;
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief BIT result for motor and sensor subsystem
 */
struct StickShakerBITResult {
    enum class TestType {
        POWER_ON_SELF_TEST,
        CONTINUOUS_BIT,
        INITIATED_BIT,
        MOTOR_RESPONSE_TEST,
        SENSOR_CALIBRATION_CHECK,
        INTERLOCK_TEST
    };

    TestType test_type;
    bool passed;
    std::chrono::steady_clock::time_point timestamp;
    uint32_t test_duration_us;

    bool motor_control_ok;
    bool motor_response_ok;
    bool vibration_sensor_ok;
    bool current_sense_ok;
    bool temperature_sense_ok;
    bool interlock_circuit_ok;
    bool redundant_driver_ok;

    float measured_frequency_error_percent;
    float measured_amplitude_error_percent;
    float motor_impedance_ohms;

    std::string failure_description;
};

/**
 * @brief Callback types for stick shaker hardware events
 */
using MotorFaultCallback = std::function<void(uint32_t fault_code, const std::string& description)>;
using VibrationCallback = std::function<void(const VibrationMeasurement& measurement)>;
using InterlockCallback = std::function<void(bool interlock_engaged)>;

/**
 * @brief Stick Shaker Motor HAL Interface
 *
 * Hardware abstraction layer for stick shaker motor driver and vibration
 * sensor feedback. Provides direct hardware register access while maintaining
 * portability across different platforms.
 *
 * This interface supports:
 * - PWM based motor speed control
 * - Real time vibration sensing via accelerometer or piezo sensor
 * - Current and temperature monitoring
 * - Safety interlocks and fault detection
 * - DO-178C compliant Built In Test capabilities
 *
 * @requirement [IR-SP-03] Interface with the stick shaker mechanism
 * @requirement [SR-SIF-04] Built in self tests at power up
 * @requirement [SR-SIF-05] Periodic built in tests during operation
 *
 * DAL: A (catastrophic failure condition for stall warning system)
 */
class StickShakerMotorHAL {
public:
    virtual ~StickShakerMotorHAL() = default;
    virtual bool isSimulationMode() const = 0;

    /**
     * @brief Initialize motor driver and vibration sensor hardware
     * @param config Hardware configuration
     * @return HALResult::SUCCESS on successful initialization
     */
    virtual HALResult initialize(const StickShakerMotorConfig& config) = 0;

    /**
     * @brief Shutdown motor driver and release hardware resources
     * @return HALResult::SUCCESS on successful shutdown
     */
    virtual HALResult shutdown() = 0;

    /**
     * @brief Reset motor driver to initial state
     * @return HALResult::SUCCESS on successful reset
     */
    virtual HALResult reset() = 0;

    /**
     * @brief Check if hardware is initialized
     * @return true if initialized and ready
     */
    virtual bool isInitialized() const = 0;

    /**
     * @brief Enable motor driver output stage
     * @return HALResult::SUCCESS if driver enabled
     */
    virtual HALResult enableMotorDriver() = 0;

    /**
     * @brief Disable motor driver output stage
     * @return HALResult::SUCCESS if driver disabled
     */
    virtual HALResult disableMotorDriver() = 0;

    /**
     * @brief Check if motor driver is enabled
     * @return true if driver output stage is enabled
     */
    virtual bool isMotorDriverEnabled() const = 0;

    /**
     * @brief Set motor speed via PWM duty cycle
     * @param duty_permille Duty cycle in permille (0 to 1000)
     * @return HALResult::SUCCESS if duty cycle set
     */
    virtual HALResult setMotorDuty(uint32_t duty_permille) = 0;

    /**
     * @brief Get current motor duty cycle
     * @return Current duty cycle in permille
     */
    virtual uint32_t getMotorDuty() const = 0;

    /**
     * @brief Set motor vibration frequency
     * @param frequency_hz Target frequency in Hz
     * @return HALResult::SUCCESS if frequency set
     */
    virtual HALResult setVibrationFrequency(float frequency_hz) = 0;

    /**
     * @brief Get current vibration frequency setting
     * @return Current frequency in Hz
     */
    virtual float getVibrationFrequency() const = 0;

    /**
     * @brief Set motor direction
     * @param forward true for forward, false for reverse
     * @return HALResult::SUCCESS if direction set
     */
    virtual HALResult setMotorDirection(bool forward) = 0;

    /**
     * @brief Engage motor brake
     * @return HALResult::SUCCESS if brake engaged
     */
    virtual HALResult engageBrake() = 0;

    /**
     * @brief Release motor brake
     * @return HALResult::SUCCESS if brake released
     */
    virtual HALResult releaseBrake() = 0;

    /**
     * @brief Read vibration sensor
     * @param measurement Output measurement structure
     * @return HALResult::SUCCESS if measurement valid
     */
    virtual HALResult readVibrationSensor(VibrationMeasurement& measurement) = 0;

    /**
     * @brief Start continuous vibration monitoring
     * @param sample_rate_hz Sample rate for monitoring
     * @return HALResult::SUCCESS if monitoring started
     */
    virtual HALResult startVibrationMonitoring(uint32_t sample_rate_hz) = 0;

    /**
     * @brief Stop continuous vibration monitoring
     * @return HALResult::SUCCESS if monitoring stopped
     */
    virtual HALResult stopVibrationMonitoring() = 0;

    /**
     * @brief Get motor driver status
     * @param status Output status structure
     * @return HALResult::SUCCESS if status retrieved
     */
    virtual HALResult getMotorStatus(MotorDriverStatus& status) = 0;

    /**
     * @brief Read motor current
     * @return Motor current in amps
     */
    virtual float readMotorCurrent() = 0;

    /**
     * @brief Read motor driver temperature
     * @return Temperature in celsius
     */
    virtual float readDriverTemperature() = 0;

    /**
     * @brief Check safety interlock state
     * @return true if interlock allows motor operation
     */
    virtual bool isInterlockClosed() const = 0;

    /**
     * @brief Clear latched fault conditions
     * @return HALResult::SUCCESS if faults cleared
     */
    virtual HALResult clearFaults() = 0;

    /**
     * @brief Get current fault code
     * @return Fault code bitmap
     */
    virtual uint32_t getFaultCode() const = 0;

    /**
     * @brief Execute power on self test
     * @param result Output test result
     * @return HALResult::SUCCESS if test completed
     */
    virtual HALResult executePowerOnSelfTest(StickShakerBITResult& result) = 0;

    /**
     * @brief Execute continuous built in test
     * @param result Output test result
     * @return HALResult::SUCCESS if test completed
     */
    virtual HALResult executeContinuousBIT(StickShakerBITResult& result) = 0;

    /**
     * @brief Execute initiated built in test
     * @param result Output test result
     * @return HALResult::SUCCESS if test completed
     */
    virtual HALResult executeInitiatedBIT(StickShakerBITResult& result) = 0;

    /**
     * @brief Test motor response to command
     * @param result Output test result
     * @return HALResult::SUCCESS if test completed
     */
    virtual HALResult testMotorResponse(StickShakerBITResult& result) = 0;

    /**
     * @brief Set motor fault callback
     * @param callback Function to call on fault
     */
    virtual void setFaultCallback(MotorFaultCallback callback) = 0;

    /**
     * @brief Set vibration measurement callback
     * @param callback Function to call on new measurement
     */
    virtual void setVibrationCallback(VibrationCallback callback) = 0;

    /**
     * @brief Set interlock state change callback
     * @param callback Function to call on interlock change
     */
    virtual void setInterlockCallback(InterlockCallback callback) = 0;

    /**
     * @brief Switch to redundant motor driver
     * @return HALResult::SUCCESS if switchover completed
     */
    virtual HALResult switchToRedundantDriver() = 0;

    /**
     * @brief Check if using redundant driver
     * @return true if redundant driver is active
     */
    virtual bool isRedundantDriverActive() const = 0;

    /**
     * @brief Get HAL state
     * @return Current HAL state
     */
    virtual HALState getState() const = 0;

    /**
     * @brief Get time since last self test
     * @return Duration since last test
     */
    virtual std::chrono::milliseconds getTimeSinceLastSelfTest() const = 0;

    /**
     * @brief Generate compliance report for certification
     * @return Formatted compliance report
     */
    virtual std::string generateComplianceReport() const = 0;
};

/**
 * @brief Platform specific implementation of stick shaker motor HAL
 *
 * Provides direct register access to motor controller hardware.
 * Implements all DO-178C BIT requirements.
 */
class StickShakerMotorHALImpl : public StickShakerMotorHAL {
public:
    StickShakerMotorHALImpl();
    explicit StickShakerMotorHALImpl(std::unique_ptr<ADCDriver> vibration_adc);
    ~StickShakerMotorHALImpl() override;

    StickShakerMotorHALImpl(const StickShakerMotorHALImpl&) = delete;
    StickShakerMotorHALImpl& operator=(const StickShakerMotorHALImpl&) = delete;

    HALResult initialize(const StickShakerMotorConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;
    bool isInitialized() const override;

    HALResult enableMotorDriver() override;
    HALResult disableMotorDriver() override;
    bool isMotorDriverEnabled() const override;

    HALResult setMotorDuty(uint32_t duty_permille) override;
    uint32_t getMotorDuty() const override;
    HALResult setVibrationFrequency(float frequency_hz) override;
    float getVibrationFrequency() const override;
    HALResult setMotorDirection(bool forward) override;

    HALResult engageBrake() override;
    HALResult releaseBrake() override;

    HALResult readVibrationSensor(VibrationMeasurement& measurement) override;
    HALResult startVibrationMonitoring(uint32_t sample_rate_hz) override;
    HALResult stopVibrationMonitoring() override;

    HALResult getMotorStatus(MotorDriverStatus& status) override;
    float readMotorCurrent() override;
    float readDriverTemperature() override;

    bool isInterlockClosed() const override;
    HALResult clearFaults() override;
    uint32_t getFaultCode() const override;

    HALResult executePowerOnSelfTest(StickShakerBITResult& result) override;
    HALResult executeContinuousBIT(StickShakerBITResult& result) override;
    HALResult executeInitiatedBIT(StickShakerBITResult& result) override;
    HALResult testMotorResponse(StickShakerBITResult& result) override;

    void setFaultCallback(MotorFaultCallback callback) override;
    void setVibrationCallback(VibrationCallback callback) override;
    void setInterlockCallback(InterlockCallback callback) override;

    HALResult switchToRedundantDriver() override;
    bool isRedundantDriverActive() const override;

    HALState getState() const override;
    std::chrono::milliseconds getTimeSinceLastSelfTest() const override;
    std::string generateComplianceReport() const override;

    void setSimulationMode(bool enable);
    bool isSimulationMode() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> pImpl_;

    bool testMotorControlRegisters();
    HALResult readVibrationSensorLocked(VibrationMeasurement& measurement);
    bool testVibrationSensor();
    bool testCurrentSensor();
    bool testTemperatureSensor();
    bool testInterlockCircuit();
    bool testMotorResponseBrief();
    bool testRedundantDriver();
    void checkForFaults();
};

/**
 * @brief Factory for creating stick shaker motor HAL instances
 */
class StickShakerMotorHALFactory {
public:
    /**
     * @brief Create motor HAL for specified platform
     * @param platform Target hardware platform
     * @param simulation_mode true to create simulation mode instance
     * @return Unique pointer to motor HAL
     */
    static std::unique_ptr<StickShakerMotorHAL> createMotorHAL(
        HardwarePlatform platform,
        bool simulation_mode = false);

    /**
     * @brief Get default configuration for motor type
     * @param motor_type Target motor type
     * @return Default configuration
     */
    static StickShakerMotorConfig getDefaultConfig(StickShakerMotorType motor_type);

    /**
     * @brief Check if platform supports stick shaker motor
     * @param platform Target platform
     * @return true if platform is supported
     */
    static bool isPlatformSupported(HardwarePlatform platform);
};

} // namespace hal
} // namespace autopilot
