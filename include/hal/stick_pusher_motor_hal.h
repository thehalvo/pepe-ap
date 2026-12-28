#pragma once

#include "hal_types.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace autopilot {
namespace hal {

enum class StickPusherActuatorType : uint8_t {
    ELECTROMECHANICAL_LINEAR = 0,
    ELECTROHYDRAULIC_SERVO = 1
};

struct StickPusherControllerRegisters {
    volatile uint32_t CTRL;
    volatile uint32_t STATUS;
    volatile uint32_t FORCE_COMMAND;
    volatile uint32_t POSITION_COMMAND;
    volatile uint32_t FORCE_LIMIT;
    volatile uint32_t POSITION_LIMIT;
    volatile uint32_t FORCE_FEEDBACK;
    volatile uint32_t POSITION_FEEDBACK;
    volatile uint32_t PILOT_FORCE_FEEDBACK;
    volatile uint32_t CURRENT_SENSE;
    volatile uint32_t TEMPERATURE;
    volatile uint32_t FAULT_STATUS;
    volatile uint32_t FAULT_CLEAR;
    volatile uint32_t INTERLOCK;
    volatile uint32_t WATCHDOG;
    volatile uint32_t DAMPING;
    volatile uint32_t CENTERING_FORCE;
    volatile uint32_t BREAKOUT_FORCE;
    volatile uint32_t STALL_FORCE_INCREASE;
    volatile uint32_t BUFFET_AMPLITUDE;
    volatile uint32_t BUFFET_FREQUENCY;
    volatile uint32_t RESERVED[9];
};

namespace StickPusherControlBits {
    constexpr uint32_t ENABLE = (1U << 0);
    constexpr uint32_t FORCE_MODE = (1U << 1);
    constexpr uint32_t POSITION_MODE = (1U << 2);
    constexpr uint32_t CURRENT_LIMIT_ENABLE = (1U << 3);
    constexpr uint32_t TEMPERATURE_MONITOR_ENABLE = (1U << 4);
    constexpr uint32_t INTERLOCK_ENABLE = (1U << 5);
    constexpr uint32_t SOFT_START_ENABLE = (1U << 6);
    constexpr uint32_t FAULT_RESET = (1U << 7);
    constexpr uint32_t WATCHDOG_ENABLE = (1U << 8);
}

namespace StickPusherStatusBits {
    constexpr uint32_t READY = (1U << 0);
    constexpr uint32_t ACTIVE = (1U << 1);
    constexpr uint32_t AT_FORCE = (1U << 2);
    constexpr uint32_t AT_POSITION = (1U << 3);
    constexpr uint32_t FAULT_ACTIVE = (1U << 4);
    constexpr uint32_t INTERLOCK_OPEN = (1U << 5);
    constexpr uint32_t PILOT_OVERRIDE = (1U << 6);
    constexpr uint32_t FEEDBACK_VALID = (1U << 7);
    constexpr uint32_t CHANNEL_HEALTHY = (1U << 8);
}

namespace StickPusherFaultBits {
    constexpr uint32_t OVERCURRENT = (1U << 0);
    constexpr uint32_t OVERTEMPERATURE = (1U << 1);
    constexpr uint32_t POSITION_SENSOR = (1U << 2);
    constexpr uint32_t FORCE_SENSOR = (1U << 3);
    constexpr uint32_t PILOT_FORCE_SENSOR = (1U << 4);
    constexpr uint32_t ACTUATOR_JAM = (1U << 5);
    constexpr uint32_t INTERLOCK = (1U << 6);
    constexpr uint32_t COMMUNICATION = (1U << 7);
    constexpr uint32_t UNDERVOLTAGE = (1U << 8);
    constexpr uint32_t DRIVER = (1U << 9);
    constexpr uint32_t WATCHDOG = (1U << 10);
}

struct StickPusherMotorConfig {
    StickPusherActuatorType actuator_type{StickPusherActuatorType::ELECTROMECHANICAL_LINEAR};
    uintptr_t controller_base_address{0};
    uintptr_t redundant_controller_base_address{0};

    uint32_t command_resolution{1000};
    float maximum_force{1.0F};
    float minimum_position_deg{-35.0F};
    float maximum_position_deg{35.0F};
    float maximum_current_amps{12.0F};
    float maximum_temperature_celsius{90.0F};

    uint32_t startup_delay_ms{25};
    uint32_t command_timeout_ms{100};
    uint32_t continuous_bit_period_ms{1000};
    bool enable_redundant_channel{true};
};

struct StickPusherFeedback {
    float position_deg{0.0F};
    float position_rate_deg_per_second{0.0F};
    float force_normalized{0.0F};
    float pilot_force_normalized{0.0F};
    float current_amps{0.0F};
    float temperature_celsius{25.0F};
    bool actuator_enabled{false};
    bool position_valid{false};
    bool force_valid{false};
    bool pilot_force_valid{false};
    bool interlock_closed{false};
    uint32_t fault_code{0};
    std::chrono::steady_clock::time_point timestamp{};
    bool pilot_override_active{false};
};

struct StickPusherBITResult {
    enum class TestType {
        POWER_ON_SELF_TEST,
        CONTINUOUS_BIT,
        INITIATED_BIT,
        ACTUATOR_RESPONSE_TEST
    };

    TestType test_type{TestType::POWER_ON_SELF_TEST};
    bool passed{false};
    std::chrono::steady_clock::time_point timestamp{};
    uint32_t test_duration_us{0};

    bool controller_registers_ok{false};
    bool position_sensor_ok{false};
    bool force_sensor_ok{false};
    bool pilot_force_sensor_ok{false};
    bool current_sense_ok{false};
    bool temperature_sense_ok{false};
    bool interlock_circuit_ok{false};
    bool actuator_response_ok{false};
    bool redundant_channel_ok{false};
    std::string failure_description;
};

using StickPusherFaultCallback =
    std::function<void(uint32_t fault_code, const std::string& description)>;
using StickPusherOverrideCallback = std::function<void(bool override_active)>;

class StickPusherMotorHAL {
public:
    virtual ~StickPusherMotorHAL() = default;

    virtual HALResult initialize(const StickPusherMotorConfig& config) = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;
    virtual bool isInitialized() const = 0;

    virtual HALResult enableActuator() = 0;
    virtual HALResult disableActuator() = 0;
    virtual bool isActuatorEnabled() const = 0;

    virtual HALResult setForceCommand(float force_normalized) = 0;
    virtual float getForceCommand() const = 0;
    virtual HALResult configureForceFeedback(float damping_coefficient,
                                             float centering_force,
                                             float breakout_force,
                                             float stall_warning_force_increase,
                                             float buffet_amplitude,
                                             float buffet_frequency_hz) = 0;

    virtual HALResult readFeedback(StickPusherFeedback& feedback) = 0;
    virtual float readPilotForce() = 0;
    virtual float readActuatorCurrent() = 0;
    virtual float readActuatorTemperature() = 0;
    virtual bool isInterlockClosed() const = 0;
    virtual HALResult clearFaults() = 0;
    virtual uint32_t getFaultCode() const = 0;

    virtual HALResult executePowerOnSelfTest(StickPusherBITResult& result) = 0;
    virtual HALResult executeContinuousBIT(StickPusherBITResult& result) = 0;
    virtual HALResult executeInitiatedBIT(StickPusherBITResult& result) = 0;
    virtual HALResult testActuatorResponse(StickPusherBITResult& result) = 0;

    virtual void setFaultCallback(StickPusherFaultCallback callback) = 0;
    virtual void setOverrideCallback(StickPusherOverrideCallback callback) = 0;

    virtual HALResult switchToRedundantChannel() = 0;
    virtual bool isRedundantChannelActive() const = 0;
    virtual HALState getState() const = 0;
    virtual std::chrono::milliseconds getTimeSinceLastSelfTest() const = 0;
    virtual std::string generateComplianceReport() const = 0;

    HALResult enableMotorDriver() { return enableActuator(); }
    HALResult disableMotorDriver() { return disableActuator(); }
    bool isMotorDriverEnabled() const { return isActuatorEnabled(); }
    HALResult setForce(float force_normalized) { return setForceCommand(force_normalized); }
    HALResult switchToRedundantDriver() { return switchToRedundantChannel(); }
    bool isRedundantDriverActive() const { return isRedundantChannelActive(); }
};

class StickPusherMotorHALImpl : public StickPusherMotorHAL {
public:
    StickPusherMotorHALImpl();
    ~StickPusherMotorHALImpl() override;

    StickPusherMotorHALImpl(const StickPusherMotorHALImpl&) = delete;
    StickPusherMotorHALImpl& operator=(const StickPusherMotorHALImpl&) = delete;

    HALResult initialize(const StickPusherMotorConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;
    bool isInitialized() const override;

    HALResult enableActuator() override;
    HALResult disableActuator() override;
    bool isActuatorEnabled() const override;

    HALResult setForceCommand(float force_normalized) override;
    float getForceCommand() const override;
    HALResult configureForceFeedback(float damping_coefficient,
                                     float centering_force,
                                     float breakout_force,
                                     float stall_warning_force_increase,
                                     float buffet_amplitude,
                                     float buffet_frequency_hz) override;

    HALResult readFeedback(StickPusherFeedback& feedback) override;
    float readPilotForce() override;
    float readActuatorCurrent() override;
    float readActuatorTemperature() override;
    bool isInterlockClosed() const override;
    HALResult clearFaults() override;
    uint32_t getFaultCode() const override;

    HALResult executePowerOnSelfTest(StickPusherBITResult& result) override;
    HALResult executeContinuousBIT(StickPusherBITResult& result) override;
    HALResult executeInitiatedBIT(StickPusherBITResult& result) override;
    HALResult testActuatorResponse(StickPusherBITResult& result) override;

    void setFaultCallback(StickPusherFaultCallback callback) override;
    void setOverrideCallback(StickPusherOverrideCallback callback) override;

    HALResult switchToRedundantChannel() override;
    bool isRedundantChannelActive() const override;
    HALState getState() const override;
    std::chrono::milliseconds getTimeSinceLastSelfTest() const override;
    std::string generateComplianceReport() const override;

    void setSimulationMode(bool enable);
    bool isSimulationMode() const;

private:
    struct Impl;
    std::unique_ptr<Impl> pImpl_;

    bool validateConfig(const StickPusherMotorConfig& config) const;
    bool testControllerRegistersLocked();
    bool testFeedbackSensorsLocked(StickPusherBITResult& result);
    bool testCurrentAndTemperatureLocked(StickPusherBITResult& result);
    bool testInterlockLocked();
    bool testRedundantChannelLocked();
    bool testActuatorResponseLocked();
    void checkFaultsLocked(uint32_t fault_code,
                           StickPusherFaultCallback& callback,
                           std::string& description);
    StickPusherFeedback readFeedbackLocked();
    void writeZeroOutputLocked();
};

class StickPusherMotorHALFactory {
public:
    static std::unique_ptr<StickPusherMotorHAL> createMotorHAL(
        HardwarePlatform platform,
        bool simulation_mode = false);

    static StickPusherMotorConfig getDefaultConfig(
        StickPusherActuatorType actuator_type);

    static bool isPlatformSupported(HardwarePlatform platform);
};

} // namespace hal
} // namespace autopilot
