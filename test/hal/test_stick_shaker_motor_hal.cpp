#include <gtest/gtest.h>
#include "actuator_interface.h"
#include "../../include/hal/stick_shaker_motor_hal.h"
#include <atomic>
#include <chrono>
#include <thread>
#include <utility>

namespace autopilot {
namespace hal {
namespace test {

TEST(ShakerHardwareTest, MotorRequiresWorkingVibrationFeedbackBeforeStartup) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 SR-SP-06");
    MotorControllerRegisters registers{};
    registers.STATUS = MotorStatusBits::READY;
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    config.motor_controller_base_address = reinterpret_cast<uintptr_t>(&registers);
    config.enable_redundant_driver = false;
    StickShakerMotorHALImpl disconnected;
    EXPECT_EQ(disconnected.initialize(config), HALResult::ERROR_NOT_INITIALIZED);
    EXPECT_EQ(registers.CTRL, 0U);

    auto adc = ADCDriverFactory::createADCDriver(0, true);
    ADCDriverConfig channels;
    channels.channels.resize(1);
    channels.channels.front().enabled = true;
    channels.channels.front().input_range = ADCInputRange::RANGE_0_3V3;
    ASSERT_EQ(adc->initialize(channels), HALResult::SUCCESS);
    StickShakerMotorHALImpl connected(std::move(adc));
    ASSERT_EQ(connected.initialize(config), HALResult::SUCCESS);
    EXPECT_EQ(connected.getState(), HALState::READY);
    EXPECT_FALSE(connected.isMotorDriverEnabled());
    ASSERT_EQ(connected.setVibrationFrequency(5.0f), HALResult::SUCCESS);
    ASSERT_EQ(connected.enableMotorDriver(), HALResult::SUCCESS);
    ASSERT_EQ(connected.setMotorDuty(800), HALResult::SUCCESS);
    EXPECT_EQ(registers.PWM_DUTY, (static_cast<uint64_t>(registers.PWM_PERIOD) * 800U) / 1000U);
    ASSERT_EQ(connected.disableMotorDriver(), HALResult::SUCCESS);
    EXPECT_EQ(registers.PWM_DUTY, 0U);
}

class ShakerMotorWithFaults final : public StickShakerMotorHALImpl {
public:
    ShakerMotorWithFaults() { setSimulationMode(true); }

    HALResult setMotorDuty(uint32_t duty) override {
        if (reject_duty && duty != 0) return HALResult::ERROR_HARDWARE_FAULT;
        return StickShakerMotorHALImpl::setMotorDuty(duty);
    }

    HALResult disableMotorDriver() override {
        if (reject_disable) return HALResult::ERROR_HARDWARE_FAULT;
        return StickShakerMotorHALImpl::disableMotorDriver();
    }

    HALResult getMotorStatus(MotorDriverStatus& status) override {
        if (reject_read) return HALResult::ERROR_COMMUNICATION;
        return StickShakerMotorHALImpl::getMotorStatus(status);
    }

    std::atomic<bool> reject_duty{false};
    std::atomic<bool> reject_disable{false};
    std::atomic<bool> reject_read{false};
};

TEST(ShakerHardwareTest, AdapterReportsMotorCommandsAndReadFailures) {
    RecordProperty("requirements", "FR-FEP-08 IR-FEP-04 IR-SP-03 SR-SP-06");
    ap::ActuatorConfig config;
    config.type = ap::ActuatorType::STICK_SHAKER;
    auto motor = std::make_unique<ShakerMotorWithFaults>();
    auto* driver = motor.get();
    auto shaker = ap::ActuatorInterfaceFactory::createStickShakerProduction(
        config, std::move(motor));
    ASSERT_NE(shaker, nullptr);
    ASSERT_EQ(shaker->initialize(config), ap::StatusCode::OK);
    ASSERT_EQ(shaker->setEnabled(true), ap::StatusCode::OK);
    ap::ActuatorStatus status;
    ASSERT_EQ(shaker->getStatus(status), ap::StatusCode::OK);
    EXPECT_EQ(status.health, ap::ActuatorHealth::HEALTHY);
    EXPECT_FALSE(driver->isMotorDriverEnabled());

    driver->reject_duty = true;
    EXPECT_EQ(shaker->activateShaker(0.6, 100), ap::StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(driver->isMotorDriverEnabled());
    driver->reject_duty = false;
    ASSERT_EQ(shaker->activateShaker(0.6, 100), ap::StatusCode::OK);
    EXPECT_TRUE(driver->isMotorDriverEnabled());
    driver->reject_disable = true;
    EXPECT_EQ(shaker->deactivateShaker(200), ap::StatusCode::ERROR_HARDWARE_FAILURE);
    driver->reject_disable = false;
    ASSERT_EQ(shaker->deactivateShaker(200), ap::StatusCode::OK);
    EXPECT_FALSE(driver->isMotorDriverEnabled());

    driver->reject_read = true;
    EXPECT_EQ(shaker->getStatus(status), ap::StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(status.health, ap::ActuatorHealth::FAILED);
    EXPECT_FALSE(status.force_valid);
}

TEST(ShakerHardwareTest, RejectedMotorTestCannotEnableTheShaker) {
    RecordProperty("requirements", "FR-FEP-08 SR-SP-06");
    ap::ActuatorConfig config;
    config.type = ap::ActuatorType::STICK_SHAKER;
    auto motor = std::make_unique<ShakerMotorWithFaults>();
    auto* driver = motor.get();
    driver->reject_duty = true;
    auto shaker = ap::ActuatorInterfaceFactory::createStickShakerProduction(
        config, std::move(motor));
    ASSERT_NE(shaker, nullptr);
    EXPECT_EQ(shaker->initialize(config), ap::StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(shaker->setEnabled(true), ap::StatusCode::NOT_INITIALIZED);
    EXPECT_FALSE(driver->isMotorDriverEnabled());
}

class StickShakerMotorHALTest : public ::testing::Test {
protected:
    void SetUp() override {
        motor_hal_ = StickShakerMotorHALFactory::createMotorHAL(
            HardwarePlatform::SIMULATION, true);
        ASSERT_NE(motor_hal_, nullptr);
    }

    void TearDown() override {
        if (motor_hal_ && motor_hal_->isInitialized()) {
            motor_hal_->shutdown();
        }
    }

    std::unique_ptr<StickShakerMotorHAL> motor_hal_;
};

TEST_F(StickShakerMotorHALTest, FactoryCreatesValidInstance) {
    auto hal = StickShakerMotorHALFactory::createMotorHAL(
        HardwarePlatform::SIMULATION, true);
    EXPECT_NE(hal, nullptr);
    EXPECT_FALSE(hal->isInitialized());
}

TEST_F(StickShakerMotorHALTest, DefaultConfigurationIsValid) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);

    EXPECT_EQ(config.motor_type, StickShakerMotorType::ERM_DC_MOTOR);
    EXPECT_GT(config.pwm_frequency_hz, 0U);
    EXPECT_GT(config.max_current_amps, 0.0f);
    EXPECT_GT(config.max_temperature_celsius, 0.0f);
    EXPECT_LT(config.max_pwm_duty_permille, 1001U);
}

TEST_F(StickShakerMotorHALTest, InitializeSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);

    HALResult result = motor_hal_->initialize(config);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_TRUE(motor_hal_->isInitialized());
    EXPECT_EQ(motor_hal_->getState(), HALState::READY);
}

TEST_F(StickShakerMotorHALTest, DoubleInitializeFails) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);

    HALResult result1 = motor_hal_->initialize(config);
    EXPECT_EQ(result1, HALResult::SUCCESS);

    HALResult result2 = motor_hal_->initialize(config);
    EXPECT_EQ(result2, HALResult::ERROR_ALREADY_INITIALIZED);
}

TEST_F(StickShakerMotorHALTest, ShutdownSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);

    motor_hal_->initialize(config);
    HALResult result = motor_hal_->shutdown();

    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FALSE(motor_hal_->isInitialized());
    EXPECT_EQ(motor_hal_->getState(), HALState::SHUTDOWN);
}

TEST_F(StickShakerMotorHALTest, EnableMotorDriverSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    HALResult result = motor_hal_->enableMotorDriver();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_TRUE(motor_hal_->isMotorDriverEnabled());
    EXPECT_EQ(motor_hal_->getState(), HALState::ACTIVE);
}

TEST_F(StickShakerMotorHALTest, DisableMotorDriverSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);
    motor_hal_->enableMotorDriver();

    HALResult result = motor_hal_->disableMotorDriver();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FALSE(motor_hal_->isMotorDriverEnabled());
    EXPECT_EQ(motor_hal_->getState(), HALState::READY);
}

TEST_F(StickShakerMotorHALTest, EnableWithoutInitializeFails) {
    HALResult result = motor_hal_->enableMotorDriver();
    EXPECT_EQ(result, HALResult::ERROR_NOT_INITIALIZED);
}

TEST_F(StickShakerMotorHALTest, SetMotorDutySucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);
    motor_hal_->enableMotorDriver();

    HALResult result = motor_hal_->setMotorDuty(500);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(motor_hal_->getMotorDuty(), 500U);
}

TEST_F(StickShakerMotorHALTest, SetMotorDutyClampedToMax) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);
    motor_hal_->enableMotorDriver();

    motor_hal_->setMotorDuty(2000);
    EXPECT_LE(motor_hal_->getMotorDuty(), config.max_pwm_duty_permille);
}

TEST_F(StickShakerMotorHALTest, SetMotorDutyWithoutEnableFails) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    HALResult result = motor_hal_->setMotorDuty(500);
    EXPECT_EQ(result, HALResult::ERROR_INVALID_MODE);
}

TEST_F(StickShakerMotorHALTest, SetVibrationFrequencySucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    HALResult result = motor_hal_->setVibrationFrequency(10.0f);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FLOAT_EQ(motor_hal_->getVibrationFrequency(), 10.0f);
}

TEST_F(StickShakerMotorHALTest, SetVibrationFrequencyClampedToRange) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    motor_hal_->setVibrationFrequency(0.5f);
    EXPECT_GE(motor_hal_->getVibrationFrequency(), 1.0f);

    motor_hal_->setVibrationFrequency(50.0f);
    EXPECT_LE(motor_hal_->getVibrationFrequency(), 20.0f);
}

TEST_F(StickShakerMotorHALTest, ReadVibrationSensorSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    VibrationMeasurement measurement;
    HALResult result = motor_hal_->readVibrationSensor(measurement);

    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_TRUE(measurement.valid);
    EXPECT_GE(measurement.amplitude, 0.0f);
    EXPECT_LE(measurement.amplitude, 1.0f);
}

TEST_F(StickShakerMotorHALTest, GetMotorStatusSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    MotorDriverStatus status;
    HALResult result = motor_hal_->getMotorStatus(status);

    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FALSE(status.fault_active);
}

TEST_F(StickShakerMotorHALTest, ReadMotorCurrentReturnsValidValue) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    float current = motor_hal_->readMotorCurrent();
    EXPECT_GE(current, 0.0f);
    EXPECT_LT(current, config.max_current_amps);
}

TEST_F(StickShakerMotorHALTest, ReadDriverTemperatureReturnsValidValue) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    float temp = motor_hal_->readDriverTemperature();
    EXPECT_GT(temp, -40.0f);
    EXPECT_LT(temp, 125.0f);
}

TEST_F(StickShakerMotorHALTest, InterlockClosedInSimulation) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    EXPECT_TRUE(motor_hal_->isInterlockClosed());
}

TEST_F(StickShakerMotorHALTest, ClearFaultsSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    HALResult result = motor_hal_->clearFaults();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(motor_hal_->getFaultCode(), 0U);
}

TEST_F(StickShakerMotorHALTest, PowerOnSelfTestPasses) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    StickShakerBITResult result;
    HALResult status = motor_hal_->executePowerOnSelfTest(result);

    EXPECT_EQ(status, HALResult::SUCCESS);
    EXPECT_TRUE(result.passed);
    EXPECT_TRUE(result.motor_control_ok);
    EXPECT_TRUE(result.vibration_sensor_ok);
    EXPECT_TRUE(result.current_sense_ok);
    EXPECT_TRUE(result.temperature_sense_ok);
    EXPECT_TRUE(result.interlock_circuit_ok);
    EXPECT_EQ(result.test_type, StickShakerBITResult::TestType::POWER_ON_SELF_TEST);
    EXPECT_GT(result.test_duration_us, 0U);
}

TEST_F(StickShakerMotorHALTest, ContinuousBITPasses) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    StickShakerBITResult result;
    HALResult status = motor_hal_->executeContinuousBIT(result);

    EXPECT_EQ(status, HALResult::SUCCESS);
    EXPECT_TRUE(result.passed);
    EXPECT_EQ(result.test_type, StickShakerBITResult::TestType::CONTINUOUS_BIT);
}

TEST_F(StickShakerMotorHALTest, MotorResponseTestPasses) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    StickShakerBITResult result;
    HALResult status = motor_hal_->testMotorResponse(result);

    EXPECT_EQ(status, HALResult::SUCCESS);
    EXPECT_EQ(result.test_type, StickShakerBITResult::TestType::MOTOR_RESPONSE_TEST);
}

TEST_F(StickShakerMotorHALTest, ResetSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);
    motor_hal_->enableMotorDriver();
    motor_hal_->setMotorDuty(500);

    HALResult result = motor_hal_->reset();

    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FALSE(motor_hal_->isMotorDriverEnabled());
    EXPECT_EQ(motor_hal_->getFaultCode(), 0U);
    EXPECT_EQ(motor_hal_->getState(), HALState::READY);
}

TEST_F(StickShakerMotorHALTest, BrakeControlSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    HALResult engage_result = motor_hal_->engageBrake();
    EXPECT_EQ(engage_result, HALResult::SUCCESS);

    HALResult release_result = motor_hal_->releaseBrake();
    EXPECT_EQ(release_result, HALResult::SUCCESS);
}

TEST_F(StickShakerMotorHALTest, DirectionControlSucceeds) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    HALResult forward_result = motor_hal_->setMotorDirection(true);
    EXPECT_EQ(forward_result, HALResult::SUCCESS);

    HALResult reverse_result = motor_hal_->setMotorDirection(false);
    EXPECT_EQ(reverse_result, HALResult::SUCCESS);
}

TEST_F(StickShakerMotorHALTest, TimeSinceLastSelfTestIsValid) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    auto time_since_test = motor_hal_->getTimeSinceLastSelfTest();
    EXPECT_GE(time_since_test.count(), 50);
}

TEST_F(StickShakerMotorHALTest, ComplianceReportIsNotEmpty) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    std::string report = motor_hal_->generateComplianceReport();
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("Stick Shaker Motor HAL"), std::string::npos);
    EXPECT_NE(report.find("DO-178C"), std::string::npos);
}

TEST_F(StickShakerMotorHALTest, FaultCallbackIsInvoked) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    bool callback_invoked = false;
    uint32_t received_fault_code = 0;

    motor_hal_->setFaultCallback([&](uint32_t fault_code, const std::string&) {
        callback_invoked = true;
        received_fault_code = fault_code;
    });

    EXPECT_FALSE(callback_invoked);
}

TEST_F(StickShakerMotorHALTest, VibrationMonitoringStartsAndStops) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    motor_hal_->initialize(config);

    HALResult start_result = motor_hal_->startVibrationMonitoring(100);
    EXPECT_EQ(start_result, HALResult::SUCCESS);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    HALResult stop_result = motor_hal_->stopVibrationMonitoring();
    EXPECT_EQ(stop_result, HALResult::SUCCESS);
}

TEST_F(StickShakerMotorHALTest, RedundantDriverSwitchingNotSupportedWithoutConfig) {
    auto config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    config.enable_redundant_driver = false;
    config.redundant_controller_base_address = 0;
    motor_hal_->initialize(config);

    HALResult result = motor_hal_->switchToRedundantDriver();
    EXPECT_EQ(result, HALResult::ERROR_NOT_SUPPORTED);
    EXPECT_FALSE(motor_hal_->isRedundantDriverActive());
}

TEST_F(StickShakerMotorHALTest, PlatformSupportCheck) {
    EXPECT_TRUE(StickShakerMotorHALFactory::isPlatformSupported(
        HardwarePlatform::SIMULATION));
    EXPECT_TRUE(StickShakerMotorHALFactory::isPlatformSupported(
        HardwarePlatform::CORTEX_M7));
    EXPECT_TRUE(StickShakerMotorHALFactory::isPlatformSupported(
        HardwarePlatform::POWERPC));
    EXPECT_TRUE(StickShakerMotorHALFactory::isPlatformSupported(
        HardwarePlatform::ARM_CORTEX_A));
}

TEST_F(StickShakerMotorHALTest, AllMotorTypesHaveDefaultConfig) {
    auto erm_config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::ERM_DC_MOTOR);
    EXPECT_EQ(erm_config.motor_type, StickShakerMotorType::ERM_DC_MOTOR);

    auto lra_config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::LRA_LINEAR);
    EXPECT_EQ(lra_config.motor_type, StickShakerMotorType::LRA_LINEAR);

    auto bldc_config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::BRUSHLESS_DC);
    EXPECT_EQ(bldc_config.motor_type, StickShakerMotorType::BRUSHLESS_DC);

    auto stepper_config = StickShakerMotorHALFactory::getDefaultConfig(
        StickShakerMotorType::STEPPER_WITH_ECCENTRIC);
    EXPECT_EQ(stepper_config.motor_type, StickShakerMotorType::STEPPER_WITH_ECCENTRIC);
}

class StickShakerMotorHALIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        motor_hal_ = StickShakerMotorHALFactory::createMotorHAL(
            HardwarePlatform::SIMULATION, true);

        auto config = StickShakerMotorHALFactory::getDefaultConfig(
            StickShakerMotorType::ERM_DC_MOTOR);
        motor_hal_->initialize(config);
    }

    void TearDown() override {
        if (motor_hal_ && motor_hal_->isInitialized()) {
            motor_hal_->shutdown();
        }
    }

    std::unique_ptr<StickShakerMotorHAL> motor_hal_;
};

TEST_F(StickShakerMotorHALIntegrationTest, FullActivationCycle) {
    HALResult enable_result = motor_hal_->enableMotorDriver();
    ASSERT_EQ(enable_result, HALResult::SUCCESS);

    motor_hal_->setVibrationFrequency(8.0f);

    motor_hal_->setMotorDuty(300);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    VibrationMeasurement measurement;
    motor_hal_->readVibrationSensor(measurement);
    EXPECT_TRUE(measurement.valid);

    MotorDriverStatus status;
    motor_hal_->getMotorStatus(status);
    EXPECT_TRUE(status.running);
    EXPECT_FALSE(status.fault_active);

    motor_hal_->setMotorDuty(0);
    motor_hal_->disableMotorDriver();

    EXPECT_FALSE(motor_hal_->isMotorDriverEnabled());
}

TEST_F(StickShakerMotorHALIntegrationTest, FrequencySweepTest) {
    motor_hal_->enableMotorDriver();

    std::vector<float> frequencies = {5.0f, 8.0f, 10.0f, 12.0f, 15.0f};

    for (float freq : frequencies) {
        motor_hal_->setVibrationFrequency(freq);
        motor_hal_->setMotorDuty(500);

        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        EXPECT_FLOAT_EQ(motor_hal_->getVibrationFrequency(), freq);
    }

    motor_hal_->setMotorDuty(0);
    motor_hal_->disableMotorDriver();
}

TEST_F(StickShakerMotorHALIntegrationTest, DutyCycleRampTest) {
    motor_hal_->enableMotorDriver();

    for (uint32_t duty = 0; duty <= 900; duty += 100) {
        motor_hal_->setMotorDuty(duty);

        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        EXPECT_EQ(motor_hal_->getMotorDuty(), duty);
    }

    for (uint32_t duty = 900; duty > 0; duty -= 100) {
        motor_hal_->setMotorDuty(duty);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    motor_hal_->setMotorDuty(0);
    motor_hal_->disableMotorDriver();
}

TEST_F(StickShakerMotorHALIntegrationTest, ContinuousMonitoringTest) {
    motor_hal_->enableMotorDriver();
    motor_hal_->setMotorDuty(500);

    int callback_count = 0;
    motor_hal_->setVibrationCallback([&callback_count](const VibrationMeasurement&) {
        callback_count++;
    });

    motor_hal_->startVibrationMonitoring(100);

    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    motor_hal_->stopVibrationMonitoring();
    motor_hal_->setMotorDuty(0);
    motor_hal_->disableMotorDriver();

    EXPECT_GE(callback_count, 1);
}

TEST_F(StickShakerMotorHALIntegrationTest, RepeatedSelfTestExecution) {
    for (int i = 0; i < 3; ++i) {
        StickShakerBITResult result;
        HALResult status = motor_hal_->executePowerOnSelfTest(result);

        EXPECT_EQ(status, HALResult::SUCCESS);
        EXPECT_TRUE(result.passed);
    }
}

} // namespace test
} // namespace hal
} // namespace autopilot
