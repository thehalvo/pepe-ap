#include <gtest/gtest.h>
#include "../../include/actuator_interface.h"
#include "../../include/hal/stick_pusher_motor_hal.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <utility>

namespace autopilot {
namespace hal {
namespace test {

class ControlledPilotOverrideMotorHAL final : public StickPusherMotorHALImpl {
public:
    ControlledPilotOverrideMotorHAL() {
        setSimulationMode(true);
    }

    HALResult readFeedback(StickPusherFeedback& feedback) override {
        const HALResult result = StickPusherMotorHALImpl::readFeedback(feedback);
        if (result != HALResult::SUCCESS) {
            return result;
        }

        const bool override_active =
            override_requested_.load() && feedback.actuator_enabled;
        feedback.pilot_force_valid = true;
        feedback.pilot_force_normalized = override_active ? -0.8F : 0.0F;

        StickPusherOverrideCallback callback;
        {
            std::lock_guard<std::mutex> lock(callback_mutex_);
            if (override_active != last_override_active_) {
                last_override_active_ = override_active;
                callback = override_callback_;
            }
        }
        if (callback) {
            callback(override_active);
        }

        return HALResult::SUCCESS;
    }

    void setOverrideCallback(StickPusherOverrideCallback callback) override {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        override_callback_ = std::move(callback);
    }

    void requestPilotOverride(bool active) {
        override_requested_.store(active);
    }

private:
    std::atomic<bool> override_requested_{false};
    std::mutex callback_mutex_;
    StickPusherOverrideCallback override_callback_;
    bool last_override_active_{false};
};

class StickPusherMotorHALTest : public ::testing::Test {
protected:
    void SetUp() override {
        motor_hal_ = StickPusherMotorHALFactory::createMotorHAL(
            HardwarePlatform::SIMULATION, true);
        ASSERT_NE(motor_hal_, nullptr);
    }

    void TearDown() override {
        if (motor_hal_ && motor_hal_->isInitialized()) {
            motor_hal_->shutdown();
        }
    }

    StickPusherMotorConfig makeConfig() const {
        return StickPusherMotorHALFactory::getDefaultConfig(
            StickPusherActuatorType::ELECTROMECHANICAL_LINEAR);
    }

    std::unique_ptr<StickPusherMotorHAL> motor_hal_;
};

TEST_F(StickPusherMotorHALTest, FactoryCreatesSimulationInstance) {
    EXPECT_FALSE(motor_hal_->isInitialized());
}

TEST_F(StickPusherMotorHALTest, DefaultConfigurationHasRegisterAddressesAndLimits) {
    const StickPusherMotorConfig config = makeConfig();
    EXPECT_NE(config.controller_base_address, 0U);
    EXPECT_NE(config.redundant_controller_base_address, 0U);
    EXPECT_EQ(config.command_resolution, 1000U);
    EXPECT_GT(config.maximum_force, 0.0F);
    EXPECT_LT(config.maximum_position_deg, 100.0F);
}

TEST_F(StickPusherMotorHALTest, InitializeRunsPowerOnSelfTest) {
    const StickPusherMotorConfig config = makeConfig();
    EXPECT_EQ(motor_hal_->initialize(config), HALResult::SUCCESS);
    EXPECT_TRUE(motor_hal_->isInitialized());
    EXPECT_EQ(motor_hal_->getState(), HALState::READY);
    EXPECT_LT(motor_hal_->getTimeSinceLastSelfTest().count(), 1000);
}

TEST_F(StickPusherMotorHALTest, MissingPilotForceIsDistinctFromNeutral) {
    RecordProperty("requirements", "PR-SP-03 DR-SP-02");
    EXPECT_TRUE(std::isnan(motor_hal_->readPilotForce()));
    ASSERT_EQ(motor_hal_->initialize(makeConfig()), HALResult::SUCCESS);
    EXPECT_FLOAT_EQ(motor_hal_->readPilotForce(), 0.0F);
}

TEST_F(StickPusherMotorHALTest, OverrideStatusBitIsIndependentOfMeasuredPilotForce) {
    RecordProperty("requirements", "DR-SP-02 IR-SP-04");
    StickPusherControllerRegisters registers{};
    const auto ready = StickPusherStatusBits::READY | StickPusherStatusBits::FEEDBACK_VALID;
    registers.STATUS = ready;
    auto config = makeConfig();
    config.controller_base_address = reinterpret_cast<uintptr_t>(&registers);
    config.enable_redundant_channel = false;
    config.redundant_controller_base_address = 0;
    bool override_active = false;
    StickPusherMotorHALImpl motor;
    motor.setSimulationMode(false);
    ASSERT_EQ(motor.initialize(config), HALResult::SUCCESS);
    motor.setOverrideCallback([&](bool active) { override_active = active; });

    StickPusherFeedback feedback;
    registers.STATUS = ready | StickPusherStatusBits::PILOT_OVERRIDE;
    ASSERT_EQ(motor.readFeedback(feedback), HALResult::SUCCESS);
    EXPECT_FLOAT_EQ(feedback.pilot_force_normalized, 0.0F);
    EXPECT_TRUE(feedback.pilot_override_active);
    EXPECT_TRUE(override_active);

    registers.STATUS = ready;
    ASSERT_EQ(motor.readFeedback(feedback), HALResult::SUCCESS);
    EXPECT_FALSE(feedback.pilot_override_active);
    EXPECT_FALSE(override_active);
}

TEST_F(StickPusherMotorHALTest, ForceCommandAndFeedbackUseHardwareContract) {
    const StickPusherMotorConfig config = makeConfig();
    ASSERT_EQ(motor_hal_->initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(motor_hal_->enableActuator(), HALResult::SUCCESS);

    EXPECT_EQ(motor_hal_->setForceCommand(0.65F), HALResult::SUCCESS);
    EXPECT_FLOAT_EQ(motor_hal_->getForceCommand(), 0.65F);

    StickPusherFeedback feedback;
    ASSERT_EQ(motor_hal_->readFeedback(feedback), HALResult::SUCCESS);
    EXPECT_TRUE(feedback.position_valid);
    EXPECT_TRUE(feedback.force_valid);
    EXPECT_TRUE(feedback.pilot_force_valid);
    EXPECT_NEAR(feedback.force_normalized, 0.65F, 0.001F);
    EXPECT_LT(feedback.pilot_force_normalized, 0.0F);
    EXPECT_TRUE(feedback.interlock_closed);
}

TEST_F(StickPusherMotorHALTest, ContinuousBITAndActuatorResponsePass) {
    const StickPusherMotorConfig config = makeConfig();
    ASSERT_EQ(motor_hal_->initialize(config), HALResult::SUCCESS);

    StickPusherBITResult continuous_result;
    ASSERT_EQ(motor_hal_->executeContinuousBIT(continuous_result), HALResult::SUCCESS);
    EXPECT_TRUE(continuous_result.passed);
    EXPECT_EQ(continuous_result.test_type,
              StickPusherBITResult::TestType::CONTINUOUS_BIT);

    StickPusherBITResult response_result;
    ASSERT_EQ(motor_hal_->testActuatorResponse(response_result), HALResult::SUCCESS);
    EXPECT_TRUE(response_result.passed);
    EXPECT_EQ(response_result.test_type,
              StickPusherBITResult::TestType::ACTUATOR_RESPONSE_TEST);
}

TEST_F(StickPusherMotorHALTest, ForceFeedbackConfigurationIsAccepted) {
    const StickPusherMotorConfig config = makeConfig();
    ASSERT_EQ(motor_hal_->initialize(config), HALResult::SUCCESS);
    EXPECT_EQ(motor_hal_->configureForceFeedback(
                  0.15F, 0.2F, 0.1F, 1.5F, 0.15F, 8.0F),
              HALResult::SUCCESS);
}

TEST_F(StickPusherMotorHALTest, RedundantChannelCanBeSelected) {
    const StickPusherMotorConfig config = makeConfig();
    ASSERT_EQ(motor_hal_->initialize(config), HALResult::SUCCESS);
    EXPECT_FALSE(motor_hal_->isRedundantChannelActive());
    EXPECT_EQ(motor_hal_->switchToRedundantChannel(), HALResult::SUCCESS);
    EXPECT_TRUE(motor_hal_->isRedundantChannelActive());
}

TEST_F(StickPusherMotorHALTest, ShutdownReinitializeReturnsToPrimaryChannel) {
    const StickPusherMotorConfig config = makeConfig();
    ASSERT_EQ(motor_hal_->initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(motor_hal_->switchToRedundantChannel(), HALResult::SUCCESS);
    ASSERT_EQ(motor_hal_->shutdown(), HALResult::SUCCESS);

    ASSERT_EQ(motor_hal_->initialize(config), HALResult::SUCCESS);
    EXPECT_FALSE(motor_hal_->isRedundantChannelActive());
}

TEST_F(StickPusherMotorHALTest, PlatformSupportIncludesCortexM7) {
    EXPECT_TRUE(StickPusherMotorHALFactory::isPlatformSupported(
        HardwarePlatform::SIMULATION));
    EXPECT_TRUE(StickPusherMotorHALFactory::isPlatformSupported(
        HardwarePlatform::CORTEX_M7));
    EXPECT_TRUE(StickPusherMotorHALFactory::isPlatformSupported(
        HardwarePlatform::POWERPC));
    EXPECT_TRUE(StickPusherMotorHALFactory::isPlatformSupported(
        HardwarePlatform::ARM_CORTEX_A));
}

TEST_F(StickPusherMotorHALTest, ProductionFactoryRejectsWrongActuatorType) {
    ap::ActuatorConfig config;
    config.type = ap::ActuatorType::CUSTOM;
    auto production = ap::ActuatorInterfaceFactory::createStickPusherProduction(config);
    ASSERT_NE(production, nullptr);
    EXPECT_EQ(production->initialize(config), ap::StatusCode::INVALID_ARGUMENT);
}

TEST_F(StickPusherMotorHALTest, ProductionPusherAppliesPilotOverrideToForceCommand) {
    ap::ActuatorConfig config;
    config.type = ap::ActuatorType::STICK_PUSHER;
    config.max_force = 0.8;
    config.max_rate = 2.0;

    auto injected_hal = std::make_unique<ControlledPilotOverrideMotorHAL>();
    auto* controlled_hal = injected_hal.get();
    auto pusher = ap::ActuatorInterfaceFactory::createStickPusherProduction(
        config, std::move(injected_hal));
    ASSERT_NE(pusher, nullptr);
    ASSERT_EQ(pusher->initialize(config), ap::StatusCode::SUCCESS);
    ASSERT_EQ(pusher->setEnabled(true), ap::StatusCode::SUCCESS);
    ASSERT_EQ(pusher->activatePusher(0.4, 2.0, 0.8), ap::StatusCode::SUCCESS);

    controlled_hal->requestPilotOverride(true);
    const auto override_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (std::chrono::steady_clock::now() < override_deadline &&
           controlled_hal->getForceCommand() > 0.01F) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_LE(controlled_hal->getForceCommand(), 0.01F);
    EXPECT_TRUE(pusher->isPilotOverriding(0.9));

    controlled_hal->requestPilotOverride(false);
    const auto recovery_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (std::chrono::steady_clock::now() < recovery_deadline &&
           controlled_hal->getForceCommand() <= 0.05F) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_GT(controlled_hal->getForceCommand(), 0.05F);
    EXPECT_FALSE(pusher->isPilotOverriding(0.9));
}

} // namespace test
} // namespace hal
} // namespace autopilot
