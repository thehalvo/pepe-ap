#include <gtest/gtest.h>
#include "../../include/actuator_interface.h"
#include "../../include/hal/stick_pusher_motor_hal.h"

namespace autopilot {
namespace hal {
namespace test {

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

} // namespace test
} // namespace hal
} // namespace autopilot
