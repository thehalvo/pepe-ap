#include "actuator_interface.h"
#include "hal/stick_pusher_motor_hal.h"
#include <gtest/gtest.h>
#include <cmath>
#include <memory>

namespace ap {
namespace test {

TEST(StickPusherHardwareAvailabilityTest, MissingMotorHALFailsSafely) {
    ActuatorConfig config;
    config.type = ActuatorType::STICK_PUSHER;

    auto pusher = ActuatorInterfaceFactory::createStickPusherProduction(
        config,
        std::unique_ptr<autopilot::hal::StickPusherMotorHAL>{});
    ASSERT_NE(pusher, nullptr);

    EXPECT_EQ(pusher->initialize(config), StatusCode::ERROR_HARDWARE_FAILURE);

    ActuatorStatus status;
    EXPECT_EQ(pusher->getStatus(status), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(status.health, ActuatorHealth::FAILED);
    EXPECT_FALSE(status.position_valid);
    EXPECT_FALSE(status.rate_valid);
    EXPECT_FALSE(status.force_valid);
    EXPECT_NE(status.fault_code, 0U);

    ActuatorCommand command;
    command.engage = true;
    command.force = 0.5;
    EXPECT_EQ(pusher->sendCommand(command), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(pusher->performSelfTest(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(pusher->setEnabled(true), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(pusher->setEnabled(false), StatusCode::ERROR_HARDWARE_FAILURE);

    ForceGradient gradient{};
    EXPECT_EQ(pusher->setForceGradient(gradient), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(pusher->activatePusher(0.2, 1.0, 0.8),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(pusher->deactivatePusher(1.0), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(pusher->applyForceModulation(0.1, 8.0),
              StatusCode::ERROR_HARDWARE_FAILURE);

    EXPECT_TRUE(std::isnan(pusher->getPilotForce()));
    EXPECT_FALSE(pusher->isPilotOverriding());
}

} // namespace test
} // namespace ap
