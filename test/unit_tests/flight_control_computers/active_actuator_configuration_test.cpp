#include "control_surface_actuator_manager.h"
#include "flight_control_computer.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <string>
#include <vector>

namespace ap {
namespace test {

namespace {

const std::vector<ControlSurfaceType> kConventionalSurfaces = {
    ControlSurfaceType::ELEVATOR_LEFT,
    ControlSurfaceType::ELEVATOR_RIGHT,
    ControlSurfaceType::AILERON_LEFT,
    ControlSurfaceType::AILERON_RIGHT,
    ControlSurfaceType::RUDDER_UPPER
};

ControlSurfaceDeflections createDeflections() {
    ControlSurfaceDeflections deflections;
    deflections.elevator_left = 4.2;
    deflections.elevator_right = 4.2;
    deflections.aileron_left = -3.1;
    deflections.aileron_right = 3.1;
    deflections.rudder_upper = 2.4;
    return deflections;
}

}

TEST(ActiveActuatorConfigurationTest, FactoryConfiguresIndependentPaths) {
    auto manager = ControlSurfaceActuatorManagerFactory::createRedundantConfiguration(
        "PRIMARY_CONTROL_BUS", "SECONDARY_CONTROL_BUS");

    ASSERT_NE(manager, nullptr);
    EXPECT_EQ(manager->getConfiguredActuatorCount(), 10U);

    for (const auto surface : kConventionalSurfaces) {
        EXPECT_TRUE(manager->hasRedundantPath(surface));
    }

    ASSERT_EQ(manager->initialize(), StatusCode::OK);
    const auto health = manager->getActuatorHealthStatus();
    ASSERT_EQ(health.size(), 10U);
    for (const auto& [actuator_id, status] : health) {
        EXPECT_FALSE(actuator_id.empty());
        EXPECT_EQ(status, ActuatorHealth::HEALTHY);
    }

    ASSERT_EQ(manager->sendCommands(createDeflections()), StatusCode::OK);
    const auto commands = manager->getCurrentCommands();
    ASSERT_EQ(commands.size(), 10U);
    for (const auto& command : commands) {
        EXPECT_TRUE(command.command_valid);
        EXPECT_TRUE(command.actuator_healthy);
        EXPECT_FALSE(command.bus_device.empty());
        EXPECT_NE(command.channel_number, 0U);
    }
}

TEST(ActiveActuatorConfigurationTest, HealthySecondaryPathContinuesAfterPrimaryDisable) {
    auto manager = ControlSurfaceActuatorManagerFactory::createRedundantConfiguration(
        "PRIMARY_CONTROL_BUS", "SECONDARY_CONTROL_BUS");
    ASSERT_NE(manager, nullptr);
    ASSERT_EQ(manager->initialize(), StatusCode::OK);

    ASSERT_EQ(manager->setActuatorEnabled("FCC_ELEVATOR_LEFT_PRIMARY", false),
              StatusCode::OK);
    ASSERT_EQ(manager->sendCommands(createDeflections()), StatusCode::OK);

    const auto commands = manager->getCurrentCommands();
    std::vector<ExtendedActuatorCommand> elevator_commands;
    for (const auto& command : commands) {
        if (command.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
            elevator_commands.push_back(command);
        }
    }

    ASSERT_EQ(elevator_commands.size(), 2U);
    const auto valid_command = std::find_if(
        elevator_commands.begin(), elevator_commands.end(),
        [](const ExtendedActuatorCommand& command) {
            return command.command_valid;
        });
    ASSERT_NE(valid_command, elevator_commands.end());
    EXPECT_EQ(valid_command->actuator_id, "FCC_ELEVATOR_LEFT_SECONDARY");
    EXPECT_EQ(valid_command->bus_device, "SECONDARY_CONTROL_BUS");

    const auto feedback = manager->getFeedback(ControlSurfaceType::ELEVATOR_LEFT);
    EXPECT_TRUE(feedback.position_valid);
    EXPECT_EQ(feedback.num_healthy_actuators, 1);
    EXPECT_TRUE(feedback.any_actuator_failed);
}

TEST(ActiveActuatorConfigurationTest, FlightControlComputerUsesConfiguredManager) {
    FlightControlComputer fcc(50.0);
    auto* manager = fcc.getControlSurfaceActuatorManager();

    ASSERT_NE(manager, nullptr);
    EXPECT_EQ(manager->getConfiguredActuatorCount(), 10U);
    for (const auto surface : kConventionalSurfaces) {
        EXPECT_TRUE(manager->hasRedundantPath(surface));
    }
}

}
}
