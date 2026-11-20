#include "control_surface_actuator_manager.h"
#include "flight_control_computer.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <string>
#include <utility>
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

class HardwareIdentityActuator final : public ActuatorInterface {
public:
    HardwareIdentityActuator(ActuatorConfig config,
                             ActuatorHardwareIdentity identity)
        : config_(std::move(config)), identity_(std::move(identity)) {}

    ActuatorHardwareIdentity getHardwareIdentity() const override {
        return identity_;
    }

    StatusCode initialize(const ActuatorConfig& config) override {
        config_ = config;
        return StatusCode::OK;
    }

    StatusCode sendCommand(const ActuatorCommand&) override {
        return enabled_ ? StatusCode::OK : StatusCode::ERROR_NOT_INITIALIZED;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        status.health = enabled_ ? ActuatorHealth::HEALTHY : ActuatorHealth::DEGRADED;
        return StatusCode::OK;
    }

    StatusCode performSelfTest() override {
        return StatusCode::OK;
    }

    StatusCode setEnabled(bool enable) override {
        enabled_ = enable;
        return StatusCode::OK;
    }

    bool isEnabled() const override {
        return enabled_;
    }

    const ActuatorConfig& getConfig() const override {
        return config_;
    }

    void registerStatusCallback(
        std::function<void(const ActuatorStatus&)>) override {}

    std::map<std::string, double> getTimingMetrics() const override {
        return {};
    }

private:
    ActuatorConfig config_;
    ActuatorHardwareIdentity identity_;
    bool enabled_ = false;
};

ActuatorHardwareIdentity createHardwareIdentity(const std::string& suffix) {
    ActuatorHardwareIdentity identity;
    identity.verified = true;
    identity.actuator_serial_number = "ACTUATOR_" + suffix;
    identity.controller_serial_number = "CONTROLLER_" + suffix;
    identity.power_source_serial_number = "POWER_" + suffix;
    identity.io_board_serial_number = "IO_" + suffix;
    identity.isolation_domain = "ISOLATION_" + suffix;
    return identity;
}

}

TEST(ActiveActuatorConfigurationTest, FactoryConfiguresIndependentPaths) {
    auto manager = ControlSurfaceActuatorManagerFactory::createRedundantConfiguration(
        "PRIMARY_CONTROL_BUS", "SECONDARY_CONTROL_BUS");

    ASSERT_NE(manager, nullptr);
    EXPECT_EQ(manager->getConfiguredActuatorCount(), 10U);

    for (const auto surface : kConventionalSurfaces) {
        EXPECT_TRUE(manager->hasRedundantPath(surface));
        EXPECT_FALSE(manager->hasIndependentPhysicalPaths(surface));
    }
    EXPECT_FALSE(manager->hasIndependentPhysicalPaths());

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

TEST(ActiveActuatorConfigurationTest, VerifiesDistinctPhysicalActuatorIdentities) {
    ControlSurfaceActuatorManager manager;

    ActuatorConfig first_config;
    first_config.actuator_id = "PHYSICAL_ELEVATOR_A";
    first_config.min_position = -25.0;
    first_config.max_position = 25.0;
    first_config.max_rate = 15.0;
    ActuatorConfig second_config = first_config;
    second_config.actuator_id = "PHYSICAL_ELEVATOR_B";

    ASSERT_EQ(manager.addActuator(
                  ControlSurfaceType::ELEVATOR_LEFT,
                  std::make_shared<HardwareIdentityActuator>(
                      first_config, createHardwareIdentity("A")),
                  true),
              StatusCode::OK);
    ASSERT_EQ(manager.addActuator(
                  ControlSurfaceType::ELEVATOR_LEFT,
                  std::make_shared<HardwareIdentityActuator>(
                      second_config, createHardwareIdentity("B")),
                  true),
              StatusCode::OK);

    EXPECT_TRUE(manager.hasIndependentPhysicalPaths(
        ControlSurfaceType::ELEVATOR_LEFT));
    EXPECT_TRUE(manager.hasIndependentPhysicalPaths());
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    EXPECT_TRUE(manager.hasIndependentPhysicalPaths());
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
