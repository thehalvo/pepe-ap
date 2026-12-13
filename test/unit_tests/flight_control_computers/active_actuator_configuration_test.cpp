#include "control_surface_actuator_manager.h"
#include "flight_control_computer.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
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
        if (!enabled_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        ++calls;
        if (on_send) {
            on_send();
        }
        return result;
    }

    std::function<void()> on_send;
    StatusCode result = StatusCode::OK;
    size_t calls = 0;
    Degrees position = 0.0;
    std::optional<TimePoint> sample_time;
    bool return_empty = false;

    StatusCode getStatus(ActuatorStatus& status) override {
        if (return_empty) return StatusCode::OK;
        status = ActuatorStatus{};
        if (sample_time) status.timestamp = *sample_time;
        status.actual_position = position;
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

std::shared_ptr<HardwareIdentityActuator> makeTestActuator(const std::string& id) {
    ActuatorConfig config;
    config.actuator_id = id;
    config.min_position = -25.0;
    config.max_position = 25.0;
    config.max_rate = 15.0;
    return std::make_shared<HardwareIdentityActuator>(config, createHardwareIdentity(id));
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
        EXPECT_EQ(command.redundant_path, command.bus_device == "SECONDARY_CONTROL_BUS");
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

TEST(ActiveActuatorConfigurationTest, RequiresAnActualDeliveryPath) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02");
    ControlSurfaceActuatorManager manager;
    EXPECT_FALSE(manager.areAllActuatorsHealthy());
    EXPECT_FALSE(manager.getFeedback(ControlSurfaceType::ELEVATOR_LEFT).position_valid);
    EXPECT_FALSE(manager.getLastAcceptedDeflections());
    EXPECT_FALSE(manager.getFailoverReference());
    EXPECT_NE(manager.initialize(), StatusCode::OK);
    EXPECT_NE(manager.sendCommands(createDeflections()), StatusCode::OK);
    EXPECT_TRUE(manager.getCurrentCommands().empty());

    auto actuator = makeTestActuator("RX");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::CUSTOM, actuator),
              StatusCode::INVALID_PARAMETER);
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator), StatusCode::OK);
    ASSERT_EQ(manager.removeActuator(ControlSurfaceType::ELEVATOR_LEFT, "RX"), StatusCode::OK);
    ASSERT_NE(manager.initialize(), StatusCode::OK);
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    EXPECT_EQ(manager.removeActuator(ControlSurfaceType::ELEVATOR_LEFT, "RX"),
              StatusCode::ERROR_INVALID_STATE);
    ASSERT_EQ(manager.sendCommands(createDeflections()), StatusCode::OK);
    EXPECT_EQ(actuator->calls, 1U);
}

TEST(ActiveActuatorConfigurationTest, RejectedCommandsNeverAdvanceTheRecoveryReference) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 SR-FCC-05 SR-FCC-07 VR-FCC-04");
    for (const bool explicit_failover : {false, true}) {
        SCOPED_TRACE(explicit_failover);
        auto manager = ControlSurfaceActuatorManagerFactory::createRedundantConfiguration(
            "PRIMARY_CONTROL_BUS", "SECONDARY_CONTROL_BUS");
        ASSERT_NE(manager, nullptr);
        ASSERT_EQ(manager->initialize(), StatusCode::OK);
        auto requested = createDeflections();
        requested.elevator_left = 0.94;
        ASSERT_EQ(manager->sendCommands(requested), StatusCode::OK);
        const auto first = manager->getLastAcceptedDeflections();
        ASSERT_TRUE(first);
        EXPECT_DOUBLE_EQ(first->elevator_left, 0.9);
        for (const auto* id : {"FCC_ELEVATOR_LEFT_PRIMARY", "FCC_ELEVATOR_LEFT_SECONDARY"}) {
            ASSERT_EQ(manager->setActuatorEnabled(id, false), StatusCode::OK);
        }
        for (const auto& path : manager->getCurrentCommands()) {
            EXPECT_EQ(path.command_valid, path.surface_type != ControlSurfaceType::ELEVATOR_LEFT);
        }

        requested.elevator_left = 18.5;
        requested.elevator_right = 8.17;
        ASSERT_NE(manager->sendCommands(requested), StatusCode::OK);
        ASSERT_NE(manager->sendFailoverCommands(requested), StatusCode::OK);
        const auto complete = manager->getLastAcceptedDeflections();
        ASSERT_TRUE(complete);
        EXPECT_EQ(complete->timestamp, first->timestamp);
        EXPECT_DOUBLE_EQ(complete->elevator_right, first->elevator_right);
        const auto partial = manager->getFailoverReference();
        ASSERT_TRUE(partial);
        EXPECT_DOUBLE_EQ(partial->elevator_left, 0.9);
        EXPECT_DOUBLE_EQ(partial->elevator_right, 8.2);
        const auto paths = manager->getCurrentCommands();
        EXPECT_EQ(std::count_if(paths.begin(), paths.end(),
                                [](const auto& path) { return path.command_valid; }), 8);

        ASSERT_EQ(manager->setActuatorEnabled("FCC_ELEVATOR_LEFT_SECONDARY", true), StatusCode::OK);
        const auto feedback = manager->getFeedback(ControlSurfaceType::ELEVATOR_LEFT);
        ASSERT_TRUE(feedback.position_valid);
        EXPECT_DOUBLE_EQ(feedback.commanded_position, 0.9);
        requested.elevator_left = 15.0;
        ASSERT_EQ(explicit_failover ? manager->sendFailoverCommands(requested)
                                    : manager->sendCommands(requested), StatusCode::OK);
        const auto restored = manager->getLastAcceptedDeflections();
        ASSERT_TRUE(restored);
        EXPECT_DOUBLE_EQ(restored->elevator_left, 2.9);
        EXPECT_GT(restored->timestamp, first->timestamp);
        ASSERT_EQ(manager->sendCommands(requested), StatusCode::OK);
        ASSERT_TRUE(manager->getLastAcceptedDeflections());
        EXPECT_DOUBLE_EQ(manager->getLastAcceptedDeflections()->elevator_left, 4.9);
        EXPECT_LE(manager->getFailoverTransientMetrics().max_applied_step_deg, 2.0 + 1e-9);
    }
}

TEST(ActiveActuatorConfigurationTest, TransferUsesEachLatestAcceptedPosition) {
    RecordProperty("requirements", "FR-FCC-03 SR-FCC-05 SR-FCC-07 VR-FCC-04");
    auto first = ControlSurfaceActuatorManagerFactory::createSimulatedConfiguration();
    auto second = ControlSurfaceActuatorManagerFactory::createSimulatedConfiguration();
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);
    ASSERT_EQ(first->initialize(), StatusCode::OK);
    ASSERT_EQ(second->initialize(), StatusCode::OK);
    auto requested = createDeflections();
    ASSERT_EQ(first->sendCommands(requested), StatusCode::OK);
    const auto initial = first->getLastAcceptedDeflections();
    ASSERT_TRUE(initial);
    ASSERT_EQ(first->setActuatorEnabled("SIM_ELEVATOR_LEFT_PRIMARY", false), StatusCode::OK);
    requested.elevator_left = -17.7;
    requested.elevator_right = 14.77;
    ASSERT_NE(first->sendCommands(requested), StatusCode::OK);
    const auto reference = first->getFailoverReference();
    ASSERT_TRUE(reference);
    EXPECT_DOUBLE_EQ(reference->elevator_left, 4.2);
    EXPECT_DOUBLE_EQ(reference->elevator_right, 14.8);
    requested.elevator_right = -17.7;
    ASSERT_EQ(second->sendFailoverCommands(requested, *reference), StatusCode::OK);
    const auto accepted = second->getLastAcceptedDeflections();
    ASSERT_TRUE(accepted);
    EXPECT_DOUBLE_EQ(accepted->elevator_left, 2.2);
    EXPECT_DOUBLE_EQ(accepted->elevator_right, 12.8);
    for (const auto& path : second->getCurrentCommands()) {
        EXPECT_EQ(path.command.timestamp, accepted->timestamp);
        EXPECT_TRUE(path.command_valid);
        EXPECT_LE(std::abs(path.command.position - path.failover_reference_position), 2.0 + 1e-9);
    }
    ASSERT_EQ(second->sendFailoverCommands(requested, *initial), StatusCode::OK);
    ASSERT_TRUE(second->getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(second->getLastAcceptedDeflections()->elevator_right, 10.8);
}

TEST(ActiveActuatorConfigurationTest, MalformedFrameHasNoPartialWrites) {
    RecordProperty("requirements", "FR-FCC-03 FR-FCC-07 SR-FCC-07 VR-FCC-04");
    ControlSurfaceActuatorManager manager;
    auto left = makeTestActuator("LEFT");
    auto right = makeTestActuator("RIGHT");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, left), StatusCode::OK);
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_RIGHT, right), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    const auto requested = createDeflections();
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    const auto first = manager.getLastAcceptedDeflections();
    ASSERT_TRUE(first);
    for (const double value : {std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::max()}) {
        auto invalid = requested;
        invalid.elevator_right = value;
        EXPECT_EQ(manager.sendCommands(invalid), StatusCode::INVALID_PARAMETER);
        EXPECT_EQ(manager.sendFailoverCommands(invalid), StatusCode::INVALID_PARAMETER);
        EXPECT_EQ(manager.sendFailoverCommands(requested, invalid), StatusCode::INVALID_PARAMETER);
    }
    auto invalid = *first;
    invalid.elevator_right = 3.14;
    EXPECT_EQ(manager.sendFailoverCommands(requested, invalid), StatusCode::INVALID_PARAMETER);
    invalid = *first;
    invalid.timestamp = TimePoint::max();
    EXPECT_EQ(manager.sendFailoverCommands(requested, invalid), StatusCode::INVALID_PARAMETER);
    invalid.timestamp = TimePoint{};
    EXPECT_EQ(manager.sendFailoverCommands(requested, invalid), StatusCode::INVALID_PARAMETER);
    EXPECT_EQ(left->calls, 1U);
    EXPECT_EQ(right->calls, 1U);
    for (const auto& path : manager.getCurrentCommands()) {
        EXPECT_FALSE(path.command_valid);
    }
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_EQ(manager.getLastAcceptedDeflections()->timestamp, first->timestamp);
}

TEST(ActiveActuatorConfigurationTest, DriverCanObserveOnlyCompletedFrames) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 SR-FCC-05");
    ControlSurfaceActuatorManager manager;
    auto first = makeTestActuator("PRIMARY");
    auto second = makeTestActuator("SECONDARY");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, first), StatusCode::OK);
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, second, true), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    auto requested = createDeflections();
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    const auto initial = manager.getLastAcceptedDeflections();
    ASSERT_TRUE(initial);
    bool observed = false;
    second->on_send = [&] {
        observed = true;
        const auto paths = manager.getCurrentCommands();
        ASSERT_EQ(paths.size(), 2U);
        for (const auto& path : paths) {
            EXPECT_EQ(path.command.timestamp, initial->timestamp);
            EXPECT_DOUBLE_EQ(path.command.position, initial->elevator_left);
        }
        ASSERT_TRUE(manager.getLastAcceptedDeflections());
        EXPECT_EQ(manager.getLastAcceptedDeflections()->timestamp, initial->timestamp);
    };
    requested.elevator_left = 5.2;
    first->result = StatusCode::ERROR_HARDWARE_FAILURE;
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    ASSERT_TRUE(observed);
    second->on_send = {};
    const auto paths = manager.getCurrentCommands();
    ASSERT_EQ(paths.size(), 2U);
    EXPECT_FALSE(paths.front().command_valid);
    EXPECT_TRUE(paths.back().command_valid);
    EXPECT_EQ(manager.getTimingMetrics().at("degraded_surface_count"), 1.0);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 5.2);

    second->on_send = [&] { second->setEnabled(false); };
    requested.elevator_left = 20.0;
    EXPECT_NE(manager.sendCommands(requested), StatusCode::OK);
    ASSERT_TRUE(manager.getFailoverReference());
    EXPECT_DOUBLE_EQ(manager.getFailoverReference()->elevator_left, 5.2);
    EXPECT_FALSE(manager.areAllActuatorsHealthy());
    first->result = StatusCode::OK;
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 7.2);
    ASSERT_EQ(manager.emergencyShutdown(), StatusCode::OK);
    for (const auto& path : manager.getCurrentCommands()) {
        EXPECT_FALSE(path.command_valid);
    }
    EXPECT_NE(manager.sendCommands(requested), StatusCode::OK);
}

TEST(ActiveActuatorConfigurationTest, ExpiredAuthorityStopsRemainingDriverCalls) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-01 SR-FCC-07 VR-FCC-04");
    ControlSurfaceActuatorManager manager;
    auto first = makeTestActuator("FIRST");
    auto second = makeTestActuator("SECOND");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, first), StatusCode::OK);
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_RIGHT, second), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    auto frame = createDeflections();
    bool current = false;
    const auto permitted = [&] { return current; };
    EXPECT_EQ(manager.trySendCommands(frame, false, nullptr, permitted),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(first->calls, 0U);
    EXPECT_EQ(second->calls, 0U);
    EXPECT_FALSE(manager.getLastAcceptedDeflections());

    current = true;
    ASSERT_EQ(manager.trySendCommands(frame, false, nullptr, permitted), StatusCode::OK);
    const auto accepted = manager.getLastAcceptedDeflections();
    ASSERT_TRUE(accepted);
    first->on_send = [&] { current = false; };
    frame.elevator_left = 6.8;
    frame.elevator_right = 6.8;
    ASSERT_EQ(manager.trySendCommands(frame, false, nullptr, permitted),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(first->calls, 2U);
    EXPECT_EQ(second->calls, 1U);
    const auto reference = manager.getFailoverReference();
    ASSERT_TRUE(reference);
    EXPECT_DOUBLE_EQ(reference->elevator_left, 6.8);
    EXPECT_DOUBLE_EQ(reference->elevator_right, 4.2);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_EQ(manager.getLastAcceptedDeflections()->timestamp, accepted->timestamp);
    first->on_send = {};
    current = true;
    frame.elevator_left = -14.0;
    frame.elevator_right = -14.0;
    ASSERT_EQ(manager.trySendCommands(frame, true, &*reference, permitted), StatusCode::OK);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 4.8);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_right, 2.2);
}

TEST(ActiveActuatorConfigurationTest, DispatcherNeverQueuesBehindAnActiveWrite) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-01 DR-FCC-04");
    ControlSurfaceActuatorManager manager;
    auto first = makeTestActuator("FIRST");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, first), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    std::promise<void> started;
    std::promise<void> release;
    auto done = release.get_future();
    first->on_send = [&] {
        started.set_value();
        done.wait();
    };
    auto pending = std::async(std::launch::async,
                              [&] { return manager.sendCommands(createDeflections()); });
    const auto ready = started.get_future().wait_for(std::chrono::seconds(2));
    if (ready != std::future_status::ready) {
        release.set_value();
        FAIL() << "Driver did not enter the write";
    }
    auto concurrent = std::async(std::launch::async, [&] {
        return manager.trySendCommands(createDeflections(), false, nullptr, [] { return true; });
    });
    const auto completed = concurrent.wait_for(std::chrono::seconds(1));
    EXPECT_TRUE(manager.getCurrentCommands().empty());
    EXPECT_FALSE(manager.getLastAcceptedDeflections());
    release.set_value();
    ASSERT_EQ(pending.get(), StatusCode::OK);
    ASSERT_EQ(completed, std::future_status::ready);
    EXPECT_EQ(concurrent.get(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(first->calls, 1U);
}

TEST(ActiveActuatorConfigurationTest, UnusableFeedbackAndUnconfirmedWritesAreDistinct) {
    RecordProperty("requirements", "FR-FCC-03 SR-FCC-05 DR-FCC-06 VR-FCC-04");
    ControlSurfaceActuatorManager manager;
    auto first = makeTestActuator("PRIMARY");
    auto second = makeTestActuator("SECONDARY");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, first), StatusCode::OK);
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, second, true), StatusCode::OK);
    EXPECT_FALSE(manager.hasOperationalPathToEachSurface());
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    ASSERT_TRUE(manager.hasOperationalPathToEachSurface());
    first->position = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(manager.hasOperationalPathToEachSurface());
    second->position = 30.0;
    EXPECT_FALSE(manager.hasOperationalPathToEachSurface());
    EXPECT_FALSE(manager.getFeedback(ControlSurfaceType::ELEVATOR_LEFT).position_valid);
    EXPECT_NE(manager.sendCommands(createDeflections()), StatusCode::OK);
    EXPECT_EQ(first->calls, 0U);
    EXPECT_EQ(second->calls, 0U);
    second->position = 0.0;
    second->result = StatusCode::ERROR_HARDWARE_FAILURE;
    ASSERT_TRUE(manager.hasOperationalPathToEachSurface());
    EXPECT_NE(manager.sendCommands(createDeflections()), StatusCode::OK);
    EXPECT_FALSE(manager.getLastAcceptedDeflections());
    second->result = StatusCode::OK;
    ASSERT_EQ(manager.sendCommands(createDeflections()), StatusCode::OK);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 2.0);
}

TEST(ActiveActuatorConfigurationTest, DriverMustSupplyCurrentFeedback) {
    RecordProperty("requirements", "FR-FCC-03 DR-FCC-06 VR-FCC-04");
    auto driver = makeTestActuator("RECEIVER");
    ControlSurfaceActuatorManager manager;
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, driver), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    driver->return_empty = true;
    EXPECT_NE(manager.sendCommands(createDeflections()), StatusCode::OK);
    driver->return_empty = false;
    for (const auto time : {TimePoint{}, TimePoint::max(),
                            std::chrono::steady_clock::now() - std::chrono::milliseconds(50)}) {
        driver->sample_time = time;
        EXPECT_NE(manager.sendCommands(createDeflections()), StatusCode::OK);
        EXPECT_FALSE(manager.getFeedback(ControlSurfaceType::ELEVATOR_LEFT).position_valid);
    }
    EXPECT_EQ(driver->calls, 0U);
    driver->sample_time = std::chrono::steady_clock::now();
    ASSERT_EQ(manager.sendCommands(createDeflections()), StatusCode::OK);
    EXPECT_EQ(driver->calls, 1U);
    EXPECT_EQ(manager.getFeedback(ControlSurfaceType::ELEVATOR_LEFT).timestamp, *driver->sample_time);
}

TEST(ActiveActuatorConfigurationTest, ObserversCannotPreemptActiveDelivery) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 DR-FCC-04");
    auto manager = ControlSurfaceActuatorManagerFactory::createRedundantConfiguration(
        "PRIMARY_CONTROL_BUS", "SECONDARY_CONTROL_BUS");
    ASSERT_NE(manager, nullptr);
    ASSERT_EQ(manager->initialize(), StatusCode::OK);
    auto frame = createDeflections();
    ASSERT_EQ(manager->sendCommands(frame), StatusCode::OK);
    std::atomic<bool> finished{false};
    std::promise<void> started;
    auto ready = started.get_future();
    auto observer = std::async(std::launch::async, [&] {
        bool consistent = true;
        started.set_value();
        do {
            const auto paths = manager->getCurrentCommands();
            consistent &= paths.size() == 10;
            for (const auto& path : paths) {
                consistent &= path.command_valid &&
                              path.command.timestamp == paths.front().command.timestamp;
            }
            consistent &= manager->getActuatorHealthStatus().size() == 10;
            consistent &= manager->getAllFeedback().size() == 5;
            consistent &= manager->hasOperationalPathToEachSurface();
            consistent &= !manager->getTimingMetrics().empty();
            consistent &= manager->getConfiguredActuatorCount() == 10;
            consistent &= !manager->getCertificationReport().empty();
        } while (!finished.load());
        return consistent;
    });
    ready.wait();
    int rejected = 0;
    for (int i = 0; i < 1000; ++i) {
        frame.aileron_left = (i % 40) * 0.1;
        const auto result = manager->trySendCommands(frame, false, nullptr, [] { return true; });
        if (result != StatusCode::OK) ++rejected;
    }
    finished.store(true);
    EXPECT_TRUE(observer.get());
    EXPECT_EQ(rejected, 0);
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
