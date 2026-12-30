#include "afdm_fcc_command_interface.h"
#include "autopilot_flight_director.h"
#include "cockpit_display_status_interface.h"
#include "control_surface_actuator_manager.h"
#include "data_fusion.h"
#include "fcc_actuator_paths.h"
#include "fcc_memory_protection_controller.h"
#include "flight_control_computer.h"
#include "multi_fcc_hardware_architecture.h"
#include "test_utils.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <future>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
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

    StatusCode sendCommand(const ActuatorCommand& command) override {
        if (!enabled_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        ++calls;
        if (on_send) {
            on_send();
        }
        if (std::chrono::steady_clock::now() >= command.valid_until) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        return result.load();
    }

    std::function<void()> on_send;
    std::atomic<StatusCode> result{StatusCode::OK};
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
    identity.enforces_command_deadline = true;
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

TEST(ActiveActuatorConfigurationTest, PositionDisagreementStopsTransferWithoutRebasing) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    ControlSurfaceActuatorManager manager;
    auto primary = makeTestActuator("PRIMARY");
    auto secondary = makeTestActuator("SECONDARY");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, primary), StatusCode::OK);
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, secondary, true),
              StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    auto requested = createDeflections();
    requested.elevator_left = 0.0;
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    const auto initial = manager.getLastAcceptedDeflections();
    ASSERT_TRUE(initial);

    primary->position = 0.0;
    secondary->position = 0.2;
    requested.elevator_left = 8.0;
    const size_t primary_calls = primary->calls;
    const size_t secondary_calls = secondary->calls;
    EXPECT_NE(manager.sendFailoverCommands(requested), StatusCode::OK);
    EXPECT_EQ(primary->calls, primary_calls);
    EXPECT_EQ(secondary->calls, secondary_calls);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_EQ(manager.getLastAcceptedDeflections()->timestamp, initial->timestamp);
    EXPECT_FALSE(manager.getFeedback(ControlSurfaceType::ELEVATOR_LEFT).position_valid);
    EXPECT_GT(manager.getFailoverTransientMetrics().feedback_disagreements, 0U);

    primary->position = 0.0;
    secondary->position = 0.0;
    ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);
    const auto first_transfer = manager.getLastAcceptedDeflections();
    ASSERT_TRUE(first_transfer);
    EXPECT_DOUBLE_EQ(first_transfer->elevator_left, 2.0);

    primary->position = 2.0;
    secondary->position = 2.2;
    requested.elevator_left = 10.0;
    const size_t transfer_primary_calls = primary->calls;
    const size_t transfer_secondary_calls = secondary->calls;
    EXPECT_NE(manager.sendFailoverCommands(requested), StatusCode::OK);
    EXPECT_EQ(primary->calls, transfer_primary_calls);
    EXPECT_EQ(secondary->calls, transfer_secondary_calls);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_EQ(manager.getLastAcceptedDeflections()->timestamp, first_transfer->timestamp);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left,
                     first_transfer->elevator_left);
}

TEST(ActiveActuatorConfigurationTest, PositionSurvivorContinuesPhysicalTransfer) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    ControlSurfaceActuatorManager manager;
    auto primary = makeTestActuator("PRIMARY");
    auto secondary = makeTestActuator("SECONDARY");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, primary), StatusCode::OK);
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, secondary, true),
              StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    auto requested = createDeflections();
    requested.elevator_left = 0.0;
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    ASSERT_EQ(manager.setActuatorEnabled("PRIMARY", false), StatusCode::OK);
    requested.elevator_left = 8.0;
    const size_t primary_calls = primary->calls;
    const size_t secondary_calls = secondary->calls;
    ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);
    EXPECT_EQ(primary->calls, primary_calls);
    EXPECT_EQ(secondary->calls, secondary_calls + 1);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 2.0);
    EXPECT_TRUE(manager.getFeedback(ControlSurfaceType::ELEVATOR_LEFT).position_valid);
}

TEST(ActiveActuatorConfigurationTest, PhysicalBoardsCompareFeedbackBeforeWriting) {
    using namespace std::chrono_literals;
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04 IR-FCC-02");
    const auto permit = [] { return true; };
    using Paths = FCCActuatorPaths<decltype(permit)>;
    Paths::Managers managers;
    auto primary = makeTestActuator("BOARD_A");
    auto secondary = makeTestActuator("BOARD_B");
    for (size_t i = 0; i < managers.size(); ++i) {
        managers[i] = std::make_shared<ControlSurfaceActuatorManager>();
        ASSERT_EQ(managers[i]->addActuator(ControlSurfaceType::ELEVATOR_LEFT,
                                            i ? secondary : primary), StatusCode::OK);
        ASSERT_EQ(managers[i]->initialize(), StatusCode::OK);
    }
    Paths paths;
    paths.start(managers);
    auto frame = createDeflections();
    const auto send = [&](bool transfer) {
        return paths.send(frame, transfer, {}, permit, std::chrono::steady_clock::now() + 100ms);
    };
    primary->position = 1.09;
    secondary->position = 1.5;
    const auto rejected = send(true);
    for (size_t i = 0; i < managers.size(); ++i) {
        EXPECT_NE(rejected[i].status, StatusCode::OK);
        EXPECT_FALSE(managers[i]->getLastAcceptedDeflections());
        EXPECT_EQ(managers[i]->getFailoverTransientMetrics().feedback_disagreements, 1U);
    }
    EXPECT_EQ(primary->calls, 0U);
    EXPECT_EQ(secondary->calls, 0U);

    // Within tolerance, both boards must honor the more restrictive reading.
    secondary->position = 1.12;
    const auto accepted = send(true);
    for (const auto& receipt : accepted) {
        ASSERT_EQ(receipt.status, StatusCode::OK);
        ASSERT_TRUE(receipt.reference);
        EXPECT_DOUBLE_EQ(receipt.reference->elevator_left, 3.0);
    }
    primary->position = 1.8;
    secondary->position = 1.3;
    const auto interrupted = send(false);
    for (const auto& receipt : interrupted) EXPECT_NE(receipt.status, StatusCode::OK);
    EXPECT_EQ(primary->calls, 1U);
    EXPECT_EQ(secondary->calls, 1U);
    for (const auto& manager : managers) {
        EXPECT_FALSE(manager->getFeedback(ControlSurfaceType::ELEVATOR_LEFT).position_valid);
    }

    // One sensor reports excessive travel even though the average is below two degrees.
    primary->position = 3.10;
    secondary->position = 3.08;
    const auto exceeded = send(true);
    for (size_t i = 0; i < managers.size(); ++i) {
        EXPECT_NE(exceeded[i].status, StatusCode::OK);
        EXPECT_EQ(managers[i]->getFailoverTransientMetrics().measured_violations, 1U);
    }
    EXPECT_EQ(primary->calls, 1U);
    EXPECT_EQ(secondary->calls, 1U);
}

TEST(ActiveActuatorConfigurationTest, StaleAndRepeatedSamplesCannotMoveTheTransferOrigin) {
    using namespace std::chrono_literals;
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    auto actuator = makeTestActuator("TRANSFER_SENSOR");
    ControlSurfaceActuatorManager manager;
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    auto frame = createDeflections();
    actuator->sample_time = std::chrono::steady_clock::now() - 30ms;
    EXPECT_NE(manager.sendFailoverCommands(frame), StatusCode::OK);
    EXPECT_EQ(actuator->calls, 0U);
    actuator->sample_time = std::chrono::steady_clock::now();
    ASSERT_EQ(manager.sendCommands(frame), StatusCode::OK);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 2.0);
    actuator->position = 1.5;
    EXPECT_NE(manager.sendCommands(frame), StatusCode::OK);
    EXPECT_EQ(actuator->calls, 1U);
    actuator->sample_time.reset();
    ASSERT_EQ(manager.sendCommands(frame), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 2.0);
    EXPECT_EQ(manager.getFailoverTransientMetrics().missing_measurements, 2U);
}

TEST(ActiveActuatorConfigurationTest, UnconstrainedTransferStillLimitsRemainingTravel) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    auto actuator = makeTestActuator("REVERSAL");
    ControlSurfaceActuatorManager manager;
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    auto frame = createDeflections();
    frame.elevator_left = 1.2;
    ASSERT_EQ(manager.sendFailoverCommands(frame), StatusCode::OK);
    ASSERT_FALSE(manager.getCurrentCommands().front().failover_transient_constrained);
    actuator->position = 1.2;
    frame.elevator_left = -1.0;
    ASSERT_EQ(manager.sendCommands(frame), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 0.4);
    manager.resetFailoverTransientMetrics();
    actuator->position = 0.3;
    EXPECT_NE(manager.sendCommands(frame), StatusCode::OK);
    EXPECT_EQ(actuator->calls, 2U);
    EXPECT_NEAR(manager.getFailoverTransientMetrics().max_cumulative_travel_deg, 2.1, 1e-9);
    EXPECT_FALSE(manager.getFailoverTransientMetrics().all_steps_within_limit);
}

TEST(ActiveActuatorConfigurationTest, PhysicalPathsDoNotWaitForAStalledPeer) {
    using namespace std::chrono_literals;
    RecordProperty("requirements", "IR-FCC-02 SR-FCC-05 SR-FCC-07 CR-HW-03");
    const auto permitted = [] { return true; };
    using Paths = FCCActuatorPaths<decltype(permitted)>;
    Paths::Managers managers;
    auto slow = makeTestActuator("PRIMARY");
    auto peer = makeTestActuator("SECONDARY");
    for (size_t i = 0; i < managers.size(); ++i) {
        managers[i] = std::make_shared<ControlSurfaceActuatorManager>();
        ASSERT_EQ(managers[i]->addActuator(ControlSurfaceType::ELEVATOR_LEFT, i ? peer : slow),
                  StatusCode::OK);
        ASSERT_EQ(managers[i]->initialize(), StatusCode::OK);
    }
    std::promise<void> release;
    const auto gate = release.get_future().share();
    std::atomic<bool> blocked{false};
    slow->on_send = [&] {
        blocked.store(true);
        gate.wait_for(2s);
    };
    Paths paths;
    paths.start(managers);
    auto frame = createDeflections();
    frame.elevator_left = 5.0;
    const auto first = paths.send(frame, false, {}, permitted,
                                  std::chrono::steady_clock::now() + 100ms);
    EXPECT_TRUE(blocked.load());
    EXPECT_EQ(first[0].status, StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(first[1].status, StatusCode::OK);
    EXPECT_EQ(peer->calls, 1U);
    frame.elevator_left = 6.0;
    const auto next = paths.send(frame, false, {true, false}, permitted,
                                 std::chrono::steady_clock::now() + 100ms);
    EXPECT_EQ(next[0].status, StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(next[1].status, StatusCode::OK);
    EXPECT_EQ(peer->calls, 2U);
    release.set_value();
    paths.stop();
    EXPECT_EQ(slow->calls, 1U);
    EXPECT_FALSE(managers[0]->getLastAcceptedDeflections());

    slow->on_send = {};
    slow->position = peer->position = 3.0;
    paths.start(managers);
    frame.elevator_left = 16.0;
    const auto recovered = paths.send(frame, false, {true, false}, permitted,
                                      std::chrono::steady_clock::now() + 100ms);
    paths.stop();
    ASSERT_EQ(recovered[0].status, StatusCode::OK);
    ASSERT_TRUE(recovered[0].reference);
    ASSERT_TRUE(next[1].reference);
    EXPECT_DOUBLE_EQ(next[1].reference->elevator_left, 6.0);
    EXPECT_DOUBLE_EQ(recovered[0].reference->elevator_left, slow->position + 2.0);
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

TEST(ActiveActuatorConfigurationTest, CumulativeMeasuredTravelStopsFailoverAtItsLimit) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    ControlSurfaceActuatorManager manager;
    auto actuator = makeTestActuator("TRAVEL");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    actuator->position = 0.0;
    auto requested = createDeflections();
    requested.elevator_left = 0.0;
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    requested.elevator_left = 1.0;
    ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);

    for (const double position : {0.5, 1.0, 0.5, 1.0}) {
        actuator->position = position;
        ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);
    }

    const auto at_limit = manager.getFailoverTransientMetrics();
    EXPECT_NEAR(at_limit.max_cumulative_travel_deg, 2.0, 1e-9);
    EXPECT_TRUE(at_limit.all_steps_within_limit);
    const size_t accepted_send_count = actuator->calls;

    actuator->position = 0.5;
    EXPECT_NE(manager.sendFailoverCommands(requested), StatusCode::OK);
    EXPECT_EQ(actuator->calls, accepted_send_count);

    const auto exceeded = manager.getFailoverTransientMetrics();
    EXPECT_NEAR(exceeded.max_cumulative_travel_deg, 2.5, 1e-9);
    EXPECT_FALSE(exceeded.all_steps_within_limit);
    manager.resetFailoverTransientMetrics();
    EXPECT_NE(manager.sendFailoverCommands(requested), StatusCode::OK);
    EXPECT_EQ(actuator->calls, accepted_send_count);
    ASSERT_EQ(manager.emergencyShutdown(), StatusCode::OK);
    ASSERT_EQ(manager.setActuatorEnabled("TRAVEL", true), StatusCode::OK);
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getCurrentCommands().front().failover_reference_position, 0.5);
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
        ASSERT_TRUE(manager->getFailoverReference());
        EXPECT_DOUBLE_EQ(manager->getFailoverReference()->elevator_right, 8.2);
        ASSERT_NE(manager->sendFailoverCommands(requested), StatusCode::OK);
        const auto complete = manager->getLastAcceptedDeflections();
        ASSERT_TRUE(complete);
        EXPECT_EQ(complete->timestamp, first->timestamp);
        EXPECT_DOUBLE_EQ(complete->elevator_right, first->elevator_right);
        const auto partial = manager->getFailoverReference();
        ASSERT_TRUE(partial);
        EXPECT_DOUBLE_EQ(partial->elevator_left, 0.9);
        const auto paths = manager->getCurrentCommands();
        for (const auto& path : paths) {
            if (path.surface_type == ControlSurfaceType::ELEVATOR_RIGHT) {
                EXPECT_DOUBLE_EQ(partial->elevator_right, path.command.position);
                EXPECT_LE(std::abs(partial->elevator_right - path.failover_reference_position), 2.0);
            }
        }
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
        EXPECT_LE(std::abs(restored->elevator_left - feedback.actual_position), 2.0);
        if (feedback.position_error < -0.5) {
            EXPECT_DOUBLE_EQ(restored->elevator_left, feedback.commanded_position);
        }
        EXPECT_GT(restored->timestamp, first->timestamp);
        ASSERT_EQ(manager->sendCommands(requested), StatusCode::OK);
        ASSERT_TRUE(manager->getLastAcceptedDeflections());
        EXPECT_LE(std::abs(manager->getLastAcceptedDeflections()->elevator_left -
                           feedback.actual_position), 2.0);
        EXPECT_LE(manager->getFailoverTransientMetrics().max_applied_step_deg, 2.0 + 1e-9);
    }
}

TEST(ActiveActuatorConfigurationTest, TransferUsesEachLatestMeasuredPosition) {
    RecordProperty("requirements", "FR-FCC-03 FR-FCC-07 SR-FCC-05 SR-FCC-07 VR-FCC-04");
    ControlSurfaceActuatorManager previous;
    ControlSurfaceActuatorManager receiver;
    const auto previous_left = makeTestActuator("PREVIOUS_LEFT");
    const auto previous_right = makeTestActuator("PREVIOUS_RIGHT");
    const auto receiver_left = makeTestActuator("RECEIVER_LEFT");
    const auto receiver_right = makeTestActuator("RECEIVER_RIGHT");
    receiver_left->position = 0.46;
    receiver_right->position = -0.46;

    ASSERT_EQ(previous.addActuator(ControlSurfaceType::ELEVATOR_LEFT, previous_left), StatusCode::OK);
    ASSERT_EQ(previous.addActuator(ControlSurfaceType::ELEVATOR_RIGHT, previous_right), StatusCode::OK);
    ASSERT_EQ(receiver.addActuator(ControlSurfaceType::ELEVATOR_LEFT, receiver_left), StatusCode::OK);
    ASSERT_EQ(receiver.addActuator(ControlSurfaceType::ELEVATOR_RIGHT, receiver_right), StatusCode::OK);
    ASSERT_EQ(previous.initialize(), StatusCode::OK);
    ASSERT_EQ(receiver.initialize(), StatusCode::OK);

    auto previous_command = createDeflections();
    previous_command.elevator_left = -8.3;
    previous_command.elevator_right = 7.6;
    ASSERT_EQ(previous.sendCommands(previous_command), StatusCode::OK);
    const auto peer_history = previous.getLastAcceptedDeflections();
    ASSERT_TRUE(peer_history);
    EXPECT_DOUBLE_EQ(peer_history->elevator_left, -8.3);
    EXPECT_DOUBLE_EQ(peer_history->elevator_right, 7.6);

    auto requested = createDeflections();
    requested.elevator_left = 20.0;
    requested.elevator_right = -20.0;
    for (int transfer = 0; transfer < 2; ++transfer) {
        ASSERT_EQ(receiver.sendFailoverCommands(requested, *peer_history), StatusCode::OK);
        const auto accepted = receiver.getLastAcceptedDeflections();
        ASSERT_TRUE(accepted);
        EXPECT_DOUBLE_EQ(accepted->elevator_left, 2.4);
        EXPECT_DOUBLE_EQ(accepted->elevator_right, -2.4);

        const auto paths = receiver.getCurrentCommands();
        ASSERT_EQ(paths.size(), 2U);
        for (const auto& path : paths) {
            EXPECT_EQ(path.command.timestamp, accepted->timestamp);
            EXPECT_TRUE(path.command_valid);
            if (path.surface_type == ControlSurfaceType::ELEVATOR_LEFT) {
                EXPECT_DOUBLE_EQ(path.failover_reference_position, 0.46);
                EXPECT_DOUBLE_EQ(path.command.position, 2.4);
            } else {
                ASSERT_EQ(path.surface_type, ControlSurfaceType::ELEVATOR_RIGHT);
                EXPECT_DOUBLE_EQ(path.failover_reference_position, -0.46);
                EXPECT_DOUBLE_EQ(path.command.position, -2.4);
            }
            EXPECT_LE(std::abs(path.command.position - path.failover_reference_position),
                      2.0 + 1e-9);
        }
    }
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
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, first->position + 2.0);
    ASSERT_EQ(manager.emergencyShutdown(), StatusCode::OK);
    for (const auto& path : manager.getCurrentCommands()) {
        EXPECT_FALSE(path.command_valid);
    }
    EXPECT_NE(manager.sendCommands(requested), StatusCode::OK);
}

TEST(ActiveActuatorConfigurationTest, TrackingLagConstrainsOnlyFurtherTravel) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    for (const Degrees previous : {-1.0, 1.0}) {
        SCOPED_TRACE(previous);
        ControlSurfaceActuatorManager manager;
        auto actuator = makeTestActuator("TRACKING_" + std::to_string(previous));
        ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator), StatusCode::OK);
        ASSERT_EQ(manager.initialize(), StatusCode::OK);

        auto requested = createDeflections();
        requested.elevator_left = previous;
        actuator->position = previous;
        ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);

        actuator->position = 0.0;
        requested.elevator_left = previous * 8.0;
        ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);
        auto commands = manager.getCurrentCommands();
        ASSERT_EQ(commands.size(), 1U);
        EXPECT_DOUBLE_EQ(commands.front().command.position, previous);
        EXPECT_TRUE(commands.front().failover_transient_constrained);
        EXPECT_GT(previous * commands.front().command.rate, 0.0);
        const auto lag_metrics = manager.getFailoverTransientMetrics();
        EXPECT_GT(lag_metrics.tracking_errors, 0U);
        EXPECT_DOUBLE_EQ(lag_metrics.max_tracking_error_deg, 1.0);

        requested.elevator_left = previous * -8.0;
        ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);
        commands = manager.getCurrentCommands();
        ASSERT_EQ(commands.size(), 1U);
        EXPECT_LE(previous * commands.front().command.position, 0.0);
        EXPECT_TRUE(commands.front().failover_transient_constrained);
    }
}

TEST(ActiveActuatorConfigurationTest, TrackingNominalResponseAndRecovery) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    auto requested = createDeflections();
    requested.elevator_left = 8.0;
    auto first_request = createDeflections();
    first_request.elevator_left = 1.0;

    ControlSurfaceActuatorManager nominal;
    auto nominal_actuator = makeTestActuator("TRACKING_NOMINAL");
    nominal_actuator->position = 1.0;
    ASSERT_EQ(nominal.addActuator(ControlSurfaceType::ELEVATOR_LEFT, nominal_actuator),
              StatusCode::OK);
    ASSERT_EQ(nominal.initialize(), StatusCode::OK);
    ASSERT_EQ(nominal.sendCommands(first_request), StatusCode::OK);
    ASSERT_EQ(nominal.sendFailoverCommands(requested), StatusCode::OK);
    auto commands = nominal.getCurrentCommands();
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_DOUBLE_EQ(commands.front().command.position, 3.0);
    EXPECT_EQ(nominal.getFailoverTransientMetrics().tracking_errors, 0U);

    ControlSurfaceActuatorManager recovering;
    auto actuator = makeTestActuator("TRACKING_RECOVERY");
    actuator->position = 1.0;
    ASSERT_EQ(recovering.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator),
              StatusCode::OK);
    ASSERT_EQ(recovering.initialize(), StatusCode::OK);
    ASSERT_EQ(recovering.sendCommands(first_request), StatusCode::OK);

    actuator->position = 0.0;
    ASSERT_EQ(recovering.sendFailoverCommands(requested), StatusCode::OK);
    commands = recovering.getCurrentCommands();
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_DOUBLE_EQ(commands.front().command.position, 1.0);

    actuator->position = 1.0;
    ASSERT_EQ(recovering.sendFailoverCommands(requested), StatusCode::OK);
    commands = recovering.getCurrentCommands();
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_DOUBLE_EQ(commands.front().command.position, 2.0);
    EXPECT_GT(recovering.getFailoverTransientMetrics().tracking_errors, 0U);
    EXPECT_DOUBLE_EQ(recovering.getFailoverTransientMetrics().max_tracking_error_deg, 1.0);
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
    TimePoint receipt = std::chrono::steady_clock::now();
    EXPECT_EQ(manager.trySendCommands(frame, false, nullptr, permitted, &receipt),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(receipt, TimePoint{});
    EXPECT_EQ(first->calls, 0U);
    EXPECT_EQ(second->calls, 0U);
    EXPECT_FALSE(manager.getLastAcceptedDeflections());

    current = true;
    ASSERT_EQ(manager.trySendCommands(frame, false, nullptr, permitted, &receipt), StatusCode::OK);
    const auto accepted = manager.getLastAcceptedDeflections();
    ASSERT_TRUE(accepted);
    EXPECT_EQ(receipt, accepted->timestamp);
    std::optional<ControlSurfaceDeflections> peer;
    EXPECT_FALSE(manager.tryGetLastAcceptedDeflections(peer, std::chrono::steady_clock::now()));
    EXPECT_FALSE(peer);
    ASSERT_TRUE(manager.tryGetLastAcceptedDeflections(
        peer, std::chrono::steady_clock::now() + std::chrono::seconds(1)));
    ASSERT_TRUE(peer);
    EXPECT_EQ(peer->timestamp, receipt);
    first->on_send = [&] { current = false; };
    frame.elevator_left = 6.8;
    frame.elevator_right = 6.8;
    ASSERT_EQ(manager.trySendCommands(frame, false, nullptr, permitted, &receipt),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(receipt, TimePoint{});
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
    first->position = 6.0;
    second->position = 4.0;
    frame.elevator_left = -14.0;
    frame.elevator_right = -14.0;
    ASSERT_EQ(manager.trySendCommands(frame, true, &*reference, permitted), StatusCode::OK);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, first->position - 2.0);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_right, second->position - 2.0);
}

TEST(ActiveActuatorConfigurationTest, OrdinaryDispatchMonitorsDisplacementFromTransferOrigin) {
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    ControlSurfaceActuatorManager manager;
    auto actuator = makeTestActuator("TRANSFER_WINDOW");
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    auto requested = createDeflections();
    requested.elevator_left = 12.0;
    actuator->position = 0.0;
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 12.0);

    ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 2.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(110));
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 2.0);
    EXPECT_DOUBLE_EQ(manager.getCurrentCommands().front().failover_reference_position, 0.0);

    actuator->position = 2.01;
    EXPECT_NE(manager.sendCommands(requested), StatusCode::OK);
    const auto metrics = manager.getFailoverTransientMetrics();
    EXPECT_EQ(metrics.measured_violations, 1U);
    EXPECT_NEAR(metrics.max_measured_displacement_deg, 2.01, 1e-9);
    EXPECT_FALSE(metrics.all_steps_within_limit);
}

TEST(ActiveActuatorConfigurationTest, SettledTransferReturnsToOrdinaryDelivery) {
    using namespace std::chrono_literals;
    RecordProperty("requirements", "FR-FCC-07 SR-FCC-07 VR-FCC-04");
    auto actuator = makeTestActuator("SETTLED");
    ControlSurfaceActuatorManager manager;
    ASSERT_EQ(manager.addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    auto requested = createDeflections();
    requested.elevator_left = 5.0;
    ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);
    ASSERT_TRUE(manager.getLastAcceptedDeflections());
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 2.0);
    actuator->position = 2.0;
    std::this_thread::sleep_for(110ms);
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 4.0);
    actuator->position = 4.0;
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 5.0);
    requested.elevator_left = 12.0;
    ASSERT_EQ(manager.sendCommands(requested), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getLastAcceptedDeflections()->elevator_left, 12.0);
    actuator->position = 10.0;
    ASSERT_EQ(manager.sendFailoverCommands(requested), StatusCode::OK);
    EXPECT_DOUBLE_EQ(manager.getCurrentCommands().front().failover_reference_position, 10.0);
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

namespace {
namespace hal = autopilot::hal;
using hal::HALResult;

// The board fixture models separate MPU address spaces for immutable configuration
// and live payloads. Each host allocation gets a bounded range in the simulated bank.
class TestPayloadBank {
public:
    static hal::platform::RuntimeMemoryRange create() {
        auto bank = std::make_shared<TestPayloadBank>();
        return {reinterpret_cast<uintptr_t>(bank->storage_.data()), bank->storage_.size(),
                [bank](uintptr_t address, size_t bytes) { return bank->map(address, bytes); }};
    }

private:
    uintptr_t map(uintptr_t address, size_t bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto next = allocations_.upper_bound(address);
        if (next != allocations_.begin()) {
            const auto& [start, mapped] = *std::prev(next);
            const auto offset = address - start;
            if (offset <= mapped.second && bytes <= mapped.second - offset) {
                return mapped.first + offset;
            }
        }
        auto& span = allocations_[address];
        if (bytes > span.second) {
            if (bytes > storage_.size() - used_) return 0;
            span = {reinterpret_cast<uintptr_t>(storage_.data() + used_), bytes};
            used_ += bytes;
        }
        return span.first;
    }

    std::mutex mutex_;
    std::map<uintptr_t, std::pair<uintptr_t, size_t>> allocations_;
    size_t used_ = 0;
    alignas(4096) std::array<uint8_t, 65536> storage_{};
};

class TestPlatform final : public hal::platform::SimulationHAL {
public:
    explicit TestPlatform(uint32_t id) : id_(id) {}
    hal::HardwarePlatform get_platform() const override { return hal::HardwarePlatform::X86_64; }
    uint32_t get_unique_device_id() const override { return id_; }
    bool get_fcc_memory_protection_layout(
        hal::platform::FCCMemoryProtectionLayout& layout) const override {
        if (!hal::platform::SimulationHAL::get_fcc_memory_protection_layout(layout)) return false;
        layout.physical_hardware = true;
        layout.writable_fcc_payloads = TestPayloadBank::create();
        layout.read_only_configuration_payloads = TestPayloadBank::create();
        return true;
    }
private:
    uint32_t id_;
};

// Exercise the real board startup contract with isolated simulated devices.
class TestBoard final : public hal::BoardSupportPackage {
public:
    explicit TestBoard(std::string serial) : serial_(std::move(serial)) {}
    BoardConfiguration get_configuration() const override {
        auto config = devices_->get_configuration();
        config.board_type = hal::BoardType::AVIONICS_FCC;
        config.serial_number = serial_;
        return config;
    }
    HALResult initialize() override { ++starts; return devices_->initialize(); }
    HALResult shutdown() override { return devices_->shutdown(); }
    HALResult reset() override { return devices_->reset(); }
    HALResult perform_power_on_self_test() override { return devices_->perform_power_on_self_test(); }
    HALResult perform_continuous_built_in_test() override {
        ++checks;
        return fail_check ? HALResult::ERROR_SELF_TEST_FAILED : devices_->perform_continuous_built_in_test();
    }
    std::shared_ptr<hal::SensorConnector> get_sensor_connector(uint32_t id) override {
        return devices_->get_sensor_connector(id);
    }
    std::shared_ptr<hal::PowerSupply> get_power_supply() override { return devices_->get_power_supply(); }
    std::shared_ptr<hal::TemperatureMonitor> get_temperature_monitor() override {
        return devices_->get_temperature_monitor();
    }
    HALResult configure_redundancy(uint32_t a, uint32_t b) override {
        return devices_->configure_redundancy(a, b);
    }
    HALResult switch_to_backup_channel(uint32_t id) override { return devices_->switch_to_backup_channel(id); }
    HALResult enable_hardware_watchdog(uint32_t ms) override { return devices_->enable_hardware_watchdog(ms); }
    HALResult kick_hardware_watchdog() override { return devices_->kick_hardware_watchdog(); }
    HALResult disable_hardware_watchdog() override { return devices_->disable_hardware_watchdog(); }
    HALResult get_unique_id(uint8_t* buffer, size_t size) const override { return devices_->get_unique_id(buffer, size); }
    HALResult get_boot_reason() const override { return devices_->get_boot_reason(); }
    uint32_t get_reset_count() const override { return devices_->get_reset_count(); }
    uint32_t get_operating_hours() const override { return devices_->get_operating_hours(); }
    int starts = 0;
    int checks = 0;
    bool fail_check = false;
private:
    std::string serial_;
    std::unique_ptr<hal::BoardSupportPackage> devices_ =
        hal::BSPFactory::create_bsp(hal::BoardType::SIMULATION_BOARD);
};

class TestProcessor final : public FCCControlProcessorHandle {
public:
    explicit TestProcessor(const FCCPhysicalChannelConfiguration& channel)
        : channel_(channel.channel_id), name_(channel.processor.processor_id) {}
    StatusCode initialize() override { return StatusCode::OK; }
    StatusCode performBuiltInTest() override { return StatusCode::OK; }
    StatusCode start() override { return StatusCode::OK; }
    StatusCode shutdown() override { return StatusCode::OK; }
    StatusCode setTargets(Feet, Degrees, double) override { return StatusCode::OK; }
    bool isHealthy() const override { return true; }
    bool isPhysicalProcessor() const override { return true; }
    bool supportsVerifiedResponses() const override { return true; }
    std::string getProcessorIdentity() const override { return name_; }
    double getUtilizationPercent() const override { return 10.0; }
    ControlCommands processSensorData(const SensorData&, AutopilotMode,
                                      const FMSGuidanceTargets&, uint64_t) override {
        ADD_FAILURE() << "Unverified processor path was selected";
        return {};
    }
    FCCControlProcessorResponse processVerifiedInput(const SensorData& input, AutopilotMode,
            const FMSGuidanceTargets&, uint64_t sequence) override {
        ControlCommands commands;
        commands.valid = true;
        commands.elevator = 0.1;
        return {commands, channel_, sequence, input.timestamp};
    }
private:
    int channel_;
    std::string name_;
};

class ReferenceTestProcessor final : public FCCControlProcessorHandle {
public:
    enum class Stall { NONE, TARGETS, COMPUTE };

    ReferenceTestProcessor(int channel_id,
                           std::string processor_id,
                           const AircraftConfiguration& aircraft)
        : channel_id_(channel_id),
          processor_id_(std::move(processor_id)),
          reference_(channel_id, aircraft) {}

    StatusCode initialize() override { return reference_.initialize(); }
    StatusCode performBuiltInTest() override { return StatusCode::OK; }
    StatusCode start() override { return StatusCode::OK; }
    StatusCode shutdown() override { return StatusCode::OK; }
    StatusCode setTargets(Feet altitude, Degrees heading, double vertical_speed) override {
        if (fail_targets.load()) throw std::runtime_error("Processor target transfer failure");
        ++target_updates;
        waitForRelease(Stall::TARGETS);
        reference_.setTargets(altitude, heading, vertical_speed);
        return StatusCode::OK;
    }
    bool isHealthy() const override { return true; }
    bool isPhysicalProcessor() const override { return true; }
    bool supportsVerifiedResponses() const override { return true; }
    std::string getProcessorIdentity() const override { return processor_id_; }
    double getUtilizationPercent() const override {
        if (fail_monitor.load()) throw std::runtime_error("Processor telemetry failure");
        return 10.0;
    }
    std::atomic<bool> fail_targets{false};
    std::atomic<bool> fail_monitor{false};
    std::function<void()> before_reply;
    std::atomic<unsigned> target_updates{0};
    std::atomic<Stall> stall{Stall::NONE};
    std::atomic<TimePoint> blocked_at{TimePoint{}};
    std::atomic<bool> resumed{false};
    void release() {
        if (!released_) resume_.set_value();
        released_ = true;
    }
    size_t callCount() const { return calls_.load(); }
    void injectOffset(double offset, uint64_t first_sequence) {
        elevator_offset_.store(offset);
        first_fault_sequence_.store(first_sequence);
    }
    void invalidateResponsesFrom(uint64_t first_sequence) {
        first_invalid_sequence_.store(first_sequence);
    }
    ControlCommands processSensorData(const SensorData&, AutopilotMode,
                                      const FMSGuidanceTargets&, uint64_t) override {
        ADD_FAILURE() << "Unverified processor path was selected";
        return {};
    }
    FCCControlProcessorResponse processVerifiedInput(
        const SensorData& input, AutopilotMode mode,
        const FMSGuidanceTargets& guidance, uint64_t sequence) override {
        ++calls_;
        waitForRelease(Stall::COMPUTE);
        auto commands = reference_.process(input, mode, guidance, sequence);
        if (before_reply) before_reply();
        if (sequence >= first_invalid_sequence_.load()) {
            return {commands, channel_id_ + 2, sequence, input.timestamp};
        }
        if (commands.valid && sequence >= first_fault_sequence_.load()) {
            commands.elevator += elevator_offset_.load();
        }
        return {commands, channel_id_, sequence, input.timestamp};
    }

private:
    void waitForRelease(Stall point) {
        if (stall.load() != point) return;
        blocked_at = std::chrono::steady_clock::now();
        gate_.wait_for(std::chrono::seconds(2));
        resumed = true;
    }

    bool released_ = false;
    std::promise<void> resume_;
    std::shared_future<void> gate_ = resume_.get_future().share();
    int channel_id_;
    std::string processor_id_;
    FCCChannel reference_;
    std::atomic<size_t> calls_{0};
    std::atomic<uint64_t> first_fault_sequence_{UINT64_MAX};
    std::atomic<uint64_t> first_invalid_sequence_{UINT64_MAX};
    std::atomic<double> elevator_offset_{0.0};
};

class PhysicalDuplexDisagreementTest : public ::testing::Test {
protected:
    struct PeerSockets {
        int fds[2]{-1, -1};
        ~PeerSockets() {
            for (const int fd : fds) {
                if (fd >= 0) ::close(fd);
            }
        }
    } peers;

    void TearDown() override {
        for (auto& processor : processors) {
            if (processor) processor->release();
        }
        if (voter_started) EXPECT_EQ(voter.stop(), StatusCode::OK);
        if (architecture) EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
    }

    void configure() {
        ASSERT_EQ(fusion.initialize(), StatusCode::OK);
        const auto resources = TestUtils::createDualPhysicalChannelConfigurations();
        std::array<std::shared_ptr<TestBoard>, 2> boards;
        ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, peers.fds), 0);
        configs.resize(2);
        inputs.resize(2);
        for (size_t i = 0; i < configs.size(); ++i) {
            auto& config = configs[i];
            const auto& hardware = resources[i];
            config.instance_id = hardware.channel_id;
            config.cross_channel_transport = CrossChannelTransport::CONNECTED_DATAGRAM;
            config.cross_channel_peer_endpoints = {
                {1 - config.instance_id, {}, 0, peers.fds[i]}};
            config.physical_resources = hardware;
            config.processor_type = hardware.processor.processor_type;
            config.physical_location = hardware.physical_location.location_id;
            config.power_supply_id = hardware.power_supply.supply_id;
            config.io_board_id = hardware.io_board.board_id;
            config.max_power_watts = 100.0;
            config.operating_temperature_c = 85.0;
            config.independent_power_supply = config.independent_cooling = true;
            config.network_interface_id = "disagreement_network" + std::to_string(i);
            config.sensor_source_id = "disagreement_sensor" + std::to_string(i);
            config.externally_scheduled_control = true;
            config.expected_processor_device_id = i + 1;
            config.platform_hal = std::make_shared<TestPlatform>(
                config.expected_processor_device_id);
            processors[i] = std::make_shared<ReferenceTestProcessor>(
                hardware.channel_id, hardware.processor.processor_id,
                config.aircraft_configuration);
            config.control_processor = processors[i];
            config.expected_board_serial_number = "disagreement_board" + std::to_string(i);
            boards[i] = std::make_shared<TestBoard>(config.expected_board_serial_number);
            config.board_support_package = boards[i];
            config.actuator_manager = std::make_shared<ControlSurfaceActuatorManager>();
            for (const auto surface : kConventionalSurfaces) {
                const auto prefix = config.io_board_id + "_" +
                    std::to_string(static_cast<int>(surface));
                for (const auto suffix : {"A", "B"}) {
                    const auto actuator = makeTestActuator(prefix + suffix);
                    ASSERT_EQ(config.actuator_manager->addActuator(
                                  surface, actuator, true),
                              StatusCode::OK);
                }
            }

            auto& sample = inputs[i];
            sample.state = TestUtils::createTestAircraftState();
            sample.origin = sample.state.origin =
                SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
            sample.fusion_metadata.origin = sample.origin;
            sample.fusion_metadata.source_id = config.sensor_source_id;
            sample.fusion_metadata.contributing_sources = {config.sensor_source_id};
            sample.fusion_metadata.valid = true;
            sample.fusion_metadata.quality_factor = 1.0;
            sample.fusion_metadata.confidence = 1.0;
            sample.airspeed_knots = sample.state.airspeed;
            sample.altitude_ft = sample.state.altitude;
            sample.aoa_deg = sample.state.angle_of_attack;
            sample.attitude = sample.state.attitude;
            sample.airspeed_valid = sample.altitude_valid = sample.attitude_valid = true;
            sample.aoa_valid = sample.rates_valid = true;
            sample.state.sensor_validity_flags = 0x3FU;
            sample.state.heading = sample.state.track = sample.state.attitude.yaw;
            sample.state.track_valid = true;
            sample.state.sensor_status.any_aoa_valid = true;
            sample.state.sensor_status.any_airspeed_valid = true;
            sample.state.sensor_status.aoa_primary_valid = true;
            sample.state.sensor_status.aoa_secondary_valid = false;
            sample.state.sensor_status.airspeed_primary_valid = true;
            sample.state.sensor_status.airspeed_secondary_valid = true;
            sample.state.sensor_status.aoa_primary_sensor_id = i == 0 ? "left_vane" : "right_vane";
            sample.state.sensor_status.aoa_primary_reading_available = true;
            sample.state.sensor_status.aoa_secondary_reading_available = false;
            sample.state.sensor_status.aoa_primary_deg = sample.aoa_deg;
        }

        architecture = std::make_shared<MultiFCCHardwareArchitecture>(2);
        ASSERT_EQ(architecture->initialize(configs), StatusCode::OK);
        auto display = std::make_shared<CockpitDisplayStatusInterface>();
        ASSERT_EQ(display->initialize(DisplayStatusConfig{}), StatusCode::OK);
        voter.setCockpitDisplayStatusInterface(display);
        voter.setHardwareRequiredAtStartup(true);
        voter.setPlatformHAL(std::make_shared<TestPlatform>(3));
        voter.setMemoryProtectionController(
            std::make_shared<FCCMemoryProtectionController>());
        ASSERT_EQ(voter.setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
        ASSERT_EQ(voter.setPhysicalChannelConfigurations(resources), StatusCode::OK);
        ASSERT_EQ(voter.initialize(), StatusCode::OK);
        ASSERT_EQ(architecture->startAll(), StatusCode::OK);
    }

    void start() {
        ASSERT_EQ(submit(), StatusCode::OK);
        ASSERT_EQ(voter.start(), StatusCode::OK);
        voter_started = true;
    }

    void refreshInputs() {
        const auto now = std::chrono::steady_clock::now();
        for (size_t i = 0; i < inputs.size(); ++i) {
            auto& input = inputs[i];
            input.timestamp = input.state.timestamp = now -
                (i == 0 ? std::chrono::milliseconds(1) : std::chrono::milliseconds(0));
            input.fusion_metadata.fusion_time = input.timestamp;
            input.state.sensor_status.aoa_primary_timestamp = input.timestamp;
        }
    }

    StatusCode submit() {
        refreshInputs();
        const auto fusion_status = fusion.updateWithIndependentSources({
            {"disagreement_sensor0", inputs[0], inputs[0].fusion_metadata.valid, "left_vane"},
            {"disagreement_sensor1", inputs[1], inputs[1].fusion_metadata.valid, "right_vane"}});
        if (fusion_status != StatusCode::OK) return fusion_status;
        const auto publication = fusion.getLatestPublishedState();
        if (!publication) return StatusCode::ERROR_INVALID_STATE;
        return voter.updatePublishedAircraftState(*publication, inputs);
    }

    ControlCommands processWithoutPublication() {
        refreshInputs();
        return architecture->process(inputs, AutopilotMode::NONE);
    }

    void assertNoIsolationAndNoFailover(uint64_t after_sequence) {
        for (int channel_id = 0; channel_id < 2; ++channel_id) {
            const auto instance = architecture->getInstance(channel_id);
            ASSERT_NE(instance, nullptr);
            EXPECT_TRUE(instance->isHardwareHealthy());
            const auto reply = instance->getCrossChannelData();
            EXPECT_TRUE(reply.valid);
            EXPECT_GT(reply.input_sequence, after_sequence);
        }
        const auto* manager = voter.getRedundancyManager();
        ASSERT_NE(manager, nullptr);
        EXPECT_EQ(manager->getChannelStatus(0), ChannelStatus::ACTIVE);
        EXPECT_EQ(manager->getChannelStatus(1), ChannelStatus::ACTIVE);
        EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 0U);
    }

    FCCActuatorDelivery awaitFrame(FCCActuatorSource source, uint32_t channel_mask,
                                   uint64_t after_cycle) {
        using namespace std::chrono_literals;
        const auto deadline = std::chrono::steady_clock::now() + 350ms;
        auto next_sample = std::chrono::steady_clock::now();
        auto frame = voter.getActuatorDelivery();
        while (std::chrono::steady_clock::now() < deadline) {
            if (std::chrono::steady_clock::now() >= next_sample) {
                EXPECT_EQ(submit(), StatusCode::OK);
                next_sample = std::chrono::steady_clock::now() + 10ms;
            }
            frame = voter.getActuatorDelivery();
            if (frame.cycle_id > after_cycle && frame.source == source &&
                frame.channel_mask == channel_mask) {
                return frame;
            }
            std::this_thread::sleep_for(1ms);
        }
        ADD_FAILURE() << "Timed out waiting for actuator source "
                      << static_cast<int>(source) << " and channel mask " << channel_mask
                      << ", observed source " << static_cast<int>(frame.source)
                      << " with mask " << frame.channel_mask;
        return frame;
    }

    FCCActuatorDelivery loseSensor(size_t channel, uint64_t after_cycle) {
        inputs[channel].fusion_metadata.valid = false;
        const auto survivor = FCCChannelVote::channelBit(static_cast<int>(1U - channel));
        const auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, survivor, after_cycle);
        EXPECT_EQ(architecture->getHealthyChannelMask(), survivor);
        EXPECT_FALSE(voter.isInSafeState());
        return frame;
    }

    void assertIsolatesChannel(size_t faulty_channel,
                               std::optional<size_t> sensor_loss_channel = std::nullopt) {
        using namespace std::chrono_literals;
        const size_t healthy_channel = 1U - faulty_channel;
        ASSERT_NO_FATAL_FAILURE(configure());
        ASSERT_NO_FATAL_FAILURE(start());

        const uint32_t healthy_bit = FCCChannelVote::channelBit(
            static_cast<int>(healthy_channel));
        auto frame = voter.getActuatorDelivery();
        frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, frame.cycle_id);
        if (sensor_loss_channel) {
            ASSERT_LT(*sensor_loss_channel, inputs.size());
            frame = loseSensor(*sensor_loss_channel, frame.cycle_id);
            inputs[*sensor_loss_channel].fusion_metadata.valid = true;
            frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, frame.cycle_id);
            EXPECT_EQ(frame.channel_mask, 3U);
            EXPECT_EQ(architecture->getHealthyChannelMask(), 3U);
            EXPECT_FALSE(voter.isInSafeState());
        }

        std::array<std::map<ControlSurfaceType, Degrees>, 2> prior_positions;
        for (size_t index = 0; index < configs.size(); ++index) {
            const auto paths = configs[index].actuator_manager->getCurrentCommands();
            for (const auto& path : paths) {
                if (path.command_valid) {
                    prior_positions[index][path.surface_type] = path.command.position;
                }
            }
        }

        ASSERT_FALSE(prior_positions[healthy_channel].empty());

        const auto recognition_start = std::chrono::steady_clock::now();
        processors[faulty_channel]->injectOffset(0.3, frame.input_sequence + 1);
        frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE,
                           healthy_bit, frame.cycle_id);
        EXPECT_LE(std::chrono::steady_clock::now() - recognition_start, 100ms);
        EXPECT_EQ(frame.channel_mask, healthy_bit);
        EXPECT_FALSE(voter.isInSafeState());
        EXPECT_EQ(architecture->getHealthyChannelMask(), healthy_bit);
        const auto* manager = voter.getRedundancyManager();
        ASSERT_NE(manager, nullptr);
        EXPECT_EQ(manager->getChannelStatus(static_cast<int>(faulty_channel)),
                  ChannelStatus::FAILED);
        EXPECT_EQ(manager->getActiveChannel(), static_cast<int>(healthy_channel));
        EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 1U);
        EXPECT_EQ(manager->getIsolationTimingMonitor().getEventsForChannel(
                      static_cast<int>(faulty_channel)).size(), 1U);
        size_t compared = 0;
        for (size_t index = 0; index < configs.size(); ++index) {
            const auto paths = configs[index].actuator_manager->getCurrentCommands();
            for (const auto& path : paths) {
                if (path.command_valid && prior_positions[index].count(path.surface_type)) {
                    ++compared;
                    EXPECT_NEAR(path.command.position,
                                prior_positions[index].at(path.surface_type), 2.0);
                }
            }
        }

        EXPECT_GT(compared, 0U);
        const size_t excluded_processor_calls = processors[faulty_channel]->callCount();
        for (int cycle = 0; cycle < 3; ++cycle) {
            frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE,
                               healthy_bit, frame.cycle_id);
            EXPECT_EQ(frame.channel_mask, healthy_bit);
            EXPECT_FALSE(voter.isInSafeState());
            EXPECT_EQ(architecture->getHealthyChannelMask(), healthy_bit);
            EXPECT_EQ(processors[faulty_channel]->callCount(), excluded_processor_calls);
        }
        EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 1U);
        EXPECT_EQ(manager->getIsolationTimingMonitor().getEventsForChannel(
                      static_cast<int>(faulty_channel)).size(), 1U);
        EXPECT_GT(processors[healthy_channel]->callCount(), 0U);
    }

    void verifyProcessorStall(size_t failed, ReferenceTestProcessor::Stall operation) {
        using namespace std::chrono_literals;
        ASSERT_NO_FATAL_FAILURE(configure());
        ASSERT_NO_FATAL_FAILURE(start());
        const auto initial = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, 0);
        const auto& stalled = processors[failed];
        const auto survivor = FCCChannelVote::channelBit(static_cast<int>(1U - failed));
        stalled->stall = operation;
        auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, survivor, initial.cycle_id);
        const auto blocked_at = stalled->blocked_at.load();
        ASSERT_NE(blocked_at, TimePoint{});
        EXPECT_GE(frame.accepted_at, blocked_at);
        EXPECT_LT(frame.accepted_at - blocked_at, 20ms);
        EXPECT_LE(frame.accepted_at - frame.sample_time, 40ms);
        EXPECT_FALSE(voter.isInSafeState());
        EXPECT_EQ(architecture->getHealthyChannelMask(), survivor);
        const auto instance = architecture->getInstance(static_cast<int>(failed));
        ASSERT_TRUE(instance);
        const auto unavailable = instance->getCrossChannelData();
        EXPECT_FALSE(unavailable.valid);
        EXPECT_FALSE(unavailable.mode_commands.mode_data_valid);
        EXPECT_FALSE(unavailable.commands.valid);
        SensorData last_input;
        uint64_t last_sequence = 0;
        EXPECT_FALSE(instance->getLastSensorData(last_input, last_sequence));
        const auto count = stalled->callCount();
        const auto sequence = frame.input_sequence;
        frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, survivor, frame.cycle_id);
        EXPECT_GT(frame.input_sequence, sequence);
        EXPECT_FALSE(stalled->resumed);
        EXPECT_EQ(stalled->callCount(), count);

        stalled->release();
        frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, survivor, frame.cycle_id);
        EXPECT_TRUE(stalled->resumed);
        EXPECT_EQ(stalled->callCount(), count);
        EXPECT_FALSE(instance->getCrossChannelData().valid);
        EXPECT_EQ(architecture->getHealthyChannelMask(), survivor);
        const auto* manager = voter.getRedundancyManager();
        ASSERT_NE(manager, nullptr);
        EXPECT_EQ(manager->getChannelStatus(static_cast<int>(failed)), ChannelStatus::FAILED);
        EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 1U);
    }

    DataFusionManager fusion;
    std::vector<FCCHardwareConfig> configs;
    std::vector<SensorData> inputs;
    std::array<std::shared_ptr<ReferenceTestProcessor>, 2> processors;
    std::shared_ptr<MultiFCCHardwareArchitecture> architecture;
    FlightControlComputer voter{50.0};
    bool voter_started = false;
};
}

TEST(ActiveActuatorConfigurationTest, PhysicalVoterChecksBothBoardsAndDrivesBothManagers) {
    RecordProperty("requirements", "IR-FCC-02 IR-FCC-04 IR-FCC-05 DR-FCC-06 SR-FCC-01");
    const auto resources = TestUtils::createDualPhysicalChannelConfigurations();
    struct PeerSockets {
        int fds[2]{-1, -1};
        ~PeerSockets() {
            for (const int fd : fds) {
                if (fd >= 0) ::close(fd);
            }
        }
    } peers;
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, peers.fds), 0);
    std::vector<FCCHardwareConfig> configs(2);
    std::array<std::shared_ptr<TestBoard>, 2> boards;
    std::array<std::vector<std::shared_ptr<HardwareIdentityActuator>>, 2> actuators;
    std::vector<SensorData> inputs(2);
    for (size_t i = 0; i < configs.size(); ++i) {
        auto& config = configs[i];
        const auto& hardware = resources[i];
        config.instance_id = hardware.channel_id;
        config.cross_channel_transport = CrossChannelTransport::CONNECTED_DATAGRAM;
        config.cross_channel_peer_endpoints = {{1 - config.instance_id, {}, 0, peers.fds[i]}};
        config.physical_resources = hardware;
        config.processor_type = hardware.processor.processor_type;
        config.physical_location = hardware.physical_location.location_id;
        config.power_supply_id = hardware.power_supply.supply_id;
        config.io_board_id = hardware.io_board.board_id;
        config.max_power_watts = 100.0;
        config.operating_temperature_c = 85.0;
        config.independent_power_supply = config.independent_cooling = true;
        config.network_interface_id = "network" + std::to_string(i);
        config.sensor_source_id = "sensor" + std::to_string(i);
        config.externally_scheduled_control = true;
        config.expected_processor_device_id = i + 1;
        config.platform_hal = std::make_shared<TestPlatform>(config.expected_processor_device_id);
        config.control_processor = std::make_shared<TestProcessor>(hardware);
        config.expected_board_serial_number = "board" + std::to_string(i);
        boards[i] = std::make_shared<TestBoard>(config.expected_board_serial_number);
        config.board_support_package = boards[i];
        config.actuator_manager = std::make_shared<ControlSurfaceActuatorManager>();
        for (const auto surface : kConventionalSurfaces) {
            const auto prefix = config.io_board_id + "_" + std::to_string(static_cast<int>(surface));
            for (const auto suffix : {"A", "B"}) {
                auto actuator = makeTestActuator(prefix + suffix);
                ASSERT_EQ(config.actuator_manager->addActuator(
                    surface, actuator, true), StatusCode::OK);
                actuators[i].push_back(std::move(actuator));
            }
        }
        auto& sample = inputs[i];
        sample.state = TestUtils::createTestAircraftState();
        sample.origin = sample.state.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        sample.fusion_metadata.origin = sample.origin;
        sample.fusion_metadata.source_id = config.sensor_source_id;
        sample.fusion_metadata.contributing_sources = {config.sensor_source_id};
        sample.fusion_metadata.quality_factor = 1.0;
        sample.fusion_metadata.confidence = 1.0;
        sample.fusion_metadata.valid = true;
        sample.airspeed_knots = sample.state.airspeed;
        sample.altitude_ft = sample.state.altitude;
        sample.aoa_deg = sample.state.angle_of_attack;
        sample.attitude = sample.state.attitude;
        sample.airspeed_valid = sample.altitude_valid = sample.attitude_valid = true;
        sample.aoa_valid = sample.rates_valid = true;
    }
    auto architecture = std::make_shared<MultiFCCHardwareArchitecture>(2);
    ASSERT_EQ(architecture->initialize(configs), StatusCode::OK);
    FlightControlComputer voter(50.0);
    auto display = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(display->initialize(DisplayStatusConfig{}), StatusCode::OK);
    voter.setCockpitDisplayStatusInterface(display);
    voter.setHardwareRequiredAtStartup(true);
    voter.setPlatformHAL(std::make_shared<TestPlatform>(3));
    voter.setMemoryProtectionController(std::make_shared<FCCMemoryProtectionController>());
    ASSERT_EQ(voter.setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
    ASSERT_EQ(voter.setPhysicalChannelConfigurations(resources), StatusCode::OK);
    ASSERT_EQ(voter.initialize(), StatusCode::OK);
    ASSERT_EQ(architecture->startAll(), StatusCode::OK);
    const auto submit = [&] {
        for (auto& input : inputs) {
            input.timestamp = input.state.timestamp = std::chrono::steady_clock::now();
            input.fusion_metadata.fusion_time = input.timestamp;
        }
        return voter.updateRedundantSensorData(inputs);
    };
    ASSERT_EQ(submit(), StatusCode::OK);
    ASSERT_EQ(voter.start(), StatusCode::OK);
    using namespace std::chrono_literals;
    const auto deadline = std::chrono::steady_clock::now() + 200ms;
    auto frame = voter.getActuatorDelivery();
    while (frame.source != FCCActuatorSource::CHANNEL_VOTE && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(5ms);
        ASSERT_EQ(submit(), StatusCode::OK);
        frame = voter.getActuatorDelivery();
    }
    ASSERT_EQ(frame.source, FCCActuatorSource::CHANNEL_VOTE)
        << "Safe state " << static_cast<int>(voter.getSafeStateEntryCondition());
    EXPECT_EQ(frame.channel_mask, 3U);
    EXPECT_EQ(frame.actuator_path_mask, 3U);
    EXPECT_EQ(frame.actuator_fault_mask, 0U);

    const auto output_positions = [](const std::vector<ExtendedActuatorCommand>& batch) {
        std::map<ControlSurfaceType, Degrees> positions;
        for (const auto& path : batch) positions[path.surface_type] = path.command.position;
        return positions;
    };
    const auto first_manager = configs[0].actuator_manager;
    const auto second_manager = configs[1].actuator_manager;
    ASSERT_EQ(first_manager->getCurrentCommands().size(), 10U);
    ASSERT_EQ(second_manager->getCurrentCommands().size(), 10U);
    EXPECT_EQ(output_positions(first_manager->getCurrentCommands()),
              output_positions(second_manager->getCurrentCommands()));

    const auto await_paths = [&](uint64_t after_cycle, uint32_t accepted_mask,
                                 uint32_t fault_mask) {
        const auto deadline = std::chrono::steady_clock::now() + 250ms;
        auto next_sample = std::chrono::steady_clock::now();
        auto observed = voter.getActuatorDelivery();
        while (std::chrono::steady_clock::now() < deadline) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_sample) {
                EXPECT_EQ(submit(), StatusCode::OK);
                next_sample = now + 15ms;
            }
            observed = voter.getActuatorDelivery();
            if (observed.cycle_id > after_cycle &&
                observed.source == FCCActuatorSource::CHANNEL_VOTE &&
                observed.actuator_path_mask == accepted_mask &&
                observed.actuator_fault_mask == fault_mask) {
                return observed;
            }
            std::this_thread::sleep_for(1ms);
        }
        ADD_FAILURE() << "Expected actuator paths " << accepted_mask
                      << " with faults " << fault_mask
                      << " after cycle " << after_cycle
                      << ", observed cycle " << observed.cycle_id
                      << " with paths " << observed.actuator_path_mask
                      << " and faults " << observed.actuator_fault_mask;
        return observed;
    };

    for (const auto& actuator : actuators[0]) {
        actuator->result = StatusCode::ERROR_HARDWARE_FAILURE;
    }
    auto one_path = await_paths(frame.cycle_id, 2U, 1U);
    EXPECT_EQ(one_path.channel_mask, 3U);
    EXPECT_EQ(one_path.actuator_channel, 1);
    const auto surviving_batch = second_manager->getCurrentCommands();
    ASSERT_EQ(surviving_batch.size(), 10U);
    for (const auto& path : surviving_batch) {
        EXPECT_TRUE(path.command_valid) << path.actuator_id;
    }

    for (int cycle = 0; cycle < 3; ++cycle) {
        const auto previous = one_path;
        one_path = await_paths(previous.cycle_id, 2U, 1U);
        EXPECT_EQ(one_path.channel_mask, 3U);
    }
    const auto degraded = voter.getCurrentDisplayStatus();
    EXPECT_TRUE(degraded.health_status.status.bits.primary_channel_ok);
    EXPECT_TRUE(degraded.health_status.status.bits.secondary_channel_ok);
    EXPECT_TRUE(degraded.health_status.status.bits.degraded_mode);
    EXPECT_FALSE(degraded.health_status.status.bits.actuator_interface_ok);
    EXPECT_FALSE(degraded.health_status.status.bits.overall_healthy);
    EXPECT_FALSE(degraded.engagement_status.status.bits.fcc_fault);

    for (const auto& actuator : actuators[0]) {
        actuator->result = StatusCode::OK;
    }
    const auto restored = await_paths(one_path.cycle_id, 3U, 0U);
    const auto restored_primary_positions =
        output_positions(first_manager->getCurrentCommands());
    const auto restored_secondary_positions =
        output_positions(second_manager->getCurrentCommands());
    ASSERT_EQ(restored_primary_positions.size(), 5U);
    ASSERT_EQ(restored_secondary_positions.size(), 5U);
    for (const auto& [surface, position] : restored_primary_positions) {
        EXPECT_NEAR(position, restored_secondary_positions.at(surface), 2.0);
    }
    EXPECT_EQ(restored.actuator_channel, 1);
    const auto confirmed = await_paths(restored.cycle_id, 3U, 0U);
    const auto recovered = voter.getCurrentDisplayStatus();
    EXPECT_TRUE(recovered.health_status.status.bits.actuator_interface_ok);
    EXPECT_TRUE(recovered.health_status.status.bits.overall_healthy);
    EXPECT_FALSE(recovered.health_status.status.bits.degraded_mode);

    // A lost voting link does not disconnect either output manager.
    ASSERT_EQ(::shutdown(peers.fds[1], SHUT_RDWR), 0);
    const auto in_flight = await_paths(confirmed.cycle_id, 3U, 0U);
    const auto isolated = await_paths(in_flight.cycle_id, 3U, 0U);
    EXPECT_TRUE(isolated.channel_mask == 1U || isolated.channel_mask == 2U);
    EXPECT_EQ(isolated.actuator_path_mask, 3U);
    EXPECT_EQ(isolated.actuator_fault_mask, 0U);

    ASSERT_EQ(voter.stop(), StatusCode::OK);
    for (size_t i = 0; i < configs.size(); ++i) {
        EXPECT_EQ(boards[i]->starts, 1);
        EXPECT_GT(boards[i]->checks, 0);
        const auto batch = configs[i].actuator_manager->getCurrentCommands();
        ASSERT_EQ(batch.size(), 10U);
        for (const auto& path : batch) EXPECT_TRUE(path.command_valid) << path.actuator_id;
    }
    boards[1]->fail_check = true;
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_EQ(voter.start(), StatusCode::ERROR_BIT_FAILURE);
    EXPECT_FALSE(voter.getHardwareHealth().board_test_passed);
    EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
    EXPECT_EQ(display->shutdown(), StatusCode::OK);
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

TEST_F(PhysicalDuplexDisagreementTest, ReferenceIsolatesFirstPhysicalChannelAndKeepsItExcluded) {
    RecordProperty("requirements", "IR-FCC-05 PR-FCC-01 SR-FCC-02 SR-FCC-03 SR-FCC-05 SR-FCC-06 SR-FCC-07 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(assertIsolatesChannel(0));
}

TEST_F(PhysicalDuplexDisagreementTest, ReferenceIsolatesSecondPhysicalChannelAndKeepsItExcluded) {
    RecordProperty("requirements", "IR-FCC-05 PR-FCC-01 SR-FCC-02 SR-FCC-03 SR-FCC-05 SR-FCC-06 SR-FCC-07 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(assertIsolatesChannel(1));
}

TEST_F(PhysicalDuplexDisagreementTest, RecoveredPhysicalChannelIsIsolatedOnLaterDisagreement) {
    RecordProperty("requirements", "IR-FCC-05 PR-FCC-01 SR-FCC-02 SR-FCC-03 SR-FCC-05 SR-FCC-06 SR-FCC-07 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(assertIsolatesChannel(0, 0));
}

TEST_F(PhysicalDuplexDisagreementTest, RecoveredPhysicalChannelRemainsHealthyAfterPeerDisagreement) {
    RecordProperty("requirements", "IR-FCC-05 PR-FCC-01 SR-FCC-02 SR-FCC-03 SR-FCC-05 SR-FCC-06 SR-FCC-07 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(assertIsolatesChannel(1, 0));
}

TEST_F(PhysicalDuplexDisagreementTest, BothPathsCheckLiveDirectorAuthority) {
    RecordProperty("requirements", "CR-SYS-02 CR-SYS-05 IR-FCC-02 IR-FCC-03");
    ASSERT_NO_FATAL_FAILURE(configure());
    std::shared_ptr<AFDMFCCCommandInterface> publisher, receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(publisher, receiver),
              StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);
    voter.setAFDMCommandInterface(receiver);
    ASSERT_TRUE(receiver->isModeAuthorityClaimed());
    ASSERT_NO_FATAL_FAILURE(start());
    uint64_t cycle = 0;
    for (int sample = 0; sample < 5; ++sample) {
        const auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, cycle);
        ASSERT_GT(frame.cycle_id, cycle);
        EXPECT_EQ(frame.actuator_path_mask, 3U);
        EXPECT_EQ(frame.actuator_fault_mask, 0U);
        cycle = frame.cycle_id;
    }
    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    EXPECT_FALSE(receiver->isModeAuthorityClaimed());
    EXPECT_NE(voter.getActuatorDelivery().cycle_id, cycle);
}

TEST_F(PhysicalDuplexDisagreementTest, LossOfChannelProtectionLeavesPeerInService) {
    RecordProperty("requirements", "DR-FCC-05 SR-FCC-05 SR-FCC-06");
    ASSERT_NO_FATAL_FAILURE(configure());
    for (const auto& config : configs) {
        ASSERT_TRUE(config.platform_hal->get_mpu()->is_mpu_enabled());
    }
    ASSERT_NO_FATAL_FAILURE(start());
    const auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, 0);
    const auto fault = std::chrono::steady_clock::now();
    ASSERT_EQ(configs[0].platform_hal->get_mpu()->disable_mpu(), autopilot::hal::HALResult::SUCCESS);
    const auto surviving = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 2U, frame.cycle_id);
    EXPECT_LE(std::chrono::steady_clock::now() - fault, std::chrono::milliseconds(200));
    EXPECT_EQ(surviving.channel_mask, 2U);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 2U);
    EXPECT_FALSE(voter.isInSafeState());
}

TEST_F(PhysicalDuplexDisagreementTest, BoardMonitorExceptionIsolatedToItsChannel) {
    RecordProperty("requirements", "CR-SYS-05 CR-HW-03 SR-FCC-05");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());
    const auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, 0);
    processors[0]->fail_monitor = true;
    const auto surviving = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 2U, frame.cycle_id);
    EXPECT_GT(surviving.cycle_id, frame.cycle_id);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 2U);
    EXPECT_FALSE(voter.isInSafeState());
}

TEST_F(PhysicalDuplexDisagreementTest, FaultAfterPrimaryReplyPreservesSecondaryVote) {
    RecordProperty("requirements", "PR-FCC-01 SR-FCC-05 SR-FCC-06 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    const auto primary = architecture->getInstance(0);
    ASSERT_TRUE(primary);
    processors[1]->before_reply = [primary] {
        // Collection releases the primary snapshot before waiting for this reply.
        if (primary->getCrossChannelData().valid) primary->reportHardwareFault();
    };
    const auto now = std::chrono::steady_clock::now();
    for (auto& input : inputs) {
        input.timestamp = input.state.timestamp = input.fusion_metadata.fusion_time = now;
    }
    EXPECT_TRUE(architecture->process(inputs, AutopilotMode::NONE).valid);
    EXPECT_EQ(primary->getHardwareStatus(), HardwareStatus::CRITICAL_FAILURE);
    EXPECT_FALSE(primary->getCrossChannelData().valid);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 2U);
    EXPECT_EQ(processors[0]->callCount(), 1U);
    EXPECT_EQ(processors[1]->callCount(), 1U);
}

TEST_F(PhysicalDuplexDisagreementTest, TargetTransferExceptionLeavesPeerInService) {
    RecordProperty("requirements", "CR-SYS-05 SR-FCC-05 SR-FCC-06");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());
    const auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, 0);
    processors[1]->fail_targets = true;
    const auto surviving = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 1U, frame.cycle_id);
    EXPECT_GT(surviving.cycle_id, frame.cycle_id);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 1U);
    EXPECT_FALSE(voter.isInSafeState());
}

TEST_F(PhysicalDuplexDisagreementTest, BlockedPrimaryTargetsDoNotDelaySecondaryControl) {
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08 VR-FCC-04");
    verifyProcessorStall(0, ReferenceTestProcessor::Stall::TARGETS);
}

TEST_F(PhysicalDuplexDisagreementTest, BlockedSecondaryCalculationCannotReplacePrimaryVote) {
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08 VR-FCC-04");
    verifyProcessorStall(1, ReferenceTestProcessor::Stall::COMPUTE);
}

TEST_F(PhysicalDuplexDisagreementTest, StandaloneTargetsReachThePeerBeforeTheBlockedCallReturns) {
    using namespace std::chrono_literals;
    RecordProperty("requirements", "PR-FCC-01 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    ASSERT_NO_FATAL_FAILURE(configure());
    processors[0]->stall = ReferenceTestProcessor::Stall::TARGETS;
    const auto start_time = std::chrono::steady_clock::now();
    architecture->setTargets(12000.0, 42.0, 500.0);
    EXPECT_LT(std::chrono::steady_clock::now() - start_time, 20ms);
    EXPECT_NE(processors[0]->blocked_at.load(), TimePoint{});
    EXPECT_FALSE(processors[0]->resumed);
    EXPECT_EQ(processors[1]->target_updates, 1U);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 2U);
    architecture->setTargets(12500.0, 45.0, 0.0);
    EXPECT_EQ(processors[0]->target_updates, 1U);
    EXPECT_EQ(processors[1]->target_updates, 2U);
    processors[0]->release();
    const auto now = std::chrono::steady_clock::now();
    for (auto& input : inputs) {
        input.timestamp = input.state.timestamp = input.fusion_metadata.fusion_time = now;
    }
    EXPECT_TRUE(architecture->process(inputs, AutopilotMode::NONE).valid);
    EXPECT_EQ(processors[0]->callCount(), 0U);
    EXPECT_EQ(processors[1]->callCount(), 1U);
    EXPECT_EQ(processors[1]->target_updates, 2U);
}

TEST_F(PhysicalDuplexDisagreementTest, TwoBlockedCalculationsEnterSafeState) {
    using namespace std::chrono_literals;
    RecordProperty("requirements", "PR-FCC-01 SR-FCC-06 SR-FCC-08 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());
    const auto initial = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, 0);
    for (auto& processor : processors) processor->stall = ReferenceTestProcessor::Stall::COMPUTE;
    const auto safe = awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, initial.cycle_id);
    for (const auto& processor : processors) {
        const auto blocked_at = processor->blocked_at.load();
        ASSERT_NE(blocked_at, TimePoint{});
        EXPECT_GE(safe.accepted_at, blocked_at);
        EXPECT_LT(safe.accepted_at - blocked_at, 20ms);
        EXPECT_FALSE(processor->resumed);
    }
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);
    EXPECT_TRUE(voter.isInSafeState());
    for (auto& processor : processors) processor->release();
    awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, safe.cycle_id);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);
}

TEST_F(PhysicalDuplexDisagreementTest, InvalidProcessorResponsePropagatesToParentOnce) {
    RecordProperty("requirements", "IR-FCC-05 SR-FCC-02 SR-FCC-06 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());

    auto frame = voter.getActuatorDelivery();
    frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, frame.cycle_id);
    processors[0]->invalidateResponsesFrom(frame.input_sequence + 1U);
    frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE,
                       FCCChannelVote::channelBit(1), frame.cycle_id);

    EXPECT_EQ(architecture->getHealthyChannelMask(), FCCChannelVote::channelBit(1));
    auto* manager = voter.getRedundancyManager();
    ASSERT_NE(manager, nullptr);
    EXPECT_EQ(manager->getChannelStatus(0), ChannelStatus::FAILED);
    EXPECT_EQ(manager->getActiveChannel(), 1);
    EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 1U);
    EXPECT_EQ(manager->getIsolationTimingMonitor().getEventsForChannel(0).size(), 1U);
    manager->restoreChannel(0);
    EXPECT_EQ(manager->getChannelStatus(0), ChannelStatus::FAILED);
    EXPECT_FALSE(architecture->getInstance(0)->isHardwareHealthy());

    const size_t failed_processor_calls = processors[0]->callCount();
    for (int cycle = 0; cycle < 3; ++cycle) {
        frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE,
                           FCCChannelVote::channelBit(1), frame.cycle_id);
        EXPECT_EQ(processors[0]->callCount(), failed_processor_calls);
    }
    EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 1U);
    EXPECT_EQ(manager->getIsolationTimingMonitor().getEventsForChannel(0).size(), 1U);
}

TEST_F(PhysicalDuplexDisagreementTest, UnexpectedStopUsesStopTimeAndKeepsPeerDispatching) {
    RecordProperty("requirements", "IR-FCC-05 SR-FCC-06 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());

    auto frame = voter.getActuatorDelivery();
    frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, frame.cycle_id);
    const auto stop_started = std::chrono::steady_clock::now();
    ASSERT_EQ(architecture->getInstance(0)->stop(), StatusCode::SUCCESS);
    frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE,
                       FCCChannelVote::channelBit(1), frame.cycle_id);

    EXPECT_EQ(architecture->getHealthyChannelMask(), FCCChannelVote::channelBit(1));
    const auto* manager = voter.getRedundancyManager();
    ASSERT_NE(manager, nullptr);
    EXPECT_EQ(manager->getChannelStatus(0), ChannelStatus::FAILED);
    EXPECT_EQ(manager->getActiveChannel(), 1);
    const auto events = manager->getIsolationTimingMonitor().getEventsForChannel(0);
    ASSERT_EQ(events.size(), 1U);
    EXPECT_GE(events.front().start_time, stop_started);
    EXPECT_LE(events.front().duration_ms, 200.0);
    EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 1U);
}

TEST_F(PhysicalDuplexDisagreementTest, TwoStoppedChannelsPreserveSafeState) {
    RecordProperty("requirements", "IR-FCC-05 SR-FCC-06 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());

    auto frame = voter.getActuatorDelivery();
    frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, frame.cycle_id);
    const auto stop_started = std::chrono::steady_clock::now();
    ASSERT_EQ(architecture->getInstance(0)->stop(), StatusCode::SUCCESS);
    ASSERT_EQ(architecture->getInstance(1)->stop(), StatusCode::SUCCESS);
    frame = awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, frame.cycle_id);

    const auto* manager = voter.getRedundancyManager();
    ASSERT_NE(manager, nullptr);
    EXPECT_EQ(manager->getChannelStatus(0), ChannelStatus::FAILED);
    EXPECT_EQ(manager->getChannelStatus(1), ChannelStatus::FAILED);
    EXPECT_EQ(manager->getActiveChannel(), -1);
    EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 2U);
    for (const int channel_id : {0, 1}) {
        const auto events = manager->getIsolationTimingMonitor().getEventsForChannel(channel_id);
        ASSERT_EQ(events.size(), 1U);
        EXPECT_GE(events.front().start_time, stop_started);
        EXPECT_LE(events.front().duration_ms, 200.0);
    }
    EXPECT_EQ(frame.source, FCCActuatorSource::SAFE_STATE);
    EXPECT_EQ(frame.channel_mask, 0U);
}

TEST_F(PhysicalDuplexDisagreementTest, NoAttributionWithoutValidatedCommonInput) {
    RecordProperty("requirements", "IR-FCC-05 SR-FCC-02 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    processors[0]->injectOffset(0.3, 1);
    EXPECT_FALSE(processWithoutPublication().valid);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);
    for (int id = 0; id < 2; ++id) {
        EXPECT_EQ(processors[id]->callCount(), 1U);
        ASSERT_TRUE(architecture->getInstance(id));
        EXPECT_TRUE(architecture->getInstance(id)->isHardwareHealthy());
    }
}

TEST_F(PhysicalDuplexDisagreementTest, AmbiguousReferenceWithholdsBothCommands) {
    RecordProperty("requirements", "IR-FCC-05 PR-FCC-01 SR-FCC-02 SR-FCC-05 SR-FCC-07 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());

    auto frame = voter.getActuatorDelivery();
    frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, frame.cycle_id);
    const uint64_t first_fault_sequence = frame.input_sequence + 2;
    processors[0]->injectOffset(0.3, first_fault_sequence);
    processors[1]->injectOffset(-0.3, first_fault_sequence);
    frame = awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, frame.cycle_id);
    const auto first_instance = architecture->getInstance(0);
    const auto second_instance = architecture->getInstance(1);
    ASSERT_NE(first_instance, nullptr);
    ASSERT_NE(second_instance, nullptr);
    EXPECT_TRUE(first_instance->isHardwareHealthy());
    EXPECT_TRUE(second_instance->isHardwareHealthy());
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);
    const auto* manager = voter.getRedundancyManager();
    ASSERT_NE(manager, nullptr);
    EXPECT_EQ(manager->getChannelStatus(0), ChannelStatus::ACTIVE);
    EXPECT_EQ(manager->getChannelStatus(1), ChannelStatus::ACTIVE);
    EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 0U);
    EXPECT_GT(processors[0]->callCount(), 0U);
    EXPECT_GT(processors[1]->callCount(), 0U);

    const auto first_cycle = frame.cycle_id;
    frame = awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, first_cycle);
    EXPECT_EQ(frame.source, FCCActuatorSource::SAFE_STATE);
    EXPECT_TRUE(first_instance->isHardwareHealthy());
    EXPECT_TRUE(second_instance->isHardwareHealthy());
}

TEST_F(PhysicalDuplexDisagreementTest, DisagreementOnReturnCannotAuthorizeIsolation) {
    RecordProperty("requirements", "SR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());
    auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, 0U);
    frame = loseSensor(0, frame.cycle_id);

    processors[0]->injectOffset(0.3, frame.input_sequence + 1U);
    inputs[0].fusion_metadata.valid = true;
    awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, frame.cycle_id);
    EXPECT_TRUE(voter.isInSafeState());
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);
    ASSERT_NO_FATAL_FAILURE(assertNoIsolationAndNoFailover(frame.input_sequence));
}

TEST_F(PhysicalDuplexDisagreementTest, IncompleteCycleRevokesComparisonAuthority) {
    RecordProperty("requirements", "SR-FCC-02 SR-FCC-06 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_NO_FATAL_FAILURE(start());
    const auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, 0U);

    const std::vector<SensorData> incomplete{inputs.front()};
    ASSERT_FALSE(architecture->process(incomplete, AutopilotMode::NONE).valid);
    processors[1]->injectOffset(0.3, frame.input_sequence + 1U);
    awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, frame.cycle_id);
    EXPECT_TRUE(voter.isInSafeState());
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);
    ASSERT_NO_FATAL_FAILURE(assertNoIsolationAndNoFailover(frame.input_sequence));
}

TEST_F(PhysicalDuplexDisagreementTest, CommonReferenceDivergenceDoesNotQualifyRecovery) {
    RecordProperty("requirements", "SR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(configure());
    ASSERT_TRUE(processWithoutPublication().valid);
    ASSERT_EQ(architecture->getHealthyChannelMask(), 3U);
    processors[0]->injectOffset(0.3, 2U);
    processors[1]->injectOffset(0.3, 2U);
    ASSERT_NO_FATAL_FAILURE(start());

    const auto frame = awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, 0U);
    EXPECT_FALSE(voter.isInSafeState());
    ASSERT_NO_FATAL_FAILURE(assertNoIsolationAndNoFailover(1U));

    processors[0]->injectOffset(0.0, frame.input_sequence + 1U);
    awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, frame.cycle_id);
    EXPECT_TRUE(voter.isInSafeState());
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);
    ASSERT_NO_FATAL_FAILURE(assertNoIsolationAndNoFailover(frame.input_sequence));
}

}
}
