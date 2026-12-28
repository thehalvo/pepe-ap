#include <gtest/gtest.h>

#include "control_surface_actuator_manager.h"

#include <stdexcept>
#include <utility>

namespace ap {
namespace {

class TestActuator final : public ActuatorInterface {
public:
    TestActuator(std::string id, bool throws_on_send, bool rejects_send)
        : throws_on_send_(throws_on_send), rejects_send_(rejects_send) {
        config_.actuator_id = std::move(id);
        config_.bus_device = config_.actuator_id;
        config_.type = ActuatorType::ELEVATOR;
        config_.bus_type = BusType::CAN_AEROSPACE;
        config_.min_position = -30.0;
        config_.max_position = 30.0;
        config_.max_rate = 10.0;
        config_.update_rate_hz = 50.0;
        config_.feedback_rate_hz = 50.0;
    }

    StatusCode initialize(const ActuatorConfig& config) override {
        config_ = config;
        return StatusCode::OK;
    }

    StatusCode sendCommand(const ActuatorCommand&) override {
        ++send_count_;
        if (throws_on_send_) throw std::runtime_error("simulated path exception");
        return rejects_send_ ? StatusCode::ERROR_HARDWARE_FAILURE : StatusCode::OK;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        status = ActuatorStatus{};
        status.timestamp = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    StatusCode performSelfTest() override { return StatusCode::OK; }

    StatusCode setEnabled(bool enable) override {
        enabled_ = enable;
        return StatusCode::OK;
    }

    bool isEnabled() const override { return enabled_; }
    const ActuatorConfig& getConfig() const override { return config_; }

    void registerStatusCallback(
        std::function<void(const ActuatorStatus&)>) override {}

    std::map<std::string, double> getTimingMetrics() const override { return {}; }

    size_t sendCount() const { return send_count_; }

private:
    ActuatorConfig config_;
    bool throws_on_send_ = false;
    bool rejects_send_ = false;
    bool enabled_ = false;
    size_t send_count_ = 0;
};

void expectHealthyPeerReceivesCommand(bool throw_from_first_path) {
    ControlSurfaceActuatorManager manager;
    auto failed_path = std::make_shared<TestActuator>(
        "ELEVATOR_PATH_A", throw_from_first_path, !throw_from_first_path);
    auto healthy_path = std::make_shared<TestActuator>(
        "ELEVATOR_PATH_B", false, false);
    ASSERT_EQ(manager.addActuator(
                  ControlSurfaceType::ELEVATOR_LEFT, failed_path, true),
              StatusCode::OK);
    ASSERT_EQ(manager.addActuator(
                  ControlSurfaceType::ELEVATOR_LEFT, healthy_path, true),
              StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    ControlSurfaceDeflections command;
    command.elevator_left = 4.0;
    EXPECT_EQ(manager.sendCommands(command), StatusCode::OK);
    EXPECT_EQ(failed_path->sendCount(), 1U);
    EXPECT_EQ(healthy_path->sendCount(), 1U);

    const auto paths = manager.inspectActuatorPaths();
    ASSERT_EQ(paths.size(), 2U);
    EXPECT_TRUE(paths[1].operational);
    const auto commands = manager.getCurrentCommands();
    ASSERT_EQ(commands.size(), 2U);
    EXPECT_FALSE(commands[0].command_valid);
    EXPECT_TRUE(commands[1].command_valid);
    EXPECT_TRUE(manager.hasOperationalPathToEachSurface());
    EXPECT_TRUE(manager.getLastAcceptedDeflections().has_value());
}

TEST(ControlSurfaceActuatorManagerTest,
     FailedPhysicalPathDoesNotBlockHealthyPeer) {
    expectHealthyPeerReceivesCommand(false);
}

TEST(ControlSurfaceActuatorManagerTest,
     ThrowingPhysicalPathDoesNotBlockHealthyPeer) {
    expectHealthyPeerReceivesCommand(true);
}

}  // namespace
}  // namespace ap
