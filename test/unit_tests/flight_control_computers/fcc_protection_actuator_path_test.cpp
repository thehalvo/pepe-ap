#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "redundancy_manager.h"
#include "stall_protection.h"
#include "control_surface_actuator_manager.h"
#include "fcc_fep_coordinator.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace ap {
namespace test {

class RecordingFEP final : public StandardFEP {
public:
    explicit RecordingFEP(const AircraftConfiguration& config)
        : StandardFEP(config) {}

    StatusCode update(const AircraftState& state) override {
        last_state = state;
        update_count.fetch_add(1, std::memory_order_release);
        return StatusCode::OK;
    }

    ControlCommands protectCommands(const ControlCommands& commands) override {
        received_elevator.store(commands.elevator, std::memory_order_release);
        ControlCommands protected_commands = commands;
        protected_commands.elevator = 0.25;
        protect_count.fetch_add(1, std::memory_order_release);
        return protected_commands;
    }

    ProtectionStatus getProtectionStatus(LimitType type) const override {
        if (protection_active.load(std::memory_order_acquire) &&
            type == LimitType::MAX_AOA) {
            ProtectionStatus status;
            status.system = ProtectionSystem::PITCH_PROTECTION;
            status.priority = ProtectionPriority::HIGH;
            status.active = true;
            status.reason = "recorded active envelope protection";
            return status;
        }
        return StandardFEP::getProtectionStatus(type);
    }

    std::atomic<int> update_count{0};
    std::atomic<int> protect_count{0};
    std::atomic<bool> protection_active{false};
    std::atomic<double> received_elevator{0.0};
    AircraftState last_state{};
};

class RecordingSPS final : public StandardSPS {
public:
    explicit RecordingSPS(const AircraftConfiguration& config)
        : StandardSPS(config) {}

    StatusCode update(const AircraftState& state) override {
        last_state = state;
        update_count.fetch_add(1, std::memory_order_release);
        return StatusCode::OK;
    }

    ControlCommands protectCommands(const ControlCommands& commands) override {
        received_elevator.store(commands.elevator, std::memory_order_release);
        ControlCommands protected_commands = commands;
        protected_commands.elevator = commands.elevator + 0.5;
        protect_count.fetch_add(1, std::memory_order_release);
        return protected_commands;
    }

    std::atomic<int> update_count{0};
    std::atomic<int> protect_count{0};
    std::atomic<double> received_elevator{0.0};
    AircraftState last_state{};
};

class RecordingActuator final : public ActuatorInterface {
public:
    StatusCode initialize(const ActuatorConfig& config) override {
        std::lock_guard<std::mutex> lock(mutex_);
        config_ = config;
        if (config_.actuator_id.empty()) {
            config_.actuator_id = "recording elevator";
        }
        return StatusCode::OK;
    }

    StatusCode sendCommand(const ActuatorCommand& command) override {
        std::lock_guard<std::mutex> lock(mutex_);
        last_command_ = command;
        send_count_.fetch_add(1, std::memory_order_release);
        return StatusCode::OK;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        status.health = ActuatorHealth::HEALTHY;
        return StatusCode::OK;
    }

    StatusCode performSelfTest() override {
        return StatusCode::OK;
    }

    StatusCode setEnabled(bool enable) override {
        enabled_.store(enable, std::memory_order_release);
        return StatusCode::OK;
    }

    bool isEnabled() const override {
        return enabled_.load(std::memory_order_acquire);
    }

    const ActuatorConfig& getConfig() const override {
        return config_;
    }

    void registerStatusCallback(
        std::function<void(const ActuatorStatus&)> callback) override {
        std::lock_guard<std::mutex> lock(mutex_);
        callback_ = std::move(callback);
    }

    std::map<std::string, double> getTimingMetrics() const override {
        return {};
    }

    int sendCount() const {
        return send_count_.load(std::memory_order_acquire);
    }

    ActuatorCommand lastCommand() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_command_;
    }

private:
    mutable std::mutex mutex_;
    ActuatorConfig config_;
    ActuatorCommand last_command_;
    std::function<void(const ActuatorStatus&)> callback_;
    std::atomic<bool> enabled_{false};
    std::atomic<int> send_count_{0};
};

SensorData createValidProtectionSensorData() {
    SensorData data;
    data.timestamp = std::chrono::steady_clock::now();
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    data.state.airspeed = 150.0;
    data.state.altitude = 10000.0;
    data.state.angle_of_attack = 3.0;
    data.state.attitude.pitch = 1.0;
    data.state.attitude.roll = 0.0;
    data.state.attitude.yaw = 90.0;
    data.state.heading = 90.0;
    return data;
}

TEST(FCCProtectionActuatorPathTest, SendsCommandsAfterFEPAndSPSProtection) {
    AircraftConfiguration config;
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    auto fep = std::make_shared<RecordingFEP>(config);
    auto sps = std::make_shared<RecordingSPS>(config);
    auto actuator = std::make_shared<RecordingActuator>();
    auto coordination_framework =
        std::make_shared<CrossSystemCoordinationFramework>();
    auto fep_coordinator = createFCCFEPCoordinator(
        fcc, fep, coordination_framework);
    ASSERT_NE(fep_coordinator, nullptr);
    ASSERT_EQ(fep_coordinator->initialize(), StatusCode::SUCCESS);

    ASSERT_NE(fcc->getControlSurfaceActuatorManager(), nullptr);
    ASSERT_EQ(
        fcc->getControlSurfaceActuatorManager()->addActuator(
            ControlSurfaceType::ELEVATOR_LEFT, actuator),
        StatusCode::OK);

    fcc->setFEP(fep);
    fcc->setSPS(sps);
    fcc->setFCCFEPCoordinationModule(
        std::shared_ptr<FCCFEPCoordinationModule>(std::move(fep_coordinator)));
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    SensorData sensor_data = createValidProtectionSensorData();
    ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(2);
    while (actuator->lastCommand().position <= 10.0 &&
           std::chrono::steady_clock::now() < deadline) {
        sensor_data.timestamp = std::chrono::steady_clock::now();
        sensor_data.state.timestamp = sensor_data.timestamp;
        ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    fcc->stop();

    EXPECT_GT(fep->update_count.load(std::memory_order_acquire), 0);
    EXPECT_GT(sps->update_count.load(std::memory_order_acquire), 0);
    EXPECT_GT(fep->protect_count.load(std::memory_order_acquire), 0);
    EXPECT_GT(sps->protect_count.load(std::memory_order_acquire), 0);
    EXPECT_FALSE(fep->getProtectionStatus(LimitType::MAX_AOA).active);
    EXPECT_EQ(fep->protect_count.load(std::memory_order_acquire),
              fep->update_count.load(std::memory_order_acquire));
    EXPECT_NEAR(sps->received_elevator.load(std::memory_order_acquire),
                0.25, 1e-9);
    EXPECT_NEAR(fcc->getControlCommands().elevator, 0.75, 1e-9);
    EXPECT_GT(actuator->sendCount(), 0);

    const auto commands = fcc->getControlSurfaceActuatorManager()->getCurrentCommands();
    const auto elevator_command = std::find_if(
        commands.begin(), commands.end(), [](const ExtendedActuatorCommand& command) {
            return command.surface_type == ControlSurfaceType::ELEVATOR_LEFT &&
                   command.command_valid;
        });
    ASSERT_NE(elevator_command, commands.end());
    EXPECT_GT(elevator_command->command.position, 0.0);
    EXPECT_GT(actuator->lastCommand().position, 0.0);
    EXPECT_GT(elevator_command->command.position, 10.0);
    EXPECT_NEAR(elevator_command->command.position,
                actuator->lastCommand().position, 1e-9);
}

TEST(FCCProtectionActuatorPathTest, SendsSafeStateCommandsWithUnhealthyFCC) {
    auto fcc = std::make_unique<FlightControlComputer>(50.0);
    SafeStateBehavior behavior;
    behavior.commands.elevator_deg = 5.0;
    behavior.commands.aileron_deg = 4.0;
    behavior.commands.rudder_deg = 3.0;
    fcc->configureSafeStateBehavior(behavior);

    auto* actuator_manager = fcc->getControlSurfaceActuatorManager();
    ASSERT_NE(actuator_manager, nullptr);
    auto actuator = std::make_shared<RecordingActuator>();
    ASSERT_EQ(
        actuator_manager->addActuator(ControlSurfaceType::ELEVATOR_LEFT, actuator),
        StatusCode::OK);

    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->updateSensorData(createValidProtectionSensorData()), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    auto* redundancy_manager = fcc->getRedundancyManager();
    ASSERT_NE(redundancy_manager, nullptr);
    redundancy_manager->reportChannelFailure(0, "test channel failure");
    redundancy_manager->reportChannelFailure(1, "test channel failure");

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(500);
    while ((!fcc->isInSafeState() || actuator->lastCommand().position <= 0.5) &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    fcc->stop();

    EXPECT_TRUE(fcc->isInSafeState());
    EXPECT_FALSE(fcc->isHealthy());
    EXPECT_GT(actuator->sendCount(), 0);
    EXPECT_GT(actuator->lastCommand().position, 0.5);
}

} // namespace test
} // namespace ap
