#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "flight_envelope_protection.h"
#include "redundancy_manager.h"
#include "stall_protection.h"
#include "control_surface_actuator_manager.h"
#include "cockpit_display_status_interface.h"
#include "fcc_fep_coordinator.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <limits>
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
        protected_commands.elevator = commands.elevator +
            elevator_offset.load(std::memory_order_acquire);
        if (change_aileron.load(std::memory_order_acquire)) {
            protected_commands.aileron = commands.aileron + 0.2;
        }
        if (emit_nonfinite.load(std::memory_order_acquire)) {
            protected_commands.elevator = std::numeric_limits<double>::quiet_NaN();
        }
        protect_count.fetch_add(1, std::memory_order_release);
        return protected_commands;
    }

    ProtectionStatus getProtectionStatus() const override {
        ProtectionStatus status;
        status.system = ProtectionSystem::STALL_PROTECTION;
        status.active = status_active.load(std::memory_order_acquire);
        status.priority = static_cast<ProtectionPriority>(
            status_priority.load(std::memory_order_acquire));
        return status;
    }

    std::atomic<int> update_count{0};
    std::atomic<int> protect_count{0};
    std::atomic<double> received_elevator{0.0};
    std::atomic<bool> status_active{false};
    std::atomic<double> elevator_offset{0.5};
    std::atomic<bool> change_aileron{false};
    std::atomic<int> status_priority{
        static_cast<int>(ProtectionPriority::NONE)};
    std::atomic<bool> emit_nonfinite{false};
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
        status = ActuatorStatus{};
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
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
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
    EXPECT_NEAR(sps->received_elevator.load(std::memory_order_acquire),
                fep->received_elevator.load(std::memory_order_acquire), 1e-9);
    // Shutdown can cancel a cycle after protection runs. Compare the vote and
    // protected command from the last delivery the FCC accepted.
    const auto vote = fcc->getAutopilotCommands();
    const auto delivered = fcc->getControlCommands();
    ASSERT_TRUE(vote.valid);
    ASSERT_TRUE(delivered.valid);
    EXPECT_NEAR(delivered.elevator, vote.elevator + 0.5, 1e-9);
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

static SensorData createAoAProtectionSample(double angle_of_attack) {
    SensorData sensor_data = createValidProtectionSensorData();
    sensor_data.aoa_deg = angle_of_attack;
    sensor_data.state.angle_of_attack = angle_of_attack;
    auto& aoa_status = sensor_data.state.sensor_status;
    aoa_status.aoa_primary_valid = true;
    aoa_status.aoa_secondary_valid = true;
    aoa_status.aoa_tertiary_valid = false;
    aoa_status.aoa_computed_valid = false;
    aoa_status.aoa_primary_reading_available = true;
    aoa_status.aoa_secondary_reading_available = true;
    aoa_status.aoa_primary_sensor_id = "AOA_LEFT";
    aoa_status.aoa_secondary_sensor_id = "AOA_RIGHT";
    aoa_status.aoa_primary_deg = angle_of_attack;
    aoa_status.aoa_secondary_deg = angle_of_attack;
    aoa_status.any_aoa_valid = true;
    aoa_status.all_aoa_invalid = false;
    aoa_status.any_airspeed_valid = true;
    return sensor_data;
}

static void expectPitchDownOnBothElevators(const ControlSurfaceActuatorManager& actuator_manager) {
    std::map<ControlSurfaceType, unsigned> links;
    for (const auto& output : actuator_manager.getCurrentCommands()) {
        if (output.surface_type != ControlSurfaceType::ELEVATOR_LEFT &&
            output.surface_type != ControlSurfaceType::ELEVATOR_RIGHT) continue;
        EXPECT_TRUE(output.command_valid);
        EXPECT_TRUE(output.actuator_healthy);
        EXPECT_GT(output.command.position, 0.0);
        links[output.surface_type] |= output.redundant_path ? 2U : 1U;
    }
    EXPECT_EQ(links[ControlSurfaceType::ELEVATOR_LEFT], 3U);
    EXPECT_EQ(links[ControlSurfaceType::ELEVATOR_RIGHT], 3U);
}

TEST(FCCProtectionActuatorPathTest, CriticalAoABoundaryKeepsProtectionOnBothElevatorPaths) {
    RecordProperty("requirements", "SR-FCC-04 SR-FCC-05 IR-FCC-02 FR-SP-04 FR-SP-05 FR-SP-07 PR-SP-03");
    const auto run_at_aoa = [](double angle_of_attack) {
        SCOPED_TRACE(angle_of_attack);
        AircraftConfiguration config;
        auto fcc = std::make_shared<FlightControlComputer>(50.0);
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
        auto fep = std::make_shared<StandardFEP>(config);
        auto sps = std::make_shared<StandardSPS>(config);
        ASSERT_EQ(fep->initialize(), StatusCode::OK);
        ASSERT_EQ(sps->initialize(), StatusCode::OK);
        fcc->setFEP(fep);
        fcc->setSPS(sps);

        ASSERT_EQ(fcc->initialize(), StatusCode::OK);
        ASSERT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
        auto display = std::make_shared<CockpitDisplayStatusInterface>();
        ASSERT_EQ(display->initialize(DisplayStatusConfig{}), StatusCode::OK);
        fcc->setCockpitDisplayStatusInterface(display);

        auto* actuator_manager = fcc->getControlSurfaceActuatorManager();
        ASSERT_NE(actuator_manager, nullptr);

        SensorData sensor_data = createAoAProtectionSample(angle_of_attack);
        sensor_data.timestamp = std::chrono::steady_clock::now();
        sensor_data.state.timestamp = sensor_data.timestamp;
        ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
        const auto exceedance_time = sensor_data.timestamp;
        ASSERT_EQ(fcc->start(), StatusCode::OK);

        const auto await_protection = [&](uint32_t expected_channels) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
            FCCActuatorDelivery delivery;
            DisplayStatusData status;
            do {
                sensor_data.timestamp = std::chrono::steady_clock::now();
                sensor_data.state.timestamp = sensor_data.timestamp;
                ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
                delivery = fcc->getActuatorDelivery();
                status = fcc->getCurrentDisplayStatus();
                if (delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
                    delivery.channel_mask == expected_channels &&
                    status.stall_warning_active && status.engagement_status.status.bits.stall_warning &&
                    sps->getStickShakerStatus().active && sps->getStickPusherStatus().active) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            } while (std::chrono::steady_clock::now() < deadline);

            EXPECT_TRUE(fcc->isHealthy());
            EXPECT_FALSE(fcc->isInSafeState());
            ASSERT_EQ(delivery.source, FCCActuatorSource::CHANNEL_VOTE);
            ASSERT_EQ(delivery.channel_mask, expected_channels);
            EXPECT_NE(delivery.actuator_path_mask, 0U);
            EXPECT_TRUE(sps->getProtectionStatus().active);
            EXPECT_TRUE(sps->getStickShakerStatus().active);
            EXPECT_TRUE(sps->getStickPusherStatus().active);
            EXPECT_TRUE(status.stall_warning_active);
            EXPECT_TRUE(status.engagement_status.status.bits.stall_warning);
            const auto commands = fcc->getControlCommands();
            ASSERT_TRUE(commands.valid);
            EXPECT_GT(commands.elevator, 0.0) << "The stick pusher commands positive elevator for pitch down";

            expectPitchDownOnBothElevators(*actuator_manager);
        };

        ASSERT_NO_FATAL_FAILURE(await_protection(3U));
        const auto activation = sps->getStickPusherStatus().start_time;
        EXPECT_GE(activation, exceedance_time);
        EXPECT_LE(activation - exceedance_time, std::chrono::seconds(1));
        fcc->getRedundancyManager()->reportChannelFailure(0, "Primary lost during stall protection");
        ASSERT_NO_FATAL_FAILURE(await_protection(2U));
        EXPECT_EQ(fcc->stop(), StatusCode::OK);
        EXPECT_EQ(display->shutdown(), StatusCode::OK);
    };

    run_at_aoa(20.0);
    run_at_aoa(21.0);
}

TEST(FCCProtectionActuatorPathTest, InitialCriticalAoAUsesFEPWithoutAutopilotOrSPS) {
    RecordProperty("requirements", "FR-FEP-02 FR-FEP-05 PR-FEP-01 DR-FEP-04");
    AircraftConfiguration config;
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    auto fep = std::make_shared<StandardFEP>(config);
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    fcc->setFEP(fep);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->getMode(), AutopilotMode::NONE);

    auto* actuator_manager = fcc->getControlSurfaceActuatorManager();
    ASSERT_NE(actuator_manager, nullptr);
    auto sensor_data = createAoAProtectionSample(21.0);
    sensor_data.airspeed_knots = sensor_data.state.airspeed = 250.0;
    const auto onset = std::chrono::steady_clock::now();
    sensor_data.timestamp = sensor_data.state.timestamp = onset;
    ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    const auto deadline = onset + std::chrono::milliseconds(200);
    FCCActuatorDelivery delivery;
    do {
        delivery = fcc->getActuatorDelivery();
        if (delivery.source != FCCActuatorSource::NONE) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < deadline);

    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_FALSE(fcc->isInSafeState());
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    EXPECT_EQ(delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_EQ(delivery.channel_mask, 3U);
    EXPECT_NE(delivery.actuator_path_mask, 0U);
    EXPECT_EQ(delivery.sample_time, onset);
    EXPECT_GE(delivery.accepted_at, onset);
    EXPECT_LE(delivery.accepted_at, deadline);
    EXPECT_TRUE(fep->getProtectionStatus(LimitType::MAX_AOA).active);
    EXPECT_FALSE(fep->getProtectionStatus(LimitType::MIN_SPEED).active);
    expectPitchDownOnBothElevators(*actuator_manager);
    const auto vote = fcc->getAutopilotCommands();
    const auto commands = fcc->getControlCommands();
    ASSERT_EQ(fcc->stop(), StatusCode::OK);
    ASSERT_TRUE(vote.valid);
    ASSERT_TRUE(commands.valid);
    EXPECT_GT(commands.elevator, vote.elevator);
    EXPECT_GT(commands.elevator, 0.0);
}

TEST(FCCProtectionActuatorPathTest, ResolvesConflictingProtectionByPriority) {
    AircraftConfiguration config;
    RecordingFEP fep(config);
    RecordingSPS sps(config);
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.elevator = -0.25;
    requested.valid = true;
    AircraftState state;

    fep.protection_active.store(true, std::memory_order_release);
    sps.status_active.store(true, std::memory_order_release);
    sps.status_priority.store(
        static_cast<int>(ProtectionPriority::LOW), std::memory_order_release);
    sps.elevator_offset.store(0.75, std::memory_order_release);
    sps.change_aileron.store(true, std::memory_order_release);
    requested.aileron = 0.1;

    auto result = arbiter.arbitrate(
        requested, state, &fep, &sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_TRUE(result.protection_active);
    EXPECT_EQ(result.source, ProtectionCommandSource::COMBINED);
    EXPECT_NEAR(result.commands.elevator, 0.25, 1e-9);
    EXPECT_NEAR(result.commands.aileron, 0.3, 1e-9);

    sps.status_priority.store(
        static_cast<int>(ProtectionPriority::EMERGENCY),
        std::memory_order_release);
    result = arbiter.arbitrate(
        requested, state, &fep, &sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::STALL_PROTECTION);
    EXPECT_NEAR(result.commands.elevator, 0.5, 1e-9);
    EXPECT_NEAR(result.commands.aileron, 0.3, 1e-9);
}

TEST(FCCProtectionActuatorPathTest, DoesNotUseStaleProtectionState) {
    AircraftConfiguration config;
    RecordingFEP fep(config);
    RecordingSPS sps(config);
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.elevator = 1.5;
    requested.valid = true;

    const auto result = arbiter.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, false);

    EXPECT_TRUE(result.command_valid);
    EXPECT_FALSE(result.protection_active);
    EXPECT_TRUE(result.command_limited);
    EXPECT_EQ(result.source, ProtectionCommandSource::CONTROL_LAW);
    EXPECT_NEAR(result.commands.elevator, 1.0, 1e-9);
    EXPECT_EQ(fep.protect_count.load(std::memory_order_acquire), 0);
    EXPECT_EQ(sps.protect_count.load(std::memory_order_acquire), 0);
}

TEST(FCCProtectionActuatorPathTest, RejectsNonfiniteProtectionCommands) {
    AircraftConfiguration config;
    RecordingSPS sps(config);
    sps.emit_nonfinite.store(true, std::memory_order_release);
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.elevator = 0.2;
    requested.valid = true;

    const auto result = arbiter.arbitrate(
        requested, AircraftState{}, nullptr, &sps, nullptr, true);

    EXPECT_FALSE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::FAIL_SAFE);
    EXPECT_DOUBLE_EQ(result.commands.elevator, 0.0);
}

TEST(FCCProtectionActuatorPathTest, SafeStateOverridesTheLastHealthySampleImmediately) {
    RecordProperty("requirements", "SR-FCC-09 DR-FCC-06 IR-FCC-04");
    FlightControlComputer fcc(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_TRUE(fcc.isHealthy());
    ASSERT_TRUE(fcc.triggerManualSafeState());
    EXPECT_TRUE(fcc.isInSafeState());
    EXPECT_FALSE(fcc.isHealthy());
    EXPECT_NE(fcc.generateBITComplianceReport().find("FCC Status: UNHEALTHY"), std::string::npos);
}

TEST(FCCProtectionActuatorPathTest, SendsSafeStateCommandsWithUnhealthyFCC) {
    RecordProperty("requirements", "FR-FCC-03 SR-FCC-09 IR-FCC-04");
    auto fcc = std::make_unique<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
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
    auto display = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(display->initialize(DisplayStatusConfig{}), StatusCode::OK);
    fcc->setCockpitDisplayStatusInterface(display);
    ASSERT_EQ(fcc->updateSensorData(createValidProtectionSensorData()), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    auto* redundancy_manager = fcc->getRedundancyManager();
    ASSERT_NE(redundancy_manager, nullptr);
    redundancy_manager->reportChannelFailure(0, "test channel failure");
    redundancy_manager->reportChannelFailure(1, "test channel failure");

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(500);
    while ((!fcc->isInSafeState() || actuator->lastCommand().position <= 0.5 ||
            !fcc->getCurrentDisplayStatus().engagement_status.status.bits.fcc_fault) &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    fcc->stop();

    EXPECT_TRUE(fcc->isInSafeState());
    EXPECT_FALSE(fcc->isHealthy());
    const auto status = fcc->getCurrentDisplayStatus();
    EXPECT_TRUE(status.engagement_status.status.bits.fcc_fault);
    EXPECT_FALSE(status.health_status.status.bits.overall_healthy);
    EXPECT_GT(actuator->sendCount(), 0);
    EXPECT_GT(actuator->lastCommand().position, 0.5);
    EXPECT_EQ(display->shutdown(), StatusCode::OK);
}

} // namespace test
} // namespace ap
