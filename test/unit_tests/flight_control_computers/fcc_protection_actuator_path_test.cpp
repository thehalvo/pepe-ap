#include "flight_control_computer.h"
#include "aural_alert_system.h"
#include "fcc_memory_protection_test_support.h"
#include "flight_envelope_protection.h"
#include "redundancy_manager.h"
#include "stall_protection.h"
#include "control_surface_actuator_manager.h"
#include "cockpit_display_status_interface.h"
#include "fcc_fep_coordinator.h"
#include "afd_sps_coordinator.h"
#include "fep_stall_protection_coordinator.h"
#include "autopilot_flight_director.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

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

class ToggleUpdateFEP final : public StandardFEP {
public:
    explicit ToggleUpdateFEP(const AircraftConfiguration& config)
        : StandardFEP(config) {}

    StatusCode update(const AircraftState& state) override {
        update_count.fetch_add(1, std::memory_order_release);
        if (fail_update.load(std::memory_order_acquire)) {
            return StatusCode::ERROR_GENERAL;
        }
        return StandardFEP::update(state);
    }

    ControlCommands protectCommands(const ControlCommands& commands) override {
        protect_count.fetch_add(1, std::memory_order_release);
        return commands;
    }

    std::atomic<bool> fail_update{true};
    std::atomic<int> update_count{0};
    std::atomic<int> protect_count{0};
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

class ToggleUpdateSPS final : public StandardSPS {
public:
    explicit ToggleUpdateSPS(const AircraftConfiguration& config)
        : StandardSPS(config) {}

    StatusCode update(const AircraftState& state) override {
        if (fail_update.load(std::memory_order_acquire)) {
            return StatusCode::ERROR_GENERAL;
        }
        (void)state;
        return StatusCode::OK;
    }

    StatusCode invalidateAoAInput() override {
        invalidation_count.fetch_add(1, std::memory_order_release);
        return StandardSPS::invalidateAoAInput();
    }

    ControlCommands protectCommands(const ControlCommands& commands) override {
        protect_count.fetch_add(1, std::memory_order_release);
        ControlCommands protected_commands = commands;
        protected_commands.elevator = 0.8;
        return protected_commands;
    }

    StallProtectionState getState() const override {
        return StallProtectionState::STALLED;
    }

    ProtectionStatus getProtectionStatus() const override {
        ProtectionStatus status;
        status.system = ProtectionSystem::STALL_PROTECTION;
        status.active = true;
        status.priority = ProtectionPriority::HIGH;
        return status;
    }

    std::atomic<bool> fail_update{false};
    std::atomic<uint32_t> invalidation_count{0};
    std::atomic<uint32_t> protect_count{0};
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
    const auto timing_evidence = fep->getInterventionTimingEvidence();
    EXPECT_EQ(timing_evidence.delivered_events, 0U);
}

TEST(FCCProtectionActuatorPathTest, FEPFailuresKeepFCCAndSPSActuatorDeliveryAvailable) {
    RecordProperty("requirements", "SR-SP-06 SR-FCC-04");
    AircraftConfiguration config;
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    auto fep = std::make_shared<ToggleUpdateFEP>(config);
    auto sps = std::make_shared<RecordingSPS>(config);
    auto actuator = std::make_shared<RecordingActuator>();
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    ASSERT_NE(fcc->getControlSurfaceActuatorManager(), nullptr);
    ASSERT_EQ(
        fcc->getControlSurfaceActuatorManager()->addActuator(
            ControlSurfaceType::ELEVATOR_LEFT, actuator),
        StatusCode::OK);
    fcc->setFEP(fep);
    fcc->setSPS(sps);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    SensorData sensor_data = createValidProtectionSensorData();
    FCCActuatorDelivery first_delivery;
    const auto first_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    do {
        sensor_data.timestamp = std::chrono::steady_clock::now();
        sensor_data.state.timestamp = sensor_data.timestamp;
        ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
        first_delivery = fcc->getActuatorDelivery();
        if (first_delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
            first_delivery.cycle_id != 0U &&
            sps->protect_count.load(std::memory_order_acquire) > 0) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < first_deadline);

    ASSERT_EQ(first_delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    ASSERT_GT(fep->update_count.load(std::memory_order_acquire), 0);
    EXPECT_EQ(fep->protect_count.load(std::memory_order_acquire), 0);
    EXPECT_GT(actuator->sendCount(), 0);
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_FALSE(fcc->isInSafeState());

    // An unavailable coordinator must leave both independent computations in service.
    fcc->setFEPStallProtectionCoordinator(
        std::make_shared<FEPStallProtectionCoordinator>(fep, sps));
    const auto coordination_baseline = fcc->getActuatorDelivery().cycle_id;
    const int updates_before_threshold_failure =
        fep->update_count.load(std::memory_order_acquire);
    fep->fail_update.store(false, std::memory_order_release);
    FCCActuatorDelivery second_delivery;
    const auto second_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    do {
        sensor_data.timestamp = std::chrono::steady_clock::now();
        sensor_data.state.timestamp = sensor_data.timestamp;
        ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
        second_delivery = fcc->getActuatorDelivery();
        if (second_delivery.cycle_id > coordination_baseline &&
            second_delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
            fep->protect_count.load(std::memory_order_acquire) > 0) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < second_deadline);

    ASSERT_GT(second_delivery.cycle_id, coordination_baseline);
    EXPECT_EQ(second_delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_GT(fep->update_count.load(std::memory_order_acquire),
              updates_before_threshold_failure);
    EXPECT_GT(fep->protect_count.load(std::memory_order_acquire), 0);
    EXPECT_GT(sps->protect_count.load(std::memory_order_acquire), 1);
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_FALSE(fcc->isInSafeState());
    ASSERT_EQ(fcc->stop(), StatusCode::OK);
    FCCSafetyEvent event;
    bool fep_failure_recorded = false;
    bool threshold_failure_recorded = false;
    while (fcc->tryReadSafetyEvent(event)) {
        fep_failure_recorded = fep_failure_recorded ||
            event.code == FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE;
        threshold_failure_recorded = threshold_failure_recorded ||
            event.code == FCCSafetyEventCode::PROTECTION_COORDINATION_FAILURE;
    }
    EXPECT_TRUE(fep_failure_recorded);
    EXPECT_TRUE(threshold_failure_recorded);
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
    aoa_status.aoa_primary_timestamp = sensor_data.state.timestamp;
    aoa_status.aoa_secondary_timestamp = sensor_data.state.timestamp;
    aoa_status.any_aoa_valid = true;
    aoa_status.all_aoa_invalid = false;
    aoa_status.any_airspeed_valid = true;
    return sensor_data;
}

static void refreshAoAProtectionSample(SensorData& sensor_data, TimePoint sample_time) {
    sensor_data.timestamp = sample_time;
    sensor_data.state.timestamp = sample_time;
    sensor_data.state.oldest_contributing_sample = sample_time;
    auto& aoa_status = sensor_data.state.sensor_status;
    aoa_status.aoa_primary_valid = true;
    aoa_status.aoa_secondary_valid = true;
    aoa_status.aoa_primary_reading_available = true;
    aoa_status.aoa_secondary_reading_available = true;
    aoa_status.aoa_primary_sensor_id = "AOA_LEFT";
    aoa_status.aoa_secondary_sensor_id = "AOA_RIGHT";
    aoa_status.aoa_primary_deg = sensor_data.state.angle_of_attack;
    aoa_status.aoa_secondary_deg = sensor_data.state.angle_of_attack;
    aoa_status.aoa_primary_timestamp = sample_time;
    aoa_status.aoa_secondary_timestamp = sample_time;
    aoa_status.any_aoa_valid = true;
    aoa_status.all_aoa_invalid = false;
}

static AircraftState createBankAndStallProtectionState(double bank_angle) {
    AircraftState state;
    const auto sample_time = std::chrono::steady_clock::now();
    state.timestamp = sample_time;
    state.attitude.roll = bank_angle;
    state.bank_angle = bank_angle;
    state.airspeed = 155.0;
    state.angle_of_attack = 16.0;

    auto& sensor_status = state.sensor_status;
    sensor_status.aoa_primary_valid = true;
    sensor_status.aoa_secondary_valid = true;
    sensor_status.aoa_tertiary_valid = false;
    sensor_status.aoa_computed_valid = false;
    sensor_status.aoa_primary_reading_available = true;
    sensor_status.aoa_secondary_reading_available = true;
    sensor_status.aoa_primary_sensor_id = "AOA_LEFT";
    sensor_status.aoa_secondary_sensor_id = "AOA_RIGHT";
    sensor_status.aoa_primary_timestamp = sample_time;
    sensor_status.aoa_secondary_timestamp = sample_time;
    sensor_status.aoa_primary_deg = state.angle_of_attack;
    sensor_status.aoa_secondary_deg = state.angle_of_attack;
    sensor_status.any_aoa_valid = true;
    sensor_status.all_aoa_invalid = false;
    sensor_status.airspeed_primary_valid = true;
    sensor_status.airspeed_secondary_valid = true;
    sensor_status.airspeed_standby_valid = true;
    sensor_status.airspeed_primary_kts = state.airspeed;
    sensor_status.airspeed_secondary_kts = state.airspeed;
    sensor_status.any_airspeed_valid = true;
    sensor_status.updateAggregateStatus();
    return state;
}

TEST(FCCProtectionActuatorPathTest, DualProtectionLossIncludesUpdateAndCommandFaults) {
    RecordProperty("requirements", "CR-SYS-05 SR-FCC-09 SR-SP-06");
    for (bool fail_at_command : {false, true}) {
        SCOPED_TRACE(fail_at_command);
        AircraftConfiguration config;
        FlightControlComputer fcc(50.0);
        ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
        auto fep = std::make_shared<ToggleUpdateFEP>(config);
        ASSERT_EQ(fep->initialize(), StatusCode::OK);
        fcc.setFEP(fep);
        auto invalid_command = std::make_shared<RecordingSPS>(config);
        auto invalid_update = std::make_shared<ToggleUpdateSPS>(config);
        if (fail_at_command) {
            invalid_command->emit_nonfinite = true;
            fcc.setSPS(invalid_command);
        } else {
            invalid_update->fail_update = true;
            fcc.setSPS(invalid_update);
        }
        ASSERT_EQ(fcc.initialize(), StatusCode::OK);
        auto sample = createValidProtectionSensorData();
        sample.state.timestamp = sample.timestamp;
        ASSERT_EQ(fcc.updateSensorData(sample), StatusCode::OK);
        ASSERT_EQ(fcc.start(), StatusCode::OK);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
        while (!fcc.isInSafeState() && std::chrono::steady_clock::now() < deadline) {
            sample.timestamp = sample.state.timestamp = std::chrono::steady_clock::now();
            EXPECT_EQ(fcc.updateSensorData(sample), StatusCode::OK);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        EXPECT_TRUE(fcc.isInSafeState());
        EXPECT_EQ(fcc.getSafeStateEntryCondition(), SafeStateEntryCondition::PROTECTION_FAILURE);
        EXPECT_NE(fcc.getActuatorDelivery().source, FCCActuatorSource::CHANNEL_VOTE);
        EXPECT_GT(fep->update_count.load(), 0);
        EXPECT_EQ(invalid_update->protect_count.load(), 0U);
        if (fail_at_command) EXPECT_GT(invalid_command->protect_count.load(), 0);
        ASSERT_EQ(fcc.stop(), StatusCode::OK);
    }
}

TEST(FCCProtectionActuatorPathTest, SPSUpdateFailureIsIsolatedAndReportsRecovery) {
    RecordProperty("requirements", "IR-SP-05 SR-SP-06 SR-FCC-04");
    class ObservingFEP final : public StandardFEP {
    public:
        using StandardFEP::StandardFEP;
        StatusCode notifyProtectionStatus(const ProtectionStatus& status) override {
            if (status.system == ProtectionSystem::STALL_PROTECTION) {
                stall_active.store(status.active);
            }
            return StandardFEP::notifyProtectionStatus(status);
        }
        std::atomic<bool> stall_active{false};
    };

    AircraftConfiguration config;
    auto failure_annunciation =
        std::make_shared<SPSFailureAnnunciationController>();
    auto sps = std::make_shared<ToggleUpdateSPS>(config);
    ASSERT_EQ(sps->setFailureAnnunciationController(failure_annunciation), StatusCode::OK);
    ASSERT_EQ(sps->initialize(), StatusCode::OK);
    auto fep = std::make_shared<ObservingFEP>(config);
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    auto envelope_coordinator = std::make_shared<FEPStallProtectionCoordinator>(fep, sps);
    ASSERT_EQ(envelope_coordinator->initialize(), StatusCode::OK);
    ASSERT_TRUE(fep->stall_active.load());

    auto afd = std::make_shared<AutopilotFlightDirector>(config);
    ASSERT_EQ(afd->initialize(), StatusCode::OK);
    auto coordination_framework =
        std::make_shared<CrossSystemCoordinationFramework>();
    auto afd_sps_coordinator = createAFDSPSCoordinator(
        afd, sps, coordination_framework);
    ASSERT_NE(afd_sps_coordinator, nullptr);
    ASSERT_EQ(afd_sps_coordinator->initialize(), StatusCode::SUCCESS);
    auto connected_afd_sps_coordinator =
        std::shared_ptr<AFDSPSCoordinationModule>(std::move(afd_sps_coordinator));
    auto sensor_data = createAoAProtectionSample(3.0);
    sensor_data.airspeed_knots = sensor_data.state.airspeed = 250.0;
    ASSERT_EQ(connected_afd_sps_coordinator->coordinate(sensor_data.state), StatusCode::OK);
    ASSERT_TRUE(connected_afd_sps_coordinator->getCurrentState().stall_protection_active);
    sps->fail_update.store(true, std::memory_order_release);

    auto display = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(display->initialize(DisplayStatusConfig{}), StatusCode::OK);
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    fcc->setFEP(fep);
    fcc->setSPS(sps);
    fcc->setFEPStallProtectionCoordinator(envelope_coordinator);
    fcc->setAFDSPSCoordinationModule(connected_afd_sps_coordinator);
    fcc->setCockpitDisplayStatusInterface(display);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc->setTargets(sensor_data.state.altitude, sensor_data.state.heading);
    ASSERT_EQ(fcc->setPilotInputIntegrationMode(
                  PilotInputIntegrationMode::PILOT_ONLY), StatusCode::OK);

    ControlCommands pilot_input;
    pilot_input.elevator = -0.2;
    pilot_input.aileron = 0.1;
    pilot_input.valid = true;
    ASSERT_EQ(fcc->setPilotInputs(pilot_input), StatusCode::OK);
    refreshAoAProtectionSample(sensor_data, std::chrono::steady_clock::now());
    ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    const auto update_inputs = [&]() {
        refreshAoAProtectionSample(sensor_data, std::chrono::steady_clock::now());
        const auto pilot_status = fcc->setPilotInputs(pilot_input);
        return pilot_status == StatusCode::OK
            ? fcc->updateSensorData(sensor_data)
            : pilot_status;
    };

    FCCActuatorDelivery failure_delivery;
    DisplayStatusData failure_display;
    const auto failure_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    do {
        ASSERT_EQ(update_inputs(), StatusCode::OK);
        failure_delivery = fcc->getActuatorDelivery();
        failure_display = fcc->getCurrentDisplayStatus();
        if (failure_delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
            failure_delivery.cycle_id != 0U &&
            failure_annunciation->isFailureActive(
                SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE) &&
            !connected_afd_sps_coordinator->getCurrentState().stall_protection_active &&
            !failure_display.stall_warning_active &&
            !failure_display.health_status.status.bits.sps_active) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < failure_deadline);

    ASSERT_EQ(failure_delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_NE(failure_delivery.actuator_path_mask, 0U);
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_FALSE(fcc->isInSafeState());
    EXPECT_FALSE(failure_display.engagement_status.status.bits.stall_warning);
    EXPECT_FALSE(failure_display.health_status.status.bits.sps_active);
    EXPECT_TRUE(failure_annunciation->isFailureActive(
        SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE));
    const auto failed_coordination = connected_afd_sps_coordinator->getCurrentState();
    EXPECT_FALSE(fep->isProtectionActive());
    EXPECT_FALSE(fep->stall_active.load());
    EXPECT_TRUE(failed_coordination.sps_update_failed);
    EXPECT_FALSE(failed_coordination.stall_protection_active);
    EXPECT_DOUBLE_EQ(failed_coordination.sps_command_authority, 0.0);
    EXPECT_GT(sps->invalidation_count.load(std::memory_order_acquire), 0U);
    EXPECT_EQ(sps->protect_count.load(std::memory_order_acquire), 0U);
    const auto delivered_commands = fcc->getControlCommands();
    ASSERT_TRUE(delivered_commands.valid);
    const auto pilot_state = fcc->getPilotInputState();
    ASSERT_TRUE(pilot_state.processed_inputs.valid);
    EXPECT_DOUBLE_EQ(delivered_commands.elevator,
                     pilot_state.processed_inputs.elevator);

    sps->fail_update.store(false, std::memory_order_release);
    FCCActuatorDelivery recovery_delivery;
    DisplayStatusData recovery_display;
    const auto recovery_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    do {
        ASSERT_EQ(update_inputs(), StatusCode::OK);
        recovery_delivery = fcc->getActuatorDelivery();
        recovery_display = fcc->getCurrentDisplayStatus();
        if (recovery_delivery.cycle_id > failure_delivery.cycle_id &&
            recovery_delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
            sps->protect_count.load(std::memory_order_acquire) > 0U &&
            !failure_annunciation->isFailureActive(
                SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE) &&
            connected_afd_sps_coordinator->getCurrentState().stall_protection_active &&
            recovery_display.stall_warning_active &&
            recovery_display.health_status.status.bits.sps_active) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < recovery_deadline);

    ASSERT_GT(recovery_delivery.cycle_id, failure_delivery.cycle_id);
    EXPECT_EQ(recovery_delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_FALSE(fcc->isInSafeState());
    EXPECT_FALSE(failure_annunciation->isFailureActive(
        SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE));
    EXPECT_TRUE(fep->stall_active.load());
    EXPECT_FALSE(connected_afd_sps_coordinator->getCurrentState().sps_update_failed);
    EXPECT_TRUE(connected_afd_sps_coordinator->getCurrentState().stall_protection_active);
    EXPECT_TRUE(recovery_display.stall_warning_active);
    EXPECT_TRUE(recovery_display.engagement_status.status.bits.stall_warning);
    EXPECT_TRUE(recovery_display.health_status.status.bits.sps_active);
    const auto recovered_vote = fcc->getAutopilotCommands();
    const auto protected_commands = fcc->getControlCommands();
    ASSERT_TRUE(recovered_vote.valid);
    ASSERT_TRUE(protected_commands.valid);
    EXPECT_DOUBLE_EQ(protected_commands.elevator, 0.8);

    ASSERT_EQ(fcc->stop(), StatusCode::OK);
    FCCSafetyEvent event;
    bool failure_recorded = false;
    bool recovery_recorded = false;
    while (fcc->tryReadSafetyEvent(event)) {
        failure_recorded = failure_recorded ||
            event.code == FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE;
        recovery_recorded = recovery_recorded ||
            event.code == FCCSafetyEventCode::PROTECTION_UPDATE_RECOVERED;
    }
    EXPECT_TRUE(failure_recorded);
    EXPECT_TRUE(recovery_recorded);
    EXPECT_EQ(display->shutdown(), StatusCode::OK);
}

class FixedElevatorFEP final : public StandardFEP {
public:
    FixedElevatorFEP(const AircraftConfiguration& config, LimitType limit_type,
                     double elevator_command, ProtectionPriority priority,
                     TimePoint activation_time = std::chrono::steady_clock::now())
        : StandardFEP(config), limit_type_(limit_type),
          elevator_command_(elevator_command), priority_(priority),
          activation_time_(activation_time) {}

    ControlCommands protectCommands(const ControlCommands& commands) override {
        ControlCommands protected_commands = commands;
        protected_commands.elevator = elevator_command_;
        last_applied_mask_.store(
            commands.elevator == elevator_command_
                ? 0U : interventionLimitBit(limit_type_),
            std::memory_order_release);
        protect_count_.fetch_add(1, std::memory_order_release);
        return protected_commands;
    }

    ProtectionStatus getProtectionStatus(LimitType type) const override {
        ProtectionStatus status;
        switch (limit_type_) {
            case LimitType::MAX_SPEED:
                status.system = ProtectionSystem::OVERSPEED_PROTECTION;
                break;
            case LimitType::MIN_SPEED:
                status.system = ProtectionSystem::UNDERSPEED_PROTECTION;
                break;
            case LimitType::MAX_AOA:
            case LimitType::MIN_AOA:
                status.system = ProtectionSystem::STALL_PROTECTION;
                break;
            case LimitType::MAX_BANK_ANGLE:
                status.system = ProtectionSystem::BANK_ANGLE_PROTECTION;
                break;
            case LimitType::MAX_PITCH_UP:
            case LimitType::MAX_PITCH_DOWN:
                status.system = ProtectionSystem::PITCH_PROTECTION;
                break;
            case LimitType::MAX_LOAD_FACTOR:
            case LimitType::MIN_LOAD_FACTOR:
                status.system = ProtectionSystem::LOAD_FACTOR_PROTECTION;
                break;
        }
        status.priority = type == limit_type_ ? priority_ : ProtectionPriority::NONE;
        status.active = type == limit_type_;
        status.activation_time = activation_time_;
        return status;
    }

    uint16_t getLastAppliedProtectionLimitMask() const override {
        return last_applied_mask_.load(std::memory_order_acquire);
    }

    int protectCount() const {
        return protect_count_.load(std::memory_order_acquire);
    }

private:
    LimitType limit_type_;
    double elevator_command_;
    ProtectionPriority priority_;
    TimePoint activation_time_;
    std::atomic<uint16_t> last_applied_mask_{0};
    std::atomic<int> protect_count_{0};
};

class FixedElevatorSPS final : public StandardSPS {
public:
    FixedElevatorSPS(const AircraftConfiguration& config, double elevator_command,
                     ProtectionPriority priority)
        : StandardSPS(config), elevator_command_(elevator_command),
          priority_(priority) {}

    ControlCommands protectCommands(const ControlCommands& commands) override {
        received_elevator_.store(commands.elevator, std::memory_order_release);
        ControlCommands protected_commands = commands;
        protected_commands.elevator = elevator_command_;
        return protected_commands;
    }

    ProtectionStatus getProtectionStatus() const override {
        ProtectionStatus status;
        status.system = ProtectionSystem::STALL_PROTECTION;
        status.priority = priority_;
        status.active = true;
        status.activation_time = activation_time_;
        return status;
    }

    bool isPilotOverrideDetected() const override {
        return pilot_override;
    }

    bool pilot_override = false;

    double receivedElevator() const {
        return received_elevator_.load(std::memory_order_acquire);
    }

private:
    double elevator_command_;
    ProtectionPriority priority_;
    TimePoint activation_time_ = std::chrono::steady_clock::now();
    std::atomic<double> received_elevator_{0.0};
};

class ObservingStandardSPS final : public StandardSPS {
public:
    explicit ObservingStandardSPS(const AircraftConfiguration& config)
        : StandardSPS(config) {}

    ControlCommands protectCommands(const ControlCommands& commands) override {
        received_elevator_.store(commands.elevator, std::memory_order_release);
        return StandardSPS::protectCommands(commands);
    }

    double receivedElevator() const {
        return received_elevator_.load(std::memory_order_acquire);
    }

private:
    std::atomic<double> received_elevator_{0.0};
};

class FixedAileronFEP final : public StandardFEP {
public:
    FixedAileronFEP(const AircraftConfiguration& config, double aileron_command,
                    bool bank_status_active = true)
        : StandardFEP(config), aileron_command_(aileron_command),
          bank_status_active_(bank_status_active) {}

    ControlCommands protectCommands(const ControlCommands& commands) override {
        ControlCommands protected_commands = commands;
        protected_commands.aileron = aileron_command_;
        return protected_commands;
    }

    ProtectionStatus getProtectionStatus(LimitType type) const override {
        ProtectionStatus status;
        status.system = ProtectionSystem::BANK_ANGLE_PROTECTION;
        const bool bank_status = type == LimitType::MAX_BANK_ANGLE &&
                                 bank_status_active_;
        status.priority = bank_status
            ? ProtectionPriority::HIGH : ProtectionPriority::NONE;
        status.active = bank_status;
        return status;
    }

private:
    double aileron_command_;
    bool bank_status_active_;
};

class FixedAileronSPS final : public StandardSPS {
public:
    FixedAileronSPS(const AircraftConfiguration& config, double aileron_command,
                    std::optional<double> elevator_command = std::nullopt)
        : StandardSPS(config), aileron_command_(aileron_command),
          elevator_command_(elevator_command) {}

    ControlCommands protectCommands(const ControlCommands& commands) override {
        ControlCommands protected_commands = commands;
        protected_commands.aileron = aileron_command_;
        protected_commands.elevator = elevator_command_.value_or(commands.elevator);
        return protected_commands;
    }

    ProtectionStatus getProtectionStatus() const override {
        ProtectionStatus status;
        status.system = ProtectionSystem::STALL_PROTECTION;
        status.priority = ProtectionPriority::EMERGENCY;
        status.active = true;
        return status;
    }

private:
    double aileron_command_;
    std::optional<double> elevator_command_;
};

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

static void expectAileronsCorrectTowardLevel(
    const ControlSurfaceActuatorManager& actuator_manager, double bank_angle) {
    std::map<ControlSurfaceType, unsigned> links;
    for (const auto& output : actuator_manager.getCurrentCommands()) {
        if (output.surface_type != ControlSurfaceType::AILERON_LEFT &&
            output.surface_type != ControlSurfaceType::AILERON_RIGHT) continue;
        EXPECT_TRUE(output.command_valid);
        EXPECT_TRUE(output.actuator_healthy);
        if (output.surface_type == ControlSurfaceType::AILERON_LEFT) {
            EXPECT_GT(output.command.position * bank_angle, 0.0);
        } else {
            EXPECT_LT(output.command.position * bank_angle, 0.0);
        }
        links[output.surface_type] |= output.redundant_path ? 2U : 1U;
    }
    EXPECT_EQ(links[ControlSurfaceType::AILERON_LEFT], 3U);
    EXPECT_EQ(links[ControlSurfaceType::AILERON_RIGHT], 3U);
}

TEST(FCCProtectionActuatorPathTest, PusherRequiresCurrentElevatorInputAndReleasesForPilotCorrection) {
    RecordProperty("requirements", "PR-SP-03 FR-FCC-06 SR-SP-07");
    FlightControlComputer fcc(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    auto sps = std::make_shared<StandardSPS>(AircraftConfiguration{});
    ASSERT_EQ(sps->initialize(), StatusCode::OK);
    fcc.setSPS(sps);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    auto sample = createAoAProtectionSample(18.0);
    refreshAoAProtectionSample(sample, std::chrono::steady_clock::now());
    ASSERT_EQ(fcc.updateSensorData(sample), StatusCode::OK);
    ASSERT_EQ(fcc.start(), StatusCode::OK);

    const auto observe = [&](const ControlCommands* input, bool expected_active) {
        const double baseline = sps->getPerformanceMetrics().at("total_updates");
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        do {
            if (input) ASSERT_EQ(fcc.setPilotInputs(*input), StatusCode::OK);
            refreshAoAProtectionSample(sample, std::chrono::steady_clock::now());
            ASSERT_EQ(fcc.updateSensorData(sample), StatusCode::OK);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        } while (sps->getPerformanceMetrics().at("total_updates") < baseline + 5.0 &&
                 std::chrono::steady_clock::now() < deadline);
        ASSERT_GE(sps->getPerformanceMetrics().at("total_updates"), baseline + 5.0);
        EXPECT_TRUE(sps->getStickShakerStatus().active);
        EXPECT_EQ(sps->getStickPusherStatus().active, expected_active);
    };
    ControlCommands neutral{};
    ControlCommands correcting{};
    correcting.elevator = 0.2;
    observe(nullptr, false);
    observe(&correcting, false);
    observe(&neutral, true);
    observe(&correcting, false);
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
}

TEST(FCCProtectionActuatorPathTest, CriticalAoABoundaryKeepsProtectionOnBothElevatorPaths) {
    RecordProperty("requirements", "SR-FCC-04 SR-FCC-05 IR-FCC-02 FR-SP-04 FR-SP-05 FR-SP-07 PR-SP-03");
    const auto run_at_aoa = [](double angle_of_attack) {
        SCOPED_TRACE(angle_of_attack);
        auto warning_system = std::make_shared<StandardWarningSystem>();
        ASSERT_EQ(warning_system->initialize(), StatusCode::OK);
        AircraftConfiguration config;
        auto fcc = std::make_shared<FlightControlComputer>(50.0);
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
        auto fep = std::make_shared<StandardFEP>(config);
        auto sps = std::make_shared<StandardSPS>(config, warning_system.get());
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
        refreshAoAProtectionSample(sensor_data, std::chrono::steady_clock::now());
        ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
        const auto exceedance_time = sensor_data.timestamp;
        ControlCommands neutral_pilot_input;
        neutral_pilot_input.elevator = 0.0;
        neutral_pilot_input.valid = true;
        ASSERT_EQ(fcc->setPilotInputs(neutral_pilot_input), StatusCode::OK);
        ASSERT_EQ(fcc->start(), StatusCode::OK);

        const auto await_protection = [&](uint32_t expected_channels) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
            FCCActuatorDelivery delivery;
            DisplayStatusData status;
            do {
                refreshAoAProtectionSample(
                    sensor_data, std::chrono::steady_clock::now());
                ASSERT_EQ(fcc->setPilotInputs(neutral_pilot_input), StatusCode::OK);
                ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
                delivery = fcc->getActuatorDelivery();
                status = fcc->getCurrentDisplayStatus();
                const bool stalled_warning_active =
                    warning_system->isWarningActive("AIRCRAFT_STALLED");
                if (delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
                    delivery.channel_mask == expected_channels &&
                    status.stall_warning_active && status.engagement_status.status.bits.stall_warning &&
                    sps->getStickShakerStatus().active && sps->getStickPusherStatus().active &&
                    stalled_warning_active) {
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
            EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
            EXPECT_TRUE(sps->getStickShakerStatus().active);
            EXPECT_TRUE(sps->getStickPusherStatus().active);
            EXPECT_TRUE(status.stall_warning_active);
            EXPECT_TRUE(status.engagement_status.status.bits.stall_warning);
            EXPECT_TRUE(warning_system->isWarningActive("AIRCRAFT_STALLED"));
            const auto active_warnings = warning_system->getActiveWarnings();
            const auto stalled_warning = std::find_if(
                active_warnings.begin(), active_warnings.end(),
                [](const ActiveWarning& warning) {
                    return warning.config.id == "AIRCRAFT_STALLED";
                });
            ASSERT_NE(stalled_warning, active_warnings.end());
            EXPECT_EQ(stalled_warning->state, WarningState::ACTIVE);
            EXPECT_EQ(stalled_warning->config.type, WarningType::COMBINED);
            EXPECT_NE(stalled_warning->timing.visual_display_time, TimePoint{});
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

TEST(FCCProtectionActuatorPathTest, StallWarningAnnunciationMatchesActiveStallStates) {
    RecordProperty("requirements", "FR-SP-07");
    EXPECT_FALSE(isStallWarningAnnunciationActive(StallProtectionState::NORMAL));
    EXPECT_FALSE(isStallWarningAnnunciationActive(StallProtectionState::APPROACHING_STALL));
    EXPECT_TRUE(isStallWarningAnnunciationActive(StallProtectionState::STALL_WARNING));
    EXPECT_TRUE(isStallWarningAnnunciationActive(StallProtectionState::STALL_PROTECTION));
    EXPECT_TRUE(isStallWarningAnnunciationActive(StallProtectionState::STALLED));
}

TEST(FCCProtectionActuatorPathTest, InitialCriticalAoAActivatesShakerWithoutFEPOrAutopilot) {
    RecordProperty("requirements", "FR-SP-01 FR-SP-04 IR-SP-03");
    const AircraftConfiguration config;
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    auto sps = std::make_shared<StandardSPS>(config);
    ASSERT_EQ(sps->initialize(), StatusCode::OK);
    fcc->setSPS(sps);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->getMode(), AutopilotMode::NONE);
    ASSERT_FALSE(sps->getStickShakerStatus().active);

    auto sensor_data = createAoAProtectionSample(21.0);
    const auto onset = std::chrono::steady_clock::now();
    refreshAoAProtectionSample(sensor_data, onset);
    ControlCommands neutral_pilot_input;
    neutral_pilot_input.elevator = 0.0;
    neutral_pilot_input.valid = true;
    ASSERT_EQ(fcc->setPilotInputs(neutral_pilot_input), StatusCode::OK);
    ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    const auto deadline = onset + std::chrono::milliseconds(200);
    auto shaker = sps->getStickShakerStatus();
    while (!shaker.active && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        shaker = sps->getStickShakerStatus();
    }

    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_FALSE(fcc->isInSafeState());
    EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
    EXPECT_TRUE(shaker.active);
    EXPECT_FALSE(shaker.activation_failed);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_GE(shaker.start_time, onset);
    EXPECT_LE(shaker.start_time, deadline);
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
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
    const auto aoa_index = static_cast<size_t>(LimitType::MAX_AOA);
    auto timing_evidence = fep->getInterventionTimingEvidence();
    const auto evidence_deadline = std::chrono::steady_clock::now() +
                                   std::chrono::milliseconds(50);
    while (!timing_evidence.latest_by_limit[aoa_index].delivered &&
           std::chrono::steady_clock::now() < evidence_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        timing_evidence = fep->getInterventionTimingEvidence();
    }
    const auto& aoa_timing = timing_evidence.latest_by_limit[aoa_index];
    EXPECT_TRUE(aoa_timing.delivered);
    EXPECT_EQ(aoa_timing.detected_at, onset);
    EXPECT_LE(aoa_timing.delivered_at, delivery.accepted_at);
    if (aoa_timing.delivered_at == delivery.accepted_at) {
        EXPECT_EQ(aoa_timing.event_id, delivery.fep_intervention_token.event_ids[aoa_index]);
    }
    EXPECT_GE(aoa_timing.response_time_ms, 0.0);
    EXPECT_LE(aoa_timing.response_time_ms, timing_evidence.budget_ms);
    EXPECT_NE(aoa_timing.event_id, 0U);
    EXPECT_EQ(timing_evidence.delivered_events, 1U);
    const auto vote = fcc->getAutopilotCommands();
    const auto commands = fcc->getControlCommands();
    ASSERT_EQ(fcc->stop(), StatusCode::OK);
    ASSERT_TRUE(vote.valid);
    ASSERT_TRUE(commands.valid);
    EXPECT_GT(commands.elevator, vote.elevator);
    EXPECT_GT(commands.elevator, 0.0);
}

TEST(FCCProtectionActuatorPathTest, SPSReductionKeepsBothBankCorrectionDirections) {
    RecordProperty("requirements", "FR-FEP-06 FR-SP-06");
    const std::array<std::pair<double, double>, 3> cases = {{
        {40.0, 0.4},
        {-40.0, -0.4},
        {40.0, 0.0}
    }};

    for (const auto& [bank_angle, original_aileron] : cases) {
        SCOPED_TRACE(bank_angle);
        AircraftConfiguration config;
        StandardFEP fep(config);
        StandardSPS sps(config);
        ASSERT_EQ(fep.initialize(), StatusCode::OK);
        ASSERT_EQ(sps.initialize(), StatusCode::OK);

        const AircraftState state = createBankAndStallProtectionState(bank_angle);
        ASSERT_EQ(fep.update(state), StatusCode::OK);
        ASSERT_EQ(sps.update(state), StatusCode::OK);
        ASSERT_TRUE(fep.getProtectionStatus(LimitType::MAX_BANK_ANGLE).active);
        ASSERT_TRUE(sps.getProtectionStatus().active);

        ControlCommands requested;
        requested.aileron = original_aileron;
        requested.elevator = -0.2;
        requested.valid = true;
        const ControlCommands fep_commands = fep.protectCommands(requested);
        const ControlCommands original_sps_commands = sps.protectCommands(requested);
        ASSERT_NEAR(std::abs(fep_commands.aileron), 0.5, 1e-9);
        EXPECT_NEAR(original_sps_commands.aileron, original_aileron * 0.5, 1e-9);

        ProtectionCommandArbiter arbiter;
        const auto result = arbiter.arbitrate(
            requested, state, &fep, &sps, nullptr, true);

        EXPECT_TRUE(result.command_valid);
        EXPECT_TRUE(result.protection_active);
        EXPECT_EQ(result.source, ProtectionCommandSource::COMBINED);
        EXPECT_LT(result.commands.aileron * bank_angle, 0.0);
        EXPECT_NEAR(result.commands.aileron, fep_commands.aileron * 0.5, 1e-9);
        EXPECT_GT(result.commands.elevator, requested.elevator);
    }
}

TEST(FCCProtectionActuatorPathTest, ConflictingSPSAileronCannotReverseFEPBankCorrection) {
    RecordProperty("requirements", "PR-FEP-04 FR-FEP-06 SR-SP-04");
    struct CandidateCase {
        double requested_aileron;
        double fep_aileron;
        double sps_aileron;
        double bank_angle;
        double expected_aileron;
    };
    const std::array<CandidateCase, 9> cases = {{
        {0.4, -0.5, -0.25, 40.0, -0.25},
        {0.4, -0.5, 0.0, 40.0, -0.5},
        {0.4, -0.5, 0.2, 40.0, -0.5},
        {0.4, -0.5, -0.8, 40.0, -0.5},
        {0.4, 0.0, 0.2, 40.0, 0.0},
        {0.0, 0.0, 0.2, 40.0, 0.0},
        {0.0, 0.0, -0.2, -40.0, 0.0},
        {-0.5, -0.5, -0.8, 40.0, -0.5},
        {0.5, 0.5, 0.8, -40.0, 0.5}
    }};

    for (const auto& test_case : cases) {
        SCOPED_TRACE(test_case.fep_aileron);
        AircraftConfiguration config;
        FixedAileronFEP fep(config, test_case.fep_aileron);
        FixedAileronSPS sps(config, test_case.sps_aileron);
        ProtectionCommandArbiter arbiter;
        ControlCommands requested;
        requested.aileron = test_case.requested_aileron;
        requested.valid = true;
        AircraftState state;
        state.attitude.roll = test_case.bank_angle;
        state.bank_angle = test_case.bank_angle;

        const auto result = arbiter.arbitrate(
            requested, state, &fep, &sps, nullptr, true);

        EXPECT_TRUE(result.command_valid);
        EXPECT_TRUE(result.protection_active);
        EXPECT_DOUBLE_EQ(result.commands.aileron, test_case.expected_aileron);
    }
}

TEST(FCCProtectionActuatorPathTest, PreservesBankAndStallRecoveryAcrossAxes) {
    RecordProperty("requirements", "SR-SP-03 SR-SP-04 FR-SP-06 FR-FEP-06");
    AircraftConfiguration config;
    for (const double direction : {1.0, -1.0}) {
        SCOPED_TRACE(direction);
        FixedAileronFEP fep(config, -0.5 * direction);
        FixedAileronSPS sps(config, 0.0, 0.6);
        ProtectionCommandArbiter arbiter;
        ControlCommands requested;
        requested.elevator = -0.4;
        requested.valid = true;
        AircraftState state;
        state.attitude.roll = 40.0 * direction;
        state.bank_angle = 40.0 * direction;

        for (const double aileron : {0.4, -0.5, -0.8}) {
            SCOPED_TRACE(aileron);
            requested.aileron = aileron * direction;
            const auto result = arbiter.arbitrate(
                requested, state, &fep, &sps, nullptr, true);

            EXPECT_TRUE(result.command_valid);
            EXPECT_TRUE(result.protection_active);
            EXPECT_EQ(result.source, ProtectionCommandSource::COMBINED);
            EXPECT_DOUBLE_EQ(result.commands.elevator, 0.6);
            EXPECT_DOUBLE_EQ(result.commands.aileron, -0.5 * direction);
        }
    }
}

TEST(FCCProtectionActuatorPathTest, BankPriorityCannotDecideAnOpposingPitchCommand) {
    RecordProperty("requirements", "SR-SP-03 SR-SP-04");
    class BankAndSpeedFEP final : public StandardFEP {
    public:
        using StandardFEP::StandardFEP;

        ControlCommands protectCommands(const ControlCommands& input) override {
            auto commands = input;
            commands.aileron = -0.5;
            commands.elevator = -0.2;
            commands.throttle = 0.3;
            return commands;
        }

        ProtectionStatus getProtectionStatus(LimitType type) const override {
            ProtectionStatus status;
            if (type == LimitType::MAX_BANK_ANGLE) {
                status.system = ProtectionSystem::BANK_ANGLE_PROTECTION;
                status.priority = ProtectionPriority::HIGH;
            } else if (type == LimitType::MAX_SPEED) {
                status.system = ProtectionSystem::OVERSPEED_PROTECTION;
                status.priority = ProtectionPriority::MEDIUM;
            } else {
                return status;
            }
            status.active = true;
            status.activation_time = TimePoint{};
            return status;
        }
    };
    AircraftConfiguration config;
    BankAndSpeedFEP fep(config);
    ControlCommands requested;
    requested.aileron = 0.4;
    requested.throttle = 0.8;
    requested.valid = true;
    for (const auto priority : {ProtectionPriority::LOW, ProtectionPriority::HIGH}) {
        FixedElevatorSPS sps(config, 0.6, priority);
        const auto result = ProtectionCommandArbiter{}.arbitrate(
            requested, AircraftState{}, &fep, &sps, nullptr, true);
        EXPECT_TRUE(result.command_valid);
        EXPECT_DOUBLE_EQ(result.commands.aileron, -0.5);
        EXPECT_DOUBLE_EQ(result.commands.throttle, 0.3);
        EXPECT_DOUBLE_EQ(result.commands.elevator,
                         priority == ProtectionPriority::HIGH ? 0.6 : -0.2);
    }
}

TEST(FCCProtectionActuatorPathTest, ActiveBankRecoverySurvivesSPSReversalWhenFEPDoesNotChangeAileron) {
    RecordProperty("requirements", "PR-FEP-04 FR-FEP-06 SR-SP-04");
    const std::array<std::pair<double, double>, 2> cases = {{{40.0, -0.5}, {-40.0, 0.5}}};

    for (const auto& [bank_angle, recovery_aileron] : cases) {
        SCOPED_TRACE(bank_angle);
        AircraftConfiguration config;
        FixedAileronFEP fep(config, recovery_aileron);
        FixedAileronSPS sps(config, -recovery_aileron);
        ProtectionCommandArbiter arbiter;
        ControlCommands requested;
        requested.aileron = recovery_aileron;
        requested.elevator = -0.2;
        requested.valid = true;
        AircraftState state;
        state.attitude.roll = bank_angle;
        state.bank_angle = bank_angle;

        const auto result = arbiter.arbitrate(
            requested, state, &fep, &sps, nullptr, true);

        EXPECT_TRUE(result.command_valid);
        EXPECT_TRUE(result.protection_active);
        EXPECT_EQ(result.source, ProtectionCommandSource::FLIGHT_ENVELOPE);
        EXPECT_DOUBLE_EQ(result.commands.aileron, recovery_aileron);
        EXPECT_DOUBLE_EQ(result.commands.elevator, requested.elevator);
    }
}

TEST(FCCProtectionActuatorPathTest, PredictiveFEPBankCommandReachesSPSWithoutActiveLimit) {
    AircraftConfiguration config;
    FixedAileronFEP fep(config, -0.5, false);
    FixedAileronSPS sps(config, -0.25);
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.aileron = 0.4;
    requested.valid = true;

    const auto result = arbiter.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::COMBINED);
    EXPECT_DOUBLE_EQ(result.commands.aileron, -0.25);
}

static void checkConnectedBankRecovery(
    const std::shared_ptr<StandardFEP>& fep, const std::shared_ptr<StandardSPS>& sps,
    double bank_angle, double requested_aileron, std::optional<double> expected_aileron,
    bool coordinator_enabled = true) {
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    ASSERT_EQ(sps->initialize(), StatusCode::OK);

    auto coordination_framework =
        std::make_shared<CrossSystemCoordinationFramework>();
    auto fep_coordinator = createFCCFEPCoordinator(
        fcc, fep, coordination_framework);
    ASSERT_NE(fep_coordinator, nullptr);
    ASSERT_EQ(fep_coordinator->initialize(), StatusCode::SUCCESS);
    auto connected_fep_coordinator =
        std::shared_ptr<FCCFEPCoordinationModule>(std::move(fep_coordinator));
    connected_fep_coordinator->setEnabled(coordinator_enabled);

    fcc->setFEP(fep);
    fcc->setSPS(sps);
    auto fep_sps_coordinator =
        std::make_shared<FEPStallProtectionCoordinator>(fep, sps);
    ASSERT_EQ(fep_sps_coordinator->initialize(), StatusCode::OK);
    fcc->setFEPStallProtectionCoordinator(fep_sps_coordinator);
    fcc->setFCCFEPCoordinationModule(connected_fep_coordinator);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(
        fcc->setPilotInputIntegrationMode(PilotInputIntegrationMode::PILOT_ONLY),
        StatusCode::OK);

    ControlCommands pilot_input;
    pilot_input.aileron = requested_aileron;
    pilot_input.valid = true;
    ASSERT_EQ(fcc->setPilotInputs(pilot_input), StatusCode::OK);

    SensorData sensor_data = createAoAProtectionSample(16.0);
    sensor_data.airspeed_knots = 155.0;
    sensor_data.state.airspeed = 155.0;
    sensor_data.state.attitude.roll = bank_angle;
    sensor_data.state.bank_angle = bank_angle;
    refreshAoAProtectionSample(sensor_data, std::chrono::steady_clock::now());
    ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
    const auto onset = sensor_data.timestamp;
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    const auto deadline = onset + std::chrono::milliseconds(200);
    std::vector<TimePoint> acquisitions{onset};
    FCCActuatorDelivery delivery;
    ControlCommands commands;
    do {
        // Sample at 50 Hz independently of how often the test checks the actuator.
        const auto now = std::chrono::steady_clock::now();
        if (now >= acquisitions.back() + std::chrono::milliseconds(20)) {
            refreshAoAProtectionSample(sensor_data, now);
            ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
            ASSERT_EQ(fcc->setPilotInputs(pilot_input), StatusCode::OK);
            acquisitions.push_back(now);
        }
        delivery = fcc->getActuatorDelivery();
        commands = fcc->getControlCommands();
        if (delivery.source == FCCActuatorSource::CHANNEL_VOTE && commands.valid) {
            const auto latency_ms = fcc->getInputToOutputLatency();
            if (fcc->getActuatorDelivery().cycle_id != delivery.cycle_id) {
                delivery = {};
                continue;
            }
            EXPECT_NE(std::find(acquisitions.begin(), acquisitions.end(), delivery.sample_time),
                      acquisitions.end());
            EXPECT_GE(delivery.accepted_at, delivery.sample_time);
            const auto age = std::chrono::duration<double, std::milli>(
                delivery.accepted_at - delivery.sample_time);
            EXPECT_NEAR(latency_ms, age.count(), 0.001);
            EXPECT_LT(commands.aileron * bank_angle, 0.0) << "Cycle " << delivery.cycle_id;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < deadline);

    if (delivery.source != FCCActuatorSource::CHANNEL_VOTE || !commands.valid) {
        FCCSafetyEvent event;
        while (fcc->tryReadSafetyEvent(event)) {
            if (event.code == FCCSafetyEventCode::ACTUATOR_DEADLINE_TRANSFER) {
                ADD_FAILURE() << "Cycle " << event.cycle_id << " transferred after "
                              << event.value << " ms, receipt after "
                              << event.auxiliary_value << " ms";
            }
        }
    }
    const bool healthy_while_running = fcc->isHealthy();
    const double unprotected_aileron =
        connected_fep_coordinator->getCurrentState().fcc_commanded.aileron;
    const double pilot_aileron = fcc->getPilotInputState().processed_inputs.aileron;
    const bool bank_protection_active =
        fep->getProtectionStatus(LimitType::MAX_BANK_ANGLE).active;
    const bool stall_protection_active = sps->getProtectionStatus().active;
    const auto* actuator_manager = fcc->getControlSurfaceActuatorManager();
    ASSERT_NE(actuator_manager, nullptr);
    expectAileronsCorrectTowardLevel(*actuator_manager, bank_angle);
    if (requested_aileron * bank_angle > 0.0) {
        EXPECT_GT(commands.elevator, 0.0);
        expectPitchDownOnBothElevators(*actuator_manager);
    }
    const StatusCode stop_status = fcc->stop();

    EXPECT_EQ(stop_status, StatusCode::OK);
    EXPECT_TRUE(healthy_while_running);
    EXPECT_EQ(delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_NE(delivery.actuator_path_mask, 0U);
    EXPECT_GE(delivery.accepted_at, onset);
    EXPECT_LE(delivery.accepted_at, deadline);
    EXPECT_TRUE(bank_protection_active);
    EXPECT_TRUE(stall_protection_active);
    EXPECT_TRUE(commands.valid);
    EXPECT_DOUBLE_EQ(unprotected_aileron, requested_aileron);
    EXPECT_DOUBLE_EQ(pilot_aileron, requested_aileron);
    EXPECT_LT(commands.aileron * bank_angle, 0.0);
    EXPECT_LE(std::abs(commands.aileron), 1.0);
    if (expected_aileron) {
        EXPECT_NEAR(commands.aileron, *expected_aileron, 1e-9);
    }
    const auto limits = fep->getLimits();
    const auto bank = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
        return limit.type == LimitType::MAX_BANK_ANGLE;
    });
    ASSERT_NE(bank, limits.end());
    EXPECT_TRUE(bank->approaching);
    EXPECT_EQ(bank->exceeding, std::abs(bank_angle) > bank->hard_limit);
    if (bank->exceeding && commands.aileron != requested_aileron) {
        const auto bank_index = static_cast<size_t>(LimitType::MAX_BANK_ANGLE);
        const auto record = fep->getInterventionTimingEvidence().latest_by_limit[bank_index];
        EXPECT_TRUE(record.delivered);
        EXPECT_LE(record.delivered_at, delivery.accepted_at);
        EXPECT_LE(record.response_time_ms, 200.0);
    }
}

TEST(FCCProtectionActuatorPathTest, ConnectedFCCPreservesBankCorrectionDuringStallProtection) {
    RecordProperty("requirements", "PR-FEP-04 FR-FEP-06 FR-SP-06 SR-FCC-04 PR-FCC-02 CR-PT-02");
    const AircraftConfiguration config;
    for (const double direction : {1.0, -1.0}) {
        SCOPED_TRACE(direction);
        checkConnectedBankRecovery(
            std::make_shared<StandardFEP>(config), std::make_shared<StandardSPS>(config),
            40.0 * direction, 0.4 * direction, -0.25 * direction);
    }
}

TEST(FCCProtectionActuatorPathTest, DisabledCoordinatorStillPublishesActiveFEPBankCorrection) {
    RecordProperty("requirements", "IR-FEP-02 FR-FEP-06 SR-FCC-04");
    const AircraftConfiguration config;
    for (const double direction : {1.0, -1.0}) {
        SCOPED_TRACE(direction);
        checkConnectedBankRecovery(
            std::make_shared<StandardFEP>(config), std::make_shared<StandardSPS>(config),
            40.0 * direction, 0.4 * direction, -0.25 * direction, false);
    }
}

TEST(FCCProtectionActuatorPathTest, ConnectedFCCTransmitsUnchangedBankRecoveryForBothBankDirections) {
    RecordProperty("requirements", "PR-FEP-04 FR-FEP-06 SR-SP-04 SR-FCC-04");
    const AircraftConfiguration config;
    for (const double direction : {1.0, -1.0}) {
        SCOPED_TRACE(direction);
        const double correction = -0.5 * direction;
        checkConnectedBankRecovery(
            std::make_shared<FixedAileronFEP>(config, correction),
            std::make_shared<FixedAileronSPS>(config, -correction),
            40.0 * direction, correction, correction);
    }
}

TEST(FCCProtectionActuatorPathTest, ConnectedFCCProtectsBothBankDirectionsBeforeAndBeyondTheHardLimit) {
    RecordProperty("requirements", "VR-FEP-01 VR-FEP-02 VR-FEP-05 VR-FEP-07 PR-FEP-04 FR-FEP-06 FR-SP-06 SR-FCC-04");
    const AircraftConfiguration config;
    const double soft_limit = config.envelope_limits.max_bank_angle_deg.soft_limit;
    const double hard_limit = config.envelope_limits.max_bank_angle_deg.hard_limit;
    ASSERT_GT(hard_limit, soft_limit);

    const std::array<double, 2> bank_magnitudes = {
        soft_limit + (hard_limit - soft_limit) * 0.5,
        hard_limit + 2.0
    };
    ASSERT_GT(bank_magnitudes[0], soft_limit);
    ASSERT_LT(bank_magnitudes[0], hard_limit);
    ASSERT_GT(bank_magnitudes[1], hard_limit);

    for (const double direction : {1.0, -1.0}) {
        for (const double bank_magnitude : bank_magnitudes) {
            const double bank_angle = direction * bank_magnitude;
            SCOPED_TRACE(bank_angle);
            checkConnectedBankRecovery(
                std::make_shared<StandardFEP>(config),
                std::make_shared<StandardSPS>(config),
                bank_angle, 0.4 * direction, std::nullopt);
        }
    }
}

TEST(FCCProtectionActuatorPathTest, FEPDeliveryTimingKeepsOriginAcrossFailureAndDelay) {
    RecordProperty("requirements", "PR-FEP-01 VR-FEP-04");
    AircraftConfiguration config;
    StandardFEP fep(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);

    auto sensor_data = createAoAProtectionSample(21.0);
    sensor_data.airspeed_knots = sensor_data.state.airspeed = 250.0;
    const auto detection_time = std::chrono::steady_clock::now() -
                               std::chrono::milliseconds(500);
    sensor_data.timestamp = detection_time;
    sensor_data.state.timestamp = std::chrono::steady_clock::now();
    sensor_data.state.oldest_contributing_sample = sensor_data.timestamp;
    ASSERT_EQ(fep.update(sensor_data.state), StatusCode::OK);

    ControlCommands requested;
    requested.elevator = -0.6;
    requested.valid = true;
    fep.protectCommands(requested);
    const uint16_t applied_limits = fep.getLastAppliedProtectionLimitMask();
    const auto aoa_index = static_cast<size_t>(LimitType::MAX_AOA);
    const uint16_t aoa_bit = static_cast<uint16_t>(1U << aoa_index);
    ASSERT_NE(applied_limits & aoa_bit, 0U);
    const auto first_token = fep.getInterventionDeliveryToken(applied_limits);
    ASSERT_NE(first_token.event_ids[aoa_index], 0U);

    sensor_data.state.timestamp = std::chrono::steady_clock::now();
    sensor_data.state.oldest_contributing_sample = sensor_data.state.timestamp;
    ASSERT_EQ(fep.update(sensor_data.state), StatusCode::OK);
    fep.protectCommands(requested);
    const auto repeated_token = fep.getInterventionDeliveryToken(
        fep.getLastAppliedProtectionLimitMask());
    EXPECT_EQ(repeated_token.event_ids[aoa_index], first_token.event_ids[aoa_index]);

    fep.recordInterventionDeliveryAttempt(
        repeated_token, std::chrono::steady_clock::now(), false);
    auto evidence = fep.getInterventionTimingEvidence();
    EXPECT_EQ(evidence.delivered_events, 0U);
    EXPECT_EQ(evidence.failed_delivery_attempts, 1U);
    EXPECT_TRUE(std::isnan(fep.getLastResponseTimeMs()));
    EXPECT_EQ(evidence.pending_events, 1U);

    const auto successful_delivery = std::chrono::steady_clock::now();
    fep.recordInterventionDeliveryAttempt(
        repeated_token, successful_delivery, true);
    evidence = fep.getInterventionTimingEvidence();
    const auto& aoa_timing = evidence.latest_by_limit[aoa_index];
    EXPECT_EQ(aoa_timing.detected_at, detection_time);
    EXPECT_TRUE(aoa_timing.delivered);
    EXPECT_EQ(aoa_timing.failed_delivery_attempts, 1U);
    EXPECT_GT(aoa_timing.response_time_ms, evidence.budget_ms);
    EXPECT_EQ(evidence.delivered_events, 1U);
    EXPECT_EQ(evidence.timing_violations, 1U);
    EXPECT_EQ(evidence.evaluated_events, 1U);
    EXPECT_EQ(fep.getTimingComplianceStats(),
              (std::make_pair(static_cast<size_t>(1), static_cast<size_t>(1))));
    EXPECT_DOUBLE_EQ(fep.getLastResponseTimeMs(), aoa_timing.response_time_ms);

    auto recovered = createAoAProtectionSample(3.0);
    recovered.airspeed_knots = recovered.state.airspeed = 250.0;
    ASSERT_EQ(fep.update(recovered.state), StatusCode::OK);
    sensor_data.state.timestamp = std::chrono::steady_clock::now();
    sensor_data.state.oldest_contributing_sample = sensor_data.state.timestamp;
    ASSERT_EQ(fep.update(sensor_data.state), StatusCode::OK);
    fep.protectCommands(requested);
    const auto rearmed = fep.getInterventionDeliveryToken(fep.getLastAppliedProtectionLimitMask());
    ASSERT_NE(rearmed.event_ids[aoa_index], 0U);
    EXPECT_NE(rearmed.event_ids[aoa_index], first_token.event_ids[aoa_index]);
    fep.recordInterventionDeliveryAttempt(first_token, std::chrono::steady_clock::now(), true);
    EXPECT_EQ(fep.getInterventionTimingEvidence().pending_events, 1U);
    fep.recordInterventionDeliveryAttempt(rearmed, std::chrono::steady_clock::now(), true);
    EXPECT_EQ(fep.getInterventionTimingEvidence().delivered_events, 2U);
}

TEST(FCCProtectionActuatorPathTest, NewObservationDuringArbitrationCannotClaimAnEarlierDelivery) {
    RecordProperty("requirements", "DR-FEP-04 PR-FEP-01 IR-FEP-02");
    class UpdatingSPS final : public StandardSPS {
    public:
        UpdatingSPS(const AircraftConfiguration& config, StandardFEP& fep)
            : StandardSPS(config), fep_(fep) {}

        ControlCommands protectCommands(const ControlCommands& request) override {
            for (const double aoa : {3.0, 21.0}) {
                auto next = createAoAProtectionSample(aoa).state;
                next.airspeed = 250.0;
                EXPECT_EQ(fep_.update(next), StatusCode::OK);
            }
            return request;
        }

    private:
        StandardFEP& fep_;
    };

    const AircraftConfiguration config;
    for (const bool coordinated : {false, true}) {
        SCOPED_TRACE(coordinated);
        auto fep = std::make_shared<StandardFEP>(config);
        ASSERT_EQ(fep->initialize(), StatusCode::OK);
        auto state = createAoAProtectionSample(21.0).state;
        state.airspeed = 250.0;
        ASSERT_EQ(fep->update(state), StatusCode::OK);
        constexpr auto index = static_cast<size_t>(LimitType::MAX_AOA);
        const auto event = fep->getInterventionTimingEvidence().latest_by_limit[index].event_id;
        ASSERT_NE(event, 0U);

        auto fcc = std::make_shared<FlightControlComputer>(50.0);
        auto coordinator = createFCCFEPCoordinator(
            fcc, fep, std::make_shared<CrossSystemCoordinationFramework>());
        ASSERT_NE(coordinator, nullptr);
        ASSERT_EQ(coordinator->initialize(), StatusCode::SUCCESS);
        UpdatingSPS sps(config, *fep);
        ASSERT_EQ(sps.initialize(), StatusCode::OK);
        ControlCommands request;
        request.valid = true;
        request.elevator = -0.6;
        const auto result = ProtectionCommandArbiter{}.arbitrate(
            request, state, fep.get(), &sps, coordinated ? coordinator.get() : nullptr, true);
        ASSERT_TRUE(result.command_valid);
        EXPECT_GT(result.commands.elevator, request.elevator);
        ASSERT_NE(result.fep_delivery.limit_mask & interventionLimitBit(LimitType::MAX_AOA), 0U);
        EXPECT_EQ(result.fep_delivery.event_ids[index], event);
        fep->recordInterventionDeliveryAttempt(
            result.fep_delivery, std::chrono::steady_clock::now(), true);
        const auto latest = fep->getInterventionTimingEvidence().latest_by_limit[index];
        EXPECT_GT(latest.event_id, event);
        EXPECT_FALSE(latest.delivered);
    }
}

TEST(FCCProtectionActuatorPathTest, FEPDeliveryAtBudgetBoundaryIsCompliant) {
    RecordProperty("requirements", "PR-FEP-01 VR-FEP-04");
    AircraftConfiguration config;
    StandardFEP fep(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    auto sensor_data = createAoAProtectionSample(21.0);
    sensor_data.airspeed_knots = sensor_data.state.airspeed = 250.0;
    const auto detection_time = std::chrono::steady_clock::now();
    sensor_data.state.timestamp = detection_time;
    ASSERT_EQ(fep.update(sensor_data.state), StatusCode::OK);

    ControlCommands requested;
    requested.elevator = -0.6;
    requested.valid = true;
    fep.protectCommands(requested);
    const auto token = fep.getInterventionDeliveryToken(
        fep.getLastAppliedProtectionLimitMask());
    const auto aoa_index = static_cast<size_t>(LimitType::MAX_AOA);
    ASSERT_NE(token.event_ids[aoa_index], 0U);

    const auto delivery_time = detection_time + std::chrono::milliseconds(200);
    std::this_thread::sleep_until(delivery_time);
    fep.recordInterventionDeliveryAttempt(token, delivery_time, true);

    const auto evidence = fep.getInterventionTimingEvidence();
    const auto& aoa_timing = evidence.latest_by_limit[aoa_index];
    ASSERT_TRUE(aoa_timing.delivered);
    EXPECT_DOUBLE_EQ(aoa_timing.response_time_ms, 200.0);
    EXPECT_FALSE(aoa_timing.timing_violation);
    EXPECT_EQ(evidence.timing_violations, 0U);
    EXPECT_EQ(evidence.evaluated_events, 1U);
    EXPECT_EQ(fep.getTimingComplianceStats(),
              (std::make_pair(static_cast<size_t>(0), static_cast<size_t>(1))));
}

TEST(FCCProtectionActuatorPathTest, ActivePitchDownEnvelopeLimitsCannotBeReversedByEqualAuthoritySPS) {
    RecordProperty("requirements", "IR-FEP-02 FR-FEP-06 SR-SP-04");
    AircraftConfiguration config;
    ObservingStandardSPS sps(config);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);

    AircraftState state = createBankAndStallProtectionState(0.0);
    state.angle_of_attack = 12.0;
    state.sensor_status.aoa_primary_deg = state.angle_of_attack;
    state.sensor_status.aoa_secondary_deg = state.angle_of_attack;
    ASSERT_EQ(sps.update(state), StatusCode::OK);
    ASSERT_EQ(sps.getState(), StallProtectionState::STALL_WARNING);
    ASSERT_EQ(sps.getProtectionStatus().priority, ProtectionPriority::MEDIUM);

    ControlCommands requested;
    requested.elevator = -0.4;
    requested.valid = true;
    const auto raw_sps = sps.protectCommands(requested);
    ASSERT_LT(raw_sps.elevator, 0.0);

    const std::array<LimitType, 4> pitch_down_limits = {
        LimitType::MIN_SPEED,
        LimitType::MAX_AOA,
        LimitType::MAX_PITCH_UP,
        LimitType::MAX_LOAD_FACTOR
    };
    ProtectionCommandArbiter arbiter;
    for (const auto limit_type : pitch_down_limits) {
        SCOPED_TRACE(static_cast<int>(limit_type));
        FixedElevatorFEP fep(
            config, limit_type, 0.2, ProtectionPriority::MEDIUM,
            std::chrono::steady_clock::now() + std::chrono::seconds(1));
        const auto result = arbiter.arbitrate(
            requested, state, &fep, &sps, nullptr, true);

        EXPECT_TRUE(result.command_valid);
        EXPECT_EQ(result.source, ProtectionCommandSource::FLIGHT_ENVELOPE);
        EXPECT_DOUBLE_EQ(result.commands.elevator, 0.2);
        EXPECT_DOUBLE_EQ(sps.receivedElevator(), requested.elevator);
        EXPECT_NE(result.fep_intervention_limit_mask &
                      interventionLimitBit(limit_type),
                  0U);
        EXPECT_EQ(fep.protectCount(), 1);
    }
}

TEST(FCCProtectionActuatorPathTest, KeepsRecoveryTargetWithoutCreatingDeliveryToken) {
    RecordProperty("requirements", "IR-FEP-02 PR-FEP-01");
    AircraftConfiguration config;
    FixedElevatorFEP fep(
        config, LimitType::MAX_AOA, 0.2, ProtectionPriority::MEDIUM,
        std::chrono::steady_clock::now() + std::chrono::seconds(1));
    FixedElevatorSPS sps(config, -0.3, ProtectionPriority::MEDIUM);
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.elevator = 0.2;
    requested.valid = true;

    const auto result = arbiter.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::FLIGHT_ENVELOPE);
    EXPECT_DOUBLE_EQ(result.commands.elevator, 0.2);
    EXPECT_EQ(result.fep_intervention_limit_mask, 0U);
    EXPECT_EQ(fep.getLastAppliedProtectionLimitMask(), 0U);
}

TEST(FCCProtectionActuatorPathTest, PilotOverrideRejectsPendingSPSPitchAndKeepsEnvelopeLimit) {
    RecordProperty("requirements", "DR-SP-02 FR-SP-06 SR-SP-04");
    AircraftConfiguration config;
    FixedElevatorSPS sps(config, 0.7, ProtectionPriority::HIGH);
    sps.pilot_override = true;
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.elevator = -0.4;
    requested.valid = true;

    const auto pilot = arbiter.arbitrate(
        requested, AircraftState{}, nullptr, &sps, nullptr, true);
    EXPECT_TRUE(pilot.command_valid);
    EXPECT_DOUBLE_EQ(pilot.commands.elevator, requested.elevator);

    FixedElevatorFEP fep(config, LimitType::MAX_AOA, 0.2, ProtectionPriority::MEDIUM,
                         std::chrono::steady_clock::now() + std::chrono::seconds(1));
    requested.elevator = 0.5;
    const auto limited = arbiter.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, true);
    EXPECT_TRUE(limited.command_valid);
    EXPECT_DOUBLE_EQ(limited.commands.elevator, 0.2);
}

TEST(FCCProtectionActuatorPathTest, PreservesStrongerPositiveSPSRecoveryAndCreditsFEP) {
    RecordProperty("requirements", "IR-FEP-02 PR-FEP-01 FR-SP-06");
    AircraftConfiguration config;
    FixedElevatorFEP fep(
        config, LimitType::MAX_AOA, 0.2, ProtectionPriority::MEDIUM,
        std::chrono::steady_clock::now() + std::chrono::seconds(1));
    FixedElevatorSPS sps(config, 0.6, ProtectionPriority::HIGH);
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.elevator = -0.4;
    requested.valid = true;

    const auto result = arbiter.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::STALL_PROTECTION);
    EXPECT_DOUBLE_EQ(result.commands.elevator, 0.6);
    EXPECT_NE(result.fep_intervention_limit_mask &
                  interventionLimitBit(LimitType::MAX_AOA),
              0U);
}

TEST(FCCProtectionActuatorPathTest, OverspeedPriorityAndEmergencyStallOverrideRemainOrdered) {
    RecordProperty("requirements", "IR-FEP-02 FR-FEP-06 SR-SP-04");
    AircraftConfiguration config;
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.elevator = 0.1;
    requested.valid = true;

    FixedElevatorFEP overspeed_fep(
        config, LimitType::MAX_SPEED, -0.4, ProtectionPriority::HIGH);
    FixedElevatorSPS warning_sps(config, 0.2, ProtectionPriority::MEDIUM);
    auto result = arbiter.arbitrate(
        requested, AircraftState{}, &overspeed_fep, &warning_sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::FLIGHT_ENVELOPE);
    EXPECT_DOUBLE_EQ(result.commands.elevator, -0.4);
    EXPECT_NE(result.fep_intervention_limit_mask &
                  interventionLimitBit(LimitType::MAX_SPEED),
              0U);

    FixedElevatorFEP second_overspeed_fep(
        config, LimitType::MAX_SPEED, -0.4, ProtectionPriority::HIGH);
    FixedElevatorSPS emergency_sps(config, 0.6, ProtectionPriority::EMERGENCY);
    result = arbiter.arbitrate(
        requested, AircraftState{}, &second_overspeed_fep,
        &emergency_sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::STALL_PROTECTION);
    EXPECT_DOUBLE_EQ(result.commands.elevator, 0.6);
    EXPECT_EQ(result.fep_intervention_limit_mask, 0U);
}

TEST(FCCProtectionActuatorPathTest, DisabledFEPDoesNotReassertStaleRecoveryAuthority) {
    RecordProperty("requirements", "IR-FEP-02 SR-FEP-05");
    AircraftConfiguration config;
    StandardFEP fep(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    auto sensor_data = createAoAProtectionSample(21.0);
    sensor_data.airspeed_knots = sensor_data.state.airspeed = 250.0;
    ASSERT_EQ(fep.update(sensor_data.state), StatusCode::OK);
    ASSERT_TRUE(fep.getProtectionStatus(LimitType::MAX_AOA).active);
    fep.setEnabled(false);

    FixedElevatorSPS sps(config, -0.4, ProtectionPriority::MEDIUM);
    ProtectionCommandArbiter arbiter;
    ControlCommands requested;
    requested.elevator = 0.2;
    requested.valid = true;
    const auto result = arbiter.arbitrate(
        requested, sensor_data.state, &fep, &sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::STALL_PROTECTION);
    EXPECT_DOUBLE_EQ(result.commands.elevator, -0.4);
    EXPECT_EQ(result.fep_intervention_limit_mask, 0U);
}

TEST(FCCProtectionActuatorPathTest, MismatchedCoordinatorCannotSkipCurrentFEP) {
    RecordProperty("requirements", "IR-FEP-02 FR-FEP-06");
    AircraftConfiguration config;
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    auto other_fep = std::make_shared<RecordingFEP>(config);
    auto framework = std::make_shared<CrossSystemCoordinationFramework>();
    auto configured = createFCCFEPCoordinator(fcc, other_fep, framework);
    ASSERT_NE(configured, nullptr);
    ASSERT_EQ(configured->initialize(), StatusCode::SUCCESS);
    auto coordinator =
        std::shared_ptr<FCCFEPCoordinationModule>(std::move(configured));
    FixedElevatorFEP fep(
        config, LimitType::MAX_AOA, 0.2, ProtectionPriority::HIGH);
    ControlCommands requested;
    requested.elevator = -0.4;
    requested.valid = true;
    ProtectionCommandArbiter arbiter;

    const auto result = arbiter.arbitrate(
        requested, AircraftState{}, &fep, nullptr, coordinator.get(), true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_DOUBLE_EQ(result.commands.elevator, 0.2);
    EXPECT_EQ(fep.protectCount(), 1);
    EXPECT_EQ(other_fep->protect_count.load(std::memory_order_acquire), 0);

    auto null_coordinator = std::make_shared<FCCFEPCoordinationModule>(
        fcc, std::shared_ptr<FlightEnvelopeProtection>{}, framework);
    FixedElevatorFEP null_bound_fep(
        config, LimitType::MAX_AOA, 0.3, ProtectionPriority::HIGH);
    const auto null_bound_result = arbiter.arbitrate(
        requested, AircraftState{}, &null_bound_fep, nullptr,
        null_coordinator.get(), true);
    EXPECT_TRUE(null_bound_result.command_valid);
    EXPECT_DOUBLE_EQ(null_bound_result.commands.elevator, 0.3);
    EXPECT_EQ(null_bound_fep.protectCount(), 1);
}

TEST(FCCProtectionActuatorPathTest, NormalOperationKeepsUnchangedAileronCommand) {
    AircraftConfiguration config;
    StandardFEP fep(config);
    StandardSPS sps(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);

    AircraftState state = createBankAndStallProtectionState(0.0);
    state.angle_of_attack = 3.0;
    state.airspeed = 250.0;
    state.sensor_status.aoa_primary_deg = state.angle_of_attack;
    state.sensor_status.aoa_secondary_deg = state.angle_of_attack;
    state.sensor_status.airspeed_primary_kts = state.airspeed;
    state.sensor_status.airspeed_secondary_kts = state.airspeed;
    state.sensor_status.updateAggregateStatus();
    ASSERT_EQ(fep.update(state), StatusCode::OK);
    ASSERT_EQ(sps.update(state), StatusCode::OK);
    ASSERT_FALSE(fep.isProtectionActive());
    ASSERT_FALSE(fep.getProtectionStatus(LimitType::MAX_BANK_ANGLE).active);
    ASSERT_FALSE(sps.getProtectionStatus().active);

    ControlCommands requested;
    requested.aileron = 0.4;
    requested.valid = true;
    ProtectionCommandArbiter arbiter;
    const auto result = arbiter.arbitrate(
        requested, state, &fep, &sps, nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_FALSE(result.protection_active);
    EXPECT_EQ(result.source, ProtectionCommandSource::CONTROL_LAW);
    EXPECT_DOUBLE_EQ(result.commands.aileron, requested.aileron);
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

TEST(FCCProtectionActuatorPathTest, CommandExceptionsIdentifyTheFailedProtectionSource) {
    RecordProperty("requirements", "SR-SP-06 FR-FCC-07");
    struct FailingFEP final : StandardFEP {
        using StandardFEP::StandardFEP;
        ControlCommands protectCommands(const ControlCommands&) override {
            throw std::runtime_error("Envelope command failure");
        }
    };
    struct FailingSPS final : StandardSPS {
        using StandardSPS::StandardSPS;
        ControlCommands protectCommands(const ControlCommands&) override {
            throw std::runtime_error("Stall command failure");
        }
    };

    AircraftConfiguration config;
    FailingFEP failed_fep(config);
    FailingSPS failed_sps(config);
    RecordingFEP healthy_fep(config);
    RecordingSPS healthy_sps(config);
    ControlCommands request;
    request.valid = true;
    ProtectionCommandArbiter arbiter;
    const auto envelope_failure = arbiter.arbitrate(
        request, AircraftState{}, &failed_fep, &healthy_sps, nullptr, true);
    EXPECT_FALSE(envelope_failure.command_valid);
    EXPECT_EQ(envelope_failure.rejected_source, ProtectionCommandSource::FLIGHT_ENVELOPE);
    const auto stall_failure = arbiter.arbitrate(
        request, AircraftState{}, &healthy_fep, &failed_sps, nullptr, true);
    EXPECT_FALSE(stall_failure.command_valid);
    EXPECT_EQ(stall_failure.rejected_source, ProtectionCommandSource::STALL_PROTECTION);
}

TEST(FCCProtectionActuatorPathTest, SafeStateOverridesTheLastHealthySampleImmediately) {
    RecordProperty("requirements", "SR-FCC-09 DR-FCC-06 IR-FCC-04 FR-SP-06");
    FlightControlComputer fcc(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_TRUE(fcc.isHealthy());
    ASSERT_EQ(fcc.setMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::GO_AROUND);
    ASSERT_GT(fcc.getAutopilotPitchGuidance(), 0.0);
    ASSERT_TRUE(fcc.triggerManualSafeState());
    EXPECT_TRUE(fcc.isInSafeState());
    EXPECT_FALSE(fcc.isHealthy());
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 0.0);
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

TEST(FCCProtectionActuatorPathTest, StallAuralWarningsProgressAndClearWithBothFCCChannelsFailed) {
    RecordProperty("requirements", "FR-SP-08 SR-FCC-09");
    std::shared_ptr<WarningSystem> warning_system = createWarningSystem();
    ASSERT_NE(warning_system, nullptr);
    ASSERT_EQ(warning_system->initialize(), StatusCode::OK);
    const auto aural_alert_system = createAuralAlertSystem();
    ASSERT_NE(aural_alert_system, nullptr);
    ASSERT_EQ(aural_alert_system->initialize(warning_system), StatusCode::OK);

    AircraftConfiguration config;
    config.stall_params.base_stall_aoa_deg = 16.0;
    config.stall_params.warning_margin_deg = 3.0;
    config.stall_params.protection_margin_deg = 1.0;
    const auto sps = std::make_shared<StandardSPS>(config, warning_system.get());
    ASSERT_EQ(sps->initialize(), StatusCode::OK);
    auto display = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(display->initialize(DisplayStatusConfig{}), StatusCode::OK);
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    fcc->setSPS(sps);
    fcc->setCockpitDisplayStatusInterface(display);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);

    auto sample_for_aoa = [](double angle_of_attack) {
        SensorData sample = createAoAProtectionSample(angle_of_attack);
        const auto sample_time = std::chrono::steady_clock::now();
        sample.timestamp = sample_time;
        sample.state.timestamp = sample_time;
        sample.state.oldest_contributing_sample = sample_time;
        sample.state.sensor_status.aoa_primary_timestamp = sample_time;
        sample.state.sensor_status.aoa_secondary_timestamp = sample_time;
        sample.airspeed_knots = 155.0;
        sample.state.airspeed = 155.0;
        return sample;
    };

    TimePoint last_sensor_sample_time{};
    const auto update_fcc_sample = [&](double angle_of_attack) {
        const SensorData sample = sample_for_aoa(angle_of_attack);
        const StatusCode status = fcc->updateSensorData(sample);
        if (status == StatusCode::OK) last_sensor_sample_time = sample.timestamp;
        return status;
    };
    ASSERT_EQ(update_fcc_sample(3.0), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);
    auto* redundancy_manager = fcc->getRedundancyManager();
    ASSERT_NE(redundancy_manager, nullptr);
    redundancy_manager->reportChannelFailure(0, "stall annunciation regression");
    redundancy_manager->reportChannelFailure(1, "stall annunciation regression");

    const auto safe_state_deadline = std::chrono::steady_clock::now() +
                                     std::chrono::milliseconds(500);
    while ((!fcc->isInSafeState() || fcc->isHealthy() ||
            fcc->getActuatorDelivery().source != FCCActuatorSource::SAFE_STATE ||
            fcc->getActuatorDelivery().channel_mask != 0U) &&
           std::chrono::steady_clock::now() < safe_state_deadline) {
        ASSERT_EQ(update_fcc_sample(3.0), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_TRUE(fcc->isInSafeState());
    ASSERT_FALSE(fcc->isHealthy());
    ASSERT_EQ(fcc->getActuatorDelivery().source, FCCActuatorSource::SAFE_STATE);
    ASSERT_EQ(fcc->getActuatorDelivery().channel_mask, 0U);
    EXPECT_FALSE(fcc->getAutopilotCommands().valid);
    double current_aoa = 3.0;
    const auto drive_and_wait = [&](double target_aoa,
                                    StallProtectionState expected_state,
                                    const std::string& warning_id) {
        SCOPED_TRACE("AoA target " + std::to_string(target_aoa));
        const auto initial_updates = sps->getPerformanceMetrics().at("total_updates");
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::seconds(7);
        do {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            const auto sample_time = std::chrono::steady_clock::now();
            const double elapsed_seconds = std::chrono::duration<double>(
                sample_time - last_sensor_sample_time).count();
            const double max_aoa_step = 5.0 * std::max(0.0, elapsed_seconds);
            const double aoa_difference = target_aoa - current_aoa;
            current_aoa += std::copysign(
                std::min(std::abs(aoa_difference), max_aoa_step), aoa_difference);
            if (update_fcc_sample(current_aoa) != StatusCode::OK) {
                ADD_FAILURE() << "Fresh stall sample was rejected";
                return false;
            }
            if (aural_alert_system->update(0.02) != StatusCode::OK) {
                ADD_FAILURE() << "Aural alert update failed";
                return false;
            }

            const auto display_status = fcc->getCurrentDisplayStatus();
            const bool both_warning_bits_active =
                display_status.stall_warning_active &&
                display_status.engagement_status.status.bits.stall_warning;
            const bool expected_warning_bits_active =
                expected_state != StallProtectionState::NORMAL;
            const bool control_remains_in_safe_state = fcc->isInSafeState() &&
                fcc->getActuatorDelivery().source == FCCActuatorSource::SAFE_STATE &&
                fcc->getActuatorDelivery().channel_mask == 0U &&
                !fcc->getAutopilotCommands().valid;
            const auto active_aural_alerts = aural_alert_system->getActiveAlerts();
            const auto active_aural_alert = active_aural_alerts.find(warning_id);
            const bool expected_warning_is_active = warning_id.empty()
                ? !warning_system->isWarningActive("STALL_APPROACHING") &&
                  !warning_system->isWarningActive("STALL_WARNING") &&
                  !warning_system->isWarningActive("STALL_PROTECTION") &&
                  !warning_system->isWarningActive("AIRCRAFT_STALLED") &&
                  active_aural_alerts.empty()
                : warning_system->isWarningActive(warning_id) &&
                  active_aural_alert != active_aural_alerts.end() &&
                  active_aural_alert->second.play_count > 0 &&
                  active_aural_alert->second.is_playing;
            if (sps->getState() == expected_state &&
                both_warning_bits_active == expected_warning_bits_active &&
                control_remains_in_safe_state &&
                expected_warning_is_active) {
                return true;
            }
        } while (std::chrono::steady_clock::now() < deadline);
        const auto watchdog = fcc->getWatchdogStatus();
        const auto metrics = sps->getPerformanceMetrics();
        ADD_FAILURE() << "Expected aural warning state " << static_cast<int>(expected_state)
                      << " at AoA " << target_aoa << ", actual state " << static_cast<int>(sps->getState())
                      << ", supplied AoA " << current_aoa << ", SPS margin " << sps->getAoAMargin()
                      << ", SPS updates " << metrics.at("total_updates") - initial_updates
                      << ", last SPS update ms " << metrics.at("last_update_time_ms")
                      << ", missed watchdog deadlines " << watchdog.missed_deadline_count
                      << ", FCC overruns " << fcc->getExecutionBudgetOverrunCount()
                      << ", maximum overrun ms " << fcc->getMaximumExecutionBudgetOverrun();
        return false;
    };

    ASSERT_TRUE(drive_and_wait(
        13.5, StallProtectionState::STALL_WARNING, "STALL_WARNING"));
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    ASSERT_TRUE(drive_and_wait(
        15.5, StallProtectionState::STALL_PROTECTION, "STALL_PROTECTION"));
    EXPECT_FALSE(warning_system->isWarningActive("STALL_WARNING"));
    EXPECT_TRUE(sps->getStickShakerStatus().active);

    ASSERT_TRUE(drive_and_wait(
        17.0, StallProtectionState::STALLED, "AIRCRAFT_STALLED"));
    EXPECT_FALSE(warning_system->isWarningActive("STALL_PROTECTION"));

    ASSERT_TRUE(drive_and_wait(3.0, StallProtectionState::NORMAL, ""));
    EXPECT_EQ(sps->getState(), StallProtectionState::NORMAL);
    EXPECT_FALSE(fcc->getCurrentDisplayStatus().stall_warning_active);
    EXPECT_FALSE(fcc->getCurrentDisplayStatus().engagement_status.status.bits.stall_warning);
    EXPECT_TRUE(aural_alert_system->getActiveAlerts().empty());
    EXPECT_FALSE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_TRUE(fcc->isInSafeState());
    EXPECT_EQ(fcc->getActuatorDelivery().source, FCCActuatorSource::SAFE_STATE);
    EXPECT_EQ(fcc->getActuatorDelivery().channel_mask, 0U);
    EXPECT_FALSE(fcc->getAutopilotCommands().valid);
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
    EXPECT_EQ(display->shutdown(), StatusCode::OK);
}

} // namespace test
} // namespace ap
