#include "dual_redundant_fcc_architecture.h"
#include "control_path_lock.h"
#include "fcc_actuator_timing.h"
#include "fcc_hardware_configuration_provider.h"
#include "multi_fcc_hardware_architecture.h"
#include "protection_command_arbiter.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "fcc_fep_coordinator.h"
#include "cross_system_coordination_framework.h"
#include "test_utils.h"
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <limits>
#include <stdexcept>
#include <string>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace ap {
namespace test {

FCCHardwareConfig makeHardwareConfig(int instance_id) {
    FCCHardwareConfig config;
    config.instance_id = instance_id;
    config.processor_type = "FCC Processor " + std::to_string(instance_id);
    config.power_supply_id = "FCC Power " + std::to_string(instance_id);
    config.physical_location = "FCC Location " + std::to_string(instance_id);
    config.max_power_watts = 100.0;
    config.operating_temperature_c = 85.0;
    config.independent_power_supply = true;
    config.independent_cooling = true;
    config.network_interface_id = "FCC Network " + std::to_string(instance_id);
    config.io_board_id = "FCC IO " + std::to_string(instance_id);
    config.sensor_source_id = "FCC Sensor " + std::to_string(instance_id);
    return config;
}

SensorData makeValidSensorData() {
    SensorData data;
    data.state.altitude = 10000.0;
    data.state.airspeed = 250.0;
    data.state.attitude.pitch = 2.0;
    data.state.attitude.roll = 1.0;
    data.state.attitude.yaw = 90.0;
    data.state.angle_of_attack = 3.0;
    data.state.pitch_rate = 0.0;
    data.state.roll_rate = 0.0;
    data.state.yaw_rate = 0.0;
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    data.timestamp = std::chrono::steady_clock::now();
    data.state.timestamp = data.timestamp;
    data.airspeed_knots = data.state.airspeed;
    data.altitude_ft = data.state.altitude;
    data.attitude = data.state.attitude;
    data.aoa_deg = data.state.angle_of_attack;
    return data;
}

SensorData makeValidatedSensorData(const std::string& source_id,
                                   double altitude = 10000.0,
                                   double airspeed = 250.0,
                                   double pitch = 2.0) {
    SensorData data = makeValidSensorData();
    data.state.altitude = data.altitude_ft = altitude;
    data.state.airspeed = data.airspeed_knots = airspeed;
    data.state.attitude.pitch = data.attitude.pitch = pitch;
    data.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.state.origin = data.origin;
    data.fusion_metadata.origin = data.origin;
    data.fusion_metadata.source_id = source_id;
    data.fusion_metadata.contributing_sources = {source_id};
    data.fusion_metadata.quality_factor = 1.0;
    data.fusion_metadata.confidence = 1.0;
    data.fusion_metadata.valid = true;
    data.fusion_metadata.fusion_time = data.timestamp;
    return data;
}

class ThrowingCommandFEP final : public StandardFEP {
public:
    using StandardFEP::StandardFEP;

    ControlCommands protectCommands(const ControlCommands&) override {
        ++calls;
        throw std::runtime_error("FEP command calculation failed");
    }

    std::atomic<unsigned> calls{0};
};

class OffsetCommandFEP final : public StandardFEP {
public:
    using StandardFEP::StandardFEP;

    ControlCommands protectCommands(const ControlCommands& input) override {
        ++calls;
        ControlCommands result = input;
        result.elevator = 0.3;
        return result;
    }

    std::atomic<unsigned> calls{0};
};

class ThrowingCommandSPS final : public StandardSPS {
public:
    using StandardSPS::StandardSPS;

    ControlCommands protectCommands(const ControlCommands&) override {
        ++calls;
        throw std::runtime_error("SPS command calculation failed");
    }

    std::atomic<unsigned> calls{0};
};

class OffsetCommandSPS final : public StandardSPS {
public:
    using StandardSPS::StandardSPS;

    ControlCommands protectCommands(const ControlCommands& input) override {
        ++calls;
        ControlCommands result = input;
        result.elevator = 0.6;
        return result;
    }

    std::atomic<unsigned> calls{0};
};

TEST(FCCPhysicalChannelsTest, ProcessorMustAcknowledgeThisChannelSequenceAndSample) {
    RecordProperty("requirements", "FR-FCC-03 FR-FCC-02 IR-FCC-05 SR-FCC-05 VR-FCC-04");
    const auto sample = std::chrono::steady_clock::now();
    FCCControlProcessorResponse response;
    EXPECT_FALSE(response.matches(0, 1, sample));
    response.channel_id = 1;
    response.input_sequence = 9;
    response.sample_time = sample;
    response.commands.valid = true;
    response.commands.elevator = 0.2;
    EXPECT_TRUE(response.matches(1, 9, sample));
    EXPECT_FALSE(response.matches(0, 9, sample));
    EXPECT_FALSE(response.matches(1, 10, sample));
    EXPECT_FALSE(response.matches(1, 9, sample + std::chrono::milliseconds(20)));
    response.input_sequence = 0;
    EXPECT_FALSE(response.matches(1, 0, sample));
    response.input_sequence = 9;
    response.commands.valid = false;
    EXPECT_FALSE(response.matches(1, 9, sample));
    response.commands.valid = true;
    response.commands.rudder = 1.01;
    EXPECT_FALSE(response.matches(1, 9, sample));
    response.commands.rudder = 0.0;
    response.commands.aileron_trim = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(response.matches(1, 9, sample));
}

TEST(FCCPhysicalChannelsTest, DualArchitectureDoesNotInferPhysicalResources) {
    DualRedundantConfig config;
    DualRedundantFCCArchitecture architecture(config);
    ASSERT_EQ(architecture.initialize(), StatusCode::SUCCESS);

    EXPECT_FALSE(architecture.hasIndependentPhysicalChannels());
    auto separation = architecture.getChannelSeparation();
    EXPECT_EQ(separation, nullptr);

    architecture.shutdown();
}

TEST(FCCPhysicalChannelsTest, DualArchitectureValidatesExplicitPhysicalResources) {
    DualRedundantConfig config;
    config.require_independent_physical_channels = true;
    config.physical_channels =
        TestUtils::createDualPhysicalChannelConfigurations();
    DualRedundantFCCArchitecture architecture(config);
    ASSERT_EQ(architecture.initialize(), StatusCode::SUCCESS);

    EXPECT_TRUE(architecture.hasIndependentPhysicalChannels());
    auto separation = architecture.getChannelSeparation();
    ASSERT_NE(separation, nullptr);
    EXPECT_TRUE(separation->validateSeparation());

    architecture.shutdown();
}

TEST(FCCPhysicalChannelsTest, RejectsSharedPowerSourceAcrossFCCChannels) {
    DualRedundantConfig config;
    config.require_independent_physical_channels = true;
    config.physical_channels =
        TestUtils::createDualPhysicalChannelConfigurations();
    config.physical_channels[1].power_supply.power_source =
        config.physical_channels[0].power_supply.power_source;
    DualRedundantFCCArchitecture architecture(config);

    EXPECT_EQ(architecture.initialize(), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(architecture.hasIndependentPhysicalChannels());
}

TEST(FCCPhysicalChannelsTest, PhysicalModeRejectsMissingHardwareEvidence) {
    MultiFCCHardwareArchitecture architecture(2);
    const std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};

    EXPECT_EQ(architecture.initialize(configs),
              StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(architecture.isPhysicalRedundancyEstablished());
}

TEST(FCCPhysicalChannelsTest, SimulationProviderCreatesTwoDistinctChannels) {
    auto provider = createSimulationFCCHardwareConfigurationProvider();
    ASSERT_NE(provider, nullptr);

    const std::vector<std::string> source_ids = {
        "sensor_bus_primary", "sensor_bus_secondary"};
    std::vector<FCCHardwareConfig> configs;
    ASSERT_EQ(provider->createChannels(
                  AircraftConfiguration{}, 50.0, source_ids, configs),
              StatusCode::SUCCESS);
    ASSERT_EQ(configs.size(), 2U);
    EXPECT_EQ(configs[0].instance_id, 0);
    EXPECT_EQ(configs[1].instance_id, 1);
    EXPECT_NE(configs[0].sensor_source_id, configs[1].sensor_source_id);
    EXPECT_NE(configs[0].actuator_manager, configs[1].actuator_manager);
    EXPECT_TRUE(configs[0].externally_scheduled_control);
    EXPECT_TRUE(configs[1].externally_scheduled_control);

    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);
    EXPECT_FALSE(architecture.isPhysicalRedundancyEstablished());
    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, FailedStartupRevokesEveryInstanceAndTheClock) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-05 DR-FCC-06 SR-FCC-09 VR-FCC-04");
    auto provider = createSimulationFCCHardwareConfigurationProvider();
    ASSERT_TRUE(provider);
    std::vector<FCCHardwareConfig> configs;
    ASSERT_EQ(provider->createChannels(AircraftConfiguration{}, 50.0,
                                       {"primary", "secondary"}, configs), StatusCode::OK);
    for (const bool clock_conflict : {false, true}) {
        SCOPED_TRACE(clock_conflict);
        MultiFCCHardwareArchitecture architecture(2, FCCHardwareExecutionMode::SIMULATION);
        EXPECT_EQ(architecture.startAll(), StatusCode::ERROR_NOT_INITIALIZED);
        ASSERT_EQ(architecture.initialize(configs), StatusCode::OK);
        auto clock = architecture.getChannelSync();
        ASSERT_TRUE(clock);
        if (clock_conflict) {
            ASSERT_EQ(clock->startSync(), StatusCode::OK);
        } else {
            ASSERT_EQ(architecture.getInstance(1)->stop(), StatusCode::OK);
        }
        EXPECT_NE(architecture.startAll(), StatusCode::OK);
        EXPECT_FALSE(clock->isActive());
        EXPECT_FALSE(architecture.meetsRedundancyRequirements());
        EXPECT_EQ(architecture.getHealthyInstanceCount(), 0);
        EXPECT_FALSE(architecture.getInstance(0)->isHardwareHealthy());
        EXPECT_FALSE(architecture.getInstance(1)->isHardwareHealthy());
        EXPECT_FALSE(architecture.process(makeValidSensorData(), AutopilotMode::HEADING_HOLD).valid);
        EXPECT_EQ(architecture.stopAll(), StatusCode::OK);
    }
}

TEST(FCCPhysicalChannelsTest, AnInactiveClockCannotQualifyAnActivePair) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-05 SR-FCC-02 SR-FCC-05 VR-FCC-04");
    auto provider = createSimulationFCCHardwareConfigurationProvider();
    ASSERT_TRUE(provider);
    std::vector<FCCHardwareConfig> configs;
    ASSERT_EQ(provider->createChannels(AircraftConfiguration{}, 50.0,
                                       {"primary", "secondary"}, configs), StatusCode::OK);
    MultiFCCHardwareArchitecture architecture(2, FCCHardwareExecutionMode::SIMULATION);
    ASSERT_EQ(architecture.initialize(configs), StatusCode::OK);
    ASSERT_EQ(architecture.startAll(), StatusCode::OK);
    EXPECT_EQ(architecture.startAll(), StatusCode::ALREADY_ACTIVE);
    const auto vote = [&] {
        return architecture.process(
            std::vector<SensorData>{
                makeValidatedSensorData(configs[0].sensor_source_id),
                makeValidatedSensorData(configs[1].sensor_source_id)},
            AutopilotMode::ALTITUDE_HOLD);
    };
    ASSERT_TRUE(vote().valid);
    ASSERT_TRUE(architecture.meetsRedundancyRequirements());
    const auto clock = architecture.getChannelSync();
    ASSERT_EQ(clock->stopSync(), StatusCode::OK);
    EXPECT_EQ(architecture.synchronizeAllInstances(), StatusCode::NOT_ACTIVE);
    EXPECT_FALSE(vote().valid);
    EXPECT_EQ(architecture.getHealthyChannelMask(), 0U);
    EXPECT_EQ(architecture.getHealthyInstanceCount(), 0);
    EXPECT_TRUE(architecture.getHealthyInstances().empty());
    EXPECT_FALSE(architecture.meetsRedundancyRequirements());
    ASSERT_EQ(clock->startSync(), StatusCode::OK);
    EXPECT_TRUE(vote().valid);
    EXPECT_EQ(architecture.getHealthyChannelMask(), 0x03U);
    EXPECT_EQ(architecture.getHealthyInstanceCount(), 2);
    EXPECT_EQ(architecture.getHealthyInstances().size(), 2U);
    EXPECT_TRUE(architecture.meetsRedundancyRequirements());
    EXPECT_EQ(architecture.stopAll(), StatusCode::OK);
    EXPECT_EQ(architecture.getHealthyChannelMask(), 0U);
    EXPECT_FALSE(clock->isActive());
    EXPECT_FALSE(architecture.meetsRedundancyRequirements());
    EXPECT_FALSE(vote().valid);
}

TEST(FCCPhysicalChannelsTest, DualChannelsReceiveOneInputSnapshot) {
    DualRedundantConfig config;
    DualRedundantFCCArchitecture architecture(config);
    ASSERT_EQ(architecture.initialize(), StatusCode::SUCCESS);

    const SensorData input = makeValidSensorData();
    architecture.processSensorData(input, AutopilotMode::ALTITUDE_HOLD);

    SensorData primary;
    SensorData secondary;
    uint64_t primary_sequence = 0;
    uint64_t secondary_sequence = 0;
    ASSERT_TRUE(architecture.getChannelInputSnapshot(
        0, primary, primary_sequence));
    ASSERT_TRUE(architecture.getChannelInputSnapshot(
        1, secondary, secondary_sequence));
    EXPECT_EQ(primary_sequence, secondary_sequence);
    EXPECT_EQ(primary.state.altitude, secondary.state.altitude);
    EXPECT_EQ(primary.state.airspeed, secondary.state.airspeed);
    EXPECT_EQ(primary.state.attitude.yaw, secondary.state.attitude.yaw);

    architecture.shutdown();
}

TEST(FCCPhysicalChannelsTest, MultiArchitectureProcessesOnSeparateInstances) {
    MultiFCCHardwareArchitecture architecture(
        3, FCCHardwareExecutionMode::SIMULATION);
    std::vector<FCCHardwareConfig> configs;
    for (int instance_id = 0; instance_id < 3; ++instance_id) {
        configs.push_back(makeHardwareConfig(instance_id));
    }

    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);
    EXPECT_FALSE(architecture.getChannelSeparation()->validateSeparation());
    EXPECT_FALSE(architecture.isPhysicalRedundancyEstablished());
    ASSERT_EQ(architecture.startAll(), StatusCode::SUCCESS);

    std::vector<SensorData> inputs;
    for (int instance_id = 0; instance_id < 3; ++instance_id) {
        inputs.push_back(makeValidatedSensorData(
            configs[static_cast<size_t>(instance_id)].sensor_source_id));
    }
    const ControlCommands commands = architecture.process(
        inputs, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(architecture.meetsRedundancyRequirements());
    EXPECT_EQ(architecture.getHealthyInstanceCount(), 3);
    EXPECT_NE(architecture.getInstance(0)->getFCC(),
              architecture.getInstance(1)->getFCC());
    EXPECT_TRUE(architecture.getInstance(0)->getCrossChannelData().valid);
    SensorData instance_zero_sensor;
    SensorData instance_one_sensor;
    uint64_t instance_zero_sequence = 0;
    uint64_t instance_one_sequence = 0;
    ASSERT_TRUE(architecture.getInstance(0)->getLastSensorData(
        instance_zero_sensor, instance_zero_sequence));
    ASSERT_TRUE(architecture.getInstance(1)->getLastSensorData(
        instance_one_sensor, instance_one_sequence));
    EXPECT_EQ(instance_zero_sequence, instance_one_sequence);
    EXPECT_EQ(instance_zero_sensor.state.altitude, instance_one_sensor.state.altitude);
    EXPECT_TRUE(commands.elevator <= 1.0);
    EXPECT_TRUE(commands.elevator >= -1.0);

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, MultiArchitectureRoutesIndependentSensorInputs) {
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    const std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};

    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    SensorData primary = makeValidatedSensorData(
        configs[0].sensor_source_id, 9000.0, 250.0, 2.0);
    SensorData secondary = makeValidatedSensorData(
        configs[1].sensor_source_id, 9050.0, 251.0, 2.1);

    const ControlCommands commands = architecture.process(
        {primary, secondary}, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(commands.valid);

    SensorData primary_snapshot;
    SensorData secondary_snapshot;
    uint64_t primary_sequence = 0;
    uint64_t secondary_sequence = 0;
    ASSERT_TRUE(architecture.getInstance(0)->getLastSensorData(
        primary_snapshot, primary_sequence));
    ASSERT_TRUE(architecture.getInstance(1)->getLastSensorData(
        secondary_snapshot, secondary_sequence));
    EXPECT_EQ(primary_snapshot.state.altitude, primary.state.altitude);
    EXPECT_EQ(secondary_snapshot.state.altitude, secondary.state.altitude);
    EXPECT_EQ(secondary_snapshot.state.airspeed, secondary.state.airspeed);
    EXPECT_NE(primary_snapshot.state.altitude, secondary_snapshot.state.altitude);
    EXPECT_EQ(primary_sequence, secondary_sequence);

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, MultiArchitectureRejectsOneSamplePresentedAsMultipleChannels) {
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    const std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    EXPECT_FALSE(architecture.process(
        makeValidSensorData(), AutopilotMode::ALTITUDE_HOLD).valid);
    EXPECT_EQ(architecture.getHealthyChannelMask(), 0U);

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, MultiArchitectureRejectsUnresolvedChannelMeasurementDisagreement) {
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    const std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);
    const auto primary = makeValidatedSensorData(
        configs[0].sensor_source_id, 9000.0, 250.0, 2.0);
    const auto secondary = makeValidatedSensorData(
        configs[1].sensor_source_id, 11000.0, 250.0, 2.0);

    EXPECT_FALSE(architecture.process(
        {primary, secondary}, AutopilotMode::ALTITUDE_HOLD).valid);
    EXPECT_EQ(architecture.getHealthyChannelMask(), 0U);

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, FailedFEPCommandKeepsHealthyStallProtectionAvailable) {
    AircraftConfiguration config;
    ThrowingCommandFEP fep(config);
    OffsetCommandSPS sps(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);
    ControlCommands requested;
    requested.elevator = -0.2;
    requested.valid = true;

    const auto result = ProtectionCommandArbiter{}.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, true, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_TRUE(result.fep_failed);
    EXPECT_FALSE(result.sps_failed);
    EXPECT_EQ(result.source, ProtectionCommandSource::STALL_PROTECTION);
    EXPECT_DOUBLE_EQ(result.commands.elevator, 0.6);
    EXPECT_EQ(fep.calls.load(), 1U);
    EXPECT_EQ(sps.calls.load(), 1U);
}

TEST(FCCPhysicalChannelsTest, FailedStallCommandKeepsHealthyFEPAvailable) {
    AircraftConfiguration config;
    OffsetCommandFEP fep(config);
    ThrowingCommandSPS sps(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);
    ControlCommands requested;
    requested.elevator = -0.2;
    requested.valid = true;

    const auto result = ProtectionCommandArbiter{}.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, true, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_FALSE(result.fep_failed);
    EXPECT_TRUE(result.sps_failed);
    EXPECT_EQ(result.source, ProtectionCommandSource::FLIGHT_ENVELOPE);
    EXPECT_DOUBLE_EQ(result.commands.elevator, 0.3);
    EXPECT_EQ(fep.calls.load(), 1U);
    EXPECT_EQ(sps.calls.load(), 1U);
}

TEST(FCCPhysicalChannelsTest, ProtectionSourceFailuresDoNotRepeatTheOtherSource) {
    AircraftConfiguration config;
    ThrowingCommandFEP fep(config);
    ThrowingCommandSPS sps(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);
    ControlCommands requested;
    requested.elevator = -0.2;
    requested.valid = true;

    const auto result = ProtectionCommandArbiter{}.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, true);

    EXPECT_FALSE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::FAIL_SAFE);
    EXPECT_TRUE(result.fep_failed);
    EXPECT_TRUE(result.sps_failed);
    EXPECT_EQ(fep.calls.load(), 1U);
    EXPECT_EQ(sps.calls.load(), 1U);
}

TEST(FCCPhysicalChannelsTest, FCCContainmentFailsClosedWhenBothProtectionSourcesFail) {
    AircraftConfiguration config;
    ThrowingCommandFEP fep(config);
    ThrowingCommandSPS sps(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);
    ControlCommands requested;
    requested.elevator = -0.2;
    requested.valid = true;

    const auto result = ProtectionCommandArbiter{}.arbitrate(
        requested, AircraftState{}, &fep, &sps, nullptr, true, true);

    EXPECT_FALSE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::FAIL_SAFE);
    EXPECT_EQ(result.rejected_source, ProtectionCommandSource::FLIGHT_ENVELOPE);
    EXPECT_TRUE(result.fep_failed);
    EXPECT_TRUE(result.sps_failed);
    EXPECT_EQ(fep.calls.load(), 1U);
    EXPECT_EQ(sps.calls.load(), 1U);
}

TEST(FCCPhysicalChannelsTest, CoordinatedFEPUsesOneProtectionEvaluation) {
    AircraftConfiguration config;
    auto fep = std::make_shared<OffsetCommandFEP>(config);
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    auto framework = std::make_shared<CrossSystemCoordinationFramework>();
    auto coordinator = std::make_shared<FCCFEPCoordinationModule>(
        fcc, fep, framework);
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    ASSERT_EQ(coordinator->initialize(), StatusCode::SUCCESS);
    coordinator->setEnabled(false);
    ControlCommands requested;
    requested.elevator = -0.2;
    requested.valid = true;

    const auto result = ProtectionCommandArbiter{}.arbitrate(
        requested, AircraftState{}, fep.get(), nullptr, coordinator.get(), true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_DOUBLE_EQ(result.commands.elevator, 0.3);
    EXPECT_EQ(fep->calls.load(), 1U);
}

TEST(FCCPhysicalChannelsTest, MultiArchitectureRejectsRepeatedSensorSource) {
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    const std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    SensorData input = makeValidatedSensorData(configs[0].sensor_source_id);

    const ControlCommands commands = architecture.process(
        std::vector<SensorData>{input, input}, AutopilotMode::ALTITUDE_HOLD);

    EXPECT_FALSE(commands.valid);
    SensorData snapshot;
    uint64_t input_sequence = 0;
    EXPECT_FALSE(architecture.getInstance(0)->getLastSensorData(
        snapshot, input_sequence));
    EXPECT_FALSE(architecture.getInstance(1)->getLastSensorData(
        snapshot, input_sequence));
    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, HealthyChannelContinuesWhenPeerInputIsStale) {
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    const std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    SensorData stale_primary = makeValidatedSensorData(configs[0].sensor_source_id);
    stale_primary.timestamp = std::chrono::steady_clock::now() -
        std::chrono::milliseconds(200);
    stale_primary.state.timestamp = stale_primary.timestamp;
    stale_primary.fusion_metadata.fusion_time = stale_primary.timestamp;

    SensorData healthy_secondary = makeValidatedSensorData(configs[1].sensor_source_id);

    const ControlCommands commands = architecture.process(
        std::vector<SensorData>{stale_primary, healthy_secondary},
        AutopilotMode::ALTITUDE_HOLD);

    EXPECT_TRUE(commands.valid);
    EXPECT_EQ(architecture.getHealthyInstanceCount(), 1);
    const auto healthy = architecture.getHealthyInstances();
    ASSERT_EQ(healthy.size(), 1U);
    EXPECT_EQ(healthy.front()->getInstanceId(), 1);
    SensorData snapshot;
    uint64_t input_sequence = 0;
    EXPECT_FALSE(architecture.getInstance(0)->getLastSensorData(
        snapshot, input_sequence));
    EXPECT_TRUE(architecture.getInstance(1)->getLastSensorData(
        snapshot, input_sequence));

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, ParentHealthUsesEligibleInputsAndHealthyBoards) {
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    const std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);
    ASSERT_NE(architecture.getInstance(1), nullptr);
    architecture.getInstance(1)->reportHardwareFault();

    const auto command = architecture.process(
        {makeValidatedSensorData(configs[0].sensor_source_id),
         makeValidatedSensorData(configs[1].sensor_source_id)},
        AutopilotMode::ALTITUDE_HOLD);

    EXPECT_TRUE(command.valid);
    EXPECT_EQ(architecture.getHealthyChannelMask(), FCCChannelVote::channelBit(0));
    EXPECT_EQ(architecture.getHealthyInstanceCount(), 1);
    EXPECT_FALSE(architecture.meetsRedundancyRequirements());
    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, RedundantInstancesUseTheirAircraftConfiguration) {
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    std::vector<FCCHardwareConfig> configs;
    for (int instance_id = 0; instance_id < 2; ++instance_id) {
        configs.push_back(makeHardwareConfig(instance_id));
    }

    AircraftConfiguration aircraft_configuration(AircraftType::GENERIC_WIDE_BODY);
    aircraft_configuration.aircraft_id = "REDUNDANT_TEST";
    aircraft_configuration.control_law_params.pitch_attitude = {0.37, 0.11, 0.19};
    aircraft_configuration.envelope_limits.max_operating_speed = 320.0;
    configs[0].aircraft_configuration = aircraft_configuration;
    configs[1].aircraft_configuration = aircraft_configuration;

    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    for (int instance_id = 0; instance_id < 2; ++instance_id) {
        const auto instance = architecture.getInstance(instance_id);
        ASSERT_NE(instance, nullptr);
        const auto fcc = instance->getFCC();
        ASSERT_NE(fcc, nullptr);
        const auto actual = fcc->getAircraftConfiguration();
        EXPECT_EQ(actual.type, aircraft_configuration.type);
        EXPECT_EQ(actual.aircraft_id, aircraft_configuration.aircraft_id);
        EXPECT_DOUBLE_EQ(
            actual.control_law_params.pitch_attitude.p_gain,
            aircraft_configuration.control_law_params.pitch_attitude.p_gain);
        EXPECT_DOUBLE_EQ(
            actual.envelope_limits.max_operating_speed,
            aircraft_configuration.envelope_limits.max_operating_speed);
    }

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, CrossChannelLinkTransfersChannelData) {
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    CrossChannelData sent;
    sent.commands.elevator = 0.25;
    sent.commands.aileron = -0.1;
    sent.commands.valid = true;
    sent.input_sequence = 42;
    sent.mode_commands.active_mode = AutopilotMode::APPROACH;
    sent.mode_commands.target_altitude_ft = 1200.0;
    sent.mode_commands.target_heading_deg = 275.0;
    sent.valid = true;
    ASSERT_EQ(architecture.getInstance(0)->sendCrossChannelData(sent),
              StatusCode::SUCCESS);

    CrossChannelData received;
    ASSERT_EQ(architecture.getInstance(1)->receiveCrossChannelData(0, received),
              StatusCode::SUCCESS);
    EXPECT_DOUBLE_EQ(received.commands.elevator, sent.commands.elevator);
    EXPECT_DOUBLE_EQ(received.commands.aileron, sent.commands.aileron);
    EXPECT_EQ(received.input_sequence, sent.input_sequence);
    EXPECT_EQ(received.mode_commands.active_mode,
              sent.mode_commands.active_mode);
    EXPECT_DOUBLE_EQ(received.mode_commands.target_altitude_ft,
                     sent.mode_commands.target_altitude_ft);
    EXPECT_DOUBLE_EQ(received.mode_commands.target_heading_deg,
                     sent.mode_commands.target_heading_deg);
    EXPECT_TRUE(received.commands.valid);
    EXPECT_TRUE(received.valid);

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, MissingCrossChannelFrameReturnsWithinCycleDeadline) {
    RecordProperty("requirements", "PR-FCC-01 IR-FCC-05 VR-FCC-04");
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    CrossChannelData received;
    const auto receive_start = std::chrono::steady_clock::now();
    const StatusCode receive_status =
        architecture.getInstance(1)->receiveCrossChannelData(0, received);
    const auto receive_duration = std::chrono::steady_clock::now() - receive_start;

    EXPECT_EQ(receive_status, StatusCode::ERROR_TIMEOUT);
    EXPECT_LT(receive_duration, std::chrono::milliseconds(20));

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, ContendedResourceCannotHoldTheVoteUntilItsOwnerReleasesIt) {
    RecordProperty("requirements", "CR-PT-01 CR-PT-05 PR-FCC-01");
    using Clock = std::chrono::steady_clock;
    std::mutex resource;
    EXPECT_FALSE(lockForControl(resource, Clock::now()).owns_lock());
    std::unique_lock<std::mutex> owner(resource);
    bool acquired = false;
    std::thread voter([&] {
        auto lock = lockForControl(resource, Clock::now() + std::chrono::seconds(1));
        acquired = lock.owns_lock();
    });
    voter.join();
    EXPECT_FALSE(acquired);
    owner.unlock();
    EXPECT_TRUE(lockForControl(resource, Clock::now() + std::chrono::seconds(1)).owns_lock());

    MultiFCCHardwareArchitecture architecture(2, FCCHardwareExecutionMode::SIMULATION);
    const auto sync = architecture.getChannelSync();
    ASSERT_EQ(sync->initialize(), StatusCode::SUCCESS);
    ChannelSyncData frame{};
    EXPECT_EQ(sync->updateChannelSync(frame, Clock::now()), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(sync->updateChannelSync(frame), StatusCode::SUCCESS);
}

TEST(FCCPhysicalChannelsTest, ExchangeNeverRenewsTheControlDeadline) {
    RecordProperty("requirements", "CR-PT-01 CR-PT-05 PR-FCC-01 IR-FCC-05");
    using namespace std::chrono_literals;
    const auto start = std::chrono::steady_clock::now();
    EXPECT_EQ(fcc_actuator_timing::exchangeDeadline(start + 8ms, start), start + 2ms);
    EXPECT_EQ(fcc_actuator_timing::exchangeDeadline(start + 500us, start), start + 500us);
    EXPECT_EQ(fcc_actuator_timing::exchangeDeadline(start, start + 1ms), start);

    CrossChannelDataLink sender(0, {}), receiver(1, {});
    ASSERT_EQ(sender.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(receiver.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(sender.connectSimulationPeer(receiver), StatusCode::SUCCESS);
    CrossChannelData sent;
    sent.commands.valid = true;
    sent.input_sequence = 7;
    EXPECT_EQ(sender.sendCrossChannelData(sent, 1, MessagePriority::HIGH, start),
              StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(sender.getLinkQuality(1).messages_sent, 0U);
    CrossChannelData received;
    EXPECT_EQ(receiver.receiveCrossChannelData(0, received, 0), StatusCode::ERROR_TIMEOUT);
    ASSERT_EQ(sender.sendCrossChannelData(sent, 1), StatusCode::SUCCESS);
    EXPECT_EQ(receiver.receiveForVote(0, 7, start, received), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(received.input_sequence, 0U);
    ASSERT_EQ(receiver.receiveForVote(0, 7, std::chrono::steady_clock::now() + 20ms, received),
              StatusCode::SUCCESS);
    EXPECT_EQ(received.input_sequence, 7U);
}

TEST(FCCPhysicalChannelsTest, ReusesFullQueueWithoutLosingRetainedFrames) {
    RecordProperty("requirements", "CR-PT-01 CR-PT-05 IR-FCC-05");
    CrossChannelLinkConfig config;
    config.incoming_queue_capacity = 3;
    CrossChannelDataLink sender(0, config), receiver(1, config);
    ASSERT_EQ(sender.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(receiver.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(sender.connectSimulationPeer(receiver), StatusCode::SUCCESS);
    CrossChannelMessage frame;
    frame.header.destination_channel = 1;
    CrossChannelData sent;
    sent.commands.valid = true;
    for (uint64_t sequence = 1; sequence <= 8; ++sequence) {
        for (uint8_t value : {1, 2}) {
            frame.payload = {value};
            ASSERT_EQ(sender.sendMessage(frame), StatusCode::SUCCESS);
        }
        sent.input_sequence = sequence;
        ASSERT_EQ(sender.sendCrossChannelData(sent, 1), StatusCode::SUCCESS);
        frame.payload = {3};
        ASSERT_EQ(sender.sendMessage(frame), StatusCode::SUCCESS);
        CrossChannelData received;
        ASSERT_EQ(receiver.receiveCrossChannelData(0, received, 0), StatusCode::SUCCESS);
        EXPECT_EQ(received.input_sequence, sequence);
        EXPECT_EQ(receiver.getMessageQueueSize(), 2U);
        for (uint8_t expected : {2, 3}) {
            CrossChannelMessage retained;
            ASSERT_EQ(receiver.receiveMessage(retained, 0), StatusCode::SUCCESS);
            ASSERT_EQ(retained.payload.size(), 1U);
            EXPECT_EQ(retained.payload.front(), expected);
        }
    }
    EXPECT_EQ(receiver.getMessageQueueSize(), 0U);
    EXPECT_EQ(receiver.getLinkQuality(0).errors_detected, 8U);
}

TEST(FCCPhysicalChannelsTest, WrongSourceFrameRemainsAvailableForExpectedPeer) {
    RecordProperty("requirements", "PR-FCC-01 IR-FCC-05 SR-FCC-02 VR-FCC-04");
    MultiFCCHardwareArchitecture architecture(
        3, FCCHardwareExecutionMode::SIMULATION);
    std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1), makeHardwareConfig(2)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    CrossChannelData sent;
    sent.input_sequence = 42;
    sent.commands.valid = true;
    sent.valid = true;
    ASSERT_EQ(architecture.getInstance(0)->sendCrossChannelData(sent),
              StatusCode::SUCCESS);

    CrossChannelData received;
    const auto receive_start = std::chrono::steady_clock::now();
    const StatusCode wrong_source_status =
        architecture.getInstance(1)->receiveCrossChannelData(2, received);
    const auto receive_duration = std::chrono::steady_clock::now() - receive_start;

    EXPECT_EQ(wrong_source_status, StatusCode::ERROR_TIMEOUT);
    EXPECT_LT(receive_duration, std::chrono::milliseconds(20));
    const auto valid_receive_start = std::chrono::steady_clock::now();
    const StatusCode valid_source_status =
        architecture.getInstance(1)->receiveCrossChannelData(0, received);
    const auto valid_receive_duration =
        std::chrono::steady_clock::now() - valid_receive_start;
    EXPECT_EQ(valid_source_status, StatusCode::SUCCESS);
    EXPECT_LT(valid_receive_duration, std::chrono::milliseconds(20));
    EXPECT_EQ(received.input_sequence, sent.input_sequence);
    EXPECT_TRUE(received.commands.valid);
    EXPECT_TRUE(received.valid);

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, CrossChannelFrameValidationRemainsEnforced) {
    RecordProperty("requirements", "IR-FCC-05 SR-FCC-02 VR-FCC-04");
    MultiFCCHardwareArchitecture architecture(
        2, FCCHardwareExecutionMode::SIMULATION);
    std::vector<FCCHardwareConfig> configs = {
        makeHardwareConfig(0), makeHardwareConfig(1)};
    ASSERT_EQ(architecture.initialize(configs), StatusCode::SUCCESS);

    CrossChannelData invalid;
    invalid.mode_commands.active_mode =
        static_cast<AutopilotMode>(std::numeric_limits<int>::max());
    ASSERT_EQ(architecture.getInstance(0)->sendCrossChannelData(invalid),
              StatusCode::SUCCESS);

    CrossChannelData received;
    EXPECT_EQ(architecture.getInstance(1)->receiveCrossChannelData(0, received),
              StatusCode::ERROR_TIMEOUT);

    architecture.stopAll();
}

TEST(FCCPhysicalChannelsTest, LinkTestRequiresRoundTripOnEveryConfiguredPath) {
    RecordProperty("requirements", "IR-FCC-05 DR-FCC-06");
    CrossChannelDataLinkManager links(2);
    ASSERT_EQ(links.initialize(std::vector<CrossChannelLinkConfig>(2)), StatusCode::SUCCESS);
    EXPECT_FALSE(links.runSystemLinkTest());
    ASSERT_EQ(links.establishFullMesh(), StatusCode::SUCCESS);
    ASSERT_TRUE(links.runSystemLinkTest());
    EXPECT_TRUE(links.getDataLink(0)->isLinkHealthy(1));
    EXPECT_TRUE(links.getDataLink(1)->isLinkHealthy(0));
    EXPECT_EQ(links.getDataLink(0)->getMessageQueueSize(), 0U);
    EXPECT_EQ(links.getDataLink(1)->getMessageQueueSize(), 0U);
    ASSERT_EQ(links.getDataLink(1)->disconnect(0), StatusCode::SUCCESS);
    EXPECT_FALSE(links.runSystemLinkTest());
}

TEST(FCCPhysicalChannelsTest, CrossChannelLinkTransfersAcrossProcesses) {
    RecordProperty("requirements", "IR-FCC-05 SR-FCC-02 VR-FCC-04");
    constexpr int sender_id = 14010;
    constexpr int receiver_id = 14011;
    int datagram_pair[2] = {-1, -1};
    int status_pipe[2] = {-1, -1};
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, datagram_pair), 0);
    ASSERT_EQ(::pipe(status_pipe), 0);

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        ::close(datagram_pair[0]);
        ::close(status_pipe[0]);
        CrossChannelLinkConfig config;
        config.transport = CrossChannelTransport::CONNECTED_DATAGRAM;
        CrossChannelPeerEndpoint endpoint;
        endpoint.channel_id = receiver_id;
        endpoint.connected_datagram_fd = datagram_pair[1];
        config.peer_endpoints.push_back(endpoint);
        CrossChannelDataLink sender(sender_id, config);
        StatusCode status = sender.initialize();
        if (status == StatusCode::SUCCESS) status = sender.connect(receiver_id);
        if (status == StatusCode::SUCCESS) {
            CrossChannelData sent;
            sent.input_sequence = 77;
            sent.commands.elevator = 0.11;
            sent.commands.aileron = 0.12;
            sent.commands.rudder = 0.13;
            sent.commands.throttle = 0.74;
            sent.commands.pitch = 1.1;
            sent.commands.roll = 1.2;
            sent.commands.yaw = 1.3;
            sent.commands.pitch_trim = 0.14;
            sent.commands.yaw_trim = 0.15;
            sent.commands.elevator_trim = 0.16;
            sent.commands.aileron_trim = 0.17;
            sent.commands.rudder_trim = 0.18;
            sent.commands.flaps = 0.19;
            sent.commands.gear = 0.20;
            sent.commands.speedbrake = 0.21;
            sent.commands.spoilers = 0.22;
            sent.commands.pitch_rate_command = 2.1;
            sent.commands.roll_rate_command = 2.2;
            sent.commands.yaw_rate_command = 2.3;
            sent.commands.speed_change_command = 2.4;
            sent.commands.pitch_angle_command = 3.1;
            sent.commands.bank_angle_command = 3.2;
            sent.commands.valid = true;
            sent.valid = true;
            status = sender.sendCrossChannelData(sent, receiver_id);
        }
        const int status_value = static_cast<int>(status);
        const ssize_t written = ::write(status_pipe[1], &status_value,
                                        sizeof(status_value));
        ::close(status_pipe[1]);
        ::close(datagram_pair[1]);
        ::_exit(written == static_cast<ssize_t>(sizeof(status_value)) &&
                        status == StatusCode::SUCCESS
                    ? 0
                    : 1);
    }

    ::close(datagram_pair[1]);
    ::close(status_pipe[1]);
    CrossChannelLinkConfig config;
    config.transport = CrossChannelTransport::CONNECTED_DATAGRAM;
    CrossChannelPeerEndpoint endpoint;
    endpoint.channel_id = sender_id;
    endpoint.connected_datagram_fd = datagram_pair[0];
    config.peer_endpoints.push_back(endpoint);
    CrossChannelDataLink receiver(receiver_id, config);
    ASSERT_EQ(receiver.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(receiver.connect(sender_id), StatusCode::SUCCESS);
    ::close(datagram_pair[0]);

    int child_status = -1;
    ASSERT_EQ(::read(status_pipe[0], &child_status, sizeof(child_status)),
              static_cast<ssize_t>(sizeof(child_status)));
    ::close(status_pipe[0]);
    EXPECT_EQ(child_status, static_cast<int>(StatusCode::SUCCESS));

    CrossChannelData received;
    ASSERT_EQ(receiver.receiveCrossChannelData(sender_id, received, 50.0),
              StatusCode::SUCCESS);
    EXPECT_EQ(received.input_sequence, 77U);
    EXPECT_DOUBLE_EQ(received.commands.elevator, 0.11);
    EXPECT_DOUBLE_EQ(received.commands.aileron, 0.12);
    EXPECT_DOUBLE_EQ(received.commands.rudder, 0.13);
    EXPECT_DOUBLE_EQ(received.commands.throttle, 0.74);
    EXPECT_DOUBLE_EQ(received.commands.pitch, 1.1);
    EXPECT_DOUBLE_EQ(received.commands.roll, 1.2);
    EXPECT_DOUBLE_EQ(received.commands.yaw, 1.3);
    EXPECT_DOUBLE_EQ(received.commands.pitch_trim, 0.14);
    EXPECT_DOUBLE_EQ(received.commands.yaw_trim, 0.15);
    EXPECT_DOUBLE_EQ(received.commands.elevator_trim, 0.16);
    EXPECT_DOUBLE_EQ(received.commands.aileron_trim, 0.17);
    EXPECT_DOUBLE_EQ(received.commands.rudder_trim, 0.18);
    EXPECT_DOUBLE_EQ(received.commands.flaps, 0.19);
    EXPECT_DOUBLE_EQ(received.commands.gear, 0.20);
    EXPECT_DOUBLE_EQ(received.commands.speedbrake, 0.21);
    EXPECT_DOUBLE_EQ(received.commands.spoilers, 0.22);
    EXPECT_DOUBLE_EQ(received.commands.pitch_rate_command, 2.1);
    EXPECT_DOUBLE_EQ(received.commands.roll_rate_command, 2.2);
    EXPECT_DOUBLE_EQ(received.commands.yaw_rate_command, 2.3);
    EXPECT_DOUBLE_EQ(received.commands.speed_change_command, 2.4);
    EXPECT_DOUBLE_EQ(received.commands.pitch_angle_command, 3.1);
    EXPECT_DOUBLE_EQ(received.commands.bank_angle_command, 3.2);
    EXPECT_TRUE(received.commands.valid);

    int wait_status = 0;
    ASSERT_EQ(::waitpid(child, &wait_status, 0), child);
    EXPECT_TRUE(WIFEXITED(wait_status));
    EXPECT_EQ(WEXITSTATUS(wait_status), 0);
}

TEST(FCCPhysicalChannelsTest, PhysicalVoteSkipsLateDataAndWaitsOnlyUntilTheSharedDeadline) {
    RecordProperty("requirements", "PR-FCC-01 IR-FCC-05 SR-FCC-02 VR-FCC-04");
    using namespace std::chrono_literals;
    struct LoopbackPort {
        int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        ~LoopbackPort() { release(); }
        void release() {
            if (fd >= 0) ::close(fd);
            fd = -1;
        }
        uint16_t reserve() const {
            sockaddr_in address{};
            address.sin_family = AF_INET;
            address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            socklen_t size = sizeof(address);
            if (::bind(fd, reinterpret_cast<sockaddr*>(&address), size) != 0 ||
                ::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &size) != 0) {
                return 0;
            }
            return ntohs(address.sin_port);
        }
    } first, second;
    CrossChannelLinkConfig source, destination;
    source.transport = destination.transport = CrossChannelTransport::UDP_DATAGRAM;
    source.bind_address = destination.bind_address = "127.0.0.1";
    source.bind_port = first.reserve();
    destination.bind_port = second.reserve();
    ASSERT_NE(source.bind_port, 0U);
    ASSERT_NE(destination.bind_port, 0U);
    source.peer_endpoints = {{1, destination.bind_address, destination.bind_port, -1}};
    destination.peer_endpoints = {{0, source.bind_address, source.bind_port, -1}};
    CrossChannelDataLink sender(0, source);
    CrossChannelDataLink receiver(1, destination);
    first.release();
    ASSERT_EQ(sender.initialize(), StatusCode::SUCCESS);
    second.release();
    ASSERT_EQ(receiver.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(sender.connect(1), StatusCode::SUCCESS);
    ASSERT_EQ(receiver.connect(0), StatusCode::SUCCESS);
    ASSERT_TRUE(sender.runIntegrityTest(receiver));

    CrossChannelData stale;
    stale.input_sequence = 27;
    stale.commands.valid = true;
    stale.valid = true;
    ASSERT_EQ(sender.sendCrossChannelData(stale, 1), StatusCode::SUCCESS);
    std::thread transfer([&] {
        std::this_thread::sleep_for(2ms);
        auto current = stale;
        current.input_sequence = 28;
        current.commands.elevator = 0.14;
        EXPECT_EQ(sender.sendCrossChannelData(current, 1), StatusCode::SUCCESS);
    });
    CrossChannelData received;
    const auto result = receiver.receiveForVote(
        0, 28, std::chrono::steady_clock::now() + 100ms, received);
    transfer.join();
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(received.input_sequence, 28U);
    EXPECT_DOUBLE_EQ(received.commands.elevator, 0.14);

    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + 2ms;
    EXPECT_EQ(receiver.receiveForVote(0, 29, deadline, received), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(receiver.receiveForVote(0, 30, deadline, received), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(received.input_sequence, 28U);
    EXPECT_LT(std::chrono::steady_clock::now() - start, 20ms);
}

TEST(FCCPhysicalChannelsTest, MalformedAndReplayedFramesAreRejected) {
    RecordProperty("requirements", "IR-FCC-05 SR-FCC-02 VR-FCC-04");
    constexpr int sender_id = 14100;
    constexpr int receiver_id = 14101;
    CrossChannelLinkConfig config;
    CrossChannelDataLink sender(sender_id, config);
    CrossChannelDataLink receiver(receiver_id, config);
    ASSERT_EQ(sender.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(receiver.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(sender.connectSimulationPeer(receiver), StatusCode::SUCCESS);

    CrossChannelMessage malformed;
    malformed.header.message_id = 20;
    malformed.header.destination_channel = receiver_id;
    malformed.header.message_type = CrossChannelMessageType::CONTROL_COMMANDS;
    malformed.header.priority = MessagePriority::HIGH;
    malformed.header.sequence_number = 2;
    malformed.payload = {0x01};
    ASSERT_EQ(sender.sendMessage(malformed), StatusCode::SUCCESS);
    CrossChannelData received;
    EXPECT_EQ(receiver.receiveCrossChannelData(sender_id, received, 0.0),
              StatusCode::ERROR_TIMEOUT);

    CrossChannelData first;
    first.input_sequence = 1;
    first.commands.valid = true;
    first.valid = true;
    ASSERT_EQ(sender.sendCrossChannelData(first, receiver_id), StatusCode::SUCCESS);
    ASSERT_EQ(receiver.receiveCrossChannelData(sender_id, received, 0.0),
              StatusCode::SUCCESS);
    EXPECT_EQ(received.input_sequence, 1U);

    ASSERT_EQ(sender.sendCrossChannelData(first, receiver_id), StatusCode::SUCCESS);
    EXPECT_EQ(receiver.receiveCrossChannelData(sender_id, received, 0.0),
              StatusCode::ERROR_TIMEOUT);

    CrossChannelData second = first;
    second.input_sequence = 2;
    CrossChannelData third = first;
    third.input_sequence = 3;
    ASSERT_EQ(sender.sendCrossChannelData(second, receiver_id), StatusCode::SUCCESS);
    ASSERT_EQ(sender.sendCrossChannelData(third, receiver_id), StatusCode::SUCCESS);
    ASSERT_EQ(receiver.receiveCrossChannelData(sender_id, received, 0.0),
              StatusCode::SUCCESS);
    EXPECT_EQ(received.input_sequence, 3U);

    CrossChannelMessage heartbeat;
    heartbeat.header.message_id = 30;
    heartbeat.header.destination_channel = receiver_id;
    heartbeat.header.message_type = CrossChannelMessageType::HEARTBEAT;
    heartbeat.header.priority = MessagePriority::LOW;
    heartbeat.header.sequence_number = 100;
    ASSERT_EQ(sender.sendMessage(heartbeat), StatusCode::SUCCESS);
    CrossChannelMessage received_message;
    ASSERT_EQ(receiver.receiveMessage(received_message, 0.0), StatusCode::SUCCESS);
    ASSERT_EQ(sender.sendMessage(heartbeat), StatusCode::SUCCESS);
    EXPECT_EQ(receiver.receiveMessage(received_message, 0.0), StatusCode::ERROR_TIMEOUT);
    EXPECT_GE(receiver.getLinkQuality(sender_id).errors_detected, 3U);
}

TEST(FCCPhysicalChannelsTest, FailedPeerDoesNotAffectOtherPeerTransport) {
    RecordProperty("requirements", "IR-FCC-05 SR-FCC-02 VR-FCC-04");
    CrossChannelLinkConfig config;
    CrossChannelDataLink source(14200, config);
    CrossChannelDataLink healthy_peer(14201, config);
    CrossChannelDataLink failed_peer(14202, config);
    ASSERT_EQ(source.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(healthy_peer.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(failed_peer.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(source.connectSimulationPeer(healthy_peer), StatusCode::SUCCESS);
    ASSERT_EQ(source.connectSimulationPeer(failed_peer), StatusCode::SUCCESS);
    ASSERT_EQ(source.disconnect(14202), StatusCode::SUCCESS);

    CrossChannelData data;
    data.input_sequence = 1;
    data.commands.valid = true;
    data.valid = true;
    EXPECT_FALSE(source.isLinkHealthy(14202));
    ASSERT_EQ(source.sendCrossChannelData(data, 14201), StatusCode::SUCCESS);
    CrossChannelData received;
    ASSERT_EQ(healthy_peer.receiveCrossChannelData(14200, received, 0.0),
              StatusCode::SUCCESS);
    EXPECT_EQ(received.input_sequence, 1U);
    EXPECT_TRUE(healthy_peer.isLinkHealthy(14200));
}

TEST(FCCPhysicalChannelsTest, ConcurrentLinkHealthReadsDoNotHideQueuedFrames) {
    RecordProperty("requirements", "PR-FCC-01 IR-FCC-05 VR-FCC-04");
    constexpr int sender_id = 12000;
    constexpr int receiver_id = 12001;
    constexpr int health_peer_count = 32;

    CrossChannelLinkConfig link_config;
    link_config.peer_health_timeout_ms = 1000.0;
    CrossChannelDataLink sender(sender_id, link_config);
    CrossChannelDataLink receiver(receiver_id, link_config);
    ASSERT_EQ(sender.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(receiver.initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(sender.connectSimulationPeer(receiver), StatusCode::SUCCESS);

    std::vector<std::unique_ptr<CrossChannelDataLink>> health_peers;
    health_peers.reserve(health_peer_count);
    for (int peer_index = 0; peer_index < health_peer_count; ++peer_index) {
        const int peer_id = receiver_id + peer_index + 1;
        auto peer = std::make_unique<CrossChannelDataLink>(
            peer_id, link_config);
        ASSERT_EQ(peer->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(peer->connectSimulationPeer(receiver), StatusCode::SUCCESS);
        health_peers.push_back(std::move(peer));
    }

    EXPECT_FALSE(receiver.isLinkHealthy(sender_id));
    CrossChannelData seed;
    seed.input_sequence = 1;
    seed.commands.valid = true;
    seed.valid = true;
    ASSERT_EQ(sender.sendCrossChannelData(seed, receiver_id), StatusCode::SUCCESS);
    CrossChannelData seed_received;
    ASSERT_EQ(receiver.receiveCrossChannelData(sender_id, seed_received, 0.0),
              StatusCode::SUCCESS);
    for (int index = 0; index < health_peer_count; ++index) {
        const int peer_id = receiver_id + index + 1;
        const auto& peer = health_peers[index];
        CrossChannelData peer_seed;
        peer_seed.input_sequence = static_cast<uint64_t>(peer_id);
        peer_seed.commands.valid = true;
        peer_seed.valid = true;
        ASSERT_EQ(peer->sendCrossChannelData(peer_seed, receiver_id), StatusCode::SUCCESS);
        CrossChannelData peer_received;
        ASSERT_EQ(receiver.receiveCrossChannelData(peer_id, peer_received, 0.0),
                  StatusCode::SUCCESS);
    }

    std::atomic<bool> run_health_reads{true};
    std::atomic<bool> topology_valid{true};
    std::atomic<uint64_t> health_read_count{0};
    std::thread health_reader([&] {
        while (run_health_reads.load(std::memory_order_acquire)) {
            const auto connected_channels = receiver.getConnectedChannels();
            if (connected_channels.size() !=
                static_cast<size_t>(health_peer_count + 1)) {
                topology_valid.store(false, std::memory_order_release);
            }
            for (const int remote_id : connected_channels) {
                if (remote_id == sender_id && !receiver.isLinkHealthy(remote_id)) {
                    topology_valid.store(false, std::memory_order_release);
                }
            }
            health_read_count.fetch_add(1, std::memory_order_release);
        }
    });

    while (health_read_count.load(std::memory_order_acquire) == 0) {
        std::this_thread::yield();
    }

    bool all_frames_received = true;
    for (uint64_t sequence = 1; sequence <= 2000; ++sequence) {
        CrossChannelData sent;
        sent.input_sequence = sequence + seed.input_sequence;
        sent.commands.valid = true;
        sent.valid = true;
        if (sender.sendCrossChannelData(sent, receiver_id) != StatusCode::SUCCESS) {
            all_frames_received = false;
            break;
        }

        CrossChannelData received;
        if (receiver.receiveCrossChannelData(sender_id, received, 0.0) !=
                StatusCode::SUCCESS ||
            received.input_sequence != sent.input_sequence) {
            all_frames_received = false;
            break;
        }
    }

    run_health_reads.store(false, std::memory_order_release);
    health_reader.join();

    EXPECT_TRUE(topology_valid.load(std::memory_order_acquire));
    EXPECT_TRUE(all_frames_received);
    EXPECT_GT(health_read_count.load(std::memory_order_acquire), 0U);
}

}
}
