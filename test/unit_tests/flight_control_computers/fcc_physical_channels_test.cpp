#include "dual_redundant_fcc_architecture.h"
#include "multi_fcc_hardware_architecture.h"
#include "test_utils.h"
#include <gtest/gtest.h>
#include <chrono>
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
    return data;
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

    const ControlCommands commands = architecture.process(
        makeValidSensorData(), AutopilotMode::ALTITUDE_HOLD);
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

}
}
