#include "afdm_fcc_command_interface.h"
#include "autopilot_flight_director.h"
#include "cockpit_display_status_interface.h"
#include "fcc_hardware_configuration_provider.h"
#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "multi_fcc_hardware_architecture.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

namespace ap {
namespace test {

class AFDMFCCCommandInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        ASSERT_EQ(command_interface_.initialize(), StatusCode::OK);
    }

    void TearDown() override {
        EXPECT_EQ(command_interface_.shutdown(), StatusCode::OK);
    }

    static ControlCommands createCommands() {
        ControlCommands commands;
        commands.elevator = 0.25;
        commands.aileron = -0.15;
        commands.rudder = 0.05;
        commands.throttle = 0.65;
        commands.pitch_rate_command = 1.0;
        commands.roll_rate_command = -2.0;
        commands.yaw_rate_command = 0.5;
        commands.valid = true;
        return commands;
    }

    static SensorData createValidatedSensorData(const std::string& source_id) {
        SensorData data;
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 2.0;
        data.state.attitude.roll = 1.0;
        data.state.attitude.yaw = 90.0;
        data.state.heading = 90.0;
        data.state.angle_of_attack = 3.0;
        data.airspeed_knots = data.state.airspeed;
        data.altitude_ft = data.state.altitude;
        data.attitude = data.state.attitude;
        data.aoa_deg = data.state.angle_of_attack;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.timestamp = std::chrono::steady_clock::now();
        data.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        data.fusion_metadata.source_id = source_id;
        data.fusion_metadata.valid = true;
        data.fusion_metadata.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        data.fusion_metadata.fusion_time = data.timestamp;
        return data;
    }

    AFDMFCCCommandInterface command_interface_;
};

TEST_F(AFDMFCCCommandInterfaceTest, PublishesAndReceivesValidatedCommand) {
    AFDMFCCCommandContext context;
    context.target_altitude_ft = 12000.0;
    context.target_heading_deg = 87.0;
    context.target_vertical_speed_fpm = 500.0;
    context.target_airspeed_kts = 240.0;
    context.autopilot_engaged = true;
    context.flight_director_active = true;

    ASSERT_EQ(command_interface_.publish(
                  createCommands(), AutopilotMode::ALTITUDE_HOLD, context),
              StatusCode::OK);

    AFDMFCCCommandMessage message;
    ASSERT_EQ(command_interface_.receive(message), StatusCode::OK);
    EXPECT_EQ(message.protocol_version,
              AFDMFCCCommandInterface::PROTOCOL_VERSION);
    EXPECT_EQ(message.message_type,
              AFDMFCCCommandInterface::MESSAGE_TYPE_CONTROL);
    EXPECT_EQ(message.source_id, AFDMFCCCommandInterface::SOURCE_AFDM);
    EXPECT_EQ(message.destination_id,
              AFDMFCCCommandInterface::DESTINATION_FCC);
    EXPECT_EQ(message.sequence_number, 1U);
    EXPECT_EQ(message.active_mode,
              static_cast<uint32_t>(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_DOUBLE_EQ(message.target_altitude_ft, 12000.0);
    EXPECT_DOUBLE_EQ(message.target_heading_deg, 87.0);
    EXPECT_DOUBLE_EQ(message.target_vertical_speed_fpm, 500.0);
    EXPECT_DOUBLE_EQ(message.target_airspeed_kts, 240.0);
    EXPECT_NE(message.flags & AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED,
              0U);
    EXPECT_NE(message.flags & AFDMFCCCommandInterface::FLAG_FLIGHT_DIRECTOR_ACTIVE,
              0U);
    EXPECT_DOUBLE_EQ(message.control_commands.elevator, 0.25);

    const auto statistics = command_interface_.getStatistics();
    EXPECT_EQ(statistics.published_messages, 1U);
    EXPECT_EQ(statistics.received_messages, 1U);
    EXPECT_EQ(statistics.last_received_sequence, 1U);
}

TEST_F(AFDMFCCCommandInterfaceTest, ReceivesLatestCommandAndDiscardsOlderCommands) {
    ControlCommands commands = createCommands();
    for (int index = 0; index < 3; ++index) {
        commands.elevator = 0.1 * static_cast<double>(index + 1);
        ASSERT_EQ(command_interface_.publish(
                      commands, AutopilotMode::HEADING_HOLD),
                  StatusCode::OK);
    }

    AFDMFCCCommandMessage message;
    ASSERT_EQ(command_interface_.receiveLatest(message), StatusCode::OK);
    EXPECT_EQ(message.sequence_number, 3U);
    EXPECT_DOUBLE_EQ(message.control_commands.elevator, 0.3);

    const auto statistics = command_interface_.getStatistics();
    EXPECT_EQ(statistics.discarded_messages, 2U);
    EXPECT_EQ(statistics.queue_depth, 0U);
}

TEST_F(AFDMFCCCommandInterfaceTest, RejectsInvalidCommandData) {
    ControlCommands commands = createCommands();
    commands.elevator = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(command_interface_.publish(commands, AutopilotMode::NONE),
              StatusCode::ERROR_DATA_INVALID);

    commands = createCommands();
    commands.throttle = 1.1;
    EXPECT_EQ(command_interface_.publish(commands, AutopilotMode::NONE),
              StatusCode::ERROR_INVALID_PARAMETER);

    commands = createCommands();
    EXPECT_EQ(command_interface_.publish(
                  commands,
                  static_cast<AutopilotMode>(AutopilotMode::NUM_MODES)),
              StatusCode::ERROR_INVALID_MODE);

    const auto statistics = command_interface_.getStatistics();
    EXPECT_EQ(statistics.published_messages, 0U);
    EXPECT_EQ(statistics.rejected_messages, 3U);
    EXPECT_EQ(statistics.invalid_messages, 3U);
}

TEST_F(AFDMFCCCommandInterfaceTest, RejectsStaleCommand) {
    AFDMFCCCommandInterface::Config config;
    config.max_command_age = std::chrono::milliseconds(1);
    AFDMFCCCommandInterface stale_interface(config);
    ASSERT_EQ(stale_interface.initialize(), StatusCode::OK);

    AFDMFCCCommandContext context;
    context.timestamp = std::chrono::steady_clock::now() -
        std::chrono::milliseconds(20);
    EXPECT_EQ(stale_interface.publish(
                  createCommands(), AutopilotMode::ALTITUDE_HOLD, context),
              StatusCode::ERROR_DATA_STALE);
    EXPECT_EQ(stale_interface.getStatistics().stale_messages, 1U);
    EXPECT_EQ(stale_interface.shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, DetectsStoppedReceiveStreamIndependentlyOfMessageAge) {
    AFDMFCCCommandInterface::Config config;
    config.max_command_age = std::chrono::milliseconds(1000);
    config.max_receive_silence = std::chrono::milliseconds(20);
    AFDMFCCCommandInterface monitored_interface(config);
    ASSERT_EQ(monitored_interface.initialize(), StatusCode::OK);

    auto statistics = monitored_interface.getStatistics();
    EXPECT_FALSE(statistics.has_received_message);
    EXPECT_FALSE(statistics.receive_stream_silent);
    EXPECT_EQ(statistics.receive_silence_duration_ms, 0U);
    EXPECT_EQ(statistics.max_receive_silence_ms, 20U);

    ASSERT_EQ(monitored_interface.publish(
                  createCommands(), AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(monitored_interface.receive(message), StatusCode::OK);

    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    statistics = monitored_interface.getStatistics();
    EXPECT_TRUE(statistics.has_received_message);
    EXPECT_TRUE(statistics.receive_stream_silent);
    EXPECT_GE(statistics.receive_silence_duration_ms, 20U);

    ASSERT_EQ(monitored_interface.publish(
                  createCommands(), AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    ASSERT_EQ(monitored_interface.receive(message), StatusCode::OK);
    statistics = monitored_interface.getStatistics();
    EXPECT_FALSE(statistics.receive_stream_silent);
    EXPECT_LT(statistics.receive_silence_duration_ms, 20U);

    EXPECT_EQ(monitored_interface.shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, RejectsChecksumAndSequenceErrors) {
    const AFDMFCCCommandContext context;
    AFDMFCCCommandMessage invalid_checksum =
        AFDMFCCCommandInterface::createMessage(
            createCommands(), AutopilotMode::APPROACH, context, 1U);
    invalid_checksum.control_commands.elevator = 0.4;
    EXPECT_EQ(command_interface_.publishFrame(invalid_checksum),
              StatusCode::ERROR_CHECKSUM_MISMATCH);

    const AFDMFCCCommandMessage first_message =
        AFDMFCCCommandInterface::createMessage(
            createCommands(), AutopilotMode::APPROACH, context, 1U);
    ASSERT_EQ(command_interface_.publishFrame(first_message), StatusCode::OK);

    const AFDMFCCCommandMessage third_message =
        AFDMFCCCommandInterface::createMessage(
            createCommands(), AutopilotMode::APPROACH, context, 3U);
    ASSERT_EQ(command_interface_.publishFrame(third_message), StatusCode::OK);

    AFDMFCCCommandMessage received;
    ASSERT_EQ(command_interface_.receive(received), StatusCode::OK);
    EXPECT_EQ(received.sequence_number, 1U);
    EXPECT_EQ(command_interface_.receive(received), StatusCode::ERROR_SEQUENCE_GAP);
    EXPECT_EQ(command_interface_.getStatistics().sequence_gap_events, 1U);
}

TEST_F(AFDMFCCCommandInterfaceTest, AFDMPublishesThroughConnectedInterface) {
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.setFCCCommandInterface(interface), StatusCode::OK);
    ASSERT_TRUE(afd.isFCCCommandInterfaceConnected());
    EXPECT_TRUE(interface->isModeAuthorityClaimed());

    EXPECT_EQ(interface->publish(
                  createCommands(), AutopilotMode::GO_AROUND),
              StatusCode::ERROR_ACCESS_DENIED);

    AutopilotState state;
    state.engaged = true;
    state.target_altitude = 10000.0;
    state.target_heading = 45.0;
    state.target_vertical_speed = 300.0;
    state.target_airspeed = 220.0;

    ASSERT_EQ(afd.publishCommandToFCC(
                  createCommands(), AutopilotMode::HEADING_HOLD, state),
              StatusCode::OK);

    AFDMFCCCommandMessage message;
    ASSERT_EQ(interface->receive(message), StatusCode::OK);
    EXPECT_EQ(message.active_mode,
              static_cast<uint32_t>(AutopilotMode::HEADING_HOLD));
    EXPECT_EQ(message.active_lateral_mode,
              static_cast<uint32_t>(AutopilotMode::HEADING_HOLD));
    EXPECT_EQ(message.active_vertical_mode,
              static_cast<uint32_t>(AutopilotMode::NONE));
    EXPECT_EQ(message.armed_lateral_mode,
              static_cast<uint32_t>(AutopilotMode::NONE));
    EXPECT_EQ(message.armed_vertical_mode,
              static_cast<uint32_t>(AutopilotMode::NONE));
    EXPECT_NE(message.flags & AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID,
              0U);
    EXPECT_DOUBLE_EQ(message.target_altitude_ft, 10000.0);
    EXPECT_DOUBLE_EQ(message.target_heading_deg, 45.0);
    EXPECT_TRUE((message.flags & AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED) != 0U);
    EXPECT_DOUBLE_EQ(message.control_commands.aileron, -0.15);

    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, FCCConsumesConnectedCommand) {
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.setFCCCommandInterface(interface), StatusCode::OK);

    FlightControlComputer fcc(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);
    EXPECT_EQ(fcc.getModeAuthorityOwner(), FCCModeAuthorityOwner::AFDM);

    const ControlCommands commands = createCommands();
    EXPECT_EQ(fcc.setMode(AutopilotMode::GO_AROUND),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fcc.setAutopilotCommands(commands, AutopilotMode::GO_AROUND),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);

    AutopilotState state;
    state.engaged = true;
    state.fd_active = true;
    state.target_altitude = 10000.0;
    state.target_heading = 45.0;
    state.current_flight_phase = FlightPhase::CRUISE;
    ASSERT_EQ(afd.publishCommandToFCC(
                  commands, AutopilotMode::ALTITUDE_HOLD, state),
              StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(fcc.getControlCommands().elevator, commands.elevator);
    EXPECT_DOUBLE_EQ(fcc.getControlCommands().aileron, commands.aileron);
    EXPECT_TRUE(fcc.isAFDMCommandInterfaceConnected());

    EXPECT_EQ(fcc.setMode(AutopilotMode::NONE),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);

    EXPECT_EQ(afd.setFCCCommandInterface(nullptr), StatusCode::OK);
    fcc.setAFDMCommandInterface(nullptr);
    EXPECT_EQ(fcc.getModeAuthorityOwner(), FCCModeAuthorityOwner::FCC);
    EXPECT_EQ(fcc.setMode(AutopilotMode::NONE), StatusCode::OK);
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, FreshCommandPrecedesOnceAndModePersistsDuringDirectorSilence) {
    auto provider = createSimulationFCCHardwareConfigurationProvider();
    ASSERT_NE(provider, nullptr);

    const std::vector<std::string> source_ids = {
        "command_test_primary", "command_test_secondary"};
    std::vector<FCCHardwareConfig> channel_configs;
    ASSERT_EQ(provider->createChannels(
                  AircraftConfiguration{}, 50.0, source_ids, channel_configs),
              StatusCode::SUCCESS);

    auto architecture = std::make_shared<MultiFCCHardwareArchitecture>(
        2, FCCHardwareExecutionMode::SIMULATION);
    ASSERT_EQ(architecture->initialize(channel_configs), StatusCode::SUCCESS);

    FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);

    auto display_status_interface =
        std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(display_status_interface->initialize(DisplayStatusConfig{}), StatusCode::OK);
    fcc.setCockpitDisplayStatusInterface(display_status_interface);

    AFDMFCCCommandInterface::Config interface_config;
    interface_config.max_command_age = std::chrono::milliseconds(150);
    interface_config.max_receive_silence = std::chrono::milliseconds(100);
    auto interface = std::make_shared<AFDMFCCCommandInterface>(interface_config);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);
    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.setFCCCommandInterface(interface), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);

    std::vector<SensorData> channel_data;
    channel_data.reserve(source_ids.size());
    for (const auto& source_id : source_ids) {
        channel_data.push_back(createValidatedSensorData(source_id));
    }
    ASSERT_EQ(fcc.updateRedundantSensorData(channel_data), StatusCode::OK);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.start(), StatusCode::OK);

    const ControlCommands direct_commands = createCommands();
    AutopilotState state;
    state.engaged = true;
    state.fd_active = true;
    state.target_altitude = 10000.0;
    state.target_heading = 90.0;
    state.current_flight_phase = FlightPhase::CRUISE;
    ASSERT_EQ(afd.publishCommandToFCC(
                  direct_commands, AutopilotMode::ALTITUDE_HOLD, state),
              StatusCode::OK);

    const auto matches_direct_command = [&]() {
        const ControlCommands output = fcc.getControlCommands();
        return std::abs(output.elevator - direct_commands.elevator) < 1e-9 &&
            std::abs(output.aileron - direct_commands.aileron) < 1e-9 &&
            std::abs(output.rudder - direct_commands.rudder) < 1e-9 &&
            std::abs(output.throttle - direct_commands.throttle) < 1e-9;
    };

    bool direct_command_observed = false;
    const auto receive_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < receive_deadline) {
        for (size_t index = 0; index < channel_data.size(); ++index) {
            channel_data[index] = createValidatedSensorData(source_ids[index]);
        }
        fcc.updateRedundantSensorData(channel_data);
        if (matches_direct_command()) {
            direct_command_observed = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(direct_command_observed);

    bool redundant_output_resumed = false;
    const auto resume_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(500);
    while (direct_command_observed &&
           std::chrono::steady_clock::now() < resume_deadline) {
        for (size_t index = 0; index < channel_data.size(); ++index) {
            channel_data[index] = createValidatedSensorData(source_ids[index]);
        }
        fcc.updateRedundantSensorData(channel_data);
        if (!matches_direct_command()) {
            redundant_output_resumed = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(redundant_output_resumed);

    const ControlCommands first_computed_output = fcc.getControlCommands();
    bool control_output_updated_during_silence = false;
    const auto silence_start = std::chrono::steady_clock::now();
    int sensor_sample_index = 0;
    while (std::chrono::steady_clock::now() - silence_start <
           std::chrono::milliseconds(300)) {
        const double altitude = sensor_sample_index > 1
            ? 10000.0 + 0.5 * static_cast<double>(sensor_sample_index - 1)
            : 10000.0;
        for (size_t index = 0; index < channel_data.size(); ++index) {
            SensorData sample = createValidatedSensorData(source_ids[index]);
            sample.state.altitude = altitude;
            sample.altitude_ft = altitude;
            channel_data[index] = sample;
        }
        EXPECT_EQ(fcc.updateRedundantSensorData(channel_data), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));

        const ControlCommands current_output = fcc.getControlCommands();
        if (std::abs(current_output.elevator - first_computed_output.elevator) > 1e-6 ||
            std::abs(current_output.pitch - first_computed_output.pitch) > 1e-6) {
            control_output_updated_during_silence = true;
        }
        ++sensor_sample_index;
    }

    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(control_output_updated_during_silence);
    EXPECT_NEAR(fcc.getAltitudeTrackingError(), 5.0, 1.0);
    EXPECT_GT(fcc.getPilotInputIntegrationMetrics()
                  ["afdm_command_interface_queue_timeouts"], 0.0);
    const auto afdm_metrics = fcc.getPilotInputIntegrationMetrics();
    EXPECT_DOUBLE_EQ(
        afdm_metrics.at("afdm_command_interface_stream_silent"), 1.0);
    EXPECT_GE(
        afdm_metrics.at("afdm_command_interface_stream_silence_duration_ms"),
        100.0);
    EXPECT_DOUBLE_EQ(
        afdm_metrics.at("afdm_command_interface_stream_silence_events"), 1.0);

    const DisplayStatusData display_status = fcc.getCurrentDisplayStatus();
    EXPECT_DOUBLE_EQ(display_status.target_altitude, state.target_altitude);
    EXPECT_DOUBLE_EQ(display_status.target_heading, state.target_heading);

    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    architecture->stopAll();
    EXPECT_EQ(interface->shutdown(), StatusCode::OK);
    EXPECT_EQ(display_status_interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, RejectsUnownedCommandsAndDuplicateModeOwner) {
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);

    const ControlCommands commands = createCommands();
    ASSERT_EQ(interface->publish(commands, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    EXPECT_EQ(fcc.processAFDMCommandInterface(),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);

    AutopilotFlightDirector first_owner(AircraftConfiguration{});
    AutopilotFlightDirector second_owner(AircraftConfiguration{});
    ASSERT_EQ(first_owner.setFCCCommandInterface(interface), StatusCode::OK);
    EXPECT_EQ(second_owner.setFCCCommandInterface(interface),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_TRUE(first_owner.isFCCCommandInterfaceConnected());
    EXPECT_FALSE(second_owner.isFCCCommandInterfaceConnected());
    EXPECT_EQ(interface->publish(commands, AutopilotMode::HEADING_HOLD),
              StatusCode::ERROR_ACCESS_DENIED);

    fcc.setAFDMCommandInterface(nullptr);
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, AFDValidatesModeStatusBeforePublication) {
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector afd(AircraftConfiguration{});
    afd.setFCCCommandInterface(interface);

    const ModeStatusIntegrityValidator* validator =
        afd.getModeStatusIntegrityValidator();
    ASSERT_NE(validator, nullptr);
    ASSERT_TRUE(validator->isInitialized());

    AutopilotState state;
    state.engaged = true;
    state.fd_active = true;
    state.current_flight_phase = FlightPhase::CRUISE;

    ASSERT_EQ(afd.publishCommandToFCC(
                  createCommands(), AutopilotMode::ALTITUDE_HOLD, state),
              StatusCode::OK);

    const auto& statistics = validator->getStatistics();
    EXPECT_EQ(statistics.messages_transmitted.load(), 1U);
    EXPECT_EQ(statistics.messages_received.load(), 1U);
    EXPECT_EQ(statistics.messages_validated.load(), 1U);

    const ModeStatusMessage status = afd.getLastModeStatusMessage();
    EXPECT_TRUE(status.integrity_valid);
    EXPECT_EQ(status.active_vertical_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(afd.getLastModeStatusIntegrityStatus(), StatusCode::OK);
    EXPECT_TRUE(afd.isModeStatusIntegrityHealthy());

    AFDMFCCCommandMessage message;
    ASSERT_EQ(interface->receive(message), StatusCode::OK);
    EXPECT_NE(message.flags & AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID, 0U);

    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

} // namespace test
} // namespace ap
