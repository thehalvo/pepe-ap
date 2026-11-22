#include "afdm_fcc_command_interface.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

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
