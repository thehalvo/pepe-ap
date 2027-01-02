#include "afdm_fcc_command_interface.h"
#include "afdm_wire.h"
#include "autopilot_flight_director.h"
#include "cockpit_display_status_interface.h"
#include "data_fusion.h"
#include "fcc_hardware_configuration_provider.h"
#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "flight_envelope_protection.h"
#include "mode_specific_control_laws.h"
#include "mode_command_structure.h"
#include "mode_transition_handler.h"
#include "multi_fcc_hardware_architecture.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <sys/socket.h>
#include <unistd.h>
#include <thread>
#include <vector>

namespace ap {
namespace test {

std::array<uint8_t, AFDMFCCCommandInterface::TRANSPORT_FRAME_SIZE>
makeModeStatusTransportFrame(
    uint64_t authority, const AFDMFCCCommandMessage& message) {
    constexpr uint32_t wire_magic = 0x31434641U;
    constexpr uint32_t wire_version = 3U;
    constexpr uint32_t wire_command = 3U;
    std::array<uint8_t, AFDMFCCCommandInterface::TRANSPORT_FRAME_SIZE> bytes{};
    afdm_wire::WireWriter writer(bytes);
    writer.uint32(wire_magic);
    writer.uint32(wire_version);
    writer.uint32(wire_command);
    writer.uint64(authority);
    writer.uint64(0U);
    writer.uint64(0U);
    writer.real(0.0);
    writer.uint32(message.protocol_version);
    writer.uint32(message.message_type);
    writer.uint32(message.source_id);
    writer.uint32(message.destination_id);
    writer.uint64(message.sequence_number);
    writer.uint64(message.timestamp_us);
    writer.uint32(message.active_mode);
    writer.uint32(message.active_vertical_mode);
    writer.uint32(message.active_lateral_mode);
    writer.uint32(message.armed_vertical_mode);
    writer.uint32(message.armed_lateral_mode);
    writer.uint32(message.current_flight_phase);
    writer.byte(message.autothrottle_engaged ? 1U : 0U);
    writer.byte(message.mode_transition_in_progress ? 1U : 0U);
    writer.uint32(message.flags);
    writer.real(message.target_altitude_ft);
    writer.real(message.target_heading_deg);
    writer.real(message.target_vertical_speed_fpm);
    writer.real(message.target_airspeed_kts);
    writer.real(message.guidance_commands.pitch);
    writer.real(message.guidance_commands.roll);
    writer.real(message.guidance_commands.yaw);
    writer.real(message.guidance_commands.pitch_rate_command);
    writer.real(message.guidance_commands.roll_rate_command);
    writer.real(message.guidance_commands.yaw_rate_command);
    writer.real(message.guidance_commands.speed_change_command);
    writer.real(message.guidance_commands.pitch_angle_command);
    writer.real(message.guidance_commands.bank_angle_command);
    writer.byte(message.guidance_commands.valid ? 1U : 0U);
    writer.uint32(message.approach_plan.revision);
    writer.uint32(message.approach_plan.active_waypoint_index);
    writer.uint64(message.approach_plan.generation);
    writer.uint32(message.checksum);
    writer.uint32(afdm_wire::calculateWireCrc(bytes.data(), bytes.size() - sizeof(uint32_t)));
    return bytes;
}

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

    static AFDMGuidanceCommands createGuidanceCommands() {
        AFDMGuidanceCommands commands;
        commands.pitch = 2.5;
        commands.roll = -1.5;
        commands.yaw = 0.5;
        commands.pitch_rate_command = 1.0;
        commands.roll_rate_command = -2.0;
        commands.yaw_rate_command = 0.5;
        commands.speed_change_command = 0.25;
        commands.pitch_angle_command = 2.5;
        commands.bank_angle_command = -5.0;
        commands.valid = true;
        return commands;
    }

    static SensorData createValidatedSensorData(const std::string& source_id) {
        SensorData data;
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        data.state.sensor_validity_flags = 0x3FU;
        data.state.attitude.pitch = 2.0;
        data.state.attitude.roll = 1.0;
        data.state.attitude.yaw = 90.0;
        data.state.heading = 90.0;
        data.state.track = 90.0;
        data.state.track_valid = true;
        data.state.angle_of_attack = 3.0;
        data.state.sensor_status.aoa_primary_valid = true;
        data.state.sensor_status.any_aoa_valid = true;
        data.state.sensor_status.airspeed_primary_valid = true;
        data.state.sensor_status.any_airspeed_valid = true;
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
        data.state.timestamp = data.timestamp;
        data.signalQuality = 1.0;
        data.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        data.fusion_metadata.source_id = source_id;
        data.fusion_metadata.contributing_sources = {source_id};
        data.fusion_metadata.valid = true;
        data.fusion_metadata.quality_factor = 1.0;
        data.fusion_metadata.confidence = 1.0;
        data.fusion_metadata.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        data.fusion_metadata.fusion_time = data.timestamp;
        return data;
    }

    static void publishCurrentFCCState(
        FlightControlComputer& fcc,
        DataFusionManager& fusion,
        const std::string& source_prefix) {
        const TimePoint sample_time = std::chrono::steady_clock::now();
        std::vector<SensorData> channels;
        channels.reserve(2U);
        for (std::size_t index = 0U; index < 2U; ++index) {
            SensorData sample = createValidatedSensorData(
                source_prefix + (index == 0U ? "_primary" : "_secondary"));
            sample.state.airspeed = 250.0 + static_cast<double>(index);
            sample.airspeed_knots = sample.state.airspeed;
            sample.state.altitude = 10000.0 + static_cast<double>(index) * 5.0;
            sample.altitude_ft = sample.state.altitude;
            sample.state.attitude.pitch = 2.0 + static_cast<double>(index) * 0.4;
            sample.attitude = sample.state.attitude;
            // Roll is held constant through the communication loss and recovery.
            sample.state.roll_rate = 0.0;
            sample.state.vertical_speed = -420.0;
            sample.state.ground_speed = 150.0;
            sample.state.mach_number = 0.24;
            sample.state.gear_down = true;
            sample.state.flight_phase = FlightPhase::CRUISE;
            sample.state.sensor_status.aoa_primary_sensor_id = "left_vane";
            sample.state.sensor_status.aoa_secondary_sensor_id = "right_vane";
            sample.state.sensor_status.aoa_primary_reading_available = true;
            sample.state.sensor_status.aoa_secondary_reading_available = true;
            sample.state.sensor_status.aoa_primary_deg = 2.9;
            sample.state.sensor_status.aoa_secondary_deg = 3.1;
            sample.timestamp = sample_time;
            sample.state.timestamp = sample_time;
            sample.fusion_metadata.contributing_sources = {
                sample.fusion_metadata.source_id};
            sample.fusion_metadata.quality_factor = 1.0;
            sample.fusion_metadata.confidence = 1.0;
            sample.fusion_metadata.fusion_time = sample_time;
            channels.push_back(std::move(sample));
        }

        ASSERT_EQ(fusion.updateWithIndependentSources({
                      {channels[0].fusion_metadata.source_id, channels[0], true, ""},
                      {channels[1].fusion_metadata.source_id, channels[1], true, ""}}),
                  StatusCode::OK);
        const auto publication = fusion.getLatestPublishedState();
        ASSERT_TRUE(publication);
        ASSERT_EQ(fcc.updatePublishedAircraftState(*publication, channels), StatusCode::OK);
        ASSERT_TRUE(fcc.getPublishedAircraftState());
    }

    AFDMFCCCommandInterface command_interface_;
};

TEST_F(AFDMFCCCommandInterfaceTest, PublishesAndReceivesValidatedCommand) {
    RecordProperty("requirements", "FR-FCC-05 FR-FCC-06 FR-FCC-07 IR-AFDM-02");
    AFDMFCCCommandContext context;
    context.target_altitude_ft = 12000.0;
    context.target_heading_deg = 87.0;
    context.target_vertical_speed_fpm = 500.0;
    context.target_airspeed_kts = 240.0;
    context.autopilot_engaged = true;
    context.flight_director_active = true;

    ASSERT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::ALTITUDE_HOLD, context),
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
    EXPECT_DOUBLE_EQ(message.guidance_commands.pitch, 2.5);
    EXPECT_DOUBLE_EQ(message.guidance_commands.roll_rate_command, -2.0);

    const auto statistics = command_interface_.getStatistics();
    EXPECT_EQ(statistics.published_messages, 1U);
    EXPECT_EQ(statistics.received_messages, 1U);
    EXPECT_EQ(statistics.last_received_sequence, 1U);
}

TEST_F(AFDMFCCCommandInterfaceTest, ContextFlagsCannotAssertModeOrEngagementValidity) {
    RecordProperty("requirements", "SR-AFDM-05");
    AFDMFCCCommandContext context;
    context.flags = AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID |
        AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED |
        AFDMFCCCommandInterface::FLAG_FLIGHT_DIRECTOR_ACTIVE;

    const auto message = AFDMFCCCommandInterface::createMessage(
        createGuidanceCommands(), AutopilotMode::HEADING_HOLD, context, 1U);
    const uint32_t protected_flags =
        AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID |
        AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED |
        AFDMFCCCommandInterface::FLAG_FLIGHT_DIRECTOR_ACTIVE;
    EXPECT_EQ(message.flags & protected_flags, 0U);

    ASSERT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD, context),
              StatusCode::OK);
    AFDMFCCCommandMessage received;
    ASSERT_EQ(command_interface_.receive(received), StatusCode::OK);
    EXPECT_EQ(received.flags & protected_flags, 0U);

    context.flags = 1U << 31U;
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD, context),
              StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(AFDMFCCCommandInterfaceTest, ValidModeStatusRequiresMatchingEngagement) {
    RecordProperty("requirements", "SR-AFDM-05");
    AFDMFCCCommandContext context;
    context.mode_status_valid = true;
    context.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD, context),
              StatusCode::ERROR_INVALID_MODE);

    context.active_lateral_mode = AutopilotMode::NONE;
    context.autopilot_engaged = true;
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::NONE, context),
              StatusCode::ERROR_INVALID_MODE);

    context.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD, context),
              StatusCode::OK);
    AFDMFCCCommandMessage received;
    ASSERT_EQ(command_interface_.receive(received), StatusCode::OK);
    EXPECT_NE(received.flags & AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID, 0U);
    EXPECT_NE(received.flags & AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED, 0U);
}

TEST_F(AFDMFCCCommandInterfaceTest, FCCPreservesGuidanceWhenTransportModeStatusIsMissing) {
    RecordProperty("requirements", "SR-AFDM-05 FR-FCC-05 IR-FCC-03 FR-AFDM-05 VR-AFDM-02");
    AFDMFCCCommandInterface::Config config;
    config.max_command_age = std::chrono::milliseconds(1000);
    config.max_receive_silence = std::chrono::milliseconds(1000);
    std::shared_ptr<AFDMFCCCommandInterface> publisher;
    std::shared_ptr<AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(
                  publisher, receiver, config), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);

    FlightControlComputer fcc(AircraftConfiguration{});
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(receiver);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);
    ASSERT_EQ(director.processInputs(createValidatedSensorData("valid_transport_mode").state, {}),
              StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ControlCommands accepted_commands = createCommands();
    accepted_commands.pitch = 3.25;
    const AutopilotState accepted_state = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC(
                  accepted_commands, accepted_state.current_mode, accepted_state),
              StatusCode::OK);
    EXPECT_FALSE(publisher->getLatestAppliedModeStatus().has_value());
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    ASSERT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 3.25);
    const auto applied = publisher->getLatestAppliedModeStatus();
    ASSERT_TRUE(applied.has_value());
    EXPECT_EQ(applied->authority_generation,
              publisher->getStatistics().authority_generation);
    EXPECT_EQ(applied->command_sequence, 1U);
    EXPECT_EQ(applied->active_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(applied->active_vertical_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(applied->autopilot_engaged);

    int descriptor = -1;
    ASSERT_EQ(publisher->duplicateTransportDescriptor(false, descriptor), StatusCode::OK);
    const auto before_invalid_status = receiver->getStatistics();
    ASSERT_EQ(before_invalid_status.received_messages, 1U);
    const AFDMFCCCommandContext invalid_context;
    AFDMGuidanceCommands invalid_commands = createGuidanceCommands();
    invalid_commands.pitch = -7.5;
    const AFDMFCCCommandMessage invalid_status = AFDMFCCCommandInterface::createMessage(
        invalid_commands, AutopilotMode::HEADING_HOLD, invalid_context, 2U);
    ASSERT_EQ(invalid_status.flags & AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID, 0U);
    const auto frame = makeModeStatusTransportFrame(
        publisher->getStatistics().authority_generation, invalid_status);
    ASSERT_EQ(send(descriptor, frame.data(), frame.size(), MSG_DONTWAIT),
              static_cast<ssize_t>(frame.size()));

    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 3.25);
    EXPECT_FALSE(fcc.getAFDMCommunicationLossStatus().latched);
    const auto after_invalid_status = receiver->getStatistics();
    EXPECT_EQ(after_invalid_status.received_messages, 1U);
    EXPECT_EQ(after_invalid_status.last_received_sequence, 1U);
    EXPECT_EQ(after_invalid_status.queue_depth, 0U);
    EXPECT_GE(after_invalid_status.rejected_messages, 1U);
    EXPECT_FALSE(after_invalid_status.receive_stream_silent);

    // Even a valid status frame cannot transfer authority while still provisional.
    AFDMFCCCommandContext provisional;
    provisional.mode_status_valid = true;
    provisional.autopilot_engaged = true;
    provisional.flight_director_active = true;
    provisional.mode_transition_in_progress = true;
    provisional.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    provisional.target_heading_deg = 45.0;
    const auto pending = AFDMFCCCommandInterface::createMessage(
        invalid_commands, AutopilotMode::HEADING_HOLD, provisional, 2U);
    const auto pending_frame = makeModeStatusTransportFrame(
        publisher->getStatistics().authority_generation, pending);
    ASSERT_EQ(send(descriptor, pending_frame.data(), pending_frame.size(), MSG_DONTWAIT),
              static_cast<ssize_t>(pending_frame.size()));
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(receiver->getStatistics().last_received_sequence, 2U);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 3.25);
    const auto after_provisional = publisher->getLatestAppliedModeStatus();
    ASSERT_TRUE(after_provisional.has_value());
    EXPECT_EQ(after_provisional->command_sequence, applied->command_sequence);
    EXPECT_EQ(after_provisional->active_mode, AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(fcc.triggerManualSafeState());
    EXPECT_FALSE(publisher->getLatestAppliedModeStatus().has_value());

    close(descriptor);
    fcc.setAFDMCommandInterface(nullptr);
    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    EXPECT_EQ(publisher->shutdown(), StatusCode::OK);
    EXPECT_EQ(receiver->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, RetainsAppliedChangesAcrossStatusRefreshesAndCockpitReads) {
    RecordProperty("requirements", "PR AFDM 03 SR AFDM 04 VR AFDM 03");
    using Interface = AFDMFCCCommandInterface;
    std::shared_ptr<Interface> publisher, receiver;
    ASSERT_EQ(Interface::createConnectedEndpoints(publisher, receiver), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    FlightControlComputer fcc(AircraftConfiguration{});
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(receiver);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);

    const auto mode = AutopilotMode::APPROACH;
    auto& manager = director.getAnnunciationManager();
    std::vector<ModeAnnunciation> received;
    const auto callback = manager.registerDisplayUpdateCallback(
        [&received](const ModeAnnunciation& event, const ModeAnnunciationConfig&) {
            received.push_back(event);
            return StatusCode::OK;
        });
    ASSERT_GT(callback, 0);
    std::vector<TimePoint> changed_at;
    for (const bool armed : {true, false, true}) {
        ASSERT_EQ(armed ? director.armMode(mode) : director.disarmMode(mode), StatusCode::OK);
        ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE), StatusCode::OK);
        ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
        const auto applied = publisher->getLatestAppliedModeStatus();
        ASSERT_TRUE(applied.has_value());
        changed_at.emplace_back(std::chrono::microseconds(applied->timestamp_us));
        ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE), StatusCode::OK);
        ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    }
    EXPECT_EQ(director.getCockpitState().armed_vertical_mode, mode);
    EXPECT_EQ(director.getCockpitState().armed_lateral_mode, mode);
    ASSERT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    ASSERT_EQ(received.size(), 3U);
    for (std::size_t i = 0; i < received.size(); ++i) {
        EXPECT_EQ(received[i].mode, mode);
        EXPECT_EQ(received[i].armed, i != 1U);
        EXPECT_EQ(received[i].annunciation_request_time, changed_at[i]);
        ASSERT_NE(received[i].delivery, nullptr);
        EXPECT_EQ(received[i].delivery->transitionTime(), changed_at[i]);
        EXPECT_TRUE(received[i].delivery->confirm(std::chrono::steady_clock::now()));
    }
    ASSERT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(received.size(), 3U);
    EXPECT_TRUE(manager.getModeAnnunciation(mode).timing_compliant);
    EXPECT_TRUE(manager.unregisterDisplayUpdateCallback(callback));
    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    fcc.setAFDMCommandInterface(nullptr);
}

TEST_F(AFDMFCCCommandInterfaceTest, CorruptedOrRepeatedFeedbackCannotRestoreAnIndication) {
    RecordProperty("requirements", "IR-FCC-03 IR-AFDM-03 PR-AFDM-03 SR-AFDM-05");
    using Interface = AFDMFCCCommandInterface;
    std::shared_ptr<Interface> publisher, receiver;
    ASSERT_EQ(Interface::createConnectedEndpoints(publisher, receiver), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    FlightControlComputer fcc(AircraftConfiguration{});
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(receiver);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);
    ASSERT_EQ(director.armMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);

    struct Descriptor {
        int fd{-1};
        ~Descriptor() { if (fd >= 0) close(fd); }
    } input, output;
    ASSERT_EQ(publisher->duplicateTransportDescriptor(false, input.fd), StatusCode::OK);
    ASSERT_EQ(receiver->duplicateTransportDescriptor(false, output.fd), StatusCode::OK);
    std::array<uint8_t, Interface::TRANSPORT_FRAME_SIZE> frame{};
    ASSERT_EQ(recv(input.fd, frame.data(), frame.size(), MSG_PEEK | MSG_DONTWAIT),
              static_cast<ssize_t>(frame.size()));
    ASSERT_EQ(director.getCockpitState().armed_vertical_mode, AutopilotMode::APPROACH);
    const auto send_feedback = [&] {
        return send(output.fd, frame.data(), frame.size(), MSG_DONTWAIT);
    };
    frame.back() ^= 1U;
    ASSERT_EQ(send_feedback(), static_cast<ssize_t>(frame.size()));
    EXPECT_FALSE(director.getCockpitState().mode_status_valid);
    EXPECT_EQ(publisher->getStatistics().checksum_failures, 1U);
    frame.back() ^= 1U;
    ASSERT_EQ(send_feedback(), static_cast<ssize_t>(frame.size()));
    EXPECT_FALSE(director.getCockpitState().mode_status_valid);
    EXPECT_TRUE(director.getModeAnnunciations().empty());

    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(director.getCockpitState().armed_lateral_mode, AutopilotMode::APPROACH);
    std::this_thread::sleep_for(std::chrono::milliseconds(405));
    EXPECT_FALSE(director.getCockpitState().mode_status_valid);
    EXPECT_TRUE(director.getModeAnnunciations().empty());
    EXPECT_TRUE(director.isModeArmed(AutopilotMode::APPROACH));
    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    fcc.setAFDMCommandInterface(nullptr);
}

TEST_F(AFDMFCCCommandInterfaceTest, ExplicitZeroTargetsRemainValidAndAbsentTargetsStayAbsent) {
    AFDMFCCCommandContext zero_context;
    zero_context.target_altitude_ft = 0.0;
    zero_context.target_heading_deg = 0.0;
    zero_context.target_vertical_speed_fpm = 0.0;
    zero_context.target_airspeed_kts = 0.0;

    const auto zero_message = AFDMFCCCommandInterface::createMessage(
        createGuidanceCommands(), AutopilotMode::HEADING_HOLD, zero_context, 1U);
    EXPECT_DOUBLE_EQ(zero_message.target_altitude_ft, 0.0);
    EXPECT_DOUBLE_EQ(zero_message.target_heading_deg, 0.0);
    EXPECT_DOUBLE_EQ(zero_message.target_vertical_speed_fpm, 0.0);
    EXPECT_NE(zero_message.flags & AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID, 0U);
    EXPECT_NE(zero_message.flags & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID, 0U);
    EXPECT_NE(zero_message.flags &
                  AFDMFCCCommandInterface::FLAG_TARGET_VERTICAL_SPEED_VALID,
              0U);
    EXPECT_EQ(zero_message.flags & AFDMFCCCommandInterface::FLAG_TARGET_AIRSPEED_VALID, 0U);

    const AFDMFCCCommandContext absent_context;
    const auto absent_message = AFDMFCCCommandInterface::createMessage(
        createGuidanceCommands(), AutopilotMode::HEADING_HOLD, absent_context, 2U);
    EXPECT_EQ(absent_message.flags &
                  (AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID |
                   AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID |
                   AFDMFCCCommandInterface::FLAG_TARGET_VERTICAL_SPEED_VALID),
              0U);

    AFDMFCCCommandContext previous_context;
    previous_context.target_altitude_ft = 12000.0;
    previous_context.target_heading_deg = 45.0;
    previous_context.target_vertical_speed_fpm = 700.0;
    ASSERT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD, previous_context),
              StatusCode::OK);
    ASSERT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD, zero_context),
              StatusCode::OK);
    AFDMFCCCommandMessage received;
    ASSERT_EQ(command_interface_.receiveLatest(received), StatusCode::OK);
    EXPECT_EQ(command_interface_.getStatistics().discarded_messages, 1U);
    EXPECT_DOUBLE_EQ(received.target_heading_deg, 0.0);
    EXPECT_NE(received.flags & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID, 0U);
    EXPECT_NE(received.flags & AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID, 0U);
    EXPECT_NE(received.flags &
                  AFDMFCCCommandInterface::FLAG_TARGET_VERTICAL_SPEED_VALID,
              0U);
    EXPECT_EQ(received.flags & AFDMFCCCommandInterface::FLAG_TARGET_AIRSPEED_VALID, 0U);

    AFDMFCCCommandContext unavailable_flag_context;
    unavailable_flag_context.flags |=
        AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID;
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD,
                  unavailable_flag_context),
              StatusCode::ERROR_DATA_INVALID);

    AFDMFCCCommandContext invalid_context;
    invalid_context.target_altitude_ft = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD, invalid_context),
              StatusCode::ERROR_DATA_INVALID);
    EXPECT_EQ(command_interface_.getStatistics().rejected_messages, 2U);
}

TEST_F(AFDMFCCCommandInterfaceTest, MeasuredInactiveSelectionsPublishZeroReferences) {
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    const auto idle_state = director.getCurrentState();
    EXPECT_FALSE(idle_state.heading_target_available);
    EXPECT_FALSE(idle_state.altitude_target_available);
    EXPECT_FALSE(idle_state.vertical_speed_target_available);
    auto aircraft = createValidatedSensorData("measured_targets").state;
    aircraft.flight_phase = FlightPhase::CRUISE;
    ASSERT_EQ(director.processInputs(aircraft, ControlCommands{}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::HEADING_HOLD, 45.0), StatusCode::OK);
    const auto heading_only_state = director.getCurrentState();
    EXPECT_TRUE(heading_only_state.heading_target_available);
    EXPECT_FALSE(heading_only_state.altitude_target_available);
    EXPECT_FALSE(heading_only_state.vertical_speed_target_available);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12000.0), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::VERTICAL_SPEED, 700.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(interface), StatusCode::OK);

    auto state = director.getCurrentState();
    ASSERT_TRUE(state.heading_target_available);
    ASSERT_TRUE(state.altitude_target_available);
    ASSERT_TRUE(state.vertical_speed_target_available);
    ASSERT_EQ(director.publishCommandToFCC({}, state.current_mode, state), StatusCode::OK);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(interface->receive(message), StatusCode::OK);
    EXPECT_DOUBLE_EQ(message.target_heading_deg, 45.0);
    EXPECT_DOUBLE_EQ(message.target_altitude_ft, 12000.0);
    EXPECT_DOUBLE_EQ(message.target_vertical_speed_fpm, 700.0);

    ASSERT_EQ(director.setModeTarget(AutopilotMode::HEADING_HOLD, 0.0), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 0.0), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::VERTICAL_SPEED, 0.0), StatusCode::OK);
    state = director.getCurrentState();
    ASSERT_TRUE(state.heading_target_available);
    ASSERT_TRUE(state.altitude_target_available);
    ASSERT_TRUE(state.vertical_speed_target_available);
    ASSERT_EQ(director.publishCommandToFCC({}, state.current_mode, state), StatusCode::OK);
    ASSERT_EQ(interface->receive(message), StatusCode::OK);
    EXPECT_DOUBLE_EQ(message.target_heading_deg, 0.0);
    EXPECT_DOUBLE_EQ(message.target_altitude_ft, 0.0);
    EXPECT_DOUBLE_EQ(message.target_vertical_speed_fpm, 0.0);
    EXPECT_NE(message.flags & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID, 0U);
    EXPECT_NE(message.flags & AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID, 0U);
    EXPECT_NE(message.flags &
                  AFDMFCCCommandInterface::FLAG_TARGET_VERTICAL_SPEED_VALID,
              0U);

    state.altitude_target_available = false;
    state.vertical_speed_target_available = false;
    ASSERT_EQ(director.publishCommandToFCC({}, state.current_mode, state), StatusCode::OK);
    ASSERT_EQ(interface->receive(message), StatusCode::OK);
    EXPECT_EQ(message.flags & AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID, 0U);
    EXPECT_EQ(message.flags &
                  AFDMFCCCommandInterface::FLAG_TARGET_VERTICAL_SPEED_VALID,
              0U);
    EXPECT_NE(message.flags & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID, 0U);

    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, ReceivesLatestCommandAndDiscardsOlderCommands) {
    AFDMGuidanceCommands commands = createGuidanceCommands();
    for (int index = 0; index < 3; ++index) {
        commands.pitch = 0.1 * static_cast<double>(index + 1);
        ASSERT_EQ(command_interface_.publish(
                      commands, AutopilotMode::HEADING_HOLD),
                  StatusCode::OK);
    }

    AFDMFCCCommandMessage message;
    ASSERT_EQ(command_interface_.receiveLatest(message), StatusCode::OK);
    EXPECT_EQ(message.sequence_number, 3U);
    EXPECT_DOUBLE_EQ(message.guidance_commands.pitch, 0.3);

    const auto statistics = command_interface_.getStatistics();
    EXPECT_EQ(statistics.discarded_messages, 2U);
    EXPECT_EQ(statistics.queue_depth, 0U);
}

TEST_F(AFDMFCCCommandInterfaceTest, RejectsInvalidCommandData) {
    AFDMGuidanceCommands commands = createGuidanceCommands();
    commands.pitch = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(command_interface_.publish(commands, AutopilotMode::NONE),
              StatusCode::ERROR_DATA_INVALID);

    commands = createGuidanceCommands();
    commands.pitch = std::numeric_limits<double>::infinity();
    EXPECT_EQ(command_interface_.publish(commands, AutopilotMode::NONE),
              StatusCode::ERROR_DATA_INVALID);

    commands = createGuidanceCommands();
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
                  createGuidanceCommands(), AutopilotMode::ALTITUDE_HOLD, context),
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
                  createGuidanceCommands(), AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(monitored_interface.receive(message), StatusCode::OK);

    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    statistics = monitored_interface.getStatistics();
    EXPECT_TRUE(statistics.has_received_message);
    EXPECT_TRUE(statistics.receive_stream_silent);
    EXPECT_GE(statistics.receive_silence_duration_ms, 20U);

    ASSERT_EQ(monitored_interface.publish(
                  createGuidanceCommands(), AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    ASSERT_EQ(monitored_interface.receive(message), StatusCode::OK);
    statistics = monitored_interface.getStatistics();
    EXPECT_FALSE(statistics.receive_stream_silent);
    EXPECT_LT(statistics.receive_silence_duration_ms, 20U);

    EXPECT_EQ(monitored_interface.shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, ProtectionRequiresTheCorrectActiveSocketPair) {
    RecordProperty("requirements", "IR-FCC-03 IR-AFDM-02 FR-FCC-05");
    using Interface = AFDMFCCCommandInterface;
    std::shared_ptr<Interface> publisher, receiver, other_publisher, other_receiver;
    ASSERT_EQ(Interface::createConnectedEndpoints(publisher, receiver), StatusCode::OK);
    ASSERT_EQ(Interface::createConnectedEndpoints(other_publisher, other_receiver), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    EXPECT_FALSE(Interface::endpointsMatch(publisher, receiver));
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    ASSERT_EQ(other_receiver->initialize(), StatusCode::OK);
    EXPECT_TRUE(Interface::endpointsMatch(publisher, receiver));
    EXPECT_FALSE(Interface::endpointsMatch(receiver, publisher));
    EXPECT_FALSE(Interface::endpointsMatch(publisher, other_receiver));
    EXPECT_FALSE(Interface::endpointsMatch(publisher, publisher));
    ASSERT_EQ(receiver->closeTransportDescriptor(), StatusCode::OK);
    EXPECT_FALSE(Interface::endpointsMatch(publisher, receiver));
}

TEST_F(AFDMFCCCommandInterfaceTest, TransportRejectsMalformedAndStaleFramesAndExpiresSilence) {
    RecordProperty("requirements", "IR-FCC-03 IR-AFDM-02 FR-FCC-05");
    AFDMFCCCommandInterface::Config config;
    config.max_command_age = std::chrono::milliseconds(10);
    config.max_receive_silence = std::chrono::milliseconds(30);
    std::shared_ptr<AFDMFCCCommandInterface> publisher;
    std::shared_ptr<AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(
                  publisher, receiver, config), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);

    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);

    ASSERT_TRUE(receiver->isModeAuthorityClaimed());
    std::this_thread::sleep_for(config.max_receive_silence + std::chrono::milliseconds(5));
    EXPECT_FALSE(receiver->isModeAuthorityClaimed());
    EXPECT_TRUE(receiver->getStatistics().receive_stream_silent);

    int descriptor = -1;
    ASSERT_EQ(publisher->duplicateTransportDescriptor(true, descriptor), StatusCode::OK);
    std::array<uint8_t, AFDMFCCCommandInterface::TRANSPORT_FRAME_SIZE>
        malformed_frame{};
    malformed_frame[0] = 0x41U;
    malformed_frame[1] = 0x46U;
    malformed_frame[2] = 0x43U;
    malformed_frame[3] = 0x31U;
    malformed_frame[4] = 1U;
    ASSERT_EQ(::send(descriptor, malformed_frame.data(), malformed_frame.size(), MSG_DONTWAIT),
              static_cast<ssize_t>(sizeof(malformed_frame)));
    AFDMFCCCommandMessage message;
    EXPECT_EQ(receiver->receiveLatest(message), StatusCode::ERROR_TIMEOUT);
    auto statistics = receiver->getStatistics();
    EXPECT_EQ(statistics.malformed_transport_frames, 1U);
    EXPECT_EQ(statistics.checksum_failures, 1U);

    auto measured_state = createValidatedSensorData("transport_stale").state;
    ASSERT_EQ(director.processInputs(measured_state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    AutopilotState state = director.getCurrentState();
    measured_state = createValidatedSensorData("transport_current").state;
    ASSERT_EQ(director.processInputs(measured_state, {}), StatusCode::OK);
    state = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC(
                  createCommands(), AutopilotMode::ALTITUDE_HOLD, state), StatusCode::OK);
    std::this_thread::sleep_for(config.max_command_age + std::chrono::milliseconds(5));
    EXPECT_EQ(receiver->receiveLatest(message), StatusCode::ERROR_TIMEOUT);
    statistics = receiver->getStatistics();
    EXPECT_EQ(statistics.stale_messages, 1U);

    ASSERT_EQ(director.publishCommandToFCC(
                  createCommands(), AutopilotMode::ALTITUDE_HOLD, state), StatusCode::OK);
    ASSERT_EQ(receiver->receiveLatest(message), StatusCode::OK);
    EXPECT_EQ(message.active_mode, static_cast<uint32_t>(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_TRUE(receiver->isModeAuthorityClaimed());
    std::this_thread::sleep_for(config.max_receive_silence + std::chrono::milliseconds(5));
    EXPECT_FALSE(receiver->isModeAuthorityClaimed());
    EXPECT_TRUE(receiver->getStatistics().receive_stream_silent);

    close(descriptor);
    EXPECT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, InvalidModeStatusTransportDoesNotRefreshAuthority) {
    RecordProperty("requirements", "SR-AFDM-05 IR-FCC-03");
    AFDMFCCCommandInterface::Config config;
    config.max_command_age = std::chrono::milliseconds(1000);
    config.max_receive_silence = std::chrono::milliseconds(250);
    std::shared_ptr<AFDMFCCCommandInterface> publisher;
    std::shared_ptr<AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(
                  publisher, receiver, config), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);

    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);
    const uint64_t authority = publisher->getStatistics().authority_generation;
    ASSERT_NE(authority, 0U);
    ASSERT_TRUE(receiver->isModeAuthorityClaimed());

    int descriptor = -1;
    ASSERT_EQ(publisher->duplicateTransportDescriptor(false, descriptor), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(180));

    const AFDMFCCCommandContext context;
    const AFDMFCCCommandMessage invalid_status = AFDMFCCCommandInterface::createMessage(
        createGuidanceCommands(), AutopilotMode::ALTITUDE_HOLD, context, 1U);
    ASSERT_EQ(invalid_status.flags & AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID, 0U);
    const auto frame = makeModeStatusTransportFrame(authority, invalid_status);
    ASSERT_EQ(send(descriptor, frame.data(), frame.size(), MSG_DONTWAIT),
              static_cast<ssize_t>(frame.size()));

    AFDMFCCCommandMessage received;
    EXPECT_EQ(receiver->receiveLatest(received), StatusCode::ERROR_TIMEOUT);
    EXPECT_TRUE(receiver->isModeAuthorityClaimed());
    const auto before_expiry = receiver->getStatistics();
    EXPECT_EQ(before_expiry.received_messages, 0U);
    EXPECT_EQ(before_expiry.last_received_sequence, 0U);
    EXPECT_EQ(before_expiry.queue_depth, 0U);
    EXPECT_FALSE(before_expiry.has_received_message);
    EXPECT_GE(before_expiry.rejected_messages, 1U);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    EXPECT_FALSE(receiver->isModeAuthorityClaimed());
    EXPECT_TRUE(receiver->getStatistics().receive_stream_silent);

    close(descriptor);
    EXPECT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    EXPECT_EQ(publisher->shutdown(), StatusCode::OK);
    EXPECT_EQ(receiver->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, ApproachRunwayAuthorityIsProtectedWithTheCommand) {
    RecordProperty("requirements", "FR-FCC-05 FR-AFDM-03 FR-AFDM-07 IR-FCC-03");
    AFDMFCCCommandContext context;
    context.mode_status_valid = context.autopilot_engaged = true;
    context.active_lateral_mode = context.active_vertical_mode = AutopilotMode::APPROACH;
    context.current_flight_phase = FlightPhase::APPROACH;
    context.target_altitude_ft = 1800.0;
    context.target_heading_deg = 0.0;
    context.target_vertical_speed_fpm = -600.0;
    context.target_airspeed_kts = 145.0;
    context.approach_plan = {41, 2, 9};
    auto cue = createGuidanceCommands();
    cue.pitch = cue.pitch_angle_command = -2.0;
    cue.roll = cue.bank_angle_command = 1.0;
    auto command = AFDMFCCCommandInterface::createMessage(cue, AutopilotMode::APPROACH, context, 1U);
    ++command.approach_plan.generation;
    EXPECT_EQ(command_interface_.publishFrame(command), StatusCode::ERROR_CHECKSUM_MISMATCH);
    context.approach_plan.revision = 0U;
    EXPECT_EQ(command_interface_.publish(cue, AutopilotMode::APPROACH, context),
              StatusCode::ERROR_DATA_INVALID);
    context.approach_plan.revision = 41;
    cue.roll = -1.0;
    EXPECT_EQ(command_interface_.publish(cue, AutopilotMode::APPROACH, context),
              StatusCode::ERROR_DATA_INVALID);
    cue.roll = cue.bank_angle_command;
    context.target_vertical_speed_fpm.reset();
    EXPECT_EQ(command_interface_.publish(cue, AutopilotMode::APPROACH, context),
              StatusCode::ERROR_DATA_INVALID);
    context.target_vertical_speed_fpm = -600.0;
    ASSERT_EQ(command_interface_.publish(cue, AutopilotMode::APPROACH, context), StatusCode::OK);
    ASSERT_EQ(command_interface_.receive(command), StatusCode::OK);
    EXPECT_EQ(command.approach_plan, context.approach_plan);
}

TEST_F(AFDMFCCCommandInterfaceTest, ApproachVotingRequiresBothReferencesFromEveryContributor) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05 SR-FCC-02");
    const ApproachReference reference{-3.5, 1.25};
    ControlCommands command;
    command.valid = true;
    command.pitch = command.pitch_angle_command = reference.pitch_deg;
    command.roll = command.bank_angle_command = reference.bank_deg;
    FCCChannelVote vote;
    vote.commands.valid = true;
    vote.contributors = 3U;
    EXPECT_TRUE(vote.retainApproachReference(reference, {command, command}, {0, 1}));
    EXPECT_TRUE(reference.matches(vote.commands));
    auto missing = command;
    missing.roll = missing.bank_angle_command = 0.0;
    EXPECT_FALSE(vote.retainApproachReference(reference, {missing, command}, {0, 1}));
    missing = command;
    missing.pitch_angle_command = -3.0;
    EXPECT_FALSE(vote.retainApproachReference(reference, {command, missing}, {0, 1}));
    EXPECT_FALSE(vote.retainApproachReference(reference, {command, command}, {0, 0}));
    vote.contributors = 2U;
    EXPECT_TRUE(vote.retainApproachReference(reference, {missing, command}, {0, 1}));
}

TEST_F(AFDMFCCCommandInterfaceTest, RejectsChecksumAndSequenceErrors) {
    const AFDMFCCCommandContext context;
    AFDMFCCCommandMessage invalid_checksum =
        AFDMFCCCommandInterface::createMessage(
            createGuidanceCommands(), AutopilotMode::APPROACH, context, 1U);
    invalid_checksum.guidance_commands.pitch = 0.4;
    EXPECT_EQ(command_interface_.publishFrame(invalid_checksum),
              StatusCode::ERROR_CHECKSUM_MISMATCH);

    AFDMFCCCommandMessage old_protocol = AFDMFCCCommandInterface::createMessage(
        createGuidanceCommands(), AutopilotMode::APPROACH, context, 1U);
    old_protocol.protocol_version = 1U;
    old_protocol.checksum = AFDMFCCCommandInterface::calculateChecksum(old_protocol);
    EXPECT_EQ(command_interface_.publishFrame(old_protocol), StatusCode::ERROR_VERSION_MISMATCH);

    const AFDMFCCCommandMessage first_message =
        AFDMFCCCommandInterface::createMessage(
            createGuidanceCommands(), AutopilotMode::APPROACH, context, 1U);
    ASSERT_EQ(command_interface_.publishFrame(first_message), StatusCode::OK);

    const AFDMFCCCommandMessage third_message =
        AFDMFCCCommandInterface::createMessage(
            createGuidanceCommands(), AutopilotMode::APPROACH, context, 3U);
    ASSERT_EQ(command_interface_.publishFrame(third_message), StatusCode::OK);

    AFDMFCCCommandMessage received;
    ASSERT_EQ(command_interface_.receive(received), StatusCode::OK);
    EXPECT_EQ(received.sequence_number, 1U);
    EXPECT_EQ(command_interface_.receive(received), StatusCode::ERROR_SEQUENCE_GAP);
    EXPECT_EQ(command_interface_.getStatistics().sequence_gap_events, 1U);
}

TEST_F(AFDMFCCCommandInterfaceTest, AFDMPublishesThroughConnectedInterface) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03");
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.initialize(), StatusCode::OK);
    ASSERT_EQ(afd.setFCCCommandInterface(interface), StatusCode::OK);
    ASSERT_TRUE(afd.isFCCCommandInterfaceConnected());
    EXPECT_TRUE(interface->isModeAuthorityClaimed());

    EXPECT_EQ(interface->publish(
                  createGuidanceCommands(), AutopilotMode::GO_AROUND),
              StatusCode::ERROR_ACCESS_DENIED);

    const auto measured_state = createValidatedSensorData("director_publication").state;
    ASSERT_EQ(afd.processInputs(measured_state, {}), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::HEADING_HOLD, 45.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    AutopilotState state = afd.getCurrentState();
    state.target_altitude = 10000.0;
    state.altitude_target_available = true;
    state.target_heading = 45.0;
    state.heading_target_available = true;
    state.target_vertical_speed = 300.0;
    state.vertical_speed_target_available = true;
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
    EXPECT_DOUBLE_EQ(message.guidance_commands.pitch_rate_command, 1.0);
    EXPECT_DOUBLE_EQ(message.guidance_commands.roll_rate_command, -2.0);
    EXPECT_DOUBLE_EQ(message.guidance_commands.yaw_rate_command, 0.5);

    state.target_heading = std::numeric_limits<double>::max();
    EXPECT_EQ(afd.publishCommandToFCC(createCommands(), state.current_mode, state),
              StatusCode::ERROR_DATA_INVALID);
    EXPECT_EQ(interface->receive(message), StatusCode::ERROR_TIMEOUT);
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, FCCKeepsCommittedModeDuringHandoverFrames) {
    RecordProperty("requirements", "FR-AFDM-05 FR-FCC-05 FR-AFDM-07 VR-AFDM-02");
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.initialize(), StatusCode::OK);
    ASSERT_EQ(afd.setFCCCommandInterface(interface), StatusCode::OK);

    FlightControlComputer fcc(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);

    AircraftState aircraft = createValidatedSensorData("handover_command_authority").state;
    ASSERT_EQ(afd.processInputs(aircraft, {}), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    AutopilotState snapshot = afd.getCurrentState();
    ASSERT_EQ(afd.publishCommandToFCC(
                  createCommands(), snapshot.current_mode, snapshot),
              StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    const auto initial_applied = interface->getLatestAppliedModeStatus();
    ASSERT_TRUE(initial_applied.has_value());
    EXPECT_EQ(initial_applied->active_mode, AutopilotMode::ALTITUDE_HOLD);

    ASSERT_EQ(afd.setModeTarget(AutopilotMode::HEADING_HOLD, 45.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_TRUE(afd.getCurrentState().mode_transition_in_progress);

    const auto transition_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(1000);
    bool transition_completed = false;
    ControlCommands handover_commands{};
    while (std::chrono::steady_clock::now() < transition_deadline) {
        aircraft.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(afd.processInputs(aircraft, {}), StatusCode::OK);
        handover_commands = afd.generateControlCommands(aircraft, {});
        snapshot = afd.getCurrentState();
        if (!snapshot.mode_transition_in_progress) {
            transition_completed = true;
            break;
        }

        ASSERT_EQ(afd.publishCommandToFCC(
                      handover_commands, snapshot.current_mode, snapshot),
                  StatusCode::OK);
        EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
        EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
        const auto provisional_applied = interface->getLatestAppliedModeStatus();
        EXPECT_FALSE(provisional_applied.has_value() &&
                     provisional_applied->active_mode == AutopilotMode::HEADING_HOLD);
        EXPECT_FALSE(fcc.getAFDMCommunicationLossStatus().latched);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_TRUE(transition_completed);

    ASSERT_EQ(afd.publishCommandToFCC(
                  handover_commands, snapshot.current_mode, snapshot),
              StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::HEADING_HOLD);
    const auto completed_applied = interface->getLatestAppliedModeStatus();
    ASSERT_TRUE(completed_applied.has_value());
    EXPECT_EQ(completed_applied->active_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_FALSE(fcc.getAFDMCommunicationLossStatus().latched);

    fcc.setAFDMCommandInterface(nullptr);
    EXPECT_EQ(afd.setFCCCommandInterface(nullptr), StatusCode::OK);
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, FailedSmoothnessCheckBlocksHandoverBeforeBlending) {
    RecordProperty("requirements", "FR-AFDM-05 FR-AFDM-07 PR-AFDM-02 VR-AFDM-02");
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    auto aircraft = createValidatedSensorData("handover_smoothness").state;
    ASSERT_EQ(director.processInputs(aircraft, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    const auto candidate = director.getCurrentState();
    ASSERT_TRUE(candidate.mode_transition_in_progress);

    // Two degrees per second is within the pitch rate limit but leaves
    // insufficient margin for the FCC transfer smoothness check.
    std::this_thread::sleep_for(TimingConstraints::FLIGHT_DIRECTOR_PERIOD);
    const auto previous = aircraft.timestamp;
    aircraft.timestamp = std::chrono::steady_clock::now();
    aircraft.pitch_rate = 2.0;
    aircraft.attitude.pitch += aircraft.pitch_rate *
        std::chrono::duration<double>(aircraft.timestamp - previous).count();
    ASSERT_EQ(director.updateScheduledAircraftState(aircraft), StatusCode::OK);
    EXPECT_FALSE(director.generateControlCommands(aircraft, {}).valid);
    EXPECT_FALSE(director.getFlightDirectorCueSnapshot().fresh);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(director.getHandoverState().handover_in_progress);
    EXPECT_FALSE(director.getHandoverState().validation_passed);
    EXPECT_NE(director.publishCommandToFCC({}, candidate.current_mode, candidate), StatusCode::OK);
    EXPECT_EQ(link->getStatistics().published_messages, 0U);
    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    ASSERT_EQ(link->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, RejectsSnapshotWithTransitionFlagCleared) {
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.initialize(), StatusCode::OK);
    ASSERT_EQ(afd.setFCCCommandInterface(interface), StatusCode::OK);

    const auto measured_state = createValidatedSensorData("stale_transition_snapshot").state;
    ASSERT_EQ(afd.processInputs(measured_state, {}), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::HEADING_HOLD, 45.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    AutopilotState snapshot = afd.getCurrentState();
    ASSERT_TRUE(snapshot.mode_transition_in_progress);
    const uint64_t mode_generation = snapshot.mode_generation;
    snapshot.mode_transition_in_progress = false;
    EXPECT_EQ(afd.getCurrentState().mode_generation, mode_generation);
    EXPECT_EQ(afd.publishCommandToFCC(
                  createCommands(), snapshot.current_mode, snapshot),
              StatusCode::ERROR_INVALID_STATE);

    AFDMFCCCommandMessage message;
    EXPECT_EQ(interface->receive(message), StatusCode::ERROR_TIMEOUT);
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, EnforcesAxisAndCoupledModeRelationships) {
    RecordProperty("requirements", "SR-AFDM-03");
    AFDMFCCCommandContext context;
    context.mode_status_valid = true;
    context.autopilot_engaged = true;
    context.flight_director_active = true;
    context.current_flight_phase = FlightPhase::CRUISE;

    context.active_vertical_mode = AutopilotMode::HEADING_HOLD;
    context.active_lateral_mode = AutopilotMode::ALTITUDE_HOLD;
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::ALTITUDE_HOLD, context),
              StatusCode::ERROR_INVALID_MODE);

    context.active_vertical_mode = AutopilotMode::APPROACH;
    context.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::HEADING_HOLD, context),
              StatusCode::ERROR_INVALID_MODE);

    context.active_vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    context.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    context.armed_vertical_mode = AutopilotMode::APPROACH;
    context.armed_lateral_mode = AutopilotMode::LNAV;
    ASSERT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::ALTITUDE_HOLD, context),
              StatusCode::OK);

    AFDMFCCCommandMessage received;
    ASSERT_EQ(command_interface_.receive(received), StatusCode::OK);
    EXPECT_EQ(received.active_vertical_mode,
              static_cast<uint32_t>(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_EQ(received.active_lateral_mode,
              static_cast<uint32_t>(AutopilotMode::HEADING_HOLD));
    EXPECT_EQ(received.armed_vertical_mode,
              static_cast<uint32_t>(AutopilotMode::APPROACH));
    EXPECT_EQ(received.armed_lateral_mode,
              static_cast<uint32_t>(AutopilotMode::LNAV));

    context.active_vertical_mode = AutopilotMode::CLIMB;
    EXPECT_EQ(command_interface_.publish(
                  createGuidanceCommands(), AutopilotMode::ALTITUDE_HOLD, context),
              StatusCode::ERROR_INVALID_MODE);
}

TEST_F(AFDMFCCCommandInterfaceTest, FCCConsumesConnectedCommand) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03");
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.initialize(), StatusCode::OK);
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

    const auto measured_state = createValidatedSensorData("fcc_connected_command").state;
    ASSERT_EQ(afd.processInputs(measured_state, {}), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12000.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    AutopilotState state = afd.getCurrentState();
    state.target_altitude = 10000.0;
    state.altitude_target_available = true;
    state.target_heading = 45.0;
    state.heading_target_available = true;
    state.current_flight_phase = FlightPhase::CRUISE;
    ASSERT_EQ(afd.publishCommandToFCC(
                  commands, AutopilotMode::ALTITUDE_HOLD, state),
              StatusCode::OK);
    EXPECT_FALSE(interface->getLatestAppliedModeStatus().has_value());
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    const auto applied = interface->getLatestAppliedModeStatus();
    ASSERT_TRUE(applied.has_value());
    EXPECT_EQ(applied->authority_generation, interface->getStatistics().authority_generation);
    EXPECT_EQ(applied->command_sequence, interface->getStatistics().last_published_sequence);
    EXPECT_EQ(applied->active_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(applied->active_vertical_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(applied->autopilot_engaged);
    EXPECT_EQ(fcc.setControlCommands(commands), StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_FALSE(fcc.getControlCommands().valid);
    EXPECT_FALSE(fcc.getAutopilotCommands().valid);
    EXPECT_DOUBLE_EQ(fcc.getControlCommands().elevator, 0.0);
    EXPECT_DOUBLE_EQ(fcc.getControlCommands().aileron, 0.0);
    EXPECT_DOUBLE_EQ(fcc.getControlCommands().rudder, 0.0);
    EXPECT_DOUBLE_EQ(fcc.getControlCommands().throttle, 0.0);
    EXPECT_FALSE(fcc.integrateControlInputs(AircraftState{}).valid);
    EXPECT_TRUE(fcc.isAFDMCommandInterfaceConnected());

    EXPECT_EQ(fcc.setMode(AutopilotMode::NONE),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);

    ASSERT_TRUE(fcc.triggerManualSafeState());
    EXPECT_FALSE(interface->getLatestAppliedModeStatus().has_value());
    EXPECT_EQ(afd.setFCCCommandInterface(nullptr), StatusCode::OK);
    fcc.setAFDMCommandInterface(nullptr);
    EXPECT_EQ(fcc.getModeAuthorityOwner(), FCCModeAuthorityOwner::FCC);
    EXPECT_EQ(fcc.setMode(AutopilotMode::NONE), StatusCode::OK);
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, SimulationUsesSelectedTargetsWithoutPublishingActuatorCommands) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05 IR-FCC-03 SR-FCC-02");
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);
    FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);
    const auto sample = createValidatedSensorData("simulation");
    ASSERT_EQ(fcc.updateSensorData(sample), StatusCode::OK);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(interface), StatusCode::OK);
    ASSERT_EQ(director.processInputs(sample.state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::HEADING_HOLD, 270.0), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 11500.0), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::VERTICAL_SPEED, 700.0), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::SPEED, 220.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    auto process = [&](const AutopilotState& state) {
        const auto mode = state.current_mode;
        EXPECT_EQ(director.publishCommandToFCC({}, mode, state), StatusCode::OK);
        EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
        const auto voted = fcc.evaluateSimulationCommands();
        EXPECT_TRUE(voted.valid);
        EXPECT_FALSE(fcc.getControlCommands().valid);
        EXPECT_FALSE(fcc.getAutopilotCommands().valid);
        CrossChannelData primary;
        CrossChannelData secondary;
        EXPECT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(0, primary));
        EXPECT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(1, secondary));
        EXPECT_EQ(primary.input_sequence, secondary.input_sequence);
        EXPECT_EQ(primary.mode_commands.active_mode, mode);
        EXPECT_DOUBLE_EQ(secondary.mode_commands.target_heading_deg,
                         primary.mode_commands.target_heading_deg);
        EXPECT_DOUBLE_EQ(secondary.mode_commands.target_altitude_ft,
                         primary.mode_commands.target_altitude_ft);
        EXPECT_DOUBLE_EQ(secondary.mode_commands.target_vertical_speed_fpm,
                         primary.mode_commands.target_vertical_speed_fpm);
        EXPECT_DOUBLE_EQ(primary.commands.aileron, voted.aileron);
        EXPECT_DOUBLE_EQ(secondary.commands.elevator, voted.elevator);
        return primary.mode_commands;
    };

    const auto initial = process(director.getCurrentState());
    EXPECT_DOUBLE_EQ(initial.target_heading_deg, 270.0);
    EXPECT_DOUBLE_EQ(initial.target_altitude_ft, 11500.0);
    EXPECT_DOUBLE_EQ(initial.target_vertical_speed_fpm, 700.0);
    EXPECT_DOUBLE_EQ(initial.target_airspeed_kts, 220.0);

    ASSERT_EQ(director.setModeTarget(AutopilotMode::HEADING_HOLD, 0.0), StatusCode::OK);
    auto state = director.getCurrentState();
    state.selected_heading = 45.0;
    state.altitude_target_available = false;
    state.vertical_speed_target_available = false;
    const auto north = process(state);
    EXPECT_DOUBLE_EQ(north.target_heading_deg, 0.0);
    EXPECT_DOUBLE_EQ(north.target_altitude_ft, 11500.0);
    EXPECT_DOUBLE_EQ(north.target_vertical_speed_fpm, 700.0);

    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::VERTICAL_SPEED, 0.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::VERTICAL_SPEED), StatusCode::OK);
    state = director.getCurrentState();
    state.selected_vertical_speed = 700.0;
    state.altitude_target_available = false;
    const auto level = process(state);
    EXPECT_DOUBLE_EQ(level.target_vertical_speed_fpm, 0.0);
    EXPECT_DOUBLE_EQ(level.target_altitude_ft, 11500.0);

    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 0.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    state = director.getCurrentState();
    state.altitude_target_available = false;
    EXPECT_DOUBLE_EQ(process(state).target_altitude_ft, 11500.0);
    state.altitude_target_available = true;
    state.selected_altitude = 11500.0;
    EXPECT_DOUBLE_EQ(process(state).target_altitude_ft, 0.0);

    for (double heading : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::max(), -1.0, 360.0}) {
        state.target_heading = heading;
        EXPECT_EQ(director.publishCommandToFCC({}, state.current_mode, state),
                  StatusCode::ERROR_DATA_INVALID);
    }
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);

    auto rejected = createValidatedSensorData("simulation");
    rejected.rates_valid = false;
    EXPECT_EQ(fcc.updateSensorData(rejected), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(fcc.evaluateSimulationCommands().valid);
}

TEST_F(AFDMFCCCommandInterfaceTest, StandaloneVerticalSelectionPreservesHeadingAndHonorsOwnership) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05");
    FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.updateSensorData(createValidatedSensorData("simulation")), StatusCode::OK);
    fcc.setTargets(10000.0, 75.0, 0.0);
    ASSERT_EQ(fcc.setVerticalTargets(AutopilotMode::VNAV, 11500.0, 500.0), StatusCode::OK);
    EXPECT_EQ(fcc.setVerticalTargets(AutopilotMode::HEADING_HOLD, 9000.0, 0.0),
              StatusCode::ERROR_INVALID_MODE);
    EXPECT_EQ(fcc.setVerticalTargets(AutopilotMode::VNAV, 9000.0,
                                    std::numeric_limits<double>::infinity()),
              StatusCode::ERROR_DATA_INVALID);
    ASSERT_TRUE(fcc.evaluateSimulationCommands().valid);
    for (int id = 0; id < 2; ++id) {
        CrossChannelData data;
        ASSERT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(id, data));
        EXPECT_EQ(data.mode_commands.active_mode, AutopilotMode::VNAV);
        EXPECT_DOUBLE_EQ(data.mode_commands.target_altitude_ft, 11500.0);
        EXPECT_DOUBLE_EQ(data.mode_commands.target_vertical_speed_fpm, 500.0);
        EXPECT_DOUBLE_EQ(data.mode_commands.target_heading_deg, 75.0);
    }
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(link);
    EXPECT_EQ(fcc.setVerticalTargets(AutopilotMode::VNAV, 9000.0, 0.0),
              StatusCode::ERROR_ACCESS_DENIED);
}

TEST_F(AFDMFCCCommandInterfaceTest, TransferringAuthorityDiscardsQueuedGuidanceAndPreviousSelections) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03");
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    AutopilotFlightDirector first(AircraftConfiguration{});
    AutopilotFlightDirector second(AircraftConfiguration{});
    ASSERT_EQ(first.initialize(), StatusCode::OK);
    ASSERT_EQ(second.initialize(), StatusCode::OK);
    ASSERT_EQ(first.setFCCCommandInterface(link), StatusCode::OK);
    FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(link);

    const auto first_sample = createValidatedSensorData("transfer_first").state;
    ASSERT_EQ(first.processInputs(first_sample, {}), StatusCode::OK);
    ASSERT_EQ(first.setModeTarget(AutopilotMode::HEADING_HOLD, 270.0), StatusCode::OK);
    ASSERT_EQ(first.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12500.0), StatusCode::OK);
    ASSERT_EQ(first.setModeTarget(AutopilotMode::VERTICAL_SPEED, 700.0), StatusCode::OK);
    ASSERT_EQ(first.setModeTarget(AutopilotMode::SPEED, 220.0), StatusCode::OK);
    ASSERT_EQ(first.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const AutopilotState previous = first.getCurrentState();
    auto commands = createCommands();
    commands.pitch = 4.0;
    ASSERT_EQ(first.publishCommandToFCC(commands, AutopilotMode::ALTITUDE_HOLD, previous),
              StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(first.publishCommandToFCC(commands, AutopilotMode::ALTITUDE_HOLD, previous),
              StatusCode::OK);
    ASSERT_EQ(first.setFCCCommandInterface(nullptr), StatusCode::OK);
    ASSERT_EQ(second.setFCCCommandInterface(link), StatusCode::OK);
    EXPECT_EQ(link->getStatistics().discarded_messages, 1U);
    EXPECT_EQ(first.publishCommandToFCC(commands, AutopilotMode::ALTITUDE_HOLD, previous),
              StatusCode::NOT_CONFIGURED);
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 0.0);

    auto second_sample = createValidatedSensorData("transfer_second").state;
    ASSERT_EQ(second.processInputs(second_sample, {}), StatusCode::OK);
    ASSERT_EQ(second.setModeTarget(AutopilotMode::HEADING_HOLD, 0.0), StatusCode::OK);
    ASSERT_EQ(second.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    AutopilotState second_state = second.getCurrentState();
    ASSERT_EQ(second.publishCommandToFCC({}, AutopilotMode::HEADING_HOLD, second_state),
              StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_FALSE(fcc.evaluateSimulationCommands().valid);
    ASSERT_EQ(fcc.updateSensorData(createValidatedSensorData("transfer")), StatusCode::OK);
    ASSERT_TRUE(fcc.evaluateSimulationCommands().valid);
    CrossChannelData data;
    ASSERT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(0, data));
    EXPECT_DOUBLE_EQ(data.mode_commands.target_heading_deg, 0.0);
    EXPECT_DOUBLE_EQ(data.mode_commands.target_altitude_ft, 10000.0);
    EXPECT_DOUBLE_EQ(data.mode_commands.target_vertical_speed_fpm, 0.0);
    EXPECT_DOUBLE_EQ(data.mode_commands.target_airspeed_kts, 250.0);

    // A transfer can also occur between reads with no intervening empty queue.
    ASSERT_EQ(second.setFCCCommandInterface(nullptr), StatusCode::OK);
    AutopilotFlightDirector replacement(AircraftConfiguration{});
    ASSERT_EQ(replacement.initialize(), StatusCode::OK);
    ASSERT_EQ(replacement.setFCCCommandInterface(link), StatusCode::OK);
    const auto measured = createValidatedSensorData("transfer_vertical_speed").state;
    ASSERT_EQ(replacement.processInputs(measured, {}), StatusCode::OK);
    ASSERT_EQ(replacement.setModeTarget(AutopilotMode::VERTICAL_SPEED, 0.0), StatusCode::OK);
    ASSERT_EQ(replacement.engageMode(AutopilotMode::VERTICAL_SPEED), StatusCode::OK);
    ASSERT_EQ(replacement.publishCommandToFCC({}, AutopilotMode::VERTICAL_SPEED),
              StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_TRUE(fcc.evaluateSimulationCommands().valid);
    ASSERT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(1, data));
    EXPECT_DOUBLE_EQ(data.mode_commands.target_heading_deg, 90.0);
    EXPECT_DOUBLE_EQ(data.mode_commands.target_vertical_speed_fpm, 0.0);

    // A new director may claim the same link between the receive and the vote.
    ASSERT_EQ(replacement.disengageAll(), StatusCode::OK);
    ASSERT_EQ(replacement.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12500.0), StatusCode::OK);
    ASSERT_EQ(replacement.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(replacement.publishCommandToFCC(commands, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    ASSERT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), commands.pitch);
    ASSERT_EQ(replacement.setFCCCommandInterface(nullptr), StatusCode::OK);
    ASSERT_EQ(second.setFCCCommandInterface(link), StatusCode::OK);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 0.0);
    ASSERT_TRUE(fcc.evaluateSimulationCommands().valid);
    for (int channel : {0, 1}) {
        ASSERT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(channel, data));
        EXPECT_EQ(data.mode_commands.active_mode, AutopilotMode::NONE);
        EXPECT_DOUBLE_EQ(data.mode_commands.target_altitude_ft, 10000.0);
        EXPECT_DOUBLE_EQ(data.mode_commands.target_heading_deg, 90.0);
    }
}

TEST_F(AFDMFCCCommandInterfaceTest, OnlyExplicitEmergencySteeringCanSelectADescentBank) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05 IR-FCC-03");
    AFDMFCCCommandInterface::Config link_config;
    link_config.max_command_age = std::chrono::milliseconds(100);
    auto link = std::make_shared<AFDMFCCCommandInterface>(link_config);
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    AircraftConfiguration config;
    config.max_bank_angle = 22.0;
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    EXPECT_EQ(director.setEmergencyDescentBankTarget(20.0), StatusCode::ERROR_INVALID_MODE);
    FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(link);
    auto sample = createValidatedSensorData("descent");
    sample.state.flight_phase = FlightPhase::DESCENT;
    sample.state.vertical_speed = -500.0;
    sample.state.attitude.roll = sample.attitude.roll = 0.0;
    ASSERT_EQ(fcc.updateSensorData(sample), StatusCode::OK);
    ASSERT_EQ(director.processInputs(sample.state, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::DESCENT), StatusCode::OK);

    auto state = director.getCurrentState();
    auto publish = [&](const ControlCommands& commands) {
        EXPECT_EQ(director.publishCommandToFCC(commands, AutopilotMode::DESCENT, state),
                  StatusCode::OK);
        AFDMFCCCommandMessage message;
        EXPECT_EQ(link->peek(message), StatusCode::OK);
        EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
        return message.guidance_commands.bank_angle_command;
    };
    auto unselected = createCommands();
    unselected.bank_angle_command = unselected.roll = -35.0;
    EXPECT_DOUBLE_EQ(publish(unselected), 0.0);
    ASSERT_EQ(director.setEmergencyDescentBankTarget(45.0), StatusCode::OK);
    EXPECT_DOUBLE_EQ(publish(unselected), 22.0);
    EXPECT_EQ(director.publishCommandToFCC({}, AutopilotMode::ALTITUDE_HOLD, AutopilotState{}),
              StatusCode::ERROR_INVALID_MODE);
    EXPECT_DOUBLE_EQ(publish({}), 22.0);
    std::this_thread::sleep_for(link_config.max_command_age + std::chrono::milliseconds(5));
    const auto expired = fcc.evaluateSimulationCommands();
    ASSERT_TRUE(expired.valid);
    EXPECT_DOUBLE_EQ(expired.aileron, 0.0);

    ASSERT_EQ(director.setEmergencyDescentBankTarget(-35.0), StatusCode::OK);
    EXPECT_DOUBLE_EQ(publish({}), -22.0);
    const auto deadline = std::chrono::steady_clock::now() + link_config.max_command_age;
    while (std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        publish({});
    }
    EXPECT_DOUBLE_EQ(publish({}), 0.0);

    ASSERT_EQ(director.setEmergencyDescentBankTarget(15.0), StatusCode::OK);
    state.lateral_mode = AutopilotMode::HEADING_HOLD;
    EXPECT_DOUBLE_EQ(publish({}), 0.0);
    state.lateral_mode = AutopilotMode::NONE;
    EXPECT_DOUBLE_EQ(publish({}), 0.0);
    ASSERT_EQ(director.setEmergencyDescentBankTarget(15.0), StatusCode::OK);
    ASSERT_EQ(director.setEmergencyDescentBankTarget(0.0), StatusCode::OK);
    EXPECT_DOUBLE_EQ(publish({}), 0.0);
    ASSERT_EQ(director.setEmergencyDescentBankTarget(15.0), StatusCode::OK);
    ASSERT_EQ(director.disengageAutopilot(), StatusCode::OK);
    sample.state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(director.processInputs(sample.state, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::DESCENT), StatusCode::OK);
    state = director.getCurrentState();
    EXPECT_DOUBLE_EQ(publish({}), 0.0);
    ASSERT_EQ(director.setEmergencyDescentBankTarget(15.0), StatusCode::OK);
    ASSERT_EQ(link->shutdown(), StatusCode::OK);
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    EXPECT_DOUBLE_EQ(publish({}), 0.0);

    const double invalid = std::numeric_limits<double>::quiet_NaN();
    config.envelope_limits.max_bank_angle_deg.soft_limit = invalid;
    EXPECT_DOUBLE_EQ(emergencyDescentBankLimit(config), 0.0);
    config.envelope_limits.max_bank_angle_deg.soft_limit = 20.0;
    config.envelope_limits.max_bank_angle_deg.hard_limit = invalid;
    EXPECT_DOUBLE_EQ(emergencyDescentBankLimit(config), 0.0);
}

TEST_F(AFDMFCCCommandInterfaceTest, SoftwareChannelsVoteBeforePilotBlendingOnEveryGuidanceUpdate) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05 FR-FCC-06 IR-FCC-03 IR-FCC-05 SR-FCC-02");
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);
    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.initialize(), StatusCode::OK);
    ASSERT_EQ(afd.setFCCCommandInterface(interface), StatusCode::OK);
    FlightControlComputer fcc(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);

    auto sensor = createValidatedSensorData("software");
    sensor.state.roll_rate = 1.0;
    ASSERT_EQ(afd.processInputs(sensor.state, {}), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10100.0), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::HEADING_HOLD, 110.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    AutopilotState state = afd.getCurrentState();
    state.lateral_mode = AutopilotMode::HEADING_HOLD;
    state.heading_target_available = true;
    state.target_heading = 110.0;
    ControlCommands pilot;
    pilot.elevator = -0.2;
    pilot.aileron = 0.1;
    pilot.rudder = 0.1;
    pilot.throttle = 0.6;
    ASSERT_EQ(fcc.setPilotInputs(pilot), StatusCode::OK);
    ASSERT_EQ(fcc.setPilotOverrideState(false, true, 0.25), StatusCode::OK);
    ASSERT_EQ(fcc.updateSensorData(sensor), StatusCode::OK);
    auto direct = createCommands();
    direct.pitch = 3.5;
    ASSERT_EQ(afd.publishCommandToFCC(direct, state.current_mode, state), StatusCode::OK);
    ASSERT_EQ(fcc.start(), StatusCode::OK);

    CrossChannelData primary;
    CrossChannelData secondary;
    ControlCommands voted;
    ControlCommands output;
    bool observed = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (std::chrono::steady_clock::now() < deadline) {
        const auto stats = interface->getStatistics();
        if (stats.received_messages >= 8U) {
            // Receiving the selection precedes both the vote and actuator acceptance.
            const auto receipt = fcc.getActuatorDelivery();
            if (receipt.source == FCCActuatorSource::CHANNEL_VOTE &&
                receipt.input_sequence >= 8U && receipt.channel_mask == 3U) {
                ASSERT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(0, primary));
                ASSERT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(1, secondary));
                voted = fcc.getAutopilotCommands();
                output = fcc.getControlCommands();
                observed = primary.input_sequence == receipt.input_sequence &&
                           secondary.input_sequence == receipt.input_sequence &&
                           fcc.getActuatorDelivery().cycle_id == receipt.cycle_id;
                if (observed) break;
            }
        } else if (stats.queue_depth == 0U) {
            direct.elevator = -direct.elevator;
            ASSERT_EQ(afd.publishCommandToFCC(direct, state.current_mode, state), StatusCode::OK);
        }
        sensor.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fcc.updateSensorData(sensor), StatusCode::OK);
        ASSERT_EQ(fcc.setPilotInputs(pilot), StatusCode::OK);
        EXPECT_NE(fcc.getControlCommands().throttle, direct.throttle);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(fcc.stop(), StatusCode::OK);
    ASSERT_GE(interface->getStatistics().received_messages, 8U);
    ASSERT_TRUE(observed);
    EXPECT_EQ(fcc.getActuatorDelivery().source, FCCActuatorSource::NONE);
    EXPECT_GE(primary.input_sequence, 8U);
    EXPECT_EQ(primary.input_sequence, secondary.input_sequence);
    ASSERT_TRUE(voted.valid);
    EXPECT_LT(voted.elevator, 0.0);
    EXPECT_GT(voted.aileron, 0.0);
    EXPECT_LT(voted.rudder, 0.0);
    EXPECT_DOUBLE_EQ(voted.elevator, (primary.commands.elevator + secondary.commands.elevator) / 2.0);
    EXPECT_DOUBLE_EQ(voted.aileron, (primary.commands.aileron + secondary.commands.aileron) / 2.0);
    EXPECT_DOUBLE_EQ(voted.rudder, (primary.commands.rudder + secondary.commands.rudder) / 2.0);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 3.5);
    ASSERT_TRUE(output.valid);
    EXPECT_DOUBLE_EQ(output.elevator, 0.75 * voted.elevator + 0.25 * pilot.elevator);
    EXPECT_DOUBLE_EQ(output.aileron, 0.75 * voted.aileron + 0.25 * pilot.aileron);
    EXPECT_DOUBLE_EQ(output.rudder, 0.75 * voted.rudder + 0.25 * pilot.rudder);
    EXPECT_DOUBLE_EQ(output.throttle, 0.75 * voted.throttle + 0.25 * pilot.throttle);
}

TEST_F(AFDMFCCCommandInterfaceTest, HardwareChannelsVoteAndDisengageAfterDirectorSilence) {
    RecordProperty("requirements", "FR-AFDM-08 FR-FCC-01 FR-FCC-05 FR-FCC-06 IR-FCC-03 IR-FCC-05 SR-FCC-02");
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
    ASSERT_EQ(afd.initialize(), StatusCode::OK);
    ASSERT_EQ(afd.setFCCCommandInterface(interface), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);

    const auto sampleForChannel = [&source_ids](size_t index) {
        auto sample = createValidatedSensorData(source_ids[index]);
        // Distinct yaw responses distinguish a vote from copying either peer.
        sample.state.roll_rate = index == 0 ? 0.0 : 0.2;
        return sample;
    };
    std::vector<SensorData> channel_data = {sampleForChannel(0), sampleForChannel(1)};
    ASSERT_EQ(fcc.updateRedundantSensorData(channel_data), StatusCode::OK);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));

    const ControlCommands direct_commands = createCommands();
    ASSERT_EQ(afd.processInputs(channel_data[0].state, {}), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::HEADING_HOLD, 180.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    AutopilotState state = afd.getCurrentState();
    state.lateral_mode = AutopilotMode::HEADING_HOLD;
    state.heading_target_available = true;
    state.target_heading = 180.0;
    ASSERT_EQ(afd.publishCommandToFCC(
                  direct_commands, AutopilotMode::ALTITUDE_HOLD, state),
              StatusCode::OK);

    CrossChannelData primary;
    CrossChannelData secondary;
    ControlCommands voted;
    const auto observeVote = [&](uint64_t minimum_sequence) {
        const auto receipt = fcc.getActuatorDelivery();
        if (receipt.source != FCCActuatorSource::CHANNEL_VOTE ||
            receipt.input_sequence < minimum_sequence || receipt.channel_mask != 3U) {
            return false;
        }
        primary = architecture->getInstance(0)->getCrossChannelData();
        secondary = architecture->getInstance(1)->getCrossChannelData();
        voted = fcc.getAutopilotCommands();
        return primary.input_sequence == receipt.input_sequence &&
               secondary.input_sequence == receipt.input_sequence &&
               fcc.getActuatorDelivery().cycle_id == receipt.cycle_id;
    };

    ASSERT_EQ(fcc.start(), StatusCode::OK);
    const auto receive_deadline = std::chrono::steady_clock::now() +
        std::chrono::seconds(1);
    bool observed = false;
    while (std::chrono::steady_clock::now() < receive_deadline) {
        for (size_t index = 0; index < channel_data.size(); ++index) {
            channel_data[index] = sampleForChannel(index);
        }
        ASSERT_EQ(fcc.updateRedundantSensorData(channel_data), StatusCode::OK);
        const auto stats = interface->getStatistics();
        const auto output = fcc.getControlCommands();
        EXPECT_NE(output.elevator, direct_commands.elevator);
        EXPECT_NE(output.aileron, direct_commands.aileron);
        EXPECT_NE(output.rudder, direct_commands.rudder);
        EXPECT_NE(output.throttle, direct_commands.throttle);
        if (stats.received_messages >= 8U) {
            observed = observeVote(8U);
            if (observed) break;
        } else if (stats.queue_depth == 0U) {
            ASSERT_EQ(afd.publishCommandToFCC(
                direct_commands, AutopilotMode::ALTITUDE_HOLD, state), StatusCode::OK);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_GE(interface->getStatistics().received_messages, 8U);
    ASSERT_TRUE(observed);
    for (const auto& snapshot : {primary, secondary}) {
        ASSERT_TRUE(snapshot.valid);
        EXPECT_GE(snapshot.input_sequence, 8U);
        EXPECT_TRUE(snapshot.commands.valid);
        EXPECT_EQ(snapshot.mode_commands.active_mode, AutopilotMode::ALTITUDE_HOLD);
        EXPECT_DOUBLE_EQ(snapshot.mode_commands.target_altitude_ft, state.target_altitude);
    }

    const ControlCommands first_computed_output = fcc.getControlCommands();
    ASSERT_TRUE(first_computed_output.valid);
    EXPECT_NE(first_computed_output.aileron, 0.0);
    bool control_output_updated_during_silence = false;
    double communication_loss_capture_altitude = std::numeric_limits<double>::quiet_NaN();
    const auto silence_start = std::chrono::steady_clock::now();
    int sensor_sample_index = 0;
    while (std::chrono::steady_clock::now() - silence_start <
           std::chrono::milliseconds(300)) {
        const double altitude = sensor_sample_index > 1
            ? 10000.0 + 0.5 * static_cast<double>(sensor_sample_index - 1)
            : 10000.0;
        for (size_t index = 0; index < channel_data.size(); ++index) {
            SensorData sample = sampleForChannel(index);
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
        if (!std::isfinite(communication_loss_capture_altitude) &&
            fcc.getAFDMCommunicationLossStatus().latched) {
            communication_loss_capture_altitude = channel_data[0].state.altitude;
        }
        ++sensor_sample_index;
    }

    if (!std::isfinite(communication_loss_capture_altitude)) {
        communication_loss_capture_altitude = channel_data[0].state.altitude;
    }
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 0.0);
    EXPECT_TRUE(control_output_updated_during_silence);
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
    EXPECT_DOUBLE_EQ(
        afdm_metrics.at("afdm_command_interface_communication_loss_latched"), 1.0);
    EXPECT_EQ(fcc.getAFDMCommunicationLossStatus().epoch, 1U);

    // A shutdown may cancel a later processor result before it reaches the actuators.
    const auto next_sequence = primary.input_sequence + 1;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (!(observed = observeVote(next_sequence)) && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(observed) << "Channel sequences " << primary.input_sequence << " and "
                          << secondary.input_sequence << " expected at least " << next_sequence;
    // The channels continue voting after disconnect, but no pilot axis is available.
    const auto delivered = fcc.getControlCommands();
    ASSERT_TRUE(delivered.valid);
    EXPECT_DOUBLE_EQ(delivered.elevator, 0.0);
    EXPECT_DOUBLE_EQ(delivered.aileron, 0.0);
    EXPECT_DOUBLE_EQ(delivered.rudder, 0.0);
    EXPECT_DOUBLE_EQ(delivered.throttle, SafeStateBehavior{}.commands.throttle_pct / 100.0);
    EXPECT_DOUBLE_EQ(fcc.getIntegratedControlOutput().autopilot_contribution, 0.0);
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_EQ(fcc.getActuatorDelivery().source, FCCActuatorSource::NONE);
    const DisplayStatusData display_status = fcc.getCurrentDisplayStatus();
    EXPECT_EQ(display_status.engagement_status.status.bits.ap_engaged, 0U);
    EXPECT_EQ(display_status.engagement_status.status.bits.fd_active, 0U);
    EXPECT_NEAR(display_status.target_altitude, communication_loss_capture_altitude, 1.0);
    EXPECT_NE(display_status.target_altitude, state.target_altitude);
    EXPECT_DOUBLE_EQ(display_status.target_heading, channel_data[0].state.attitude.yaw);
    const AutopilotState stale_engaged_state = afd.getCurrentState();
    ASSERT_EQ(afd.publishCommandToFCC(
                  direct_commands, stale_engaged_state.current_mode, stale_engaged_state),
              StatusCode::OK);
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_TRUE(fcc.getAFDMCommunicationLossStatus().latched);
    EXPECT_TRUE(primary.valid);
    EXPECT_TRUE(secondary.valid);
    EXPECT_EQ(primary.input_sequence, secondary.input_sequence);
    EXPECT_GT(primary.input_sequence, 8U);
    ASSERT_TRUE(voted.valid);
    EXPECT_NE(primary.commands.rudder, secondary.commands.rudder);
    EXPECT_DOUBLE_EQ(voted.elevator, (primary.commands.elevator + secondary.commands.elevator) / 2.0);
    EXPECT_DOUBLE_EQ(voted.aileron, (primary.commands.aileron + secondary.commands.aileron) / 2.0);
    EXPECT_DOUBLE_EQ(voted.rudder, (primary.commands.rudder + secondary.commands.rudder) / 2.0);
    architecture->stopAll();
    EXPECT_EQ(interface->shutdown(), StatusCode::OK);
    EXPECT_EQ(display_status_interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, LocalSilenceDisengagesDirectorAndRequiresFreshDisarm) {
    RecordProperty("requirements", "FR-AFDM-08 FR-FCC-05 IR-FCC-03");
    AFDMFCCCommandInterface::Config interface_config;
    interface_config.max_command_age = std::chrono::milliseconds(1000);
    interface_config.max_receive_silence = std::chrono::milliseconds(30);
    auto interface = std::make_shared<AFDMFCCCommandInterface>(interface_config);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    auto fcc = std::make_shared<FlightControlComputer>(AircraftConfiguration{});
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    DataFusionManager fusion;
    ASSERT_EQ(fusion.initialize(), StatusCode::OK);
    fcc->setAFDMCommandInterface(interface);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(interface), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "local_silence"));
    ASSERT_EQ(director.setScheduledAircraftStateSource(fcc), StatusCode::OK);

    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const AutopilotState original_engagement = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC(
                  createCommands(), original_engagement.current_mode, original_engagement),
              StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc->getMode(), AutopilotMode::ALTITUDE_HOLD);

    std::this_thread::sleep_for(interface_config.max_receive_silence +
                                std::chrono::milliseconds(10));
    EXPECT_EQ(fcc->processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    const auto loss = fcc->getAFDMCommunicationLossStatus();
    ASSERT_TRUE(loss.latched);
    ASSERT_EQ(loss.epoch, 1U);

    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "local_silence"));
    const auto state = *fcc->getPublishedAircraftState();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    EXPECT_EQ(director.getCurrentMode(), AutopilotMode::NONE);
    for (const auto& annunciation : director.getModeAnnunciations()) {
        EXPECT_FALSE(annunciation.active);
        EXPECT_FALSE(annunciation.armed);
    }
    EXPECT_EQ(director.publishCommandToFCC(
                  createCommands(), original_engagement.current_mode, original_engagement),
              StatusCode::ERROR_INVALID_MODE);

    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "local_silence"));
    EXPECT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(director.getCurrentMode(), AutopilotMode::NONE);
    const AutopilotState safe_state = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE, safe_state), StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    EXPECT_TRUE(fcc->getAFDMCommunicationLossStatus().latched);
    EXPECT_TRUE(fcc->getAFDMCommunicationLossStatus().disarm_seen);
    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "local_silence"));
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const AutopilotState fresh_engagement = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC(
                  createCommands(), fresh_engagement.current_mode, fresh_engagement),
              StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(fcc->getAFDMCommunicationLossStatus().latched);
    EXPECT_EQ(director.getCurrentMode(), AutopilotMode::ALTITUDE_HOLD);

    fcc->setAFDMCommandInterface(nullptr);
    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    EXPECT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, QueuedPreLossDisarmCannotClearCommunicationLoss) {
    RecordProperty("requirements", "FR-AFDM-08 FR-FCC-05 IR-FCC-03");
    AFDMFCCCommandInterface::Config interface_config;
    interface_config.max_command_age = std::chrono::milliseconds(1000);
    interface_config.max_receive_silence = std::chrono::milliseconds(30);
    auto interface = std::make_shared<AFDMFCCCommandInterface>(interface_config);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    FlightControlComputer fcc(AircraftConfiguration{});
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(interface), StatusCode::OK);

    const auto state = createValidatedSensorData("queued_pre_loss_disarm").state;
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    auto engaged_state = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC(
                  createCommands(), engaged_state.current_mode, engaged_state), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);

    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    const AutopilotState queued_disarm = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE, queued_disarm), StatusCode::OK);
    std::this_thread::sleep_for(interface_config.max_receive_silence +
                                std::chrono::milliseconds(10));
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_INVALID_STATE);
    EXPECT_TRUE(fcc.getAFDMCommunicationLossStatus().latched);
    EXPECT_FALSE(fcc.getAFDMCommunicationLossStatus().disarm_seen);

    const AutopilotState fresh_disarm = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE, fresh_disarm), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_TRUE(fcc.getAFDMCommunicationLossStatus().latched);
    EXPECT_TRUE(fcc.getAFDMCommunicationLossStatus().disarm_seen);

    fcc.setAFDMCommandInterface(nullptr);
    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    EXPECT_EQ(interface->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, TransportSilenceRemainsLatchedUntilSourceReturnsAndFreshDisarmArrives) {
    RecordProperty("requirements", "FR-AFDM-08 FR-FCC-05 IR-FCC-03");
    AFDMFCCCommandInterface::Config interface_config;
    interface_config.max_command_age = std::chrono::milliseconds(1000);
    interface_config.max_receive_silence = std::chrono::milliseconds(30);
    std::shared_ptr<AFDMFCCCommandInterface> publisher;
    std::shared_ptr<AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(
                  publisher, receiver, interface_config), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);

    auto fcc = std::make_shared<FlightControlComputer>(AircraftConfiguration{});
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    DataFusionManager fusion;
    ASSERT_EQ(fusion.initialize(), StatusCode::OK);
    fcc->setAFDMCommandInterface(receiver);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "transport_silence"));

    auto state = *fcc->getPublishedAircraftState();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 12000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const AutopilotState original_engagement = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC(
                  createCommands(), original_engagement.current_mode, original_engagement),
              StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc->getMode(), AutopilotMode::ALTITUDE_HOLD);

    std::this_thread::sleep_for(interface_config.max_receive_silence +
                                std::chrono::milliseconds(10));
    EXPECT_EQ(fcc->processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    const auto first_loss = fcc->getAFDMCommunicationLossStatus();
    ASSERT_TRUE(first_loss.latched);
    ASSERT_EQ(first_loss.epoch, 1U);

    ASSERT_EQ(director.getCurrentMode(), AutopilotMode::ALTITUDE_HOLD);
    ASSERT_EQ(director.publishCommandToFCC(
                  createCommands(), original_engagement.current_mode, original_engagement),
              StatusCode::OK);
    EXPECT_EQ(fcc->processAFDMCommandInterface(), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    ASSERT_EQ(director.setScheduledAircraftStateSource(fcc), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "transport_silence"));
    state = *fcc->getPublishedAircraftState();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    EXPECT_EQ(director.getCurrentMode(), AutopilotMode::NONE);
    for (const auto& annunciation : director.getModeAnnunciations()) {
        EXPECT_FALSE(annunciation.active);
        EXPECT_FALSE(annunciation.armed);
    }

    const AutopilotState safe_state = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE, safe_state), StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    ASSERT_TRUE(fcc->getAFDMCommunicationLossStatus().latched);
    EXPECT_TRUE(fcc->getAFDMCommunicationLossStatus().disarm_seen);

    std::this_thread::sleep_for(interface_config.max_receive_silence +
                                std::chrono::milliseconds(10));
    EXPECT_EQ(fcc->processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    const auto repeated_loss = fcc->getAFDMCommunicationLossStatus();
    ASSERT_TRUE(repeated_loss.latched);
    EXPECT_FALSE(repeated_loss.disarm_seen);
    EXPECT_EQ(repeated_loss.epoch, first_loss.epoch + 1U);
    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "transport_silence"));
    state = *fcc->getPublishedAircraftState();
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "transport_silence"));
    EXPECT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(director.getCurrentMode(), AutopilotMode::NONE);
    const AutopilotState second_safe_state = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC(
                  {}, AutopilotMode::NONE, second_safe_state), StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publishCurrentFCCState(*fcc, fusion, "transport_silence"));
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const AutopilotState recovered_engagement = director.getCurrentState();
    ASSERT_EQ(director.publishCommandToFCC(
                  createCommands(), recovered_engagement.current_mode,
                  recovered_engagement), StatusCode::OK);
    ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(director.getCurrentMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(fcc->getAFDMCommunicationLossStatus().latched);
    EXPECT_EQ(director.getCurrentMode(), fcc->getMode());

    fcc->setAFDMCommandInterface(nullptr);
    ASSERT_EQ(director.setFCCCommandInterface(nullptr), StatusCode::OK);
    EXPECT_EQ(publisher->shutdown(), StatusCode::OK);
    EXPECT_EQ(receiver->shutdown(), StatusCode::OK);
}

TEST_F(AFDMFCCCommandInterfaceTest, RejectsUnownedCommandsAndDuplicateModeOwner) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03");
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    FlightControlComputer fcc(50.0);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setAFDMCommandInterface(interface);

    const AFDMGuidanceCommands commands = createGuidanceCommands();
    ASSERT_EQ(interface->publish(commands, AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    EXPECT_EQ(fcc.processAFDMCommandInterface(),
              StatusCode::ERROR_ACCESS_DENIED);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_FALSE(fcc.getAFDMCommunicationLossStatus().latched);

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

TEST_F(AFDMFCCCommandInterfaceTest, DirectorRejectsConflictingAxesBeforePublishing) {
    RecordProperty("requirements", "SR-AFDM-03 SR-AFDM-05");
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    ASSERT_EQ(director.processInputs(createValidatedSensorData("axes").state, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    const auto current = director.getCurrentState();
    auto invalid = current;
    const auto reject = [&] {
        EXPECT_EQ(director.publishCommandToFCC(createCommands(), current.current_mode, invalid),
                  StatusCode::ERROR_INVALID_MODE);
        EXPECT_EQ(director.getLastModeStatusIntegrityStatus(), StatusCode::ERROR_INVALID_MODE);
        EXPECT_FALSE(director.getLastModeStatusMessage().integrity_valid);
        EXPECT_EQ(link->getStatistics().published_messages, 0U);
        EXPECT_EQ(link->getStatistics().rejected_messages, 0U);
    };
    invalid.vertical_mode = AutopilotMode::HEADING_HOLD;
    invalid.lateral_mode = AutopilotMode::ALTITUDE_HOLD;
    reject();
    invalid = current;
    invalid.lateral_mode = AutopilotMode::GO_AROUND;
    reject();
    invalid = current;
    invalid.vertical_mode = AutopilotMode::CLIMB;
    reject();
    invalid = current;
    invalid.armed_lateral_mode = AutopilotMode::ALTITUDE_HOLD;
    reject();
    invalid = current;
    invalid.armed_vertical_mode = AutopilotMode::HEADING_HOLD;
    reject();
    invalid = current;
    invalid.vertical_mode = AutopilotMode::NONE;
    reject();
    invalid = current;
    invalid.engaged = false;
    reject();

    const auto& statistics = director.getModeStatusIntegrityValidator()->getStatistics();
    EXPECT_EQ(statistics.mode_value_errors.load(), 7U);
    EXPECT_EQ(statistics.total_violations.load(), 7U);
    ASSERT_EQ(director.publishCommandToFCC(createCommands(), current.current_mode, current),
              StatusCode::OK);
    EXPECT_EQ(link->getStatistics().published_messages, 1U);
    EXPECT_TRUE(director.getLastModeStatusMessage().integrity_valid);
}

TEST_F(AFDMFCCCommandInterfaceTest, AFDValidatesModeStatusBeforePublication) {
    auto interface = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    AutopilotFlightDirector afd(AircraftConfiguration{});
    ASSERT_EQ(afd.initialize(), StatusCode::OK);
    afd.setFCCCommandInterface(interface);

    const ModeStatusIntegrityValidator* validator =
        afd.getModeStatusIntegrityValidator();
    ASSERT_NE(validator, nullptr);
    ASSERT_TRUE(validator->isInitialized());

    const auto measured_state = createValidatedSensorData("mode_status_publication").state;
    ASSERT_EQ(afd.processInputs(measured_state, {}), StatusCode::OK);
    ASSERT_EQ(afd.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(afd.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    AutopilotState state = afd.getCurrentState();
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

TEST_F(AFDMFCCCommandInterfaceTest, GoAroundCuesAndControlLawsAgreeAcrossThePitchTarget) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-04 FR-FCC-05 FR-AFDM-07 VR-FCC-01");
    AircraftConfiguration config;
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    auto state = createValidatedSensorData("go_around").state;
    state.altitude = 1300.0;
    state.airspeed = 150.0;
    state.vertical_speed = -500.0;
    state.attitude.roll = 4.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = state.localizer_captured = state.glideslope_captured = true;
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::GO_AROUND, 3000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    ModeLogic logic(config);
    ModeTransitionHandler transition;
    ASSERT_EQ(transition.initialize(), StatusCode::OK);
    EXPECT_DOUBLE_EQ(transition.calculateTargetAttitude(
        AutopilotMode::APPROACH, AutopilotMode::GO_AROUND, state.attitude).pitch, 15.0);
    EXPECT_DOUBLE_EQ(DiscreteModeCommandGenerator::generateGoAroundCommand(
        state, GoAroundCommand::GoAroundPhase::INITIATION).target_pitch_deg, 15.0);

    for (const double pitch : {0.0, 10.0, 12.0, 15.0, 17.0}) {
        SCOPED_TRACE(pitch);
        state.attitude.pitch = pitch;
        const auto cue = director.generateControlCommands(state, {});
        const auto legacy = logic.generateCommands(state, AutopilotMode::GO_AROUND, 3000.0);
        ASSERT_TRUE(cue.valid);
        ASSERT_TRUE(legacy.valid);
        EXPECT_DOUBLE_EQ(cue.throttle, 1.0);
        for (const auto& guidance : {cue, legacy}) {
            EXPECT_DOUBLE_EQ(guidance.pitch, 15.0);
            EXPECT_DOUBLE_EQ(guidance.pitch_angle_command, 15.0);
            EXPECT_DOUBLE_EQ(guidance.pitch_rate_command, pitch < 15.0 ? 3.0 : pitch > 15.0 ? -3.0 : 0.0);
            EXPECT_DOUBLE_EQ(guidance.roll, 0.0);
            EXPECT_DOUBLE_EQ(guidance.roll_rate_command, -5.0);
            EXPECT_DOUBLE_EQ(guidance.elevator, 0.0);
            EXPECT_DOUBLE_EQ(guidance.aileron, 0.0);
            EXPECT_DOUBLE_EQ(guidance.rudder, 0.0);
        }
        PitchControlLaw law(config);
        AdvancedControlLawManager advanced(config);
        const auto direct = law.execute(state, AutopilotMode::GO_AROUND,
                                        ControlLawFlightPhase::DESCENT, 0.02);
        const auto managed = advanced.executeAll(state, AutopilotMode::GO_AROUND,
                                                  ControlLawFlightPhase::CLIMB, 0.02);
        ASSERT_TRUE(direct.valid);
        ASSERT_TRUE(managed.valid);
        EXPECT_DOUBLE_EQ(direct.pitch_angle_command, cue.pitch);
        EXPECT_DOUBLE_EQ(direct.elevator, pitch < 15.0 ? -0.01 : pitch > 15.0 ? 0.01 : 0.0);
        EXPECT_DOUBLE_EQ(managed.elevator, direct.elevator);
        EXPECT_LT(managed.aileron, 0.0);
        EXPECT_EQ(advanced.getFlightPhase(), ControlLawFlightPhase::GO_AROUND);
    }
}

TEST_F(AFDMFCCCommandInterfaceTest, PitchDemandAndElevatorDirectionAgree) {
    RecordProperty("requirements", "FR-SP-06");
    AircraftConfiguration config;
    auto state = createValidatedSensorData("pitch_direction").state;
    state.altitude = 10000.0;
    state.attitude.pitch = 2.0;
    state.pitch_rate = 0.0;
    state.vertical_speed = 0.0;
    auto fcc_state = state;
    fcc_state.attitude.pitch = 10.0;

    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(
                  AutopilotMode::ALTITUDE_HOLD, state.altitude + 5000.0),
              StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    const ControlCommands director_nose_up =
        director.generateControlCommands(state, {});
    ASSERT_TRUE(director_nose_up.valid);
    EXPECT_GT(director_nose_up.pitch_rate_command, 0.0);
    EXPECT_LT(director_nose_up.elevator, 0.0);

    ModeLogic mode_logic(config);
    ASSERT_EQ(mode_logic.initialize(), StatusCode::OK);
    const ControlCommands mode_logic_nose_up = mode_logic.generateCommands(
        state, AutopilotMode::ALTITUDE_HOLD, state.altitude + 5000.0);
    EXPECT_LT(mode_logic_nose_up.elevator, 0.0);
    const ControlCommands mode_logic_climb = mode_logic.generateCommands(
        state, AutopilotMode::CLIMB, 1000.0);
    EXPECT_LT(mode_logic_climb.elevator, 0.0);

    PitchControlLaw fcc_nose_up_law(config);
    fcc_nose_up_law.setTargetPitch(15.0);
    const ControlCommands fcc_nose_up = fcc_nose_up_law.execute(
        fcc_state, AutopilotMode::GO_AROUND,
        ControlLawFlightPhase::GO_AROUND, 0.02);
    ASSERT_TRUE(fcc_nose_up.valid);
    EXPECT_LT(fcc_nose_up.elevator, 0.0);

    ASSERT_EQ(director.setModeTarget(
                  AutopilotMode::ALTITUDE_HOLD, state.altitude - 5000.0),
              StatusCode::OK);
    const ControlCommands director_nose_down =
        director.generateControlCommands(state, {});
    ASSERT_TRUE(director_nose_down.valid);
    EXPECT_LT(director_nose_down.pitch_rate_command, 0.0);
    EXPECT_GT(director_nose_down.elevator, 0.0);

    const ControlCommands mode_logic_nose_down = mode_logic.generateCommands(
        state, AutopilotMode::ALTITUDE_HOLD, state.altitude - 5000.0);
    EXPECT_GT(mode_logic_nose_down.elevator, 0.0);
    const ControlCommands mode_logic_descent = mode_logic.generateCommands(
        state, AutopilotMode::DESCENT, -1000.0);
    EXPECT_GT(mode_logic_descent.elevator, 0.0);

    PitchControlLaw fcc_nose_down_law(config);
    fcc_nose_down_law.setTargetPitch(5.0);
    const ControlCommands fcc_nose_down = fcc_nose_down_law.execute(
        fcc_state, AutopilotMode::GO_AROUND,
        ControlLawFlightPhase::GO_AROUND, 0.02);
    ASSERT_TRUE(fcc_nose_down.valid);
    EXPECT_GT(fcc_nose_down.elevator, 0.0);

    const ControlCommands vnav_nose_up = mode_logic.generateCommands(
        state, AutopilotMode::VNAV, state.altitude + 5000.0);
    const ControlCommands approach_vnav_nose_down = mode_logic.generateCommands(
        state, AutopilotMode::APPROACH_VNAV, state.altitude - 100.0);
    EXPECT_LT(vnav_nose_up.elevator, 0.0);
    EXPECT_GT(approach_vnav_nose_down.elevator, 0.0);
}

TEST_F(AFDMFCCCommandInterfaceTest, GoAroundReferencesRespectAircraftBoundsAndRejectBadSelections) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-04 FR-FCC-05 FR-FCC-07 PR-AFDM-06");
    AircraftConfiguration config;
    config.max_pitch_angle = 14.0;
    config.envelope_limits.max_pitch_up_deg = {13.0, 14.5};
    config.control_law_params.max_pitch_rate_deg_s = 1.0;
    config.control_law_params.max_roll_rate_deg_s = 1.5;
    config.control_law_params.phase_gains_valid = true;
    auto& gains = config.control_law_params.phase_gains;
    gains[static_cast<size_t>(ControlLawFlightPhase::GO_AROUND)].pitch_attitude = {0.1, 0.0, 0.0};
    auto sample = createValidatedSensorData("bounded");
    sample.state.attitude.pitch = sample.attitude.pitch = 12.0;
    sample.state.vertical_speed = -500.0;
    sample.state.flight_phase = FlightPhase::APPROACH;
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    sample.state.flight_phase = FlightPhase::APPROACH;
    ASSERT_EQ(director.processInputs(sample.state, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    const auto cue = director.generateControlCommands(sample.state, {});
    ASSERT_TRUE(cue.valid);
    EXPECT_DOUBLE_EQ(cue.pitch_angle_command, 13.0);
    EXPECT_DOUBLE_EQ(cue.pitch_rate_command, 1.0);
    EXPECT_DOUBLE_EQ(cue.roll_rate_command, -1.5);

    FlightControlComputer fcc(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.updateSensorData(sample), StatusCode::OK);
    ASSERT_EQ(fcc.setMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 13.0);
    const auto standalone = fcc.evaluateSimulationCommands();
    ASSERT_TRUE(standalone.valid);
    EXPECT_DOUBLE_EQ(standalone.pitch_angle_command, cue.pitch);
    EXPECT_DOUBLE_EQ(standalone.elevator, -0.002);

    auto selected = cue;
    selected.pitch = selected.pitch_angle_command = 11.0;
    selected.elevator = -0.9;
    ASSERT_EQ(fcc.setAutopilotCommands(selected, AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 11.0);
    EXPECT_DOUBLE_EQ(fcc.evaluateSimulationCommands().elevator, 0.002);
    ASSERT_EQ(fcc.setAutopilotCommands({}, AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 11.0);
    for (const double invalid : {12.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        selected.pitch_angle_command = invalid;
        EXPECT_EQ(fcc.setAutopilotCommands(selected, AutopilotMode::GO_AROUND), StatusCode::ERROR_DATA_INVALID);
        EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 11.0);
    }
    ASSERT_EQ(fcc.setMode(AutopilotMode::NONE), StatusCode::OK);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 0.0);
    ASSERT_EQ(fcc.setMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 13.0);
    config.envelope_limits.max_pitch_up_deg.hard_limit = std::numeric_limits<double>::quiet_NaN();
    PitchControlLaw invalid_law(config);
    EXPECT_FALSE(invalid_law.execute(sample.state, AutopilotMode::GO_AROUND,
                                     ControlLawFlightPhase::GO_AROUND, 0.02).valid);
    AutopilotFlightDirector invalid_director(config);
    EXPECT_EQ(invalid_director.engageMode(AutopilotMode::GO_AROUND), StatusCode::ERROR_DATA_INVALID);
}

TEST_F(AFDMFCCCommandInterfaceTest, GoAroundHandoverRetainsElevatorSlewAndDropsApproachErrors) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-04 FR-FCC-05 FR-AFDM-05 VR-AFDM-02");
    AircraftConfiguration config;
    config.control_law_params.pitch_attitude = {1.0, 0.1, 0.2};
    ControlLawManager manager(config);
    auto state = createValidatedSensorData("transition").state;
    state.attitude.pitch = 12.0;
    state.vertical_speed = -500.0;
    FMSGuidanceTargets approach;
    approach.vertical_mode = approach.lateral_mode = AutopilotMode::APPROACH;
    approach.vertical_valid = approach.lateral_valid = true;
    approach.vnav_path_mode = true;
    approach.approach = ApproachReference{-3.0, 0.0};
    approach.flight_path_angle_deg = -3.0;
    manager.setFMSGuidance(approach);
    double previous = 0.0;
    for (int i = 0; i < 8; ++i) {
        previous = manager.executeAll(state, AutopilotMode::APPROACH,
            ControlLawFlightPhase::APPROACH, 0.02, approach).elevator;
    }
    EXPECT_NEAR(previous, 0.08, 1e-12);
    for (int cycle = 0; cycle < 16; ++cycle) {
        state.vertical_speed = cycle < 5 ? -500.0 : 1000.0;
        const auto phase = manager.determineFlightPhase(state, AutopilotMode::GO_AROUND);
        EXPECT_EQ(phase, ControlLawFlightPhase::GO_AROUND);
        const auto command = manager.executeAll(state, AutopilotMode::GO_AROUND, phase, 0.02, approach);
        ASSERT_TRUE(command.valid);
        EXPECT_DOUBLE_EQ(command.pitch_angle_command, 15.0);
        EXPECT_LE(std::abs(command.elevator - previous), 0.010000000001);
        EXPECT_LT(command.elevator, previous);
        previous = command.elevator;
    }
    EXPECT_LT(previous, -0.06);
    const auto exit = manager.executeAll(state, AutopilotMode::APPROACH,
                                          ControlLawFlightPhase::APPROACH, 0.02, approach);
    EXPECT_NEAR(exit.elevator, previous + 0.01, 1e-12);
    EXPECT_DOUBLE_EQ(exit.pitch_angle_command, -3.0);
}

TEST_F(AFDMFCCCommandInterfaceTest, ChangingGoAroundReferenceCannotReverseFCCCommandAgainstCue) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-04 FR-FCC-05 FR-AFDM-05");
    AircraftConfiguration config;
    config.control_law_params.phase_gains_valid = true;
    config.control_law_params.phase_gains[
        static_cast<size_t>(ControlLawFlightPhase::GO_AROUND)].pitch_attitude =
            {0.1, 0.0, 0.02};
    FlightControlComputer fcc(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    auto sample = createValidatedSensorData("go_around_reference_change");
    sample.state.attitude.pitch = sample.attitude.pitch = 10.0;
    sample.state.pitch_rate = 0.0;
    ASSERT_EQ(fcc.updateSensorData(sample), StatusCode::OK);

    auto selectPitch = [&fcc](double pitch) {
        ControlCommands guidance;
        guidance.pitch = guidance.pitch_angle_command = pitch;
        guidance.valid = true;
        return fcc.setAutopilotCommands(guidance, AutopilotMode::GO_AROUND);
    };
    ASSERT_EQ(selectPitch(9.5), StatusCode::OK);
    const auto initial = fcc.evaluateSimulationCommands();
    ASSERT_TRUE(initial.valid);
    EXPECT_DOUBLE_EQ(initial.pitch_angle_command, 9.5);
    EXPECT_GT(initial.elevator, 0.0);

    ASSERT_EQ(selectPitch(9.9), StatusCode::OK);
    const auto changed = fcc.evaluateSimulationCommands();
    ASSERT_TRUE(changed.valid);
    EXPECT_DOUBLE_EQ(changed.pitch_angle_command, 9.9);
    EXPECT_GT(changed.elevator, 0.0)
        << "The target remains below measured pitch, so the FCC must command nose down";
    EXPECT_LE(std::abs(changed.elevator - initial.elevator), 0.010000000001);

    ASSERT_EQ(selectPitch(10.5), StatusCode::OK);
    const auto pitch_up = fcc.evaluateSimulationCommands();
    ASSERT_TRUE(pitch_up.valid);
    EXPECT_DOUBLE_EQ(pitch_up.pitch_angle_command, 10.5);
    EXPECT_LT(pitch_up.elevator, 0.0)
        << "Negative elevator is the FCC nose up convention";

    PitchControlLaw damping_law(config);
    damping_law.setTargetPitch(10.5);
    sample.state.pitch_rate = 1.0;
    const auto damped = damping_law.execute(
        sample.state, AutopilotMode::GO_AROUND,
        ControlLawFlightPhase::GO_AROUND, 0.02);
    ASSERT_TRUE(damped.valid);
    EXPECT_NEAR(damped.elevator, -0.0008, 1e-12);

    sample.state.pitch_rate = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(damping_law.execute(
        sample.state, AutopilotMode::GO_AROUND,
        ControlLawFlightPhase::GO_AROUND, 0.02).valid);
}

TEST_F(AFDMFCCCommandInterfaceTest, GoAroundIncidenceGuardPreservesNoseDownRecovery) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-04 FR-FEP-03 FR-FEP-06 FR-SP-05");
    AircraftConfiguration config;
    ControlLawManager manager(config);
    manager.setFEP(std::make_shared<StandardFEP>(config));
    auto state = createValidatedSensorData("protection").state;
    state.angle_of_attack = 17.0;
    for (int i = 0; i < 5; ++i) {
        const auto guarded = manager.executeAll(state, AutopilotMode::GO_AROUND,
                                                ControlLawFlightPhase::GO_AROUND, 0.02);
        ASSERT_TRUE(guarded.valid);
        EXPECT_DOUBLE_EQ(guarded.elevator, 0.0);
    }
    state.angle_of_attack = 3.0;
    EXPECT_DOUBLE_EQ(manager.executeAll(state, AutopilotMode::GO_AROUND,
        ControlLawFlightPhase::GO_AROUND, 0.02).elevator, -0.01);
    manager.resetAll();
    state.attitude.pitch = 17.0;
    state.angle_of_attack = 17.0;
    EXPECT_DOUBLE_EQ(manager.executeAll(state, AutopilotMode::GO_AROUND,
        ControlLawFlightPhase::GO_AROUND, 0.02).elevator, 0.01);
}

TEST_F(AFDMFCCCommandInterfaceTest, GoAroundSavedBeforeDisengagementCannotReactivateTheFCC) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-04 FR-FCC-05 FR-AFDM-06 IR-FCC-03");
    AircraftConfiguration config;
    FlightControlComputer fcc(config);
    AutopilotFlightDirector director(config);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    fcc.setAFDMCommandInterface(link);
    auto state = createValidatedSensorData("primary").state;
    state.flight_phase = FlightPhase::APPROACH;
    ASSERT_EQ(director.processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    const auto saved = director.getCurrentState();
    const auto cue = director.generateControlCommands(state, {});
    ASSERT_TRUE(cue.valid);
    ASSERT_EQ(director.publishCommandToFCC(cue, saved.current_mode, saved), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::GO_AROUND);
    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_EQ(director.publishCommandToFCC(cue, saved.current_mode, saved), StatusCode::ERROR_INVALID_MODE);
    EXPECT_EQ(director.publishCommandToFCC({}, saved.current_mode), StatusCode::ERROR_INVALID_MODE);
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 0.0);
}

TEST_F(AFDMFCCCommandInterfaceTest, SavedModeSelectionCannotReturnAfterDisengagement) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-05 FR-AFDM-03 IR-AFDM-02");
    AircraftConfiguration config;
    FlightControlComputer fcc(config);
    AutopilotFlightDirector director(config);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    fcc.setAFDMCommandInterface(link);
    const auto measured_state = createValidatedSensorData("altitude_mode_authority").state;
    ASSERT_EQ(director.processInputs(measured_state, {}), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const AutopilotState saved = director.getCurrentState();
    const auto cue = director.generateControlCommands(measured_state, {});
    ASSERT_TRUE(cue.valid);
    ASSERT_EQ(director.publishCommandToFCC(
                  cue, AutopilotMode::ALTITUDE_HOLD, saved), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);

    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    const AutopilotState disengaged_state = director.getCurrentState();
    ASSERT_NE(disengaged_state.mode_generation, saved.mode_generation);
    EXPECT_EQ(director.publishCommandToFCC({}, AutopilotMode::NONE, saved),
              StatusCode::ERROR_INVALID_MODE);
    ASSERT_EQ(director.publishCommandToFCC(
                  {}, AutopilotMode::NONE, disengaged_state), StatusCode::OK);
    AFDMFCCCommandMessage disengaged;
    ASSERT_EQ(link->peek(disengaged), StatusCode::OK);
    EXPECT_EQ(disengaged.active_mode, static_cast<uint32_t>(AutopilotMode::NONE));
    EXPECT_EQ(disengaged.active_vertical_mode, static_cast<uint32_t>(AutopilotMode::NONE));
    EXPECT_EQ(disengaged.active_lateral_mode, static_cast<uint32_t>(AutopilotMode::NONE));
    EXPECT_EQ(disengaged.flags & AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED, 0U);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);

    EXPECT_EQ(director.publishCommandToFCC(
                  cue, AutopilotMode::ALTITUDE_HOLD, saved), StatusCode::ERROR_INVALID_MODE);
    EXPECT_EQ(director.publishCommandToFCC(
                  {}, AutopilotMode::ALTITUDE_HOLD), StatusCode::ERROR_INVALID_MODE);
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
    EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 0.0);

    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const AutopilotState reengaged_state = director.getCurrentState();
    ASSERT_NE(reengaged_state.mode_generation, disengaged_state.mode_generation);
    EXPECT_EQ(director.publishCommandToFCC(
                  cue, AutopilotMode::ALTITUDE_HOLD, saved), StatusCode::ERROR_INVALID_MODE);
    ASSERT_EQ(director.publishCommandToFCC(
                  cue, AutopilotMode::ALTITUDE_HOLD, reengaged_state), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(director.publishCommandToFCC(
                  {}, AutopilotMode::NONE, disengaged_state), StatusCode::ERROR_INVALID_MODE);
    EXPECT_EQ(fcc.processAFDMCommandInterface(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::ALTITUDE_HOLD);

    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    ASSERT_EQ(director.publishCommandToFCC(
                  {}, AutopilotMode::NONE, director.getCurrentState()), StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
}

TEST_F(AFDMFCCCommandInterfaceTest, GoAroundVotesTrackTrafficAndSilenceOnBothArchitectures) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-04 FR-FCC-05 IR-FCC-03 IR-FCC-05 SR-FCC-02");
    for (const bool use_hardware_model : {false, true}) {
        SCOPED_TRACE(use_hardware_model);
        const std::vector<std::string> sources{"go_around_primary", "go_around_secondary"};
        AircraftConfiguration config;
        FlightControlComputer fcc(config);
        std::shared_ptr<MultiFCCHardwareArchitecture> architecture;
        if (use_hardware_model) {
            auto provider = createSimulationFCCHardwareConfigurationProvider();
            ASSERT_NE(provider, nullptr);
            std::vector<FCCHardwareConfig> channels;
            ASSERT_EQ(provider->createChannels(config, 50.0, sources, channels), StatusCode::OK);
            architecture = std::make_shared<MultiFCCHardwareArchitecture>(2, FCCHardwareExecutionMode::SIMULATION);
            ASSERT_EQ(architecture->initialize(channels), StatusCode::OK);
            ASSERT_EQ(fcc.setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
        }
        ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
        ASSERT_EQ(fcc.initialize(), StatusCode::OK);
        auto link = std::make_shared<AFDMFCCCommandInterface>();
        ASSERT_EQ(link->initialize(), StatusCode::OK);
        AutopilotFlightDirector director(config);
        ASSERT_EQ(director.initialize(), StatusCode::OK);
        ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
        fcc.setAFDMCommandInterface(link);
        std::vector<SensorData> samples(2);
        auto refresh = [&](double vertical_speed) {
            for (size_t i = 0; i < samples.size(); ++i) {
                auto& sample = samples[i];
                sample = createValidatedSensorData(sources[i]);
                sample.state.airspeed = sample.airspeed_knots = 150.0;
                sample.state.altitude = sample.altitude_ft = 1300.0;
                sample.state.attitude.pitch = sample.attitude.pitch = 12.0;
                sample.state.vertical_speed = vertical_speed;
                sample.state.flight_phase = FlightPhase::APPROACH;
                sample.state.nav_valid = true;
                sample.state.localizer_captured = true;
                sample.state.glideslope_captured = true;
            }
            return architecture ? fcc.updateRedundantSensorData(samples) : fcc.updateSensorData(samples[0]);
        };
        ASSERT_EQ(refresh(-500.0), StatusCode::OK);
        ASSERT_EQ(director.processInputs(samples[0].state, {}), StatusCode::OK);
        ASSERT_EQ(director.engageMode(AutopilotMode::APPROACH), StatusCode::OK);
        ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::APPROACH), StatusCode::OK);
        ASSERT_EQ(fcc.start(), StatusCode::OK);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (std::chrono::steady_clock::now() < deadline && fcc.getAutopilotCommands().elevator <= 0.0) {
            ASSERT_EQ(refresh(-500.0), StatusCode::OK);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        ASSERT_GT(fcc.getAutopilotCommands().elevator, 0.0);
        ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
        auto cue = director.generateControlCommands(samples[0].state, {});
        ASSERT_TRUE(cue.valid);
        cue.elevator = 0.3;
        auto mixed_modes = director.getCurrentState();
        mixed_modes.vertical_mode = AutopilotMode::APPROACH;
        EXPECT_EQ(director.publishCommandToFCC(cue, AutopilotMode::GO_AROUND, mixed_modes),
                  StatusCode::ERROR_INVALID_MODE);
        while (std::chrono::steady_clock::now() < deadline && link->getStatistics().received_messages < 6U) {
            ASSERT_EQ(refresh(-500.0), StatusCode::OK);
            if (link->getStatistics().queue_depth == 0U) {
                ASSERT_EQ(director.publishCommandToFCC(cue, AutopilotMode::GO_AROUND), StatusCode::OK);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        ASSERT_GE(link->getStatistics().received_messages, 6U);
        const auto fresh = fcc.getAutopilotCommands();
        ASSERT_TRUE(fresh.valid);
        EXPECT_LT(fresh.elevator, 0.0);
        EXPECT_DOUBLE_EQ(fresh.pitch_angle_command, 15.0);
        EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 15.0);
        const auto timeouts = fcc.getPilotInputIntegrationMetrics()["afdm_command_interface_queue_timeouts"];
        ASSERT_EQ(director.publishCommandToFCC({}, AutopilotMode::GO_AROUND), StatusCode::OK);
        while (std::chrono::steady_clock::now() < deadline &&
               (fcc.getAutopilotCommands().elevator > -0.059 ||
                fcc.getPilotInputIntegrationMetrics()["afdm_command_interface_queue_timeouts"] < timeouts + 2)) {
            ASSERT_EQ(refresh(1000.0), StatusCode::OK);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        const auto receipt = fcc.getActuatorDelivery();
        ASSERT_EQ(receipt.source, FCCActuatorSource::CHANNEL_VOTE)
            << "Safe state condition " << static_cast<int>(fcc.getSafeStateEntryCondition())
            << " execution overruns " << fcc.getExecutionBudgetOverrunCount()
            << " maximum overrun in ms " << fcc.getMaximumExecutionBudgetOverrun();
        EXPECT_EQ(receipt.channel_mask, 3U);
        EXPECT_EQ(fcc.getMode(), AutopilotMode::GO_AROUND);
        EXPECT_DOUBLE_EQ(fcc.getAutopilotPitchGuidance(), 15.0);
        const auto voted = fcc.getAutopilotCommands();
        ASSERT_TRUE(voted.valid);
        EXPECT_NEAR(voted.elevator, -0.06, 1e-12);
        EXPECT_DOUBLE_EQ(voted.pitch, 15.0);
        EXPECT_LT(fcc.getControlCommands().elevator, 0.0);
        EXPECT_GE(fcc.getPilotInputIntegrationMetrics().at("afdm_command_interface_queue_timeouts"), timeouts + 2);
        CrossChannelData votes[2];
        for (int i = 0; i < 2; ++i) {
            if (architecture) {
                votes[i] = architecture->getInstance(i)->getCrossChannelData();
            } else {
                ASSERT_TRUE(fcc.getRedundancyManager()->getChannelCrossChannelData(i, votes[i]));
            }
            ASSERT_TRUE(votes[i].valid);
            EXPECT_EQ(votes[i].mode_commands.active_mode, AutopilotMode::GO_AROUND);
            EXPECT_DOUBLE_EQ(votes[i].pitch_error, 3.0);
            EXPECT_DOUBLE_EQ(votes[i].commands.pitch_angle_command, 15.0);
            EXPECT_DOUBLE_EQ(votes[i].commands.elevator, voted.elevator);
        }
        EXPECT_EQ(votes[0].input_sequence, votes[1].input_sequence);
        EXPECT_GE(votes[0].input_sequence, receipt.input_sequence);
        ASSERT_EQ(fcc.stop(), StatusCode::OK);
        EXPECT_EQ(fcc.getActuatorDelivery().source, FCCActuatorSource::NONE);
        EXPECT_EQ(fcc.getAutopilotCommands().valid, voted.valid);
        if (architecture) {
            architecture->stopAll();
        }
        EXPECT_EQ(link->shutdown(), StatusCode::OK);
    }
}

} // namespace test
} // namespace ap
