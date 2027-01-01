#include <gtest/gtest.h>
#include "afdm_fcc_command_interface.h"
#include "arinc664_display_driver.h"
#include "autopilot_flight_director.h"
#include "cockpit_display_coordinator.h"
#include "flight_control_computer.h"
#include "hal/afdx_hal_interface.h"
#include "pilot_interfaces/mode_control_panel.h"
#include <chrono>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

namespace {

uint16_t calculateMessageCRC(const std::vector<uint8_t>& message) {
    uint16_t crc = 0xFFFF;
    const auto add_byte = [&crc](uint8_t value) {
        crc ^= static_cast<uint16_t>(value) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) != 0
                ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                : static_cast<uint16_t>(crc << 1);
        }
    };

    for (size_t index = 0; index < 14; ++index) {
        add_byte(message[index]);
    }
    for (size_t index = ap::DisplayMessageHeader::HEADER_SIZE;
         index < message.size(); ++index) {
        add_byte(message[index]);
    }
    return crc;
}

std::vector<uint8_t> createModeRequestMessage(
    const ap::ModeSelectRequestPayload& request,
    uint32_t sequence_number,
    uint16_t source_id) {
    std::vector<uint8_t> message(
        ap::DisplayMessageHeader::HEADER_SIZE + sizeof(request), 0);
    ap::DisplayMessageHeader header{};
    header.message_type = static_cast<uint8_t>(ap::DisplayMessageType::MODE_SELECT_REQUEST);
    header.message_version = 1;
    header.payload_length = static_cast<uint16_t>(sizeof(request));
    header.sequence_number = sequence_number;
    header.timestamp_ms = request.timestamp_ms;
    header.source_id = source_id;
    std::memcpy(message.data(), &header, ap::DisplayMessageHeader::HEADER_SIZE);
    std::memcpy(message.data() + ap::DisplayMessageHeader::HEADER_SIZE,
                &request, sizeof(request));
    const uint16_t crc = calculateMessageCRC(message);
    message[14] = static_cast<uint8_t>(crc & 0xFF);
    message[15] = static_cast<uint8_t>((crc >> 8) & 0xFF);
    return message;
}

std::shared_ptr<ap::AutopilotFlightDirector> createAutopilot() {
    ap::AircraftConfiguration config;
    config.max_speed = 350.0;
    config.max_altitude = 45000.0;
    config.max_bank_angle = 35.0;
    config.max_pitch_angle = 20.0;
    config.min_speed = 60.0;
    config.stall_params.base_stall_speed_kts = 55.0;
    config.max_climb_rate = 6000.0;
    config.max_descent_rate = 6000.0;
    return std::make_shared<ap::AutopilotFlightDirector>(config);
}

ap::AircraftState measuredState(ap::FlightPhase phase) {
    ap::AircraftState state;
    state.flight_phase = phase;
    state.nav_valid = phase == ap::FlightPhase::APPROACH;
    state.approach_captured = phase == ap::FlightPhase::APPROACH;
    state.altitude = 8500.0;
    state.airspeed = 190.0;
    state.angle_of_attack = 3.0;
    state.heading = 275.0;
    state.attitude.yaw = state.heading;
    state.timestamp = std::chrono::steady_clock::now();
    return state;
}

uint32_t steadyTimeMs() {
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
}

class MCPModeInputTest : public ::testing::Test {
protected:
    void SetUp() override {
        autopilot_ = createAutopilot();
        ASSERT_EQ(autopilot_->initialize(), ap::StatusCode::OK);
        ASSERT_EQ(autopilot_->updateScheduledInputSnapshot(
                      measuredState(ap::FlightPhase::CRUISE), {}), ap::StatusCode::OK);
        panel_ = std::make_unique<pilot_interfaces::ModeControlPanel>();
        panel_->initialize(autopilot_.get(), &autopilot_->getAnnunciationManager());
    }

    std::shared_ptr<ap::AutopilotFlightDirector> autopilot_;
    std::unique_ptr<pilot_interfaces::ModeControlPanel> panel_;
};

TEST_F(MCPModeInputTest, ButtonSelectionEngagesModeAndUsesSelectedHeading) {
    panel_->setSelectedHeading(274);
    panel_->onButtonPress(pilot_interfaces::MCPButton::HDG_SEL);
    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 274.0);
    EXPECT_EQ(panel_->getState().selected_heading.load(), 274);
    EXPECT_EQ(panel_->getState().lateral_mode.load(), ap::AutopilotMode::HEADING_HOLD);
}

TEST_F(MCPModeInputTest, ConnectedPanelDisplaysOnlyFreshFCCModeStatus) {
    RecordProperty("requirements", "PR-AFDM-03 IR-AFDM-03 SR-AFDM-04 SR-AFDM-05");

    std::shared_ptr<ap::AFDMFCCCommandInterface> publisher;
    std::shared_ptr<ap::AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(ap::AFDMFCCCommandInterface::createConnectedEndpoints(publisher, receiver),
              ap::StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), ap::StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), ap::StatusCode::OK);

    ap::FlightControlComputer fcc(ap::AircraftConfiguration{});
    ASSERT_EQ(fcc.initialize(), ap::StatusCode::OK);
    fcc.setAFDMCommandInterface(receiver);
    ASSERT_EQ(autopilot_->setFCCCommandInterface(publisher), ap::StatusCode::OK);
    ASSERT_EQ(panel_->initializeLampDriver(), ap::StatusCode::SUCCESS);

    panel_->update(0.02);
    EXPECT_FALSE(panel_->getState().mode_status_valid.load());
    EXPECT_EQ(panel_->getState().lateral_mode.load(), ap::AutopilotMode::NONE);
    EXPECT_EQ(panel_->getState().vertical_mode.load(), ap::AutopilotMode::NONE);
    ASSERT_EQ(panel_->updateButtonIllumination(), ap::StatusCode::SUCCESS);
    EXPECT_EQ(panel_->getButtonLampState(pilot_interfaces::MCPButton::HDG_SEL).state,
              pilot_interfaces::LampState::OFF);

    panel_->setSelectedHeading(274);
    panel_->onButtonPress(pilot_interfaces::MCPButton::HDG_SEL);
    panel_->update(0.02);
    ASSERT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(panel_->getState().lateral_mode.load(), ap::AutopilotMode::NONE);
    EXPECT_EQ(panel_->getState().requested_mode.load(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_FALSE(panel_->getState().mode_status_valid.load());

    ap::ControlCommands commands;
    commands.valid = true;
    commands.pitch = 2.0;
    commands.aileron = 0.1;
    const auto requested_state = autopilot_->getCurrentState();
    ASSERT_EQ(autopilot_->publishCommandToFCC(
                  commands, requested_state.current_mode, requested_state),
              ap::StatusCode::OK);
    ASSERT_EQ(fcc.processAFDMCommandInterface(), ap::StatusCode::OK);
    panel_->update(0.02);

    EXPECT_TRUE(panel_->getState().mode_status_valid.load());
    EXPECT_EQ(panel_->getState().lateral_mode.load(), ap::AutopilotMode::HEADING_HOLD);
    ASSERT_EQ(panel_->updateButtonIllumination(), ap::StatusCode::SUCCESS);
    EXPECT_EQ(panel_->getButtonLampState(pilot_interfaces::MCPButton::HDG_SEL).state,
              pilot_interfaces::LampState::ON_STEADY);

    ASSERT_TRUE(fcc.triggerManualSafeState());
    panel_->onButtonRelease(pilot_interfaces::MCPButton::HDG_SEL);
    pilot_interfaces::MCPModeRequest unconfirmed_selection;
    unconfirmed_selection.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    unconfirmed_selection.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
    ASSERT_TRUE(panel_->enqueueModeRequest(unconfirmed_selection));
    panel_->update(0.02);
    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(panel_->getState().mode_status_valid.load());
    EXPECT_EQ(panel_->getState().lateral_mode.load(), ap::AutopilotMode::NONE);
    EXPECT_EQ(panel_->getState().vertical_mode.load(), ap::AutopilotMode::NONE);
    ASSERT_EQ(panel_->updateButtonIllumination(), ap::StatusCode::SUCCESS);
    EXPECT_EQ(panel_->getButtonLampState(pilot_interfaces::MCPButton::HDG_SEL).state,
              pilot_interfaces::LampState::OFF);
    EXPECT_EQ(panel_->getButtonLampState(pilot_interfaces::MCPButton::ALT_HOLD).state,
              pilot_interfaces::LampState::OFF);

    fcc.setAFDMCommandInterface(nullptr);
    ASSERT_EQ(autopilot_->setFCCCommandInterface(nullptr), ap::StatusCode::OK);
    EXPECT_EQ(publisher->shutdown(), ap::StatusCode::OK);
    EXPECT_EQ(receiver->shutdown(), ap::StatusCode::OK);
}

TEST_F(MCPModeInputTest, PilotCanSelectModeAfterOverrideAndMCPResynchronization) {
    RecordProperty("requirements", "FR-AFDM-06 SR-AFDM-06");
    ap::OverrideDetectionConfig detection_config;
    detection_config.detection_timeout = std::chrono::milliseconds(500);
    detection_config.hysteresis_time = std::chrono::milliseconds(20);
    detection_config.enable_predictive_detection = false;
    ap::OverrideTransitionConfig transition_config;
    transition_config.fade_out_duration = std::chrono::milliseconds(20);
    transition_config.min_manual_time = std::chrono::milliseconds(20);
    ASSERT_EQ(autopilot_->configureOverrideHandling(
                  detection_config, transition_config), ap::StatusCode::OK);

    panel_->setSelectedHeading(270);
    panel_->onButtonPress(pilot_interfaces::MCPButton::HDG_SEL);
    panel_->update(0.02);
    ASSERT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    panel_->onButtonRelease(pilot_interfaces::MCPButton::HDG_SEL);

    auto state = measuredState(ap::FlightPhase::CRUISE);
    ap::ControlCommands pilot_input;
    pilot_input.elevator = 0.3;
    ASSERT_EQ(autopilot_->processInputs(state, pilot_input), ap::StatusCode::OK);
    ASSERT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::NONE);
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());

    panel_->update(0.02);
    EXPECT_EQ(panel_->getState().lateral_mode.load(), ap::AutopilotMode::NONE);
    EXPECT_EQ(panel_->getState().vertical_mode.load(), ap::AutopilotMode::NONE);
    EXPECT_FALSE(panel_->getState().cmd_a_engaged.load());
    EXPECT_FALSE(panel_->getState().cmd_b_engaged.load());

    for (int sample = 0; sample < 3; ++sample) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        ASSERT_EQ(autopilot_->processInputs(state, ap::ControlCommands{}),
                  ap::StatusCode::OK);
    }
    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::NONE);
    EXPECT_TRUE(autopilot_->isPilotOverrideActive());

    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    panel_->onButtonPress(pilot_interfaces::MCPButton::HDG_SEL);
    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_FALSE(autopilot_->isPilotOverrideActive());
    EXPECT_EQ(panel_->getState().lateral_mode.load(), ap::AutopilotMode::HEADING_HOLD);
}

TEST_F(MCPModeInputTest, QueuedModeRequestArmsAndDisarmsMode) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");
    pilot_interfaces::MCPModeRequest request;
    request.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    request.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
    request.action = pilot_interfaces::MCPModeAction::ARM;
    request.target_altitude_ft = 12000;

    ASSERT_TRUE(panel_->enqueueModeRequest(request));
    panel_->update(0.02);
    EXPECT_TRUE(autopilot_->isModeArmed(ap::AutopilotMode::ALTITUDE_HOLD));
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::ALTITUDE_HOLD), 12000.0);

    request.action = pilot_interfaces::MCPModeAction::DISARM;
    ASSERT_TRUE(panel_->enqueueModeRequest(request));
    panel_->update(0.02);
    EXPECT_FALSE(autopilot_->isModeArmed(ap::AutopilotMode::ALTITUDE_HOLD));
}

TEST_F(MCPModeInputTest, HigherPriorityEngagementWinsOverNewerConflict) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");
    const uint32_t now_ms = steadyTimeMs();

    pilot_interfaces::MCPModeRequest higher_priority;
    higher_priority.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    higher_priority.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    higher_priority.target_heading_deg = 245;
    higher_priority.priority = 9;
    higher_priority.timestamp_ms = now_ms - 40;
    ASSERT_TRUE(panel_->enqueueModeRequest(higher_priority));

    pilot_interfaces::MCPModeRequest lower_priority;
    lower_priority.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    lower_priority.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
    lower_priority.target_altitude_ft = 18000;
    lower_priority.priority = 2;
    lower_priority.timestamp_ms = now_ms - 5;
    ASSERT_TRUE(panel_->enqueueModeRequest(lower_priority));

    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 245.0);
    EXPECT_EQ(panel_->getState().selected_altitude.load(), 0U);
}

TEST_F(MCPModeInputTest, NewerTimestampWinsOverLaterArrivingOlderTarget) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");
    const uint32_t now_ms = steadyTimeMs();

    pilot_interfaces::MCPModeRequest newer_request;
    newer_request.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    newer_request.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    newer_request.target_heading_deg = 280;
    newer_request.priority = 4;
    newer_request.timestamp_ms = now_ms - 5;
    ASSERT_TRUE(panel_->enqueueModeRequest(newer_request));

    pilot_interfaces::MCPModeRequest older_request = newer_request;
    older_request.target_heading_deg = 120;
    older_request.timestamp_ms = now_ms - 40;
    ASSERT_TRUE(panel_->enqueueModeRequest(older_request));

    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 280.0);
    EXPECT_EQ(panel_->getState().selected_heading.load(), 280U);
}

TEST_F(MCPModeInputTest, LowerPriorityArmCannotReplaceEngagementTarget) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");
    const uint32_t now_ms = steadyTimeMs();

    pilot_interfaces::MCPModeRequest engagement;
    engagement.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    engagement.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    engagement.target_heading_deg = 250;
    engagement.priority = 8;
    engagement.timestamp_ms = now_ms - 25;
    ASSERT_TRUE(panel_->enqueueModeRequest(engagement));

    pilot_interfaces::MCPModeRequest arm;
    arm.requested_mode = ap::AutopilotMode::NAVIGATION;
    arm.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    arm.action = pilot_interfaces::MCPModeAction::ARM;
    arm.target_heading_deg = 110;
    arm.priority = 1;
    arm.timestamp_ms = now_ms - 5;
    ASSERT_TRUE(panel_->enqueueModeRequest(arm));

    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 250.0);
    EXPECT_EQ(panel_->getState().selected_heading.load(), 250U);
    EXPECT_TRUE(autopilot_->isModeArmed(ap::AutopilotMode::NAVIGATION));
}

TEST_F(MCPModeInputTest, IndependentArmAndEngagementBothApply) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");

    pilot_interfaces::MCPModeRequest altitude_arm;
    altitude_arm.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    altitude_arm.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
    altitude_arm.action = pilot_interfaces::MCPModeAction::ARM;
    altitude_arm.target_altitude_ft = 14000;
    altitude_arm.priority = 8;
    ASSERT_TRUE(panel_->enqueueModeRequest(altitude_arm));

    pilot_interfaces::MCPModeRequest heading_engagement;
    heading_engagement.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    heading_engagement.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    heading_engagement.target_heading_deg = 235;
    heading_engagement.priority = 1;
    ASSERT_TRUE(panel_->enqueueModeRequest(heading_engagement));

    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(autopilot_->isModeArmed(ap::AutopilotMode::ALTITUDE_HOLD));
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::ALTITUDE_HOLD), 14000.0);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 235.0);
}

TEST_F(MCPModeInputTest, NewerEngagementWinsOverFourteenQueuedDisengages) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");
    pilot_interfaces::MCPModeRequest disconnect_request;
    disconnect_request.requested_mode = ap::AutopilotMode::NONE;
    disconnect_request.action = pilot_interfaces::MCPModeAction::DISENGAGE;
    for (int request_index = 0; request_index < 14; ++request_index) {
        ASSERT_TRUE(panel_->enqueueModeRequest(disconnect_request));
    }

    pilot_interfaces::MCPModeRequest altitude_request;
    altitude_request.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    altitude_request.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
    altitude_request.target_altitude_ft = 16500;
    ASSERT_TRUE(panel_->enqueueModeRequest(altitude_request));

    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::ALTITUDE_HOLD), 16500.0);
}

TEST_F(MCPModeInputTest, RejectsFutureAndExpiredRequests) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");
    pilot_interfaces::MCPModeRequest request;
    request.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    request.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    request.target_heading_deg = 260;
    request.timestamp_ms = steadyTimeMs() + 10000;
    EXPECT_FALSE(panel_->enqueueModeRequest(request));

    request.timestamp_ms = steadyTimeMs() - 1001;
    EXPECT_FALSE(panel_->enqueueModeRequest(request));
    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::NONE);
}

TEST_F(MCPModeInputTest, ExpiredRequestsReleaseBoundedQueueCapacity) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");
    pilot_interfaces::MCPModeRequest arm_request;
    arm_request.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    arm_request.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
    arm_request.action = pilot_interfaces::MCPModeAction::ARM;
    arm_request.target_altitude_ft = 15000;
    arm_request.timestamp_ms = steadyTimeMs() - 950;

    for (int request_index = 0; request_index < 16; ++request_index) {
        ASSERT_TRUE(panel_->enqueueModeRequest(arm_request));
    }
    EXPECT_FALSE(panel_->enqueueModeRequest(arm_request));

    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    pilot_interfaces::MCPModeRequest heading_request;
    heading_request.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    heading_request.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    heading_request.target_heading_deg = 215;
    ASSERT_TRUE(panel_->enqueueModeRequest(heading_request));
    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 215.0);
}

TEST_F(MCPModeInputTest, PilotDisconnectClearsQueuedAndPendingModeSelections) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 SR-AFDM-06");
    panel_->setSelectedAltitude(12000);
    panel_->onButtonPress(pilot_interfaces::MCPButton::ALT_HOLD);
    panel_->update(0.02);
    ASSERT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::ALTITUDE_HOLD);
    panel_->onButtonRelease(pilot_interfaces::MCPButton::ALT_HOLD);

    pilot_interfaces::MCPModeRequest queued_request;
    queued_request.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    queued_request.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    queued_request.target_heading_deg = 210;
    ASSERT_TRUE(panel_->enqueueModeRequest(queued_request));

    panel_->onButtonPress(pilot_interfaces::MCPButton::HDG_HOLD);
    ASSERT_TRUE(panel_->getState().mode_change_requested.load());
    panel_->onButtonPress(pilot_interfaces::MCPButton::AP_DISENGAGE);
    panel_->update(0.02);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::NONE);
    EXPECT_FALSE(panel_->getState().mode_change_requested.load());
}

TEST_F(MCPModeInputTest, ProcessesFourteenQueuedRequestsBeforeHeadingSelection) {
    RecordProperty("requirements", "PR-AFDM-01 IR-AFDM-01");
    using namespace std::chrono_literals;
    pilot_interfaces::MCPModeRequest altitude_request;
    altitude_request.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    altitude_request.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
    altitude_request.target_altitude_ft = 12000;

    for (int request_index = 0; request_index < 7; ++request_index) {
        altitude_request.action = pilot_interfaces::MCPModeAction::ARM;
        ASSERT_TRUE(panel_->enqueueModeRequest(altitude_request));
        altitude_request.action = pilot_interfaces::MCPModeAction::DISARM;
        ASSERT_TRUE(panel_->enqueueModeRequest(altitude_request));
    }

    pilot_interfaces::MCPModeRequest heading_request;
    heading_request.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    heading_request.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    heading_request.target_heading_deg = 286;
    const auto selected = std::chrono::steady_clock::now();
    ASSERT_TRUE(panel_->enqueueModeRequest(heading_request));

    std::this_thread::sleep_until(selected + 100ms);
    ASSERT_EQ(autopilot_->updateScheduledInputSnapshot(
                  measuredState(ap::FlightPhase::CRUISE), {}), ap::StatusCode::OK);
    panel_->update(0.1);

    ASSERT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_LE(std::chrono::steady_clock::now() - selected, 1s);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 286.0);
    EXPECT_FALSE(autopilot_->isModeArmed(ap::AutopilotMode::ALTITUDE_HOLD));
}

TEST_F(MCPModeInputTest, ButtonSelectionRunsAfterQueuedRequestsAreDrained) {
    pilot_interfaces::MCPModeRequest disconnect_request;
    disconnect_request.requested_mode = ap::AutopilotMode::NONE;
    disconnect_request.action = pilot_interfaces::MCPModeAction::DISENGAGE;
    for (int request_index = 0; request_index < 14; ++request_index) {
        ASSERT_TRUE(panel_->enqueueModeRequest(disconnect_request));
    }

    pilot_interfaces::MCPModeRequest altitude_request;
    altitude_request.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    altitude_request.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
    altitude_request.target_altitude_ft = 12000;
    ASSERT_TRUE(panel_->enqueueModeRequest(altitude_request));

    panel_->setSelectedHeading(212);
    panel_->onButtonPress(pilot_interfaces::MCPButton::HDG_HOLD);
    panel_->update(0.1);

    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 212.0);
}

TEST_F(MCPModeInputTest, RequestsQueuedDuringDispatchWaitForTheNextUpdate) {
    RecordProperty("requirements", "PR-AFDM-01 IR-AFDM-01");
    pilot_interfaces::MCPModeRequest request;
    request.requested_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    request.action = pilot_interfaces::MCPModeAction::ARM;
    ASSERT_TRUE(panel_->enqueueModeRequest(request));
    bool submitted = false;
    panel_->registerStateChangeCallback([&](const pilot_interfaces::MCPState&) {
        if (!submitted) {
            request.action = pilot_interfaces::MCPModeAction::DISARM;
            submitted = panel_->enqueueModeRequest(request);
        }
    });

    panel_->update(0.1);
    ASSERT_TRUE(submitted);
    EXPECT_TRUE(autopilot_->isModeArmed(request.requested_mode));
    panel_->update(0.1);
    EXPECT_FALSE(autopilot_->isModeArmed(request.requested_mode));
}

TEST_F(MCPModeInputTest, RejectsInvalidSelectedTarget) {
    pilot_interfaces::MCPModeRequest request;
    request.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    request.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    request.target_heading_deg = 360;

    EXPECT_FALSE(panel_->enqueueModeRequest(request));
    panel_->update(0.02);
    EXPECT_EQ(autopilot_->getActiveMode(), ap::AutopilotMode::NONE);
}

TEST_F(MCPModeInputTest, SyncPreservesUnavailableTargetsAndAppliesSelectedZeroHeading) {
    panel_->setSelectedHeading(225);
    panel_->setSelectedAltitude(18000);
    panel_->setSelectedVerticalSpeed(900);
    panel_->update(0.02);

    EXPECT_EQ(panel_->getState().selected_heading.load(), 225);
    EXPECT_EQ(panel_->getState().selected_altitude.load(), 18000U);
    EXPECT_EQ(panel_->getState().selected_vertical_speed.load(), 900);

    pilot_interfaces::MCPModeRequest request;
    request.requested_mode = ap::AutopilotMode::HEADING_HOLD;
    request.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    request.target_heading_deg = 45;
    ASSERT_TRUE(panel_->enqueueModeRequest(request));
    panel_->update(0.02);
    EXPECT_DOUBLE_EQ(
        autopilot_->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 45.0);
    EXPECT_EQ(panel_->getState().selected_heading.load(), 45U);

    request.target_heading_deg = 0;
    ASSERT_TRUE(panel_->enqueueModeRequest(request));
    panel_->update(0.02);

    EXPECT_EQ(panel_->getState().selected_heading.load(), 0U);
    EXPECT_EQ(panel_->getState().selected_altitude.load(), 18000U);
    EXPECT_EQ(panel_->getState().selected_vertical_speed.load(), 900);
}

TEST(MCPModeInputIntegrationTest, ARINC664RequestActivatesMCPModePath) {
    RecordProperty("requirements", "IR-AFDM-01 FR-AFDM-01 PR-AFDM-01");
    auto autopilot = createAutopilot();
    ASSERT_EQ(autopilot->initialize(), ap::StatusCode::OK);

    auto hal_unique = autopilot::hal::create_afdx_hal("");
    ASSERT_NE(hal_unique, nullptr);
    ASSERT_EQ(hal_unique->initialize(), autopilot::hal::HALStatusCode::SUCCESS);
    auto hal = std::shared_ptr<autopilot::hal::AFDXHAL>(
        hal_unique.release(), [](autopilot::hal::AFDXHAL* interface) {
            interface->deinitialize();
            delete interface;
        });

    auto driver = std::shared_ptr<ap::ARINC664DisplayDriver>(
        ap::createARINC664DisplayDriver());
    ASSERT_NE(driver, nullptr);
    ASSERT_EQ(driver->initialize(ap::ARINC664DisplayConfig{}, hal), ap::StatusCode::SUCCESS);

    pilot_interfaces::CockpitDisplayCoordinator coordinator;
    coordinator.initialize(autopilot.get(), nullptr, nullptr, nullptr,
                           nullptr, nullptr, nullptr, nullptr);
    ASSERT_TRUE(coordinator.connectMCPInputDriver(driver));
    ASSERT_EQ(driver->start(), ap::StatusCode::SUCCESS);

    ASSERT_EQ(autopilot->updateScheduledInputSnapshot(
                  measuredState(ap::FlightPhase::CRUISE), {}), ap::StatusCode::OK);
    ap::ModeSelectRequestPayload request{};
    request.requested_mode = 1;
    request.target_type = 1;
    request.action = 0;
    request.target_altitude_ft = 18000;
    request.timestamp_ms = steadyTimeMs();

    const auto first_result = driver->deserializeMessage(
        createModeRequestMessage(request, 1, 9));
    ASSERT_TRUE(first_result.crc_valid);
    ASSERT_TRUE(first_result.sequence_valid);
    coordinator.getMCP()->update(0.02);
    EXPECT_EQ(autopilot->getActiveMode(), ap::AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot->getModeTarget(ap::AutopilotMode::ALTITUDE_HOLD), 18000.0);

    request.requested_mode = 2;
    request.target_type = 0;
    request.target_heading_deg = 300;
    request.timestamp_ms = steadyTimeMs();
    const auto duplicate_result = driver->deserializeMessage(
        createModeRequestMessage(request, 1, 9));
    ASSERT_TRUE(duplicate_result.crc_valid);
    EXPECT_FALSE(duplicate_result.sequence_valid);
    coordinator.getMCP()->update(0.02);
    EXPECT_EQ(autopilot->getActiveMode(), ap::AutopilotMode::ALTITUDE_HOLD);

    request.timestamp_ms = steadyTimeMs();
    const auto next_result = driver->deserializeMessage(
        createModeRequestMessage(request, 2, 9));
    ASSERT_TRUE(next_result.crc_valid);
    ASSERT_TRUE(next_result.sequence_valid);
    coordinator.getMCP()->update(0.02);
    EXPECT_EQ(autopilot->getActiveMode(), ap::AutopilotMode::HEADING_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 300.0);
    EXPECT_EQ(coordinator.getMCP()->getState().selected_heading.load(), 300);

    ASSERT_EQ(autopilot->updateScheduledInputSnapshot(
                  measuredState(ap::FlightPhase::APPROACH), {}), ap::StatusCode::OK);
    ap::ModeSelectRequestPayload approach_request{};
    approach_request.requested_mode = 3;
    approach_request.target_type = 2;
    approach_request.action = 0;
    approach_request.target_altitude_ft = 8000;
    approach_request.target_heading_deg = 240;
    approach_request.timestamp_ms = steadyTimeMs();
    ASSERT_TRUE(driver->deserializeMessage(
        createModeRequestMessage(approach_request, 3, 9)).sequence_valid);
    coordinator.getMCP()->update(0.02);
    EXPECT_DOUBLE_EQ(
        autopilot->getModeTarget(ap::AutopilotMode::APPROACH), 8000.0);
    EXPECT_DOUBLE_EQ(
        autopilot->getModeTarget(ap::AutopilotMode::HEADING_HOLD), 240.0);

    ASSERT_EQ(autopilot->disengage(), ap::StatusCode::OK);
    ASSERT_EQ(autopilot->updateScheduledInputSnapshot(
                  measuredState(ap::FlightPhase::CRUISE), {}), ap::StatusCode::OK);
    ap::ModeSelectRequestPayload high_priority_request{};
    high_priority_request.requested_mode = 1;
    high_priority_request.target_type = 1;
    high_priority_request.target_altitude_ft = 17000;
    high_priority_request.priority = 9;
    high_priority_request.timestamp_ms = steadyTimeMs() - 40;
    ASSERT_TRUE(driver->deserializeMessage(
        createModeRequestMessage(high_priority_request, 4, 9)).sequence_valid);

    ap::ModeSelectRequestPayload low_priority_request{};
    low_priority_request.requested_mode = 2;
    low_priority_request.target_type = 0;
    low_priority_request.target_heading_deg = 110;
    low_priority_request.priority = 2;
    low_priority_request.timestamp_ms = steadyTimeMs() - 5;
    ASSERT_TRUE(driver->deserializeMessage(
        createModeRequestMessage(low_priority_request, 5, 9)).sequence_valid);
    coordinator.getMCP()->update(0.02);
    EXPECT_EQ(autopilot->getActiveMode(), ap::AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(
        autopilot->getModeTarget(ap::AutopilotMode::ALTITUDE_HOLD), 17000.0);

    ap::ModeSelectRequestPayload stale_request{};
    stale_request.requested_mode = 2;
    stale_request.target_type = 0;
    stale_request.target_heading_deg = 90;
    stale_request.timestamp_ms = steadyTimeMs() - 1001;
    ASSERT_TRUE(driver->deserializeMessage(
        createModeRequestMessage(stale_request, 6, 9)).sequence_valid);
    coordinator.getMCP()->update(0.02);
    EXPECT_EQ(autopilot->getActiveMode(), ap::AutopilotMode::ALTITUDE_HOLD);

    ap::ModeSelectRequestPayload future_request = stale_request;
    future_request.target_heading_deg = 80;
    future_request.timestamp_ms = steadyTimeMs() + 10000;
    ASSERT_TRUE(driver->deserializeMessage(
        createModeRequestMessage(future_request, 7, 9)).sequence_valid);
    coordinator.getMCP()->update(0.02);
    EXPECT_EQ(autopilot->getActiveMode(), ap::AutopilotMode::ALTITUDE_HOLD);

    EXPECT_EQ(driver->stop(), ap::StatusCode::SUCCESS);
    coordinator.disconnectMCPInputDriver();
    EXPECT_EQ(driver->shutdown(), ap::StatusCode::SUCCESS);
}

}
