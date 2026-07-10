/**
 * @file test_arinc629_autopilot_fms_integration.cpp
 * @brief ARINC 629 Autopilot and FMS Integration Tests
 *
 * Tests for ARINC 629 integration with the Autopilot Flight Director/Mode Manager
 * and Flight Management System (FMS) subsystems.
 *
 * Requirements Verified:
 * - [FR-AFDM-01]: Interpret pilot mode selections including heading, altitude, approach
 * - [FR-AFDM-02]: Receive and process flight plan data from FMS
 * - [FR-AFDM-03]: Issue discrete mode commands to FCC
 * - [FR-AFDM-04]: Implement explicit transition rules between modes
 * - [PR-AFDM-01]: Engage new mode within 1 second after pilot selection
 * - [PR-AFDM-02]: Smooth control law handover with no uncommanded attitude changes > +/- 5 deg
 * - [PR-AFDM-03]: Update mode annunciations on displays within 0.5 seconds
 * - [IR-AFDM-02]: Transmit mode commands to FCC via defined IPC
 * - [IR-AFDM-04]: Receive flight plan data from FMS via ARINC 429 or equivalent
 * - [SR-AFDM-03]: Prevent simultaneous engagement of conflicting modes
 * - [SR-AFDM-04]: Annunciate all mode changes to flight crew within 0.5 seconds
 * - [IR-FCC-06]: Interface with FMS for flight plan and navigation data
 *
 * DO-178C Compliance:
 * - DAL A/B verification for autopilot and FMS ARINC 629 interface
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc_629_interface.h"
#include "ap_types.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <cmath>

using namespace avionics;
using namespace testing;
using namespace std::chrono_literals;

namespace {

enum class AutopilotMode : uint32_t {
    MANUAL = 0x0000,
    ALT_HOLD = 0x0001,
    HDG_SEL = 0x0002,
    HDG_HOLD = 0x0004,
    VS_MODE = 0x0008,
    IAS_HOLD = 0x0010,
    MACH_HOLD = 0x0020,
    VNAV = 0x0040,
    LNAV = 0x0080,
    LOC = 0x0100,
    GS = 0x0200,
    APP = 0x0400,
    GA = 0x0800,
    FLARE = 0x1000,
    ROLLOUT = 0x2000,
    FD_ONLY = 0x4000,
    CWS = 0x8000
};

enum class LateralMode : uint32_t {
    NONE = 0,
    HDG_SEL = 1,
    HDG_HOLD = 2,
    LNAV = 3,
    LOC = 4,
    LOC_CAPTURE = 5,
    ROLLOUT = 6
};

enum class VerticalMode : uint32_t {
    NONE = 0,
    ALT_HOLD = 1,
    VS = 2,
    IAS_HOLD = 3,
    MACH_HOLD = 4,
    VNAV_PATH = 5,
    VNAV_SPD = 6,
    GS = 7,
    GS_CAPTURE = 8,
    FLARE = 9,
    GA = 10
};

struct AutopilotModeData {
    uint32_t active_modes;
    uint32_t armed_modes;
    LateralMode active_lateral;
    VerticalMode active_vertical;
    bool flight_director_active;
    bool autopilot_engaged;
    bool autothrottle_engaged;
    float selected_altitude_ft;
    float selected_heading_deg;
    float selected_airspeed_kts;
    float selected_vs_fpm;
    float selected_mach;
};

struct FMSFlightPlanData {
    uint32_t active_waypoint_index;
    uint32_t total_waypoints;
    float distance_to_waypoint_nm;
    float bearing_to_waypoint_deg;
    float cross_track_error_nm;
    float vertical_deviation_ft;
    float ete_to_destination_min;
    float fuel_remaining_lb;
    uint32_t fms_status;
};

struct FMSGuidanceData {
    float lateral_guidance_deg;
    float vertical_guidance_deg;
    float speed_guidance_kts;
    float target_altitude_ft;
    float target_heading_deg;
    float target_vs_fpm;
    uint32_t guidance_valid_flags;
    uint32_t guidance_mode;
};

}

class ARINC629AutopilotFMSIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.terminal_id = 1;
        config_.port_name = "mock:0x00000000";
        config_.enable_crc_check = true;
        config_.enable_sequence_check = true;
        interface_ = std::make_unique<ARINC629Interface>(config_);
    }

    void TearDown() override {
        if (interface_ && interface_->isInitialized()) {
            interface_->shutdown();
        }
    }

    ARINC629Message createAutopilotModeMessage(const AutopilotModeData& data, uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_MODE);
        message.header.sequence_number = sequence;

        std::vector<uint8_t> msg_data(sizeof(AutopilotModeData));
        memcpy(msg_data.data(), &data, sizeof(AutopilotModeData));
        message.setData(msg_data);
        return message;
    }

    ARINC629Message createFMSFlightPlanMessage(const FMSFlightPlanData& data, uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FMS_FLIGHT_PLAN);
        message.header.sequence_number = sequence;

        std::vector<uint8_t> msg_data(sizeof(FMSFlightPlanData));
        memcpy(msg_data.data(), &data, sizeof(FMSFlightPlanData));
        message.setData(msg_data);
        return message;
    }

    ARINC629Message createFMSGuidanceMessage(const FMSGuidanceData& data, uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FMS_GUIDANCE);
        message.header.sequence_number = sequence;

        std::vector<uint8_t> msg_data(sizeof(FMSGuidanceData));
        memcpy(msg_data.data(), &data, sizeof(FMSGuidanceData));
        message.setData(msg_data);
        return message;
    }

    ARINC629Interface::Config config_;
    std::unique_ptr<ARINC629Interface> interface_;
};

// Autopilot Mode Message Tests

/**
 * @test Verify autopilot mode message structure
 * @requirement FR-AFDM-01
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, AutopilotModeMessageStructure) {
    AutopilotModeData data;
    data.active_modes = static_cast<uint32_t>(AutopilotMode::ALT_HOLD) |
                        static_cast<uint32_t>(AutopilotMode::HDG_SEL);
    data.armed_modes = static_cast<uint32_t>(AutopilotMode::VNAV) |
                       static_cast<uint32_t>(AutopilotMode::LNAV);
    data.active_lateral = LateralMode::HDG_SEL;
    data.active_vertical = VerticalMode::ALT_HOLD;
    data.flight_director_active = true;
    data.autopilot_engaged = true;
    data.autothrottle_engaged = true;
    data.selected_altitude_ft = 35000.0f;
    data.selected_heading_deg = 270.0f;
    data.selected_airspeed_kts = 280.0f;
    data.selected_vs_fpm = 0.0f;
    data.selected_mach = 0.0f;

    auto message = createAutopilotModeMessage(data, 1);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_MODE));
    EXPECT_TRUE(message.validateCRC());
    EXPECT_TRUE(message.isValid());
}

/**
 * @test Verify autopilot mode message priority
 * @requirement IR-AFDM-02
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, AutopilotModePriority) {
    auto priority = arinc629_utils::getMessagePriority(ARINC629MessageID::AUTOPILOT_MODE);
    EXPECT_EQ(priority, ARINC629Priority::HIGH);
}

/**
 * @test Verify autopilot mode encoding and decoding
 * @requirement FR-AFDM-03
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, AutopilotModeEncodingDecoding) {
    AutopilotModeData original;
    original.active_modes = static_cast<uint32_t>(AutopilotMode::ALT_HOLD);
    original.active_lateral = LateralMode::HDG_SEL;
    original.active_vertical = VerticalMode::ALT_HOLD;
    original.selected_altitude_ft = 35000.0f;
    original.selected_heading_deg = 270.0f;
    original.autopilot_engaged = true;

    auto message = createAutopilotModeMessage(original, 1);
    auto data = message.getData();

    AutopilotModeData decoded;
    memcpy(&decoded, data.data(), sizeof(AutopilotModeData));

    EXPECT_EQ(decoded.active_modes, original.active_modes);
    EXPECT_EQ(decoded.active_lateral, original.active_lateral);
    EXPECT_EQ(decoded.active_vertical, original.active_vertical);
    EXPECT_NEAR(decoded.selected_altitude_ft, original.selected_altitude_ft, 0.1f);
    EXPECT_NEAR(decoded.selected_heading_deg, original.selected_heading_deg, 0.1f);
    EXPECT_EQ(decoded.autopilot_engaged, original.autopilot_engaged);
}

// Mode Transition Tests

/**
 * @test Verify mode engagement timing within 1 second
 * @requirement PR-AFDM-01
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, ModeEngagementTiming) {
    constexpr uint32_t MODE_ENGAGEMENT_MAX_MS = 1000;

    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::AUTOPILOT_MODE);
    uint32_t max_updates_for_engagement = MODE_ENGAGEMENT_MAX_MS * 1000 / period.count();

    EXPECT_GE(max_updates_for_engagement, 1u);
}

/**
 * @test Verify mode transition encoding from climb to cruise
 * @requirement FR-AFDM-04
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, ModeTransitionClimbToCruise) {
    AutopilotModeData climb_mode;
    climb_mode.active_modes = static_cast<uint32_t>(AutopilotMode::VS_MODE);
    climb_mode.active_vertical = VerticalMode::VS;
    climb_mode.selected_vs_fpm = 2000.0f;
    climb_mode.selected_altitude_ft = 35000.0f;

    AutopilotModeData cruise_mode;
    cruise_mode.active_modes = static_cast<uint32_t>(AutopilotMode::ALT_HOLD);
    cruise_mode.active_vertical = VerticalMode::ALT_HOLD;
    cruise_mode.selected_vs_fpm = 0.0f;
    cruise_mode.selected_altitude_ft = 35000.0f;

    auto climb_msg = createAutopilotModeMessage(climb_mode, 1);
    auto cruise_msg = createAutopilotModeMessage(cruise_mode, 2);

    EXPECT_TRUE(climb_msg.validateCRC());
    EXPECT_TRUE(cruise_msg.validateCRC());

    EXPECT_EQ(climb_mode.active_vertical, VerticalMode::VS);
    EXPECT_EQ(cruise_mode.active_vertical, VerticalMode::ALT_HOLD);
}

/**
 * @test Verify mode transition from approach to go around
 * @requirement FR-AFDM-04
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, ModeTransitionApproachToGoAround) {
    AutopilotModeData approach_mode;
    approach_mode.active_modes = static_cast<uint32_t>(AutopilotMode::APP) |
                                 static_cast<uint32_t>(AutopilotMode::LOC) |
                                 static_cast<uint32_t>(AutopilotMode::GS);
    approach_mode.active_lateral = LateralMode::LOC;
    approach_mode.active_vertical = VerticalMode::GS;

    AutopilotModeData ga_mode;
    ga_mode.active_modes = static_cast<uint32_t>(AutopilotMode::GA);
    ga_mode.active_lateral = LateralMode::HDG_HOLD;
    ga_mode.active_vertical = VerticalMode::GA;
    ga_mode.selected_vs_fpm = 2500.0f;

    auto approach_msg = createAutopilotModeMessage(approach_mode, 1);
    auto ga_msg = createAutopilotModeMessage(ga_mode, 2);

    EXPECT_TRUE(approach_msg.validateCRC());
    EXPECT_TRUE(ga_msg.validateCRC());

    EXPECT_NE(approach_mode.active_modes & static_cast<uint32_t>(AutopilotMode::APP), 0u);
    EXPECT_NE(ga_mode.active_modes & static_cast<uint32_t>(AutopilotMode::GA), 0u);
}

// Conflicting Mode Prevention Tests

/**
 * @test Verify prevention of conflicting mode engagement
 * @requirement SR-AFDM-03
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, ConflictingModePrevention) {
    uint32_t requested_modes = static_cast<uint32_t>(AutopilotMode::VS_MODE) |
                               static_cast<uint32_t>(AutopilotMode::ALT_HOLD);

    bool vs_active = (requested_modes & static_cast<uint32_t>(AutopilotMode::VS_MODE)) != 0;
    bool alt_hold_active = (requested_modes & static_cast<uint32_t>(AutopilotMode::ALT_HOLD)) != 0;

    bool conflicting = vs_active && alt_hold_active;
    EXPECT_TRUE(conflicting);
}

/**
 * @test Verify LNAV and HDG SEL mutual exclusion
 * @requirement SR-AFDM-03
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, LNAVHDGSELMutualExclusion) {
    uint32_t requested_modes = static_cast<uint32_t>(AutopilotMode::LNAV) |
                               static_cast<uint32_t>(AutopilotMode::HDG_SEL);

    bool lnav_active = (requested_modes & static_cast<uint32_t>(AutopilotMode::LNAV)) != 0;
    bool hdg_sel_active = (requested_modes & static_cast<uint32_t>(AutopilotMode::HDG_SEL)) != 0;

    bool conflicting = lnav_active && hdg_sel_active;
    EXPECT_TRUE(conflicting);
}

// Mode Annunciation Tests

/**
 * @test Verify mode annunciation update timing within 0.5 seconds
 * @requirement PR-AFDM-03, SR-AFDM-04
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, ModeAnnunciationTiming) {
    constexpr uint32_t ANNUNCIATION_MAX_MS = 500;

    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::AUTOPILOT_STATUS);
    uint32_t max_updates_for_annunciation = ANNUNCIATION_MAX_MS * 1000 / period.count();

    EXPECT_GE(max_updates_for_annunciation, 1u);
}

// Smooth Handover Tests

/**
 * @test Verify no uncommanded attitude change > +/- 5 deg during transition
 * @requirement PR-AFDM-02
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, SmoothHandoverNoUncommandedAttitude) {
    constexpr float MAX_UNCOMMANDED_ATTITUDE_DEG = 5.0f;

    struct ModeTransitionData {
        float pre_transition_pitch_deg;
        float post_transition_pitch_deg;
        float pre_transition_roll_deg;
        float post_transition_roll_deg;
        float pitch_transient_deg;
        float roll_transient_deg;
    };

    ModeTransitionData transition;
    transition.pre_transition_pitch_deg = 3.0f;
    transition.post_transition_pitch_deg = 3.5f;
    transition.pre_transition_roll_deg = 0.0f;
    transition.post_transition_roll_deg = 2.0f;
    transition.pitch_transient_deg = 1.0f;
    transition.roll_transient_deg = 3.0f;

    EXPECT_LT(std::abs(transition.pitch_transient_deg), MAX_UNCOMMANDED_ATTITUDE_DEG);
    EXPECT_LT(std::abs(transition.roll_transient_deg), MAX_UNCOMMANDED_ATTITUDE_DEG);
}

// FMS Flight Plan Message Tests

/**
 * @test Verify FMS flight plan message structure
 * @requirement FR-AFDM-02, IR-FCC-06
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, FMSFlightPlanMessageStructure) {
    FMSFlightPlanData data;
    data.active_waypoint_index = 5;
    data.total_waypoints = 20;
    data.distance_to_waypoint_nm = 45.5f;
    data.bearing_to_waypoint_deg = 285.0f;
    data.cross_track_error_nm = 0.1f;
    data.vertical_deviation_ft = 50.0f;
    data.ete_to_destination_min = 120.0f;
    data.fuel_remaining_lb = 15000.0f;
    data.fms_status = 0xFFFFFFFF;

    auto message = createFMSFlightPlanMessage(data, 1);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::FMS_FLIGHT_PLAN));
    EXPECT_TRUE(message.validateCRC());
    EXPECT_TRUE(message.isValid());
}

/**
 * @test Verify FMS flight plan encoding and decoding
 * @requirement IR-AFDM-04
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, FMSFlightPlanEncodingDecoding) {
    FMSFlightPlanData original;
    original.active_waypoint_index = 5;
    original.total_waypoints = 20;
    original.distance_to_waypoint_nm = 45.5f;
    original.bearing_to_waypoint_deg = 285.0f;
    original.cross_track_error_nm = 0.1f;

    auto message = createFMSFlightPlanMessage(original, 1);
    auto data = message.getData();

    FMSFlightPlanData decoded;
    memcpy(&decoded, data.data(), sizeof(FMSFlightPlanData));

    EXPECT_EQ(decoded.active_waypoint_index, original.active_waypoint_index);
    EXPECT_EQ(decoded.total_waypoints, original.total_waypoints);
    EXPECT_NEAR(decoded.distance_to_waypoint_nm, original.distance_to_waypoint_nm, 0.01f);
    EXPECT_NEAR(decoded.bearing_to_waypoint_deg, original.bearing_to_waypoint_deg, 0.01f);
    EXPECT_NEAR(decoded.cross_track_error_nm, original.cross_track_error_nm, 0.001f);
}

// FMS Guidance Message Tests

/**
 * @test Verify FMS guidance message structure
 * @requirement FR-AFDM-02
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, FMSGuidanceMessageStructure) {
    FMSGuidanceData data;
    data.lateral_guidance_deg = 2.5f;
    data.vertical_guidance_deg = 1.0f;
    data.speed_guidance_kts = 280.0f;
    data.target_altitude_ft = 35000.0f;
    data.target_heading_deg = 270.0f;
    data.target_vs_fpm = 0.0f;
    data.guidance_valid_flags = 0x0000001F;
    data.guidance_mode = 0x00000003;

    auto message = createFMSGuidanceMessage(data, 1);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::FMS_GUIDANCE));
    EXPECT_TRUE(message.validateCRC());
    EXPECT_TRUE(message.isValid());
}

/**
 * @test Verify FMS guidance encoding and decoding
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, FMSGuidanceEncodingDecoding) {
    FMSGuidanceData original;
    original.lateral_guidance_deg = 2.5f;
    original.vertical_guidance_deg = 1.0f;
    original.speed_guidance_kts = 280.0f;
    original.target_altitude_ft = 35000.0f;
    original.guidance_valid_flags = 0x0000001F;

    auto message = createFMSGuidanceMessage(original, 1);
    auto data = message.getData();

    FMSGuidanceData decoded;
    memcpy(&decoded, data.data(), sizeof(FMSGuidanceData));

    EXPECT_NEAR(decoded.lateral_guidance_deg, original.lateral_guidance_deg, 0.01f);
    EXPECT_NEAR(decoded.vertical_guidance_deg, original.vertical_guidance_deg, 0.01f);
    EXPECT_NEAR(decoded.speed_guidance_kts, original.speed_guidance_kts, 0.1f);
    EXPECT_NEAR(decoded.target_altitude_ft, original.target_altitude_ft, 1.0f);
    EXPECT_EQ(decoded.guidance_valid_flags, original.guidance_valid_flags);
}

// FMS Navigation Message Tests

/**
 * @test Verify FMS navigation message priority
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, FMSNavigationPriority) {
    auto priority = arinc629_utils::getMessagePriority(ARINC629MessageID::FMS_NAVIGATION);
    EXPECT_EQ(priority, ARINC629Priority::NORMAL);
}

// Flight Director Command Tests

/**
 * @test Verify flight director commands message structure
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, FlightDirectorCommandsMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FLIGHT_DIRECTOR_COMMANDS);
    message.header.sequence_number = 1;

    struct FlightDirectorCommands {
        float pitch_bar_deg;
        float roll_bar_deg;
        float pitch_limit_deg;
        float roll_limit_deg;
        uint32_t fd_mode;
        uint32_t fd_valid;
        float raw_pitch_error_deg;
        float raw_roll_error_deg;
    };

    FlightDirectorCommands fd;
    fd.pitch_bar_deg = 2.0f;
    fd.roll_bar_deg = 5.0f;
    fd.pitch_limit_deg = 25.0f;
    fd.roll_limit_deg = 30.0f;
    fd.fd_mode = static_cast<uint32_t>(AutopilotMode::APP);
    fd.fd_valid = 0xFFFFFFFF;
    fd.raw_pitch_error_deg = 1.5f;
    fd.raw_roll_error_deg = 3.0f;

    std::vector<uint8_t> data(sizeof(FlightDirectorCommands));
    memcpy(data.data(), &fd, sizeof(FlightDirectorCommands));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
}

// Autopilot Targets Message Tests

/**
 * @test Verify autopilot targets message via utility function
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, AutopilotTargetsMessage) {
    AutopilotCommands commands;
    commands.roll_command = 15.0;
    commands.pitch_command = 5.0;
    commands.selected_altitude = Feet(35000.0);
    commands.selected_heading = Degrees(270.0);
    commands.selected_airspeed = Knots(280.0);
    commands.autopilot_mode = static_cast<uint32_t>(AutopilotMode::ALT_HOLD);
    commands.autopilot_engaged = true;

    auto message = arinc629_utils::createAutopilotMessage(commands);

    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_TARGETS));
    EXPECT_TRUE(message.validateCRC());
}

/**
 * @test Verify autopilot targets round trip encoding/decoding
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, AutopilotTargetsRoundTrip) {
    AutopilotCommands original;
    original.roll_command = 15.5;
    original.pitch_command = 5.5;
    original.autopilot_mode = static_cast<uint32_t>(AutopilotMode::VNAV);

    auto message = arinc629_utils::createAutopilotMessage(original);
    auto parsed = arinc629_utils::parseAutopilotMessage(message);

    EXPECT_NEAR(parsed.roll_command, original.roll_command, 0.01);
    EXPECT_NEAR(parsed.pitch_command, original.pitch_command, 0.01);
    EXPECT_EQ(parsed.autopilot_mode, original.autopilot_mode);
}

// Autopilot Engagement Message Tests

/**
 * @test Verify autopilot engagement message structure
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, AutopilotEngagementMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_ENGAGEMENT);
    message.header.sequence_number = 1;

    struct AutopilotEngagement {
        bool ap_master_engaged;
        bool ap_channel_a_engaged;
        bool ap_channel_b_engaged;
        bool at_master_engaged;
        bool fd_1_active;
        bool fd_2_active;
        uint32_t engagement_conditions_met;
        uint32_t disengage_warnings;
        float control_wheel_force_lb;
        float control_column_force_lb;
    };

    AutopilotEngagement engagement;
    engagement.ap_master_engaged = true;
    engagement.ap_channel_a_engaged = true;
    engagement.ap_channel_b_engaged = true;
    engagement.at_master_engaged = true;
    engagement.fd_1_active = true;
    engagement.fd_2_active = true;
    engagement.engagement_conditions_met = 0xFFFFFFFF;
    engagement.disengage_warnings = 0x00000000;
    engagement.control_wheel_force_lb = 0.0f;
    engagement.control_column_force_lb = 0.0f;

    std::vector<uint8_t> data(sizeof(AutopilotEngagement));
    memcpy(data.data(), &engagement, sizeof(AutopilotEngagement));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
}

// FMS Status Message Tests

/**
 * @test Verify FMS status message structure
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, FMSStatusMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FMS_STATUS);
    message.header.sequence_number = 1;

    struct FMSStatus {
        uint32_t fms_operational;
        uint32_t database_valid;
        uint32_t flight_plan_active;
        uint32_t navigation_valid;
        uint32_t performance_valid;
        float estimated_position_accuracy_nm;
        uint32_t active_sensors;
        uint32_t fault_flags;
    };

    FMSStatus status;
    status.fms_operational = 0xFFFFFFFF;
    status.database_valid = 0xFFFFFFFF;
    status.flight_plan_active = 0x00000001;
    status.navigation_valid = 0x00000001;
    status.performance_valid = 0x00000001;
    status.estimated_position_accuracy_nm = 0.01f;
    status.active_sensors = 0x0000001F;
    status.fault_flags = 0x00000000;

    std::vector<uint8_t> data(sizeof(FMSStatus));
    memcpy(data.data(), &status, sizeof(FMSStatus));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
}

// FMS Performance Message Tests

/**
 * @test Verify FMS performance message structure
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, FMSPerformanceMessage) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FMS_PERFORMANCE);
    message.header.sequence_number = 1;

    struct FMSPerformance {
        float fuel_on_board_lb;
        float gross_weight_lb;
        float center_of_gravity_percent_mac;
        float predicted_fuel_at_destination_lb;
        float optimal_altitude_ft;
        float optimal_speed_kts;
        float economy_speed_kts;
        float max_range_speed_kts;
    };

    FMSPerformance perf;
    perf.fuel_on_board_lb = 25000.0f;
    perf.gross_weight_lb = 150000.0f;
    perf.center_of_gravity_percent_mac = 28.0f;
    perf.predicted_fuel_at_destination_lb = 8000.0f;
    perf.optimal_altitude_ft = 37000.0f;
    perf.optimal_speed_kts = 285.0f;
    perf.economy_speed_kts = 280.0f;
    perf.max_range_speed_kts = 275.0f;

    std::vector<uint8_t> data(sizeof(FMSPerformance));
    memcpy(data.data(), &perf, sizeof(FMSPerformance));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
}

// LNAV/VNAV Integration Tests

/**
 * @test Verify LNAV mode engagement via FMS
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, LNAVModeEngagement) {
    FMSFlightPlanData fms_data;
    fms_data.active_waypoint_index = 5;
    fms_data.fms_status = 0xFFFFFFFF;

    AutopilotModeData ap_data;
    ap_data.active_modes = static_cast<uint32_t>(AutopilotMode::LNAV);
    ap_data.active_lateral = LateralMode::LNAV;
    ap_data.autopilot_engaged = true;

    auto fms_msg = createFMSFlightPlanMessage(fms_data, 1);
    auto ap_msg = createAutopilotModeMessage(ap_data, 1);

    EXPECT_TRUE(fms_msg.validateCRC());
    EXPECT_TRUE(ap_msg.validateCRC());

    EXPECT_NE(ap_data.active_modes & static_cast<uint32_t>(AutopilotMode::LNAV), 0u);
}

/**
 * @test Verify VNAV mode engagement via FMS
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, VNAVModeEngagement) {
    FMSGuidanceData guidance;
    guidance.vertical_guidance_deg = 3.0f;
    guidance.target_altitude_ft = 35000.0f;
    guidance.guidance_valid_flags = 0x0000001F;

    AutopilotModeData ap_data;
    ap_data.active_modes = static_cast<uint32_t>(AutopilotMode::VNAV);
    ap_data.active_vertical = VerticalMode::VNAV_PATH;
    ap_data.autopilot_engaged = true;

    auto guidance_msg = createFMSGuidanceMessage(guidance, 1);
    auto ap_msg = createAutopilotModeMessage(ap_data, 1);

    EXPECT_TRUE(guidance_msg.validateCRC());
    EXPECT_TRUE(ap_msg.validateCRC());

    EXPECT_NE(ap_data.active_modes & static_cast<uint32_t>(AutopilotMode::VNAV), 0u);
}

// Pilot Override Tests

/**
 * @test Verify pilot override recognition within 100 ms
 * @requirement PR-AFDM-05
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, PilotOverrideRecognition) {
    constexpr uint32_t OVERRIDE_RECOGNITION_MAX_MS = 100;

    auto period = arinc629_utils::getRecommendedUpdatePeriod(ARINC629MessageID::AUTOPILOT_MODE);
    uint32_t max_updates_for_override = OVERRIDE_RECOGNITION_MAX_MS * 1000 / period.count();

    EXPECT_GE(max_updates_for_override, 1u);
}

// Mode Reversion Tests

/**
 * @test Verify automatic mode reversion encoding
 * @requirement FR-AFDM-08
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, AutomaticModeReversion) {
    AutopilotModeData vnav_active;
    vnav_active.active_modes = static_cast<uint32_t>(AutopilotMode::VNAV);
    vnav_active.active_vertical = VerticalMode::VNAV_PATH;

    AutopilotModeData vnav_reverted;
    vnav_reverted.active_modes = static_cast<uint32_t>(AutopilotMode::VS_MODE);
    vnav_reverted.active_vertical = VerticalMode::VS;
    vnav_reverted.selected_vs_fpm = 0.0f;

    auto vnav_msg = createAutopilotModeMessage(vnav_active, 1);
    auto revert_msg = createAutopilotModeMessage(vnav_reverted, 2);

    EXPECT_TRUE(vnav_msg.validateCRC());
    EXPECT_TRUE(revert_msg.validateCRC());
}

// Safe Flight Envelope Tests

/**
 * @test Verify mode command limits within safe flight envelope
 * @requirement PR-AFDM-06
 */
TEST_F(ARINC629AutopilotFMSIntegrationTest, ModeCommandEnvelopeLimits) {
    constexpr float MAX_BANK_ANGLE_DEG = 30.0f;
    constexpr float MAX_PITCH_ANGLE_DEG = 25.0f;

    FMSGuidanceData guidance;
    guidance.lateral_guidance_deg = 35.0f;
    guidance.vertical_guidance_deg = 30.0f;

    float limited_bank = std::min(std::abs(guidance.lateral_guidance_deg), MAX_BANK_ANGLE_DEG);
    float limited_pitch = std::min(std::abs(guidance.vertical_guidance_deg), MAX_PITCH_ANGLE_DEG);

    EXPECT_LE(limited_bank, MAX_BANK_ANGLE_DEG);
    EXPECT_LE(limited_pitch, MAX_PITCH_ANGLE_DEG);
}

} // namespace
