#include <gtest/gtest.h>
#include "afdm_fcc_command_interface.h"
#include "autopilot_flight_director.h"
#include "mode_annunciation_timing_validator.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include "autopilot_flight_director_test_support.h"
#include <chrono>
#include <limits>
#include <memory>
#include <thread>

namespace ap {
namespace test {

TEST(FMSDirectorStartup, OnlyRequestedDisplaysAreTimedBeforeFirstPilotInput) {
    RecordProperty("requirements", "FR-FCC-02 PR-AFDM-03 SR-AFDM-04 VR-AFDM-03");
    AircraftConfiguration config;
    auto fms = std::make_shared<FMSInterface>(config);
    auto database = std::make_shared<NavigationDatabaseManager>(config);
    ASSERT_EQ(fms->initialize(), StatusCode::OK);
    ASSERT_EQ(database->initialize(), StatusCode::OK);
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initializeFMSIntegration(fms, database), StatusCode::OK);
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    auto& manager = director.getAnnunciationManager();
    ASSERT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_TRUE(director.getModeAnnunciations().empty());
    EXPECT_DOUBLE_EQ(director.getTimingMetrics().at("annunciation_time_ms"), 0.0);
    for (const auto mode : {AutopilotMode::LNAV, AutopilotMode::VNAV, AutopilotMode::LNAV_VNAV}) {
        const auto initial = manager.getModeAnnunciation(mode);
        EXPECT_EQ(initial.mode, mode);
        EXPECT_FALSE(initial.annunciation_pending);
        EXPECT_EQ(initial.update_sequence_number, 0U);
        EXPECT_EQ(initial.timing_event_id, 0U);
    }

    const auto mode = AutopilotMode::LNAV_VNAV;
    std::shared_ptr<AnnunciationDelivery> receipt;
    ASSERT_GT(manager.registerDisplayUpdateCallback(
        [&receipt](const ModeAnnunciation& event, const ModeAnnunciationConfig&) {
            receipt = event.delivery;
            return StatusCode::OK;
        }), 0);
    ASSERT_EQ(manager.requestModeAnnunciation(mode, true, false, AnnunciationPriority::STATUS),
              StatusCode::OK);
    ASSERT_TRUE(manager.getModeAnnunciation(mode).annunciation_pending);
    ASSERT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    ASSERT_NE(receipt, nullptr);
    EXPECT_TRUE(manager.getModeAnnunciation(mode).annunciation_pending);
    const auto presented_at = std::chrono::steady_clock::now();
    ASSERT_TRUE(receipt->confirm(presented_at));
    ASSERT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    const auto displayed = manager.getModeAnnunciation(mode);
    EXPECT_FALSE(displayed.annunciation_pending);
    EXPECT_TRUE(displayed.timing_compliant);
    EXPECT_EQ(displayed.update_sequence_number, 1U);
    EXPECT_GE(displayed.annunciation_display_time, displayed.annunciation_request_time);
    EXPECT_EQ(displayed.annunciation_display_time, presented_at);
    EXPECT_LE(displayed.actual_display_time_ms, 500.0);

    ASSERT_EQ(manager.requestModeAnnunciation(mode, false, false, AnnunciationPriority::STATUS,
              std::chrono::steady_clock::now() - std::chrono::milliseconds(510)),
              StatusCode::OK);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::ERROR_TIMING_VIOLATION);
    const auto late = manager.getModeAnnunciation(mode);
    EXPECT_FALSE(late.annunciation_pending);
    EXPECT_FALSE(late.timing_compliant);
    EXPECT_EQ(late.annunciation_display_time, TimePoint{});
    AnnunciationTimingEvent failure;
    ASSERT_TRUE(manager.getTimingValidator()->getTimingEvent(late.timing_event_id, failure));
    EXPECT_EQ(failure.display_time, TimePoint{});
    EXPECT_GT(failure.elapsed_ms, 500.0);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_TRUE(manager.hasTimingViolations());
}

class FMSGuidanceActivationTest : public ::testing::Test {
protected:
    void SetUp() override {
        fms_ = std::make_shared<FMSInterface>(config_);
        ASSERT_EQ(fms_->initialize(), StatusCode::OK);

        navigation_database_ =
            std::make_shared<NavigationDatabaseManager>(config_);
        ASSERT_EQ(navigation_database_->initialize(), StatusCode::OK);

        autopilot_ = std::make_unique<AutopilotFlightDirector>(config_);
        ASSERT_EQ(autopilot_->initialize(), StatusCode::OK);
        ASSERT_EQ(
            autopilot_->initializeFMSIntegration(fms_, navigation_database_),
            StatusCode::OK);
    }

    FlightPlan createFlightPlan() const {
        FlightPlan plan;
        plan.flight_plan_id = "FMS01";
        plan.departure_airport = "KJFK";
        plan.arrival_airport = "KORF";

        Waypoint first;
        first.identifier = "EAST1";
        first.position = Position(40.0, -73.5, 12000.0, true);
        first.type = WaypointType::INTERSECTION;
        first.leg_type = LegType::DIRECT_TO_FIX;
        first.target_altitude = 12000.0;
        first.altitude_constraint = true;
        plan.waypoints.push_back(first);

        Waypoint second;
        second.identifier = "EAST2";
        second.position = Position(40.0, -73.0, 14000.0, true);
        second.type = WaypointType::INTERSECTION;
        second.leg_type = LegType::TRACK_TO_FIX;
        second.target_altitude = 14000.0;
        second.altitude_constraint = true;
        plan.waypoints.push_back(second);

        plan.active_waypoint_index = 0;
        return plan;
    }

    AircraftState createAircraftState() const {
        AircraftState state;
        state.altitude = 10000.0;
        state.airspeed = 250.0;
        state.ground_speed = 250.0;
        state.heading = 0.0;
        state.track = 0.0;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 0.0;
        state.position.latitude = 40.0;
        state.position.longitude = -74.0;
        state.position.altitude = 10000.0;
        state.flight_phase = FlightPhase::CRUISE;
        state.nav_valid = true;
        state.sensor_validity_flags = 0xFFFF;
        return state;
    }

    AircraftConfiguration config_;
    std::shared_ptr<FMSInterface> fms_;
    std::shared_ptr<NavigationDatabaseManager> navigation_database_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
};

TEST_F(FMSGuidanceActivationTest, LoadedPlanDrivesCoupledFlightDirector) {
    ASSERT_EQ(fms_->loadFlightPlan(createFlightPlan()), StatusCode::OK);
    const AircraftState state = createAircraftState();

    ASSERT_EQ(submitCurrentAircraftState(*autopilot_, state), StatusCode::OK);

    ASSERT_EQ(
        autopilot_->engageMode(AutopilotMode::LNAV_VNAV),
        StatusCode::OK);
    ASSERT_EQ(autopilot_->updateFMSGuidance(state), StatusCode::OK);

    const AutopilotState autopilot_state = autopilot_->getCurrentState();
    const ControlCommands commands =
        autopilot_->generateControlCommands(state, ControlCommands{});

    EXPECT_EQ(autopilot_state.current_mode, AutopilotMode::LNAV_VNAV);
    EXPECT_TRUE(autopilot_state.fd_active);
    EXPECT_TRUE(autopilot_state.flight_director_on);
    EXPECT_GT(autopilot_state.target_heading, 1.0);
    EXPECT_EQ(autopilot_state.target_altitude, 12000.0);
    EXPECT_TRUE(commands.valid);
    EXPECT_TRUE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV));
    EXPECT_EQ(autopilot_->getFMSStatus(), FMSDataValidity::VALID);
}

TEST_F(FMSGuidanceActivationTest, VNAVPublishesValidatedTargetsWithoutReplacingLateralGuidance) {
    RecordProperty("requirements", "FR-FCC-05 IR-FCC-03");
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_EQ(autopilot_->setFCCCommandInterface(link), StatusCode::OK);
    VerticalGuidanceCommand guidance{};
    guidance.active_mode = FMSNavigationMode::LNAV_VNAV;
    guidance.target_altitude = 11500.0;
    guidance.target_vertical_speed = 500.0;
    guidance.guidance_valid = true;
    const auto now = std::chrono::steady_clock::now();
    EXPECT_EQ(autopilot_->setVNAVGuidance(guidance, now), StatusCode::ERROR_INVALID_MODE);

    ASSERT_EQ(fms_->loadFlightPlan(createFlightPlan()), StatusCode::OK);
    const AircraftState state = createAircraftState();
    ASSERT_EQ(submitCurrentAircraftState(*autopilot_, state), StatusCode::OK);
    ASSERT_EQ(autopilot_->engageMode(AutopilotMode::LNAV_VNAV), StatusCode::OK);
    ASSERT_EQ(autopilot_->updateFMSGuidance(state), StatusCode::OK);
    const auto heading = autopilot_->getCurrentState().target_heading;
    ASSERT_GT(heading, 1.0);
    ASSERT_EQ(autopilot_->setVNAVGuidance(guidance, now), StatusCode::OK);
    auto invalid = guidance;
    invalid.target_altitude = 12500.0;
    invalid.target_vertical_speed = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(autopilot_->setVNAVGuidance(invalid, now), StatusCode::ERROR_DATA_INVALID);

    ASSERT_EQ(autopilot_->publishCommandToFCC({}, AutopilotMode::LNAV_VNAV), StatusCode::OK);
    AFDMFCCCommandMessage message;
    ASSERT_EQ(link->peek(message), StatusCode::OK);
    EXPECT_DOUBLE_EQ(message.target_heading_deg, heading);
    EXPECT_DOUBLE_EQ(message.target_altitude_ft, guidance.target_altitude);
    EXPECT_DOUBLE_EQ(message.target_vertical_speed_fpm, guidance.target_vertical_speed);
}

TEST_F(FMSGuidanceActivationTest, GuidanceFailureRevertsToSafeBasicMode) {
    ASSERT_EQ(fms_->loadFlightPlan(createFlightPlan()), StatusCode::OK);
    const AircraftState valid_state = createAircraftState();

    ASSERT_EQ(submitCurrentAircraftState(*autopilot_, valid_state), StatusCode::OK);

    ASSERT_EQ(
        autopilot_->engageMode(AutopilotMode::LNAV_VNAV),
        StatusCode::OK);
    ASSERT_EQ(autopilot_->updateFMSGuidance(valid_state), StatusCode::OK);

    AircraftState invalid_state = valid_state;
    invalid_state.position.latitude = std::numeric_limits<double>::quiet_NaN();

    EXPECT_EQ(
        autopilot_->updateFMSGuidance(invalid_state),
        StatusCode::INVALID_DATA);
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV));
    EXPECT_EQ(autopilot_->getFMSStatus(), FMSDataValidity::INVALID);
}

TEST_F(FMSGuidanceActivationTest, PilotOverrideDisconnectsFMSGuidance) {
    ASSERT_EQ(fms_->loadFlightPlan(createFlightPlan()), StatusCode::OK);
    const AircraftState state = createAircraftState();

    ASSERT_EQ(submitCurrentAircraftState(*autopilot_, state), StatusCode::OK);

    ASSERT_EQ(
        autopilot_->engageMode(AutopilotMode::LNAV_VNAV),
        StatusCode::OK);
    ASSERT_EQ(autopilot_->updateFMSGuidance(state), StatusCode::OK);
    ASSERT_TRUE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV));

    ASSERT_EQ(autopilot_->processPilotOverride(true), StatusCode::OK);
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV));
}

}
}
