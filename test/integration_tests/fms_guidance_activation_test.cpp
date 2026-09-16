#include <gtest/gtest.h>
#include "autopilot_flight_director.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include <limits>
#include <memory>

namespace ap {
namespace test {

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

TEST_F(FMSGuidanceActivationTest, GuidanceFailureRevertsToSafeBasicMode) {
    ASSERT_EQ(fms_->loadFlightPlan(createFlightPlan()), StatusCode::OK);
    const AircraftState valid_state = createAircraftState();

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
