#include <gtest/gtest.h>
#include "fms_interface.h"
#include "fms_autopilot_integration.h"
#include "autopilot_flight_director.h"
#include "navigation_database.h"
#include "../test/autopilot_flight_director_test_support.h"
#include <memory>
#include <chrono>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for FMS integration testing
 */
class FMSIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_.cruise_speed = 250.0;
        config_.cruise_altitude = 35000.0;
        config_.max_altitude = 41000.0;
        config_.max_speed = 350.0;
        config_.max_bank_angle = 30.0;
        config_.max_pitch_angle = 20.0;
        config_.max_takeoff_weight = 75000.0;

        // Create FMS interface
        fms_ = std::make_shared<FMSInterface>(config_);
        fms_->initialize();

        // Create mock navigation database
        nav_db_ = std::make_shared<NavigationDatabase>();

        // Create autopilot flight director
        autopilot_ = std::make_unique<AutopilotFlightDirector>(config_);
        autopilot_->initialize();

        // Create FMS-autopilot integration
        fms_integration_ = std::make_shared<FMSAutopilotIntegration>(fms_, nav_db_);
        fms_integration_->initialize();

        // Initialize autopilot with FMS
        autopilot_->initializeFMSIntegration(fms_, nav_db_);
    }

    // Helper function to create test flight plan
    FlightPlan createTestFlightPlan() {
        FlightPlan plan;
        plan.flight_plan_id = "TEST001";
        plan.departure_airport = "KLAX";
        plan.arrival_airport = "KSFO";
        plan.is_active = false;
        plan.is_valid = false;

        // Add waypoints
        Waypoint wpt1;
        wpt1.identifier = "LAX";
        wpt1.position = {33.9425, -118.4081, 125.0, true};
        wpt1.type = WaypointType::AIRPORT;
        wpt1.leg_type = LegType::INITIAL_FIX;
        wpt1.target_altitude = 5000.0;
        wpt1.altitude_constraint = true;
        wpt1.target_speed = 250.0;
        wpt1.speed_constraint = true;
        wpt1.procedure_name = "LOOP7 SID";
        plan.waypoints.push_back(wpt1);

        Waypoint wpt2;
        wpt2.identifier = "SYMON";
        wpt2.position = {34.2, -118.5, 0.0, true};
        wpt2.type = WaypointType::INTERSECTION;
        wpt2.leg_type = LegType::TRACK_TO_FIX;
        wpt2.target_altitude = 10000.0;
        wpt2.altitude_constraint = true;
        wpt2.distance_nm = 20.0;
        plan.waypoints.push_back(wpt2);

        Waypoint wpt3;
        wpt3.identifier = "AVE";
        wpt3.position = {35.5, -119.0, 0.0, true};
        wpt3.type = WaypointType::VOR;
        wpt3.leg_type = LegType::TRACK_TO_FIX;
        wpt3.target_altitude = 35000.0;
        wpt3.altitude_constraint = false;
        wpt3.distance_nm = 100.0;
        plan.waypoints.push_back(wpt3);

        Waypoint wpt4;
        wpt4.identifier = "MENLO";
        wpt4.position = {37.2, -121.5, 0.0, true};
        wpt4.type = WaypointType::INTERSECTION;
        wpt4.leg_type = LegType::TRACK_TO_FIX;
        wpt4.target_altitude = 10000.0;
        wpt4.altitude_constraint = true;
        wpt4.procedure_name = "MENLO STAR";
        wpt4.distance_nm = 150.0;
        plan.waypoints.push_back(wpt4);

        Waypoint wpt5;
        wpt5.identifier = "SFO";
        wpt5.position = {37.6213, -122.3790, 13.0, true};
        wpt5.type = WaypointType::AIRPORT;
        wpt5.leg_type = LegType::TRACK_TO_FIX;
        wpt5.target_altitude = 0.0;
        wpt5.altitude_constraint = true;
        wpt5.distance_nm = 30.0;
        plan.waypoints.push_back(wpt5);

        plan.active_waypoint_index = 0;

        return plan;
    }

    // Helper function to create aircraft state
    AircraftState createAircraftState(double lat, double lon, double alt,
                                     double hdg, double spd) {
        AircraftState state;
        state.latitude = lat;
        state.longitude = lon;
        state.altitude = alt;
        state.attitude.yaw = hdg;
        state.airspeed = spd;
        state.vertical_speed = 0.0;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.angular_velocity = {0.0, 0.0, 0.0};
        state.sideslip_angle = 0.0;
        state.angle_of_attack = 2.5;
        state.static_pressure = 29.92;
        state.fuel_flow = 2000.0;
        state.fuel_remaining = 10000.0;
        state.throttle_position = 0.7;
        return state;
    }

protected:
    AircraftConfiguration config_;
    std::shared_ptr<FMSInterface> fms_;
    std::shared_ptr<NavigationDatabase> nav_db_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
    std::shared_ptr<FMSAutopilotIntegration> fms_integration_;
};

/**
 * @brief Test FMS initialization
 */
TEST_F(FMSIntegrationTest, FMSInitialization) {
    EXPECT_EQ(fms_->initialize(), StatusCode::OK);

    FMSStatus status = fms_->getFMSStatus();
    EXPECT_TRUE(status.system_operational);
    EXPECT_TRUE(status.navigation_database_valid);
    EXPECT_FALSE(status.flight_plan_active);
}

/**
 * @brief Test flight plan loading and validation
 */
TEST_F(FMSIntegrationTest, FlightPlanLoading) {
    FlightPlan plan = createTestFlightPlan();

    EXPECT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    FlightPlan loaded_plan = fms_->getActiveFlightPlan();
    EXPECT_TRUE(loaded_plan.is_active);
    EXPECT_TRUE(loaded_plan.is_valid);
    EXPECT_EQ(loaded_plan.waypoints.size(), 5);
    EXPECT_EQ(loaded_plan.departure_airport, "KLAX");
    EXPECT_EQ(loaded_plan.arrival_airport, "KSFO");
}

/**
 * @brief Test lateral guidance computation
 */
TEST_F(FMSIntegrationTest, LateralGuidanceComputation) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Update position near first waypoint
    Position pos = {33.95, -118.41, 5000.0, true};
    ASSERT_EQ(fms_->updateCurrentPosition(pos), StatusCode::OK);

    // Create aircraft state
    AircraftState state = createAircraftState(33.95, -118.41, 5000.0, 360.0, 250.0);

    // Compute lateral guidance
    LateralGuidanceCommand lateral = fms_->computeLateralGuidance(state);

    EXPECT_TRUE(lateral.guidance_valid);
    EXPECT_EQ(lateral.active_mode, FMSNavigationMode::NONE);
    EXPECT_EQ(lateral.active_waypoint_id, "LAX");
    EXPECT_GT(lateral.distance_to_waypoint_nm, 0.0);
}

/**
 * @brief Test vertical guidance computation
 */
TEST_F(FMSIntegrationTest, VerticalGuidanceComputation) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Create aircraft state at 3000 ft, target is 5000 ft
    AircraftState state = createAircraftState(33.95, -118.41, 3000.0, 360.0, 250.0);

    // Update position
    Position pos = {33.95, -118.41, 3000.0, true};
    ASSERT_EQ(fms_->updateCurrentPosition(pos), StatusCode::OK);

    // Compute vertical guidance
    VerticalGuidanceCommand vertical = fms_->computeVerticalGuidance(state);

    EXPECT_TRUE(vertical.guidance_valid);
    EXPECT_EQ(vertical.target_altitude, 5000.0); // First waypoint constraint
    EXPECT_GT(vertical.altitude_error_ft, 0.0); // Should climb
}

/**
 * @brief Test waypoint sequencing
 */
TEST_F(FMSIntegrationTest, WaypointSequencing) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Get initial active waypoint
    Waypoint initial_wpt = fms_->getActiveWaypoint();
    EXPECT_EQ(initial_wpt.identifier, "LAX");

    // Proceed to next waypoint
    EXPECT_EQ(fms_->proceedToNextWaypoint(), StatusCode::OK);

    // Verify new active waypoint
    Waypoint next_wpt = fms_->getActiveWaypoint();
    EXPECT_EQ(next_wpt.identifier, "SYMON");
}

/**
 * @brief Test LNAV mode activation
 */
TEST_F(FMSIntegrationTest, LNAVModeActivation) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Activate LNAV mode
    EXPECT_EQ(fms_->activateNavigationMode(FMSNavigationMode::LNAV), StatusCode::OK);
    EXPECT_TRUE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV));

    // Enable LNAV in FMS integration
    EXPECT_EQ(fms_integration_->setLNAVEnabled(true), StatusCode::OK);
}

/**
 * @brief Test VNAV mode activation
 */
TEST_F(FMSIntegrationTest, VNAVModeActivation) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Activate VNAV mode
    EXPECT_EQ(fms_->activateNavigationMode(FMSNavigationMode::VNAV), StatusCode::OK);
    EXPECT_TRUE(fms_->isNavigationModeActive(FMSNavigationMode::VNAV));

    // Enable VNAV in FMS integration
    EXPECT_EQ(fms_integration_->setVNAVEnabled(true), StatusCode::OK);
}

/**
 * @brief Test FMS-Autopilot integration update
 */
TEST_F(FMSIntegrationTest, FMSAutopilotIntegrationUpdate) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Enable LNAV/VNAV
    ASSERT_EQ(fms_integration_->setLNAVEnabled(true), StatusCode::OK);
    ASSERT_EQ(fms_integration_->setVNAVEnabled(true), StatusCode::OK);

    // Create aircraft state
    AircraftState state = createAircraftState(33.95, -118.41, 5000.0, 360.0, 250.0);

    // Update guidance
    EXPECT_EQ(fms_integration_->updateGuidance(state, *autopilot_), StatusCode::OK);

    // Check synchronization
    EXPECT_TRUE(fms_integration_->isSynchronized());

    // Get navigation performance
    NavigationPerformanceMetrics metrics = fms_integration_->getNavigationPerformance();
    EXPECT_TRUE(metrics.rnp_containment_assured);
}

/**
 * @brief Test direct-to navigation
 */
TEST_F(FMSIntegrationTest, DirectToNavigation) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Create direct-to waypoint
    Waypoint direct_wpt;
    direct_wpt.identifier = "AVE";
    direct_wpt.position = {35.5, -119.0, 0.0, true};
    direct_wpt.type = WaypointType::VOR;

    // Activate direct-to
    EXPECT_EQ(fms_->activateDirectToNavigation(direct_wpt), StatusCode::OK);

    // Verify active waypoint changed
    Waypoint active = fms_->getActiveWaypoint();
    EXPECT_EQ(active.identifier, "AVE");
}

/**
 * @brief Test flight plan modification
 */
TEST_F(FMSIntegrationTest, FlightPlanModification) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Insert new waypoint
    Waypoint new_wpt;
    new_wpt.identifier = "INSRT";
    new_wpt.position = {34.0, -118.7, 0.0, true};
    new_wpt.type = WaypointType::USER_DEFINED;
    new_wpt.leg_type = LegType::DIRECT_TO_FIX;
    new_wpt.target_altitude = 7500.0;
    new_wpt.altitude_constraint = true;

    EXPECT_EQ(fms_->insertWaypoint(new_wpt, 2), StatusCode::OK);

    // Verify insertion
    FlightPlan modified = fms_->getActiveFlightPlan();
    EXPECT_EQ(modified.waypoints.size(), 6);
    EXPECT_EQ(modified.waypoints[2].identifier, "INSRT");
}

/**
 * @brief Test navigation mode transitions
 */
TEST_F(FMSIntegrationTest, NavigationModeTransitions) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Test mode sequence: LNAV -> LNAV_VNAV -> VNAV -> NONE
    EXPECT_EQ(fms_->activateNavigationMode(FMSNavigationMode::LNAV), StatusCode::OK);
    EXPECT_TRUE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV));

    EXPECT_EQ(fms_->activateNavigationMode(FMSNavigationMode::LNAV_VNAV), StatusCode::OK);
    EXPECT_TRUE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV));

    EXPECT_EQ(fms_->deactivateNavigationMode(FMSNavigationMode::LNAV_VNAV), StatusCode::OK);
    EXPECT_FALSE(fms_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV));
}

/**
 * @brief Test timing requirements
 */
TEST_F(FMSIntegrationTest, TimingRequirements) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Create aircraft state
    AircraftState state = createAircraftState(33.95, -118.41, 5000.0, 360.0, 250.0);

    // Measure lateral guidance computation time
    auto start = std::chrono::steady_clock::now();
    LateralGuidanceCommand lateral = fms_->computeLateralGuidance(state);
    auto end = std::chrono::steady_clock::now();

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    EXPECT_LT(duration.count(), 50); // Should complete within 50ms

    // Check timing metrics
    auto metrics = fms_->getTimingMetrics();
    EXPECT_LT(metrics["guidance_computation_time_ms"], 50.0);
}

/**
 * @brief Test cross-track error calculation
 */
TEST_F(FMSIntegrationTest, CrossTrackError) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Move to second waypoint to have a defined track
    ASSERT_EQ(fms_->proceedToNextWaypoint(), StatusCode::OK);

    // Position aircraft off track
    Position off_track = {34.1, -118.6, 10000.0, true}; // Slightly off course
    ASSERT_EQ(fms_->updateCurrentPosition(off_track), StatusCode::OK);

    AircraftState state = createAircraftState(34.1, -118.6, 10000.0, 360.0, 280.0);

    // Compute lateral guidance
    LateralGuidanceCommand lateral = fms_->computeLateralGuidance(state);
    EXPECT_TRUE(lateral.guidance_valid);
    EXPECT_NE(lateral.cross_track_error_nm, 0.0); // Should have cross-track error

    // Get cross-track error directly
    double xte = fms_->getCrossTrackError();
    EXPECT_EQ(xte, lateral.cross_track_error_nm);
}

/**
 * @brief Test altitude constraints
 */
TEST_F(FMSIntegrationTest, AltitudeConstraints) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Test each waypoint with altitude constraint
    for (size_t i = 0; i < plan.waypoints.size(); i++) {
        if (plan.waypoints[i].altitude_constraint) {
            // Set active waypoint
            while (fms_->getActiveWaypoint().identifier != plan.waypoints[i].identifier &&
                   i > plan.active_waypoint_index) {
                fms_->proceedToNextWaypoint();
            }

            // Create state below constraint altitude
            double current_alt = plan.waypoints[i].target_altitude - 1000.0;
            AircraftState state = createAircraftState(
                plan.waypoints[i].position.latitude_degrees,
                plan.waypoints[i].position.longitude_degrees,
                current_alt, 360.0, 250.0);

            // Compute vertical guidance
            VerticalGuidanceCommand vertical = fms_->computeVerticalGuidance(state);
            EXPECT_TRUE(vertical.guidance_valid);
            EXPECT_EQ(vertical.target_altitude, plan.waypoints[i].target_altitude);
            EXPECT_GT(vertical.target_vertical_speed, 0.0); // Should climb
        }
    }
}

/**
 * @brief Test emergency navigation
 */
TEST_F(FMSIntegrationTest, EmergencyNavigation) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    // Activate emergency navigation to nearest airport
    EXPECT_EQ(fms_->activateEmergencyNavigation("KSJC"), StatusCode::OK);

    // Verify flight plan changed
    FlightPlan emergency_plan = fms_->getActiveFlightPlan();
    EXPECT_EQ(emergency_plan.waypoints.size(), 1);
    EXPECT_EQ(emergency_plan.waypoints[0].identifier, "KSJC");
    EXPECT_EQ(emergency_plan.waypoints[0].type, WaypointType::AIRPORT);
}

/**
 * @brief Test FMS status and health monitoring
 */
TEST_F(FMSIntegrationTest, FMSStatusMonitoring) {
    FMSStatus status = fms_->getFMSStatus();

    EXPECT_TRUE(status.system_operational);
    EXPECT_TRUE(status.navigation_database_valid);
    EXPECT_FALSE(status.flight_plan_active); // No plan loaded yet
    EXPECT_TRUE(status.gps_primary);
    EXPECT_FALSE(status.position_valid); // No position update yet

    // Update position
    Position pos = {37.0, -122.0, 5000.0, true};
    fms_->updateCurrentPosition(pos);

    status = fms_->getFMSStatus();
    EXPECT_TRUE(status.position_valid);
}

/**
 * @brief Test performance data
 */
TEST_F(FMSIntegrationTest, PerformanceData) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);

    PerformanceData perf = fms_->getPerformanceData();

    EXPECT_EQ(perf.cruise_speed, config_.cruise_speed);
    EXPECT_EQ(perf.cruise_altitude, config_.cruise_altitude);
    EXPECT_GT(perf.distance_to_destination_nm, 0.0);
    EXPECT_GT(perf.time_to_destination.count(), 0);
}

/**
 * @brief Test certification evidence generation
 */
TEST_F(FMSIntegrationTest, CertificationEvidence) {
    // Perform various operations
    FlightPlan plan = createTestFlightPlan();
    fms_->loadFlightPlan(plan);
    fms_->activateNavigationMode(FMSNavigationMode::LNAV);

    Position pos = {34.0, -118.5, 10000.0, true};
    fms_->updateCurrentPosition(pos);

    AircraftState state = createAircraftState(34.0, -118.5, 10000.0, 360.0, 280.0);
    fms_->computeLateralGuidance(state);
    fms_->computeVerticalGuidance(state);

    // Generate certification evidence
    auto evidence = fms_->generateCertificationEvidence();

    EXPECT_EQ(evidence["system_operational"], "true");
    EXPECT_EQ(evidence["nav_database_valid"], "true");
    EXPECT_EQ(evidence["active_flight_plan"], "true");
    EXPECT_FALSE(evidence["avg_guidance_computation_ms"].empty());
}

/**
 * @brief Test autopilot FMS mode engagement
 */
TEST_F(FMSIntegrationTest, AutopilotFMSModeEngagement) {
    // Load flight plan
    FlightPlan plan = createTestFlightPlan();
    ASSERT_EQ(fms_->loadFlightPlan(plan), StatusCode::OK);
    AircraftState state = createAircraftState(34.0, -118.5, 10000.0, 360.0, 280.0);
    state.nav_valid = true;
    ASSERT_EQ(submitCurrentAircraftState(*autopilot_, state), StatusCode::OK);

    // Request LNAV mode
    EXPECT_EQ(autopilot_->requestModeEngagement(AutopilotMode::LNAV), StatusCode::OK);
    EXPECT_EQ(autopilot_->engageMode(AutopilotMode::LNAV), StatusCode::OK);
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::LNAV);

    // Request VNAV mode
    EXPECT_EQ(autopilot_->requestModeEngagement(AutopilotMode::VNAV), StatusCode::OK);
    EXPECT_EQ(autopilot_->engageMode(AutopilotMode::VNAV), StatusCode::OK);
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::VNAV);

    // Request combined LNAV/VNAV
    EXPECT_EQ(autopilot_->requestModeEngagement(AutopilotMode::LNAV_VNAV), StatusCode::OK);
    EXPECT_EQ(autopilot_->engageMode(AutopilotMode::LNAV_VNAV), StatusCode::OK);
    EXPECT_EQ(autopilot_->getActiveMode(), AutopilotMode::LNAV_VNAV);
}

} // namespace test
} // namespace ap
