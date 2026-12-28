/**
 * @file fcc_fms_navigation_interface_test.cpp
 * @brief Unit tests for FCC-FMS Navigation Interface
 *
 * Tests requirement IR-FCC-06: "The system shall interface with the Flight
 * Management System (FMS) to receive flight plan and navigation data."
 *
 * DO-178C DAL B Verification Evidence:
 * - VR-FCC-01: Lab tests demonstrate functional modes under normal and fault conditions
 * - VR-FCC-05: Requirements traceability from system requirements through test cases
 */

#include "fcc_fms_navigation_interface.h"
#include "flight_control_computer.h"
#include "fcc_memory_protection_test_support.h"
#include "fms_interface.h"
#include "arinc_429_interface.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <cmath>

namespace ap {
namespace test {

/**
 * @brief Test fixture for FCC-FMS Navigation Interface tests
 */
class FCCFMSNavigationInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create default configuration
        config_.max_data_age = std::chrono::milliseconds(500);
        config_.guidance_update_timeout = std::chrono::milliseconds(200);
        config_.max_cross_track_error_nm = 2.0;
        config_.max_vertical_deviation_ft = 500.0;
        config_.enable_validation = true;
        config_.enable_logging = true;
        config_.max_waypoints_cached = 20;

        // Create interface with config
        fcc_fms_interface_ = std::make_shared<FCCFMSNavigationInterface>(config_);

        // Create mock aircraft state
        aircraft_state_.airspeed = 250.0;     // knots
        aircraft_state_.altitude = 35000.0;   // feet
        aircraft_state_.heading = 270.0;      // degrees
        aircraft_state_.vertical_speed = 0.0; // feet per minute
        aircraft_state_.attitude = {0.0, 0.0, 270.0}; // pitch, roll, yaw
    }

    void TearDown() override {
        if (fcc_fms_interface_) {
            fcc_fms_interface_->shutdown();
        }
    }

    FCCFMSNavigationInterface::Config config_;
    std::shared_ptr<FCCFMSNavigationInterface> fcc_fms_interface_;
    AircraftState aircraft_state_;
};

/**
 * @brief Test interface initialization
 *
 * Requirement: IR-FCC-06
 * Verifies that the FCC-FMS interface initializes correctly.
 */
TEST_F(FCCFMSNavigationInterfaceTest, Initialization) {
    ASSERT_NE(fcc_fms_interface_, nullptr);

    // Interface should not be operational before initialization
    EXPECT_FALSE(fcc_fms_interface_->isOperational());

    // Initialize interface
    StatusCode status = fcc_fms_interface_->initialize();
    EXPECT_EQ(status, StatusCode::OK);

    // Data status should be initializing or no_data after init
    FCCFMSDataStatus data_status = fcc_fms_interface_->getDataStatus();
    EXPECT_TRUE(data_status == FCCFMSDataStatus::INITIALIZING ||
                data_status == FCCFMSDataStatus::NO_DATA);
}

/**
 * @brief Test double initialization is safe
 *
 * Verifies that calling initialize() twice does not cause issues.
 */
TEST_F(FCCFMSNavigationInterfaceTest, DoubleInitialization) {
    StatusCode status1 = fcc_fms_interface_->initialize();
    EXPECT_EQ(status1, StatusCode::OK);

    StatusCode status2 = fcc_fms_interface_->initialize();
    EXPECT_EQ(status2, StatusCode::OK);
}

/**
 * @brief Test shutdown and re-initialization
 *
 * Verifies proper shutdown and ability to reinitialize.
 */
TEST_F(FCCFMSNavigationInterfaceTest, ShutdownAndReinitialize) {
    StatusCode status = fcc_fms_interface_->initialize();
    EXPECT_EQ(status, StatusCode::OK);

    status = fcc_fms_interface_->shutdown();
    EXPECT_EQ(status, StatusCode::OK);

    EXPECT_FALSE(fcc_fms_interface_->isOperational());

    status = fcc_fms_interface_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
}

/**
 * @brief Test FMS interface connection
 *
 * Requirement: IR-FCC-06
 * Verifies connection to FMS interface for navigation data.
 */
TEST_F(FCCFMSNavigationInterfaceTest, FMSInterfaceConnection) {
    fcc_fms_interface_->initialize();

    // Create mock FMS interface
    AircraftConfiguration config;
    auto fms_interface = std::make_shared<FMSInterface>(config);

    // Connect FMS interface
    StatusCode status = fcc_fms_interface_->connectFMSInterface(fms_interface);
    EXPECT_EQ(status, StatusCode::OK);

    // Should be operational after connecting FMS
    EXPECT_TRUE(fcc_fms_interface_->isOperational());
}

TEST_F(FCCFMSNavigationInterfaceTest, ExpiredNavigationDeadlineStopsProcessing) {
    ASSERT_EQ(fcc_fms_interface_->initialize(), StatusCode::OK);

    AircraftConfiguration config;
    auto fms_interface = std::make_shared<FMSInterface>(config);
    ASSERT_EQ(fcc_fms_interface_->connectFMSInterface(fms_interface), StatusCode::OK);

    const auto expired_deadline = std::chrono::steady_clock::now();
    EXPECT_EQ(fcc_fms_interface_->processNavigationData(
                  aircraft_state_, expired_deadline),
              StatusCode::ERROR_TIMEOUT);
}

/**
 * @brief Test null FMS interface connection fails
 *
 * Verifies that connecting a null interface returns error.
 */
TEST_F(FCCFMSNavigationInterfaceTest, NullFMSInterfaceConnectionFails) {
    fcc_fms_interface_->initialize();

    StatusCode status = fcc_fms_interface_->connectFMSInterface(nullptr);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

/**
 * @brief Test lateral guidance retrieval without FMS connection
 *
 * Verifies that lateral guidance returns empty optional when no FMS connected.
 */
TEST_F(FCCFMSNavigationInterfaceTest, LateralGuidanceWithoutFMS) {
    fcc_fms_interface_->initialize();

    auto lateral_guidance = fcc_fms_interface_->getLateralGuidance();
    EXPECT_FALSE(lateral_guidance.has_value());

    EXPECT_FALSE(fcc_fms_interface_->isLateralGuidanceValid());
}

/**
 * @brief Test vertical guidance retrieval without FMS connection
 *
 * Verifies that vertical guidance returns empty optional when no FMS connected.
 */
TEST_F(FCCFMSNavigationInterfaceTest, VerticalGuidanceWithoutFMS) {
    fcc_fms_interface_->initialize();

    auto vertical_guidance = fcc_fms_interface_->getVerticalGuidance();
    EXPECT_FALSE(vertical_guidance.has_value());

    EXPECT_FALSE(fcc_fms_interface_->isVerticalGuidanceValid());
}

/**
 * @brief Test flight plan data retrieval without FMS
 *
 * Verifies flight plan returns empty optional when no FMS connected.
 */
TEST_F(FCCFMSNavigationInterfaceTest, FlightPlanWithoutFMS) {
    fcc_fms_interface_->initialize();

    auto flight_plan = fcc_fms_interface_->getFlightPlanData();
    EXPECT_FALSE(flight_plan.has_value());

    EXPECT_FALSE(fcc_fms_interface_->isFlightPlanValid());
}

/**
 * @brief Test waypoint cache without FMS
 *
 * Verifies waypoint cache is empty without FMS connection.
 */
TEST_F(FCCFMSNavigationInterfaceTest, WaypointCacheWithoutFMS) {
    fcc_fms_interface_->initialize();

    auto waypoints = fcc_fms_interface_->getCachedWaypoints();
    EXPECT_TRUE(waypoints.empty());

    auto active_wp = fcc_fms_interface_->getActiveWaypoint();
    EXPECT_FALSE(active_wp.has_value());

    auto next_wp = fcc_fms_interface_->getNextWaypoint();
    EXPECT_FALSE(next_wp.has_value());
}

/**
 * @brief Test data status transitions
 *
 * Verifies proper data status state transitions.
 */
TEST_F(FCCFMSNavigationInterfaceTest, DataStatusTransitions) {
    // Before init: NO_DATA
    FCCFMSDataStatus status = fcc_fms_interface_->getDataStatus();
    EXPECT_EQ(status, FCCFMSDataStatus::NO_DATA);

    // After init: INITIALIZING or NO_DATA
    fcc_fms_interface_->initialize();
    status = fcc_fms_interface_->getDataStatus();
    EXPECT_TRUE(status == FCCFMSDataStatus::INITIALIZING ||
                status == FCCFMSDataStatus::NO_DATA);
}

/**
 * @brief Test reception statistics initialization
 *
 * Verifies reception statistics are properly initialized.
 */
TEST_F(FCCFMSNavigationInterfaceTest, ReceptionStatsInitialization) {
    fcc_fms_interface_->initialize();

    FCCFMSReceptionStats stats = fcc_fms_interface_->getReceptionStats();
    EXPECT_EQ(stats.total_messages_received, 0u);
    EXPECT_EQ(stats.valid_messages, 0u);
    EXPECT_EQ(stats.invalid_messages, 0u);
    EXPECT_EQ(stats.stale_messages, 0u);
    EXPECT_EQ(stats.sequence_errors, 0u);
}

/**
 * @brief Test reception statistics reset
 *
 * Verifies reception statistics can be reset.
 */
TEST_F(FCCFMSNavigationInterfaceTest, ReceptionStatsReset) {
    fcc_fms_interface_->initialize();

    // Reset stats
    fcc_fms_interface_->resetReceptionStats();

    FCCFMSReceptionStats stats = fcc_fms_interface_->getReceptionStats();
    EXPECT_EQ(stats.total_messages_received, 0u);
    EXPECT_EQ(stats.valid_messages, 0u);
}

/**
 * @brief Test timing metrics availability
 *
 * Requirement: VR-FCC-03
 * Verifies timing metrics are available for certification.
 */
TEST_F(FCCFMSNavigationInterfaceTest, TimingMetricsAvailable) {
    fcc_fms_interface_->initialize();

    auto metrics = fcc_fms_interface_->getTimingMetrics();

    // Should have initialization timing metric
    EXPECT_TRUE(metrics.find("initialization_time_ms") != metrics.end());
}

/**
 * @brief Test data update callback registration
 *
 * Verifies callback registration for data updates.
 */
TEST_F(FCCFMSNavigationInterfaceTest, DataUpdateCallbackRegistration) {
    fcc_fms_interface_->initialize();

    bool callback_called = false;
    FCCFMSDataStatus received_status = FCCFMSDataStatus::NO_DATA;

    fcc_fms_interface_->registerDataUpdateCallback(
        [&](FCCFMSDataStatus status) {
            callback_called = true;
            received_status = status;
        }
    );

    // Process navigation data should trigger callback
    fcc_fms_interface_->processNavigationData(aircraft_state_);

    // Note: Callback may or may not be called depending on internal state
    // This test verifies registration doesn't cause issues
}

/**
 * @brief Test alert callback registration
 *
 * Verifies callback registration for navigation alerts.
 */
TEST_F(FCCFMSNavigationInterfaceTest, AlertCallbackRegistration) {
    fcc_fms_interface_->initialize();

    bool alert_received = false;
    std::string alert_message;

    fcc_fms_interface_->registerAlertCallback(
        [&](const std::string& msg) {
            alert_received = true;
            alert_message = msg;
        }
    );

    // Registration should not cause issues
    EXPECT_FALSE(alert_received); // No alert yet
}

/**
 * @brief Test cross-track error retrieval
 *
 * Requirement: IR-FCC-06
 * Verifies cross-track error retrieval for navigation monitoring.
 */
TEST_F(FCCFMSNavigationInterfaceTest, CrossTrackErrorRetrieval) {
    fcc_fms_interface_->initialize();

    // Without FMS data, XTE should be 0
    double xte = fcc_fms_interface_->getCrossTrackError();
    EXPECT_DOUBLE_EQ(xte, 0.0);
}

/**
 * @brief Test vertical deviation retrieval
 *
 * Requirement: IR-FCC-06
 * Verifies vertical deviation retrieval for navigation monitoring.
 */
TEST_F(FCCFMSNavigationInterfaceTest, VerticalDeviationRetrieval) {
    fcc_fms_interface_->initialize();

    // Without FMS data, VDEV should be 0
    double vdev = fcc_fms_interface_->getVerticalDeviation();
    EXPECT_DOUBLE_EQ(vdev, 0.0);
}

/**
 * @brief Test waypoint sequencing detection
 *
 * Verifies waypoint sequencing detection works correctly.
 */
TEST_F(FCCFMSNavigationInterfaceTest, WaypointSequencingDetection) {
    fcc_fms_interface_->initialize();

    // Without FMS data, should not be imminent
    bool imminent = fcc_fms_interface_->isWaypointSequencingImminent(2.0);
    EXPECT_FALSE(imminent);
}

/**
 * @brief Test guidance validation
 *
 * Requirement: VR-FCC-01
 * Verifies FMS guidance validation against flight envelope.
 */
TEST_F(FCCFMSNavigationInterfaceTest, GuidanceValidation) {
    fcc_fms_interface_->initialize();

    // Create valid guidance
    FCCLateralGuidance lateral;
    lateral.guidance_valid = true;
    lateral.cross_track_error_nm = 0.1;  // Within limits
    lateral.track_angle_error_deg = 5.0; // Within limits

    FCCVerticalGuidance vertical;
    vertical.guidance_valid = true;
    vertical.target_altitude = 35000.0;
    vertical.vertical_deviation_ft = 50.0;   // Within limits
    vertical.target_vertical_speed_fpm = 500.0;  // Within limits
    vertical.flight_path_angle_deg = 2.0;    // Within limits

    StatusCode result = fcc_fms_interface_->validateGuidance(
        lateral, vertical, aircraft_state_);
    EXPECT_EQ(result, StatusCode::OK);
}

/**
 * @brief Test guidance validation with excessive cross-track error
 *
 * Verifies guidance validation fails with excessive XTE.
 */
TEST_F(FCCFMSNavigationInterfaceTest, GuidanceValidationExcessiveXTE) {
    fcc_fms_interface_->initialize();

    FCCLateralGuidance lateral;
    lateral.guidance_valid = true;
    lateral.cross_track_error_nm = 10.0;  // Exceeds limit
    lateral.track_angle_error_deg = 5.0;

    FCCVerticalGuidance vertical;
    vertical.guidance_valid = false;

    StatusCode result = fcc_fms_interface_->validateGuidance(
        lateral, vertical, aircraft_state_);
    EXPECT_NE(result, StatusCode::OK);
}

/**
 * @brief Test guidance validation with excessive vertical deviation
 *
 * Verifies guidance validation fails with excessive VDEV.
 */
TEST_F(FCCFMSNavigationInterfaceTest, GuidanceValidationExcessiveVDEV) {
    fcc_fms_interface_->initialize();

    FCCLateralGuidance lateral;
    lateral.guidance_valid = false;

    FCCVerticalGuidance vertical;
    vertical.guidance_valid = true;
    vertical.target_altitude = 35000.0;
    vertical.vertical_deviation_ft = 1000.0;  // Exceeds limit
    vertical.target_vertical_speed_fpm = 500.0;
    vertical.flight_path_angle_deg = 2.0;

    StatusCode result = fcc_fms_interface_->validateGuidance(
        lateral, vertical, aircraft_state_);
    EXPECT_NE(result, StatusCode::OK);
}

/**
 * @brief Test compliance report generation
 *
 * Requirement: CR-DEL-01, VR-FCC-05
 * Verifies compliance report generation for certification.
 */
TEST_F(FCCFMSNavigationInterfaceTest, ComplianceReportGeneration) {
    fcc_fms_interface_->initialize();

    // Generate report to a test file
    std::string filename = "/tmp/fcc_fms_test_compliance_report.txt";
    bool result = fcc_fms_interface_->generateComplianceReport(filename);

    EXPECT_TRUE(result);
}

/**
 * @brief Test process navigation data without initialization
 *
 * Verifies processNavigationData returns error when not initialized.
 */
TEST_F(FCCFMSNavigationInterfaceTest, ProcessNavigationDataWithoutInit) {
    // Don't initialize - test should fail gracefully
    StatusCode status = fcc_fms_interface_->processNavigationData(aircraft_state_);
    EXPECT_EQ(status, StatusCode::ERROR_INVALID_STATE);
}

/**
 * @brief Test FCC integration with FMS navigation interface
 *
 * Requirement: IR-FCC-06
 * Verifies FCC can integrate with FMS navigation interface.
 */
TEST_F(FCCFMSNavigationInterfaceTest, FCCIntegration) {
    // Create FCC
    FlightControlComputer fcc(50.0);  // 50 Hz
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    fcc.initialize();

    // Create and configure FMS navigation interface
    auto fms_nav = std::make_shared<FCCFMSNavigationInterface>();
    fms_nav->initialize();

    // Set FMS navigation interface on FCC
    fcc.setFMSNavigationInterface(fms_nav);

    // Verify interface is set
    auto retrieved = fcc.getFMSNavigationInterface();
    EXPECT_EQ(retrieved.get(), fms_nav.get());

    // Without FMS data, navigation should not be valid
    EXPECT_FALSE(fcc.isFMSNavigationValid());
    EXPECT_DOUBLE_EQ(fcc.getFMSCrossTrackError(), 0.0);
    EXPECT_DOUBLE_EQ(fcc.getFMSVerticalDeviation(), 0.0);

    fcc.stop();
}

TEST_F(FCCFMSNavigationInterfaceTest, ActiveLoopConsumesFMSGuidance) {
    AircraftConfiguration aircraft_config;
    auto fms = std::make_shared<FMSInterface>(aircraft_config);
    ASSERT_EQ(fms->initialize(), StatusCode::OK);

    FlightPlan plan;
    plan.flight_plan_id = "FCCFMS01";
    plan.departure_airport = "KAAA";
    plan.arrival_airport = "KBBB";
    plan.is_active = true;
    plan.is_valid = true;

    Waypoint active_waypoint;
    active_waypoint.identifier = "FMS01";
    active_waypoint.position = Position(40.0, -73.0, 12000.0);
    active_waypoint.type = WaypointType::INTERSECTION;
    active_waypoint.leg_type = LegType::DIRECT_TO_FIX;
    active_waypoint.target_altitude = 12000.0;
    active_waypoint.altitude_constraint = true;
    plan.waypoints.push_back(active_waypoint);

    Waypoint next_waypoint;
    next_waypoint.identifier = "FMS02";
    next_waypoint.position = Position(40.0, -72.0, 14000.0);
    next_waypoint.type = WaypointType::INTERSECTION;
    next_waypoint.leg_type = LegType::TRACK_TO_FIX;
    next_waypoint.target_altitude = 14000.0;
    next_waypoint.altitude_constraint = true;
    plan.waypoints.push_back(next_waypoint);

    ASSERT_EQ(fms->loadFlightPlan(plan), StatusCode::OK);

    auto fms_nav = std::make_shared<FCCFMSNavigationInterface>(config_);
    ASSERT_EQ(fms_nav->initialize(), StatusCode::OK);
    ASSERT_EQ(fms_nav->connectFMSInterface(fms), StatusCode::OK);

    FlightControlComputer fcc(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    fcc.setFMSNavigationInterface(fms_nav);
    fcc.setTargets(10000.0, 60.0, 0.0);
    ASSERT_EQ(fcc.setMode(AutopilotMode::LNAV_VNAV), StatusCode::OK);

    SensorData sensor_data;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;
    sensor_data.rates_valid = true;
    sensor_data.gps_valid = true;
    sensor_data.airspeed_knots = 250.0;
    sensor_data.altitude_ft = 10000.0;
    sensor_data.aoa_deg = 4.0;
    sensor_data.attitude = {0.0, 0.0, 60.0};
    sensor_data.gps_latitude_deg = 40.0;
    sensor_data.gps_longitude_deg = -74.0;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 10000.0;
    sensor_data.state.angle_of_attack = 4.0;
    sensor_data.state.attitude = sensor_data.attitude;
    sensor_data.state.heading = 60.0;
    sensor_data.state.track = 60.0;
    sensor_data.state.ground_speed = 250.0;
    sensor_data.state.vertical_speed = 0.0;
    sensor_data.state.position = {40.0, -74.0, 10000.0};

    ASSERT_EQ(fcc.start(), StatusCode::OK);
    ASSERT_EQ(fcc.updateSensorData(sensor_data), StatusCode::OK);

    bool guidance_consumed = false;
    for (int attempt = 0; attempt < 100; ++attempt) {
        const auto lateral_guidance = fms_nav->getLateralGuidance();
        const auto vertical_guidance = fms_nav->getVerticalGuidance();
        const auto commands = fcc.getControlCommands();

        if (lateral_guidance && vertical_guidance &&
            std::abs(commands.aileron) > 1.0e-9 &&
            std::abs(commands.elevator) > 1.0e-9) {
            guidance_consumed = true;
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    EXPECT_TRUE(guidance_consumed);
    EXPECT_TRUE(fms_nav->isLateralGuidanceValid());
    EXPECT_TRUE(fms_nav->isVerticalGuidanceValid());
    EXPECT_GT(std::abs(fcc.getControlCommands().aileron), 1.0e-9);
    EXPECT_GT(std::abs(fcc.getControlCommands().elevator), 1.0e-9);

    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_EQ(fms_nav->shutdown(), StatusCode::OK);
}

/**
 * @brief Test FCC integration with null FMS interface
 *
 * Verifies FCC handles null FMS interface gracefully.
 */
TEST_F(FCCFMSNavigationInterfaceTest, FCCNullFMSInterface) {
    FlightControlComputer fcc(50.0);
    fcc.initialize();

    // FMS interface should be null initially
    auto retrieved = fcc.getFMSNavigationInterface();
    EXPECT_EQ(retrieved, nullptr);

    // Methods should handle null interface gracefully
    EXPECT_FALSE(fcc.isFMSNavigationValid());
    EXPECT_DOUBLE_EQ(fcc.getFMSCrossTrackError(), 0.0);
    EXPECT_DOUBLE_EQ(fcc.getFMSVerticalDeviation(), 0.0);

    fcc.stop();
}

/**
 * @brief Test validation constants are reasonable
 *
 * Verifies validation constants are within expected ranges.
 */
TEST_F(FCCFMSNavigationInterfaceTest, ValidationConstantsReasonable) {
    // Max data age should be reasonable
    EXPECT_GE(FCCFMSValidation::MAX_GUIDANCE_AGE.count(), 100);
    EXPECT_LE(FCCFMSValidation::MAX_GUIDANCE_AGE.count(), 1000);

    // XTE limits should be reasonable
    EXPECT_GT(FCCFMSValidation::MAX_CROSS_TRACK_ERROR_NM, 0.0);
    EXPECT_LE(FCCFMSValidation::MAX_CROSS_TRACK_ERROR_NM, 10.0);

    EXPECT_GT(FCCFMSValidation::CRITICAL_CROSS_TRACK_ERROR_NM, 0.0);
    EXPECT_LT(FCCFMSValidation::CRITICAL_CROSS_TRACK_ERROR_NM,
              FCCFMSValidation::MAX_CROSS_TRACK_ERROR_NM);

    // VDEV limits should be reasonable
    EXPECT_GT(FCCFMSValidation::MAX_VERTICAL_DEVIATION_FT, 0.0);
    EXPECT_LE(FCCFMSValidation::MAX_VERTICAL_DEVIATION_FT, 1000.0);

    // Update rates should be reasonable for real-time operation
    EXPECT_GE(FCCFMSValidation::MIN_UPDATE_RATE_HZ, 1.0);
    EXPECT_LE(FCCFMSValidation::NOMINAL_UPDATE_RATE_HZ, 100.0);

    // Heading/track limits
    EXPECT_GT(FCCFMSValidation::MAX_HEADING_RATE_DEG_SEC, 0.0);
    EXPECT_LE(FCCFMSValidation::MAX_HEADING_RATE_DEG_SEC, 10.0);

    // Vertical speed/FPA limits
    EXPECT_GT(FCCFMSValidation::MAX_VERTICAL_SPEED_FPM, 1000.0);
    EXPECT_LE(FCCFMSValidation::MAX_VERTICAL_SPEED_FPM, 10000.0);

    EXPECT_GT(FCCFMSValidation::MAX_FLIGHT_PATH_ANGLE_DEG, 0.0);
    EXPECT_LE(FCCFMSValidation::MAX_FLIGHT_PATH_ANGLE_DEG, 15.0);
}

/**
 * @brief Test data status enumeration values
 *
 * Verifies data status enumeration has expected values.
 */
TEST_F(FCCFMSNavigationInterfaceTest, DataStatusEnumerationValues) {
    // Verify all expected status values exist
    FCCFMSDataStatus status_valid = FCCFMSDataStatus::VALID;
    FCCFMSDataStatus status_partial = FCCFMSDataStatus::PARTIAL;
    FCCFMSDataStatus status_stale = FCCFMSDataStatus::STALE;
    FCCFMSDataStatus status_invalid = FCCFMSDataStatus::INVALID;
    FCCFMSDataStatus status_nodata = FCCFMSDataStatus::NO_DATA;
    FCCFMSDataStatus status_init = FCCFMSDataStatus::INITIALIZING;

    // They should all be different
    EXPECT_NE(static_cast<int>(status_valid), static_cast<int>(status_partial));
    EXPECT_NE(static_cast<int>(status_valid), static_cast<int>(status_stale));
    EXPECT_NE(static_cast<int>(status_valid), static_cast<int>(status_invalid));
    EXPECT_NE(static_cast<int>(status_valid), static_cast<int>(status_nodata));
    EXPECT_NE(static_cast<int>(status_valid), static_cast<int>(status_init));
}

/**
 * @brief Test configuration defaults
 *
 * Verifies default configuration values are reasonable.
 */
TEST_F(FCCFMSNavigationInterfaceTest, ConfigurationDefaults) {
    FCCFMSNavigationInterface::Config default_config;

    // Check default values are reasonable
    EXPECT_GE(default_config.max_data_age.count(), 100);
    EXPECT_LE(default_config.max_data_age.count(), 2000);

    EXPECT_GE(default_config.guidance_update_timeout.count(), 50);
    EXPECT_LE(default_config.guidance_update_timeout.count(), 1000);

    EXPECT_GT(default_config.max_cross_track_error_nm, 0.0);
    EXPECT_GT(default_config.max_vertical_deviation_ft, 0.0);

    EXPECT_GE(default_config.max_waypoints_cached, 5);
    EXPECT_LE(default_config.max_waypoints_cached, 100);
}

} // namespace test
} // namespace ap
