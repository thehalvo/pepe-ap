#include <gtest/gtest.h>
#include "rnp_rnav_approach_system.h"
#include "rnp_rnav_autopilot_integration.h"
#include "navigation_database.h"
#include "fms_interface.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "sensors/gps_ins_integration.h"
#include <cmath>
#include <iostream>
#include <thread>
#include <chrono>
#include <vector>

namespace ap {
namespace test {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::vector<autopilot::sensors::GPSRawMeasurement> createHealthyGpsMeasurements(
    const Eigen::Vector3d& receiver_position,
    const Eigen::Vector3d& receiver_velocity) {
    std::vector<autopilot::sensors::GPSRawMeasurement> measurements;
    constexpr int satellite_count = 8;
    constexpr double orbital_range_m = 20200000.0;
    const double elevation_rad = 45.0 * kPi / 180.0;

    for (int index = 0; index < satellite_count; ++index) {
        autopilot::sensors::GPSRawMeasurement measurement{};
        const double azimuth_rad = static_cast<double>(index) * 2.0 * kPi /
                                   static_cast<double>(satellite_count);
        measurement.satellite_prn = static_cast<uint8_t>(index + 1);
        measurement.satellite_position_ecef_m = receiver_position + Eigen::Vector3d(
            orbital_range_m * std::cos(elevation_rad) * std::cos(azimuth_rad),
            orbital_range_m * std::cos(elevation_rad) * std::sin(azimuth_rad),
            orbital_range_m * std::sin(elevation_rad));
        measurement.satellite_velocity_ecef_ms = Eigen::Vector3d(0.0, 3880.0, 0.0);

        const Eigen::Vector3d line_of_sight =
            measurement.satellite_position_ecef_m - receiver_position;
        measurement.pseudorange_m = line_of_sight.norm() +
            autopilot::sensors::GPSMeasurementPredictor::sagnacCorrection(
                receiver_position, measurement.satellite_position_ecef_m);
        measurement.pseudorange_rate_ms =
            (measurement.satellite_velocity_ecef_ms - receiver_velocity).dot(
                line_of_sight.normalized());
        measurement.cnr_db_hz = 45.0;
        measurement.cycle_slip_detected = false;
        measurement.half_cycle_resolved = true;
        measurement.lock_time_s = 100;
        measurement.timestamp = std::chrono::steady_clock::now();
        measurements.push_back(measurement);
    }

    return measurements;
}

bool initializeHealthyGps(
    const std::shared_ptr<autopilot::sensors::GPSINSTightlyCoupledIntegration>& gps_ins) {
    if (!gps_ins->initialize(Eigen::Vector3d(-2706174.0, -4261066.0, 3885731.0),
                             Eigen::Vector3d::Zero(),
                             Eigen::Quaterniond::Identity())) {
        std::cerr << "gps test initialization failed" << std::endl;
        return false;
    }

    for (int epoch = 0; epoch < 2; ++epoch) {
        auto navigation = gps_ins->getNavigationSolution();
        autopilot::sensors::GPSData gps_solution{};
        gps_solution.latitude_deg = navigation.latitude_rad * 180.0 / kPi;
        gps_solution.longitude_deg = navigation.longitude_rad * 180.0 / kPi;
        gps_solution.altitude_msl_m = navigation.altitude_m;
        gps_solution.velocity_north_ms = navigation.velocity_ned_ms.x();
        gps_solution.velocity_east_ms = navigation.velocity_ned_ms.y();
        gps_solution.velocity_down_ms = navigation.velocity_ned_ms.z();

        if (!gps_ins->processGPSMeasurements(
                createHealthyGpsMeasurements(navigation.position_ecef_m,
                                             navigation.velocity_ecef_ms),
                gps_solution)) {
            std::cerr << "gps test measurement epoch failed: " << epoch << std::endl;
            return false;
        }
    }

    auto navigation = gps_ins->getNavigationSolution();
    std::cerr << "gps test state " << static_cast<int>(navigation.integration_state)
              << " valid " << navigation.solution_valid
              << " position " << navigation.position_uncertainty_m.norm()
              << " velocity " << navigation.velocity_uncertainty_ms.norm()
              << " attitude " << navigation.attitude_uncertainty_rad.norm() * 180.0 / kPi
              << " innovation " << navigation.innovation_chi_squared << std::endl;
    return gps_ins->isHealthy();
}

RNPApproachProcedure createIntegrationProcedure() {
    RNPApproachProcedure procedure;
    procedure.procedure_id = "TEST01";
    procedure.airport_icao = "KSEA";
    procedure.runway_id = "01";
    procedure.approach_type = RNAVApproachType::LNAV_VNAV;
    procedure.effective_date = std::chrono::steady_clock::now() - std::chrono::hours(1);
    procedure.expiry_date = std::chrono::steady_clock::now() + std::chrono::hours(24);
    procedure.vertical_path_angle = 3.0;

    RNPApproachProcedure::ApproachSegment final_segment;
    final_segment.segment_name = "FINAL";
    final_segment.required_rnp = RNPValue::RNP_0_3;

    Waypoint final_waypoint;
    final_waypoint.identifier = "FIN01";
    final_waypoint.position = Position{47.4, -122.3, 1000.0, true};
    final_segment.waypoints.push_back(final_waypoint);
    procedure.segments.push_back(final_segment);

    procedure.final_approach_point = GeoPosition{47.4, -122.3, 1000.0};
    procedure.missed_approach_point = GeoPosition{47.35, -122.25, 800.0};
    return procedure;
}

bool prepareAutopilotForApproach(AutopilotFlightDirector& autopilot) {
    if (autopilot.requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL) !=
        StatusCode::OK) {
        return false;
    }

    AircraftState state{};
    ControlCommands pilot_input{};

    state.altitude = 100.0;
    state.airspeed = 120.0;
    if (autopilot.processInputs(state, pilot_input) != StatusCode::OK ||
        autopilot.getCurrentFlightPhase() != FlightPhase::INITIAL_CLIMB) {
        return false;
    }

    state.altitude = 5000.0;
    state.airspeed = 180.0;
    if (autopilot.processInputs(state, pilot_input) != StatusCode::OK ||
        autopilot.getCurrentFlightPhase() != FlightPhase::CLIMB) {
        return false;
    }

    state.altitude = 35000.0;
    state.airspeed = 280.0;
    if (autopilot.processInputs(state, pilot_input) != StatusCode::OK ||
        autopilot.getCurrentFlightPhase() != FlightPhase::CRUISE) {
        return false;
    }

    if (autopilot.requestFlightPhaseTransition(FlightPhase::DESCENT) != StatusCode::OK ||
        autopilot.requestFlightPhaseTransition(FlightPhase::APPROACH) != StatusCode::OK) {
        return false;
    }

    state.altitude = 3000.0;
    state.airspeed = 180.0;
    return autopilot.processInputs(state, pilot_input) == StatusCode::OK &&
           autopilot.getCurrentFlightPhase() == FlightPhase::APPROACH;
}

}

class RNPRNAVApproachSystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test configuration
        config_.rnp_alert_threshold = 0.9;
        config_.rnp_caution_threshold = 0.75;
        config_.rf_leg_capable = true;
        config_.vnav_capable = true;
        config_.sbas_capable = false;
        
        // Create system components
        AircraftConfiguration aircraft_config;
        aircraft_config.has_rnp_capability = true;
        aircraft_config.has_rf_leg_capability = true;
        
        nav_database_ = std::make_shared<NavigationDatabaseManager>(aircraft_config);
        fms_interface_ = std::make_shared<FMSInterface>(aircraft_config);
        
        autopilot::sensors::GPSINSConfig gps_config;
        gps_config.initial_position_uncertainty_m = 1.0;
        gps_config.initial_velocity_uncertainty_ms = 0.1;
        gps_config.initial_attitude_uncertainty_deg = 0.1;
        gps_ins_ = std::make_shared<autopilot::sensors::GPSINSTightlyCoupledIntegration>(gps_config);
        
        // Create RNP system
        rnp_system_ = std::make_unique<RNPRNAVApproachSystem>(config_);
        
        // Initialize systems
        ASSERT_EQ(nav_database_->initialize(), StatusCode::OK);
        ASSERT_EQ(fms_interface_->initialize(), StatusCode::OK);
        ASSERT_TRUE(initializeHealthyGps(gps_ins_));
        ASSERT_EQ(rnp_system_->initialize(nav_database_, fms_interface_, gps_ins_),
                  StatusCode::SUCCESS);
    }
    
    void TearDown() override {
        rnp_system_.reset();
    }
    
    // Create test approach procedure
    RNPApproachProcedure createTestProcedure() {
        RNPApproachProcedure procedure;
        procedure.procedure_id = "RNAV32R";
        procedure.airport_icao = "KSEA";
        procedure.runway_id = "32R";
        procedure.approach_type = RNAVApproachType::LNAV_VNAV;
        
        // Initial approach segment
        RNPApproachProcedure::ApproachSegment initial_segment;
        initial_segment.segment_name = "INITIAL";
        initial_segment.required_rnp = RNPValue::RNP_1;
        initial_segment.minimum_altitude = 3000.0;
        
        // Add waypoints
        Waypoint iaf;
        iaf.identifier = "MOVVE";
        iaf.position = Position{47.5, -122.5, 3000.0, true};
        iaf.leg_type = LegType::TRACK_TO_FIX;
        initial_segment.waypoints.push_back(iaf);
        
        Waypoint if_wp;
        if_wp.identifier = "FINLE";
        if_wp.position = Position{47.45, -122.4, 2500.0, true};
        if_wp.leg_type = LegType::TRACK_TO_FIX;
        initial_segment.waypoints.push_back(if_wp);
        
        procedure.segments.push_back(initial_segment);
        
        // Final approach segment
        RNPApproachProcedure::ApproachSegment final_segment;
        final_segment.segment_name = "FINAL";
        final_segment.required_rnp = RNPValue::RNP_0_3;
        final_segment.minimum_altitude = 1000.0;
        
        Waypoint faf;
        faf.identifier = "JIPNY";
        faf.position = Position{47.4, -122.35, 2000.0, true};
        faf.leg_type = LegType::TRACK_TO_FIX;
        final_segment.waypoints.push_back(faf);
        
        Waypoint map;
        map.identifier = "RW32R";
        map.position = Position{47.35, -122.3, 400.0, true};
        map.leg_type = LegType::TRACK_TO_FIX;
        final_segment.waypoints.push_back(map);
        
        procedure.segments.push_back(final_segment);
        
        // Set approach parameters
        procedure.final_approach_point = GeoPosition{faf.position.latitude_degrees, faf.position.longitude_degrees, faf.position.altitude_msl};
        procedure.missed_approach_point = GeoPosition{map.position.latitude_degrees, map.position.longitude_degrees, map.position.altitude_msl};
        procedure.vertical_path_angle = 3.0;
        procedure.threshold_crossing_height = 50.0;
        procedure.decision_altitude = 250.0;
        procedure.authorization_required = false;
        
        // Set validity
        procedure.effective_date = std::chrono::steady_clock::now() - std::chrono::hours(24);
        procedure.expiry_date = std::chrono::steady_clock::now() + std::chrono::hours(24*28);
        procedure.database_cycle = 2401;
        
        return procedure;
    }
    
    // Create test aircraft state
    AircraftState createTestState(double lat, double lon, double alt) {
        AircraftState state;
        state.position.latitude = lat;
        state.position.longitude = lon;
        state.altitude = alt;
        state.airspeed = 180.0;
        state.ground_speed = 175.0;
        state.track = 315.0; // Northwest
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 315.0;
        return state;
    }
    
    RNPApproachConfig config_;
    std::unique_ptr<RNPRNAVApproachSystem> rnp_system_;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::shared_ptr<FMSInterface> fms_interface_;
    std::shared_ptr<autopilot::sensors::GPSINSTightlyCoupledIntegration> gps_ins_;
};

//=============================================================================
// Basic Functionality Tests
//=============================================================================

TEST_F(RNPRNAVApproachSystemTest, InitializationTest) {
    EXPECT_FALSE(rnp_system_->isApproachActive());
    EXPECT_EQ(rnp_system_->getCurrentPhase(), RNPApproachPhase::INACTIVE);
    EXPECT_FALSE(rnp_system_->getLoadedProcedure().has_value());
}

TEST_F(RNPRNAVApproachSystemTest, LoadProcedureTest) {
    auto procedure = createTestProcedure();
    auto result = rnp_system_->loadApproachProcedure(procedure);
    
    ASSERT_EQ(result, StatusCode::SUCCESS);
    ASSERT_TRUE(rnp_system_->getLoadedProcedure().has_value());
    
    auto loaded = rnp_system_->getLoadedProcedure().value();
    EXPECT_EQ(loaded.procedure_id, "RNAV32R");
    EXPECT_EQ(loaded.airport_icao, "KSEA");
    EXPECT_EQ(loaded.segments.size(), 2);
}

TEST_F(RNPRNAVApproachSystemTest, InvalidProcedureTest) {
    RNPApproachProcedure invalid_procedure;
    // Missing required fields
    
    auto result = rnp_system_->loadApproachProcedure(invalid_procedure);
    EXPECT_NE(result, StatusCode::SUCCESS);
}

TEST_F(RNPRNAVApproachSystemTest, ArmApproachTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    
    auto result = rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(rnp_system_->getCurrentPhase(), RNPApproachPhase::ARMED);
}

TEST_F(RNPRNAVApproachSystemTest, ActivateApproachTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    
    auto result = rnp_system_->activateApproach();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(rnp_system_->isApproachActive());
    EXPECT_EQ(rnp_system_->getCurrentPhase(), RNPApproachPhase::INITIAL_APPROACH);
}

//=============================================================================
// Guidance Calculation Tests
//=============================================================================

TEST_F(RNPRNAVApproachSystemTest, LateralGuidanceTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    // Position near first waypoint
    auto state = createTestState(47.48, -122.48, 3000.0);
    ASSERT_EQ(rnp_system_->updateGuidance(state), StatusCode::SUCCESS);
    
    auto guidance = rnp_system_->getGuidance();
    EXPECT_TRUE(guidance.lateral_guidance_valid);
    EXPECT_NEAR(guidance.distance_to_waypoint_nm, 1.5, 0.5); // Approximate
    EXPECT_EQ(guidance.active_waypoint_id, "MOVVE");
}

TEST_F(RNPRNAVApproachSystemTest, VerticalGuidanceTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    // Force to final approach phase
    auto state = createTestState(47.38, -122.33, 1800.0);
    
    // Update multiple times to transition to final approach
    for (int i = 0; i < 5; i++) {
        rnp_system_->updateGuidance(state);
    }
    
    auto guidance = rnp_system_->getGuidance();
    if (guidance.vertical_guidance_available) {
        EXPECT_GT(guidance.sink_rate_fpm, -1500.0);
        EXPECT_LT(guidance.sink_rate_fpm, -300.0);
        EXPECT_NEAR(guidance.vertical_path_angle_deg, 3.0, 0.1);
    }
}

TEST_F(RNPRNAVApproachSystemTest, CrossTrackErrorTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    // Position right of course
    auto state = createTestState(47.49, -122.47, 3000.0);
    ASSERT_EQ(rnp_system_->updateGuidance(state), StatusCode::SUCCESS);
    
    auto guidance = rnp_system_->getGuidance();
    EXPECT_GT(guidance.cross_track_error_nm, 0.0); // Right of track
    EXPECT_LT(guidance.cross_track_error_nm, 1.0); // But not too far
}

//=============================================================================
// RNP Monitoring Tests
//=============================================================================

TEST_F(RNPRNAVApproachSystemTest, ANPCalculationTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    auto state = createTestState(47.48, -122.48, 3000.0);
    ASSERT_EQ(rnp_system_->updateGuidance(state), StatusCode::SUCCESS);
    
    auto performance = rnp_system_->getPerformanceMetrics();
    EXPECT_GT(performance.horizontal_anp_nm, 0.0);
    EXPECT_LT(performance.horizontal_anp_nm, 1.0); // Should be well within RNP 1
    EXPECT_EQ(performance.rnp_level, RNPValue::RNP_1);
}

TEST_F(RNPRNAVApproachSystemTest, RNPContainmentMonitoringTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    auto state = createTestState(47.48, -122.48, 3000.0);
    ASSERT_EQ(rnp_system_->updateGuidance(state), StatusCode::SUCCESS);
    
    auto performance = rnp_system_->getPerformanceMetrics();
    EXPECT_EQ(performance.containment_status, RNPContainmentStatus::NORMAL);
    EXPECT_LT(performance.containment_ratio, 1.0);
    EXPECT_TRUE(performance.integrity_available);
}

TEST_F(RNPRNAVApproachSystemTest, RNPAlertingTest) {
    RNPMonitoringSystem monitor({0.75, 0.9, 1.0, 6.0});
    
    NavigationPerformance perf;
    perf.horizontal_anp_nm = 0.5;
    perf.required_rnp_nm = 1.0;
    perf.containment_ratio = 0.5;
    
    auto status = monitor.updateMonitoring(perf);
    EXPECT_EQ(status, RNPContainmentStatus::NORMAL);
    EXPECT_FALSE(monitor.isAlertRequired());
    
    // Test caution level
    perf.horizontal_anp_nm = 0.8;
    perf.containment_ratio = 0.8;
    status = monitor.updateMonitoring(perf);
    EXPECT_EQ(status, RNPContainmentStatus::CAUTION);
    
    // Test warning level
    perf.horizontal_anp_nm = 0.95;
    perf.containment_ratio = 0.95;
    status = monitor.updateMonitoring(perf);
    EXPECT_EQ(status, RNPContainmentStatus::WARNING);
    EXPECT_TRUE(monitor.isAlertRequired());
    
    // Test exceeded
    perf.horizontal_anp_nm = 1.1;
    perf.containment_ratio = 1.1;
    status = monitor.updateMonitoring(perf);
    EXPECT_EQ(status, RNPContainmentStatus::EXCEEDED);
    EXPECT_TRUE(monitor.isAlertRequired());
    EXPECT_EQ(monitor.getAlertMessage(), "RNP EXCEEDED - EXECUTE MISSED APPROACH");
}

//=============================================================================
// Phase Transition Tests
//=============================================================================

TEST_F(RNPRNAVApproachSystemTest, PhaseTransitionTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    EXPECT_EQ(rnp_system_->getCurrentPhase(), RNPApproachPhase::INITIAL_APPROACH);
    
    // Position near FAF
    auto state = createTestState(47.41, -122.36, 2100.0);
    for (int i = 0; i < 5; i++) {
        rnp_system_->updateGuidance(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // Should transition to intermediate or final
    auto phase = rnp_system_->getCurrentPhase();
    EXPECT_TRUE(phase == RNPApproachPhase::INTERMEDIATE_APPROACH ||
                phase == RNPApproachPhase::FINAL_APPROACH);
}

TEST_F(RNPRNAVApproachSystemTest, MissedApproachTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    auto result = rnp_system_->executeMissedApproach();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(rnp_system_->getCurrentPhase(), RNPApproachPhase::MISSED_APPROACH);
}

//=============================================================================
// Integration Tests
//=============================================================================

TEST_F(RNPRNAVApproachSystemTest, AutopilotCouplingTest) {
    AircraftConfiguration aircraft_config;
    auto autopilot = std::make_shared<AutopilotFlightDirector>(aircraft_config);
    autopilot->initialize();
    ASSERT_EQ(autopilot->initializeFMSIntegration(fms_interface_, nav_database_),
              StatusCode::OK);
    ASSERT_TRUE(prepareAutopilotForApproach(*autopilot));
    
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    auto result = rnp_system_->coupleToAutopilot(*autopilot);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    
    auto state = autopilot->getCurrentState();
    EXPECT_TRUE(state.current_mode == AutopilotMode::APPROACH_VNAV ||
                state.current_mode == AutopilotMode::APPROACH);
}

TEST_F(RNPRNAVApproachSystemTest, DeviationDisplayTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    auto state = createTestState(47.48, -122.48, 3000.0);
    ASSERT_EQ(rnp_system_->updateGuidance(state), StatusCode::SUCCESS);
    
    double lateral_dots, vertical_dots;
    auto result = rnp_system_->getDeviationDisplay(lateral_dots, vertical_dots);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_GE(lateral_dots, -2.0);
    EXPECT_LE(lateral_dots, 2.0);
}

//=============================================================================
// RF Leg Tests
//=============================================================================

TEST_F(RNPRNAVApproachSystemTest, RFLegDetectionTest) {
    auto procedure = createTestProcedure();
    
    // Add RF leg to procedure
    procedure.segments[0].rf_leg_required = true;
    procedure.segments[0].waypoints[0].leg_type = LegType::RADIUS_TO_FIX;
    
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    EXPECT_TRUE(rnp_system_->isRFLegRequired());
}

//=============================================================================
// Certification Evidence Tests
//=============================================================================

TEST_F(RNPRNAVApproachSystemTest, CertificationEvidenceTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    // Perform several guidance updates
    auto state = createTestState(47.48, -122.48, 3000.0);
    for (int i = 0; i < 10; i++) {
        rnp_system_->updateGuidance(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    auto evidence = rnp_system_->getCertificationEvidence();
    EXPECT_FALSE(evidence.empty());
    EXPECT_TRUE(evidence.find("timing_guidance_update_us") != evidence.end());
    EXPECT_TRUE(evidence.find("event_approach_armed") != evidence.end());
    EXPECT_TRUE(evidence.find("event_approach_activated") != evidence.end());
    EXPECT_TRUE(evidence.find("certification_log") != evidence.end());
}

TEST_F(RNPRNAVApproachSystemTest, PerformanceTimingTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->armApproach(RNAVApproachType::LNAV_VNAV), StatusCode::SUCCESS);
    ASSERT_EQ(rnp_system_->activateApproach(), StatusCode::SUCCESS);
    
    auto state = createTestState(47.48, -122.48, 3000.0);
    
    // Measure guidance update time
    auto start = std::chrono::steady_clock::now();
    auto result = rnp_system_->updateGuidance(state);
    auto end = std::chrono::steady_clock::now();
    
    EXPECT_EQ(result, StatusCode::SUCCESS);
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    EXPECT_LT(duration.count(), 100); // Must complete within 100ms per requirements
}

//=============================================================================
// Error Handling Tests
//=============================================================================

TEST_F(RNPRNAVApproachSystemTest, InvalidApproachTypeTest) {
    auto procedure = createTestProcedure();
    procedure.approach_type = RNAVApproachType::LPV; // Requires SBAS
    
    // System doesn't have SBAS capability
    auto result = rnp_system_->loadApproachProcedure(procedure);
    EXPECT_NE(result, StatusCode::SUCCESS);
}

TEST_F(RNPRNAVApproachSystemTest, ExpiredDatabaseTest) {
    auto procedure = createTestProcedure();
    procedure.expiry_date = std::chrono::steady_clock::now() - std::chrono::hours(24);
    
    auto result = rnp_system_->loadApproachProcedure(procedure);
    EXPECT_NE(result, StatusCode::SUCCESS);
}

TEST_F(RNPRNAVApproachSystemTest, ActivateWithoutArmTest) {
    auto procedure = createTestProcedure();
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    
    // Try to activate without arming
    auto result = rnp_system_->activateApproach();
    EXPECT_NE(result, StatusCode::SUCCESS);
}

//=============================================================================
// Integration Manager Tests
//=============================================================================

class RNPAutopilotIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        aircraft_config_.has_rnp_capability = true;
        aircraft_config_.has_rf_leg_capability = true;
        
        // Create system components
        RNPApproachConfig rnp_config;
        rnp_config.rf_leg_capable = true;
        rnp_config.vnav_capable = true;
        rnp_system_ = std::make_shared<RNPRNAVApproachSystem>(rnp_config);
        
        autopilot_ = std::make_shared<AutopilotFlightDirector>(aircraft_config_);
        
        fcc_ = std::make_shared<FlightControlComputer>();
        
        // Create integration manager
        integration_ = std::make_unique<RNPRNAVAutopilotIntegration>();
        
        // Initialize
        nav_database_ = std::make_shared<NavigationDatabaseManager>(aircraft_config_);
        fms_interface_ = std::make_shared<FMSInterface>(aircraft_config_);
        autopilot::sensors::GPSINSConfig gps_config;
        gps_config.initial_position_uncertainty_m = 1.0;
        gps_config.initial_velocity_uncertainty_ms = 0.1;
        gps_config.initial_attitude_uncertainty_deg = 0.1;
        gps_ins_ = std::make_shared<autopilot::sensors::GPSINSTightlyCoupledIntegration>(gps_config);
        
        ASSERT_EQ(nav_database_->initialize(), StatusCode::OK);
        ASSERT_EQ(fms_interface_->initialize(), StatusCode::OK);
        ASSERT_TRUE(initializeHealthyGps(gps_ins_));
        fms_integration_ = std::make_shared<FMSAutopilotIntegration>(
            fms_interface_, nav_database_);
        ASSERT_EQ(fms_integration_->initialize(), StatusCode::OK);
        ASSERT_EQ(rnp_system_->initialize(nav_database_, fms_interface_, gps_ins_),
                  StatusCode::SUCCESS);
        ASSERT_EQ(autopilot_->initialize(), StatusCode::OK);
        ASSERT_EQ(autopilot_->initializeFMSIntegration(fms_interface_, nav_database_),
                  StatusCode::OK);
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
        
        ASSERT_EQ(integration_->initialize(rnp_system_, autopilot_, fms_integration_, fcc_),
                  StatusCode::SUCCESS);
    }
    
    AircraftConfiguration aircraft_config_;
    std::unique_ptr<RNPRNAVAutopilotIntegration> integration_;
    std::shared_ptr<RNPRNAVApproachSystem> rnp_system_;
    std::shared_ptr<AutopilotFlightDirector> autopilot_;
    std::shared_ptr<FMSAutopilotIntegration> fms_integration_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::shared_ptr<FMSInterface> fms_interface_;
    std::shared_ptr<autopilot::sensors::GPSINSTightlyCoupledIntegration> gps_ins_;
};

TEST_F(RNPAutopilotIntegrationTest, IntegrationInitializationTest) {
    EXPECT_EQ(integration_->getIntegrationStatus(), RNPIntegrationStatus::STANDBY);
    EXPECT_FALSE(integration_->isRNPApproachAvailable()); // No procedure loaded
}

TEST_F(RNPAutopilotIntegrationTest, ModeSelectionTest) {
    RNPModeSelection mode_selection;
    mode_selection.rnp_approach_armed = true;
    mode_selection.vnav_enabled = true;
    mode_selection.selected_approach_type = RNAVApproachType::LNAV_VNAV;
    mode_selection.auto_sequencing_enabled = true;
    
    auto procedure = createIntegrationProcedure();
    
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);
    
    auto result = integration_->armRNPApproach(mode_selection);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(integration_->getIntegrationStatus(), RNPIntegrationStatus::ARMED);
}

TEST_F(RNPAutopilotIntegrationTest, GuidanceConversionTest) {
    auto procedure = createIntegrationProcedure();
    
    ASSERT_EQ(rnp_system_->loadApproachProcedure(procedure), StatusCode::SUCCESS);

    AircraftState state;
    state.position.latitude = 0.01;
    state.position.longitude = 0.01;
    state.altitude = 1500.0;
    state.airspeed = 150.0;
    state.ground_speed = 150.0;
    state.track = 270.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = true;
    state.approach_captured = true;

    ASSERT_EQ(autopilot_->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL),
              StatusCode::OK);
    ASSERT_EQ(autopilot_->requestFlightPhaseTransition(FlightPhase::INITIAL_CLIMB),
              StatusCode::OK);
    ASSERT_EQ(autopilot_->requestFlightPhaseTransition(FlightPhase::CLIMB),
              StatusCode::OK);
    ASSERT_EQ(autopilot_->requestFlightPhaseTransition(FlightPhase::CRUISE),
              StatusCode::OK);
    ASSERT_EQ(autopilot_->requestFlightPhaseTransition(FlightPhase::DESCENT),
              StatusCode::OK);
    ASSERT_EQ(autopilot_->requestFlightPhaseTransition(FlightPhase::APPROACH),
              StatusCode::OK);
    ControlCommands pilot_input;
    ASSERT_EQ(autopilot_->processInputs(state, pilot_input), StatusCode::OK);
    
    RNPModeSelection mode_selection;
    mode_selection.selected_approach_type = RNAVApproachType::LNAV_VNAV;
    ASSERT_EQ(integration_->armRNPApproach(mode_selection), StatusCode::SUCCESS);
    ASSERT_EQ(integration_->activateRNPApproach(), StatusCode::SUCCESS);
    
    // Process integration
    auto result = integration_->processIntegration(state);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    
    auto guidance = integration_->getIntegratedGuidance();
    EXPECT_TRUE(guidance.lateral_valid);
    EXPECT_GE(guidance.heading_command, 0.0);
    EXPECT_LE(guidance.heading_command, 360.0);
}

TEST_F(RNPAutopilotIntegrationTest, SelfTestTest) {
    auto result = integration_->performSelfTest();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(RNPAutopilotIntegrationTest, CertificationMetricsTest) {
    auto metrics = integration_->getCertificationMetrics();
    EXPECT_FALSE(metrics.empty());
    EXPECT_TRUE(metrics.find("integration_status") != metrics.end());
    EXPECT_TRUE(metrics.find("rnp_mode_active") != metrics.end());
}

//=============================================================================
// Health Monitor Tests
//=============================================================================

TEST(RNPHealthMonitorTest, SystemHealthTest) {
    RNPSystemHealthMonitor monitor;
    
    // Create test systems
    RNPApproachConfig config;
    RNPRNAVApproachSystem rnp_system(config);
    RNPRNAVAutopilotIntegration integration;
    
    auto status = monitor.updateHealthStatus(rnp_system, integration);
    
    // Initially unhealthy because systems not initialized
    EXPECT_FALSE(status.system_healthy);
    EXPECT_FALSE(status.active_faults.empty());
}

TEST(RNPHealthMonitorTest, AvailabilityCalculationTest) {
    RNPSystemHealthMonitor monitor;
    
    // Initial availability should be 0
    EXPECT_EQ(monitor.getSystemAvailability(), 0.0);
    
    // After some updates, availability should be calculated
    RNPApproachConfig config;
    RNPRNAVApproachSystem rnp_system(config);
    RNPRNAVAutopilotIntegration integration;
    
    for (int i = 0; i < 5; i++) {
        monitor.updateHealthStatus(rnp_system, integration);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // Should have some availability data
    auto availability = monitor.getSystemAvailability();
    EXPECT_GE(availability, 0.0);
    EXPECT_LE(availability, 100.0);
}

} // namespace test
} // namespace ap
