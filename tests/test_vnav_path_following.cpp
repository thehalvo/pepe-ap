#include <gtest/gtest.h>
#include "vnav_path_following.h"
#include "vnav_autopilot_integration.h"
#include "vnav_performance_monitor.h"
#include "flight_control_computer.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <thread>
#include <cmath>

namespace ap {
namespace test {

/**
 * @brief Test fixture for VNAV path following system
 */
class VNAVPathFollowingTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create standard aircraft configuration
        aircraft_config_ = AircraftConfiguration{};
        aircraft_config_.max_altitude = 41000.0;
        aircraft_config_.max_climb_rate = 3000.0;
        aircraft_config_.max_descent_rate = 4000.0;
        aircraft_config_.cruise_altitude = 35000.0;
        aircraft_config_.cruise_speed = 450.0;
        aircraft_config_.climb_speed = 280.0;
        aircraft_config_.descent_speed = 280.0;
        
        // Create VNAV system
        vnav_system_ = std::make_shared<VNAVPathFollowing>(aircraft_config_);
        
        // Create test flight plan
        createTestFlightPlan();
        
        // Create test aircraft state
        createTestAircraftState();
    }
    
    void createTestFlightPlan() {
        test_flight_plan_.flight_plan_id = "TEST001";
        test_flight_plan_.departure_airport = "KJFK";
        test_flight_plan_.arrival_airport = "KLAX";
        test_flight_plan_.is_valid = true;
        test_flight_plan_.is_active = true;
        
        // Add waypoints
        Waypoint wpt1;
        wpt1.identifier = "CLIMB1";
        wpt1.position.latitude_degrees = 40.7;
        wpt1.position.longitude_degrees = -73.8;
        wpt1.position.altitude_msl = 15000.0;
        wpt1.position.position_valid = true;
        wpt1.target_altitude = 15000.0;
        wpt1.altitude_constraint = true;
        wpt1.distance_nm = 50.0;
        test_flight_plan_.waypoints.push_back(wpt1);
        
        Waypoint wpt2;
        wpt2.identifier = "CRUISE";
        wpt2.position.latitude_degrees = 41.0;
        wpt2.position.longitude_degrees = -95.0;
        wpt2.position.altitude_msl = 35000.0;
        wpt2.position.position_valid = true;
        wpt2.target_altitude = 35000.0;
        wpt2.altitude_constraint = true;
        wpt2.distance_nm = 500.0;
        test_flight_plan_.waypoints.push_back(wpt2);
        
        Waypoint wpt3;
        wpt3.identifier = "DESCNT";
        wpt3.position.latitude_degrees = 35.0;
        wpt3.position.longitude_degrees = -115.0;
        wpt3.position.altitude_msl = 10000.0;
        wpt3.position.position_valid = true;
        wpt3.target_altitude = 10000.0;
        wpt3.altitude_constraint = true;
        wpt3.distance_nm = 1800.0;
        test_flight_plan_.waypoints.push_back(wpt3);
        
        test_flight_plan_.total_distance_nm = 2350.0;
    }
    
    void createTestAircraftState() {
        test_state_.altitude = 5000.0;
        test_state_.airspeed = 250.0;
        test_state_.ground_speed = 240.0;
        test_state_.vertical_speed = 0.0;
        test_state_.attitude.pitch = 2.5;
        test_state_.attitude.roll = 0.0;
        test_state_.position.latitude = 40.6;
        test_state_.position.longitude = -73.7;
        test_state_.position.altitude = 5000.0;
    }
    
    AircraftConfiguration aircraft_config_;
    std::shared_ptr<VNAVPathFollowing> vnav_system_;
    FlightPlan test_flight_plan_;
    AircraftState test_state_;
};

/**
 * @brief Test VNAV system initialization
 */
TEST_F(VNAVPathFollowingTest, TestInitialization) {
    auto status = vnav_system_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    
    // Verify initial state
    EXPECT_EQ(vnav_system_->getCurrentMode(), VNAVPathMode::IDLE);
    EXPECT_FALSE(vnav_system_->getActivePath().is_valid);
    EXPECT_DOUBLE_EQ(vnav_system_->getVerticalDeviation(), 0.0);
}

/**
 * @brief Test vertical path computation for climb
 */
TEST_F(VNAVPathFollowingTest, TestClimbPathComputation) {
    ASSERT_EQ(vnav_system_->initialize(), StatusCode::OK);
    
    // Compute path in climb phase
    auto status = vnav_system_->computeVerticalPath(test_flight_plan_, test_state_);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Verify path was computed
    auto path = vnav_system_->getActivePath();
    EXPECT_TRUE(path.is_valid);
    EXPECT_GT(path.segments.size(), 0);
    
    // Verify climb mode
    EXPECT_EQ(vnav_system_->getCurrentMode(), VNAVPathMode::CLIMB);
    
    // Check first segment is climb
    if (!path.segments.empty()) {
        EXPECT_EQ(path.segments[0].type, VerticalPathSegmentType::CONSTANT_CLIMB);
        EXPECT_GT(path.segments[0].vertical_speed_fpm, 0);
        EXPECT_EQ(path.segments[0].start_altitude, test_state_.altitude);
    }
}

/**
 * @brief Test vertical path computation for descent
 */
TEST_F(VNAVPathFollowingTest, TestDescentPathComputation) {
    ASSERT_EQ(vnav_system_->initialize(), StatusCode::OK);
    
    // Set aircraft at cruise altitude
    test_state_.altitude = 35000.0;
    test_flight_plan_.active_waypoint_index = 1; // At cruise waypoint
    
    // Compute path in descent phase
    auto status = vnav_system_->computeVerticalPath(test_flight_plan_, test_state_);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Verify descent planning
    auto performance = vnav_system_->getPerformanceData();
    EXPECT_GT(performance.distance_to_tod_nm, 0);
    EXPECT_EQ(performance.top_of_descent_altitude, test_state_.altitude);
}

/**
 * @brief Test path following update
 */
TEST_F(VNAVPathFollowingTest, TestPathFollowingUpdate) {
    ASSERT_EQ(vnav_system_->initialize(), StatusCode::OK);
    ASSERT_EQ(vnav_system_->computeVerticalPath(test_flight_plan_, test_state_), StatusCode::OK);
    
    // Update path following
    auto guidance = vnav_system_->updatePathFollowing(test_state_);
    
    // Verify guidance is valid
    EXPECT_TRUE(guidance.guidance_valid);
    EXPECT_EQ(guidance.active_mode, FMSNavigationMode::VNAV);
    
    // Should command climb
    EXPECT_GT(guidance.target_vertical_speed, 0);
    EXPECT_GT(guidance.target_altitude, test_state_.altitude);
}

/**
 * @brief Test altitude constraint handling
 */
TEST_F(VNAVPathFollowingTest, TestAltitudeConstraints) {
    ASSERT_EQ(vnav_system_->initialize(), StatusCode::OK);
    
    // Add altitude constraint
    VerticalPathConstraint constraint;
    constraint.waypoint_id = "RESTR1";
    constraint.altitude_type = AltitudeConstraintType::AT_OR_BELOW;
    constraint.target_altitude = 8000.0;
    constraint.distance_nm = 100.0;
    constraint.is_mandatory = true;
    
    auto status = vnav_system_->addAltitudeConstraint(constraint);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Compute path with constraint
    status = vnav_system_->computeVerticalPath(test_flight_plan_, test_state_);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Verify constraint is in path
    auto path = vnav_system_->getActivePath();
    EXPECT_EQ(path.constraints.size(), 1);
    EXPECT_EQ(path.constraints[0].waypoint_id, "RESTR1");
}

/**
 * @brief Test TOD calculation
 */
TEST_F(VNAVPathFollowingTest, TestTODCalculation) {
    ASSERT_EQ(vnav_system_->initialize(), StatusCode::OK);
    
    // Set at cruise altitude
    test_state_.altitude = 35000.0;
    
    // Compute path
    auto status = vnav_system_->computeVerticalPath(test_flight_plan_, test_state_);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Check TOD calculation
    auto performance = vnav_system_->getPerformanceData();
    
    // TOD should be reasonable distance from destination
    double expected_tod_distance = (35000.0 - 10000.0) / 6076.0 / std::tan(3.0 * M_PI / 180.0);
    EXPECT_NEAR(performance.distance_to_tod_nm, expected_tod_distance, 50.0);
    
    // Not at TOD yet
    EXPECT_FALSE(vnav_system_->isAtTopOfDescent());
}

/**
 * @brief Test energy state management
 */
TEST_F(VNAVPathFollowingTest, TestEnergyManagement) {
    ASSERT_EQ(vnav_system_->initialize(), StatusCode::OK);
    
    // High energy state (high speed, high altitude)
    test_state_.altitude = 35000.0;
    test_state_.airspeed = 500.0; // Over speed
    
    // Compute path and update
    ASSERT_EQ(vnav_system_->computeVerticalPath(test_flight_plan_, test_state_), StatusCode::OK);
    vnav_system_->updatePathFollowing(test_state_);
    
    // Check energy state
    auto energy_state = vnav_system_->getEnergyState();
    EXPECT_GT(energy_state.total_energy, 0);
    EXPECT_GT(energy_state.kinetic_energy, 0);
    EXPECT_GT(energy_state.potential_energy, 0);
}

/**
 * @brief Test VNAV autopilot integration
 */
class VNAVIntegrationTest : public VNAVPathFollowingTest {
protected:
    void SetUp() override {
        VNAVPathFollowingTest::SetUp();
        
        // Create FCC
        fcc_ = std::make_shared<FlightControlComputer>(50.0);
        fcc_->setAircraftConfiguration(aircraft_config_);
        
        // Create VNAV integration
        vnav_integration_ = std::make_shared<VNAVAutopilotIntegration>(vnav_system_, fcc_);
    }
    
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<VNAVAutopilotIntegration> vnav_integration_;
};

/**
 * @brief Test VNAV integration initialization
 */
TEST_F(VNAVIntegrationTest, TestIntegrationInitialization) {
    auto status = vnav_integration_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    
    // Verify initial status
    EXPECT_EQ(vnav_integration_->getStatus(), VNAVIntegrationStatus::READY);
    EXPECT_FALSE(vnav_integration_->isVNAVAvailable()); // No flight plan yet
}

/**
 * @brief Test VNAV mode validation
 */
TEST_F(VNAVIntegrationTest, TestModeValidation) {
    ASSERT_EQ(vnav_integration_->initialize(), StatusCode::OK);
    
    // Test validation without flight plan
    auto validation = vnav_integration_->validateModeTransition(
        AutopilotMode::ALTITUDE_HOLD, test_state_);
    
    EXPECT_FALSE(validation.transition_allowed);
    EXPECT_FALSE(validation.missing_conditions.empty());
    
    // Add flight plan
    vnav_integration_->updateFlightPlan(test_flight_plan_);
    
    // Test validation with adequate altitude
    test_state_.altitude = 1000.0;
    validation = vnav_integration_->validateModeTransition(
        AutopilotMode::ALTITUDE_HOLD, test_state_);
    
    EXPECT_TRUE(validation.transition_allowed);
}

/**
 * @brief Test VNAV command generation
 */
TEST_F(VNAVIntegrationTest, TestCommandGeneration) {
    ASSERT_EQ(vnav_integration_->initialize(), StatusCode::OK);
    
    // Create VNAV guidance
    VerticalGuidanceCommand vnav_guidance;
    vnav_guidance.target_altitude = 10000.0;
    vnav_guidance.target_vertical_speed = 1000.0;
    vnav_guidance.altitude_error_ft = 5000.0;
    vnav_guidance.guidance_valid = true;
    vnav_guidance.active_mode = FMSNavigationMode::VNAV;
    
    // Generate commands
    auto commands = vnav_integration_->generateVNAVCommands(test_state_, vnav_guidance);
    
    EXPECT_TRUE(commands.valid);
    EXPECT_NE(commands.pitch, 0.0);
    EXPECT_NE(commands.elevator, 0.0);
}

/**
 * @brief Test performance monitoring
 */
TEST_F(VNAVIntegrationTest, TestPerformanceMonitoring) {
    // Create performance monitor
    auto monitor = std::make_shared<VNAVPerformanceMonitor>(vnav_system_, vnav_integration_);
    
    auto status = monitor->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    
    // Record some samples
    monitor->recordSample(VNAVMetricType::PATH_COMPUTATION_TIME, 150.0, "test");
    monitor->recordSample(VNAVMetricType::VERTICAL_TRACKING_ERROR, 25.0, "test");
    monitor->recordSample(VNAVMetricType::PATH_COMPUTATION_TIME, 180.0, "test");
    
    // Get statistics
    auto stats = monitor->getStatistics(VNAVMetricType::PATH_COMPUTATION_TIME);
    EXPECT_EQ(stats.sample_count, 2);
    EXPECT_DOUBLE_EQ(stats.mean, 165.0);
    EXPECT_LE(stats.min_value, 150.0);
    EXPECT_GE(stats.max_value, 180.0);
}

/**
 * @brief Test VNAV timing requirements
 */
TEST_F(VNAVPathFollowingTest, TestTimingRequirements) {
    ASSERT_EQ(vnav_system_->initialize(), StatusCode::OK);
    
    // Measure path computation time
    auto start = std::chrono::steady_clock::now();
    auto status = vnav_system_->computeVerticalPath(test_flight_plan_, test_state_);
    auto end = std::chrono::steady_clock::now();
    
    EXPECT_EQ(status, StatusCode::OK);
    
    // Verify timing requirement (200ms)
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    EXPECT_LE(duration_ms, 200);
    
    // Check timing metrics
    auto metrics = vnav_system_->getTimingMetrics();
    auto computation_time_it = metrics.find("path_computation_time_ms");
    if (computation_time_it != metrics.end()) {
        EXPECT_LE(computation_time_it->second, 200.0);
    }
}

/**
 * @brief Test certification compliance
 */
TEST_F(VNAVIntegrationTest, TestCertificationCompliance) {
    auto monitor = std::make_shared<VNAVPerformanceMonitor>(vnav_system_, vnav_integration_);
    ASSERT_EQ(monitor->initialize(), StatusCode::OK);
    
    // Simulate operations
    vnav_integration_->initialize();
    vnav_integration_->updateFlightPlan(test_flight_plan_);
    
    // Record performance data
    monitor->recordSample(VNAVMetricType::PATH_COMPUTATION_TIME, 150.0);
    monitor->recordSample(VNAVMetricType::VERTICAL_TRACKING_ERROR, 30.0);
    monitor->recordSample(VNAVMetricType::CONSTRAINT_COMPLIANCE, 1.0);
    
    // Check compliance
    auto compliance = monitor->checkCertificationCompliance();
    
    // Verify key requirements
    EXPECT_TRUE(compliance["path_computation_timing"]);
    EXPECT_TRUE(compliance["vertical_tracking_accuracy"]);
}

/**
 * @brief Test VNAV fault handling
 */
TEST_F(VNAVIntegrationTest, TestFaultHandling) {
    ASSERT_EQ(vnav_integration_->initialize(), StatusCode::OK);
    vnav_integration_->updateFlightPlan(test_flight_plan_);
    
    // Test invalid guidance handling
    VerticalGuidanceCommand invalid_guidance;
    invalid_guidance.guidance_valid = false;
    
    // Should handle gracefully
    auto commands = vnav_integration_->generateVNAVCommands(test_state_, invalid_guidance);
    EXPECT_TRUE(commands.valid); // Should still generate safe commands
    
    // Test extreme vertical speed
    VerticalGuidanceCommand extreme_guidance;
    extreme_guidance.target_vertical_speed = 10000.0; // Way too high
    extreme_guidance.guidance_valid = true;
    
    commands = vnav_integration_->generateVNAVCommands(test_state_, extreme_guidance);
    EXPECT_TRUE(commands.valid);
    // Commands should be limited
    EXPECT_LE(std::abs(commands.pitch), 15.0);
}

/**
 * @brief Integration test for complete VNAV operation
 */
TEST_F(VNAVIntegrationTest, TestCompleteVNAVOperation) {
    // Initialize all components
    ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
    ASSERT_EQ(vnav_integration_->initialize(), StatusCode::OK);
    
    // Load flight plan
    vnav_integration_->updateFlightPlan(test_flight_plan_);
    
    // Simulate VNAV engagement
    AutopilotFlightDirector autopilot(aircraft_config_);
    autopilot.initialize();
    
    // Process several cycles
    for (int i = 0; i < 10; ++i) {
        // Update VNAV
        auto status = vnav_integration_->processIntegration(test_state_, autopilot);
        EXPECT_EQ(status, StatusCode::OK);
        
        // Simulate altitude change
        test_state_.altitude += 100.0;
        
        // Small delay
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Verify metrics
    auto metrics = vnav_integration_->getMetrics();
    EXPECT_GE(metrics.avg_vertical_tracking_error_ft, 0);
    
    // Generate certification evidence
    auto evidence = vnav_integration_->generateCertificationEvidence();
    EXPECT_FALSE(evidence.empty());
}

} // namespace test
} // namespace ap