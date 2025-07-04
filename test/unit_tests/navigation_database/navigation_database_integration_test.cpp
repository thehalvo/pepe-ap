#include <gtest/gtest.h>
#include "navigation_database.h"
#include "fms_interface.h"
#include "aircraft_configuration.h"
#include <memory>

namespace ap {
namespace test {

/**
 * @brief Integration test for Navigation Database with FMS Interface
 */
class NavigationDatabaseIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        test_config_ = std::make_unique<AircraftConfiguration>();
        test_config_->mass_kg = 45000.0;
        test_config_->max_altitude_ft = 42000.0;
        test_config_->max_speed_knots = 350.0;
        test_config_->dal_level = DAL::B;
        
        // Create navigation database manager
        nav_db_manager_ = std::make_shared<NavigationDatabaseManager>(*test_config_);
        
        // Create FMS interface
        fms_interface_ = std::make_shared<FMSInterface>(*test_config_);
        
        // Create integration manager
        integration_manager_ = std::make_unique<NavigationDatabaseIntegration>(
            nav_db_manager_, fms_interface_);
        
        // Initialize test aircraft state
        test_aircraft_state_.position.latitude = 40.6413; // JFK
        test_aircraft_state_.position.longitude = -73.7781;
        test_aircraft_state_.altitude = 5000.0;
        test_aircraft_state_.airspeed = 250.0;
        test_aircraft_state_.attitude.yaw = 90.0;
    }
    
    void TearDown() override {
        integration_manager_.reset();
        fms_interface_.reset();
        nav_db_manager_.reset();
        test_config_.reset();
    }
    
    std::unique_ptr<AircraftConfiguration> test_config_;
    std::shared_ptr<NavigationDatabaseManager> nav_db_manager_;
    std::shared_ptr<FMSInterface> fms_interface_;
    std::unique_ptr<NavigationDatabaseIntegration> integration_manager_;
    AircraftState test_aircraft_state_;
};

/**
 * @brief Test integration manager initialization
 */
TEST_F(NavigationDatabaseIntegrationTest, IntegrationInitializationTest) {
    ASSERT_NE(integration_manager_, nullptr);
    
    // Test integration initialization
    StatusCode init_result = integration_manager_->initialize();
    EXPECT_EQ(init_result, StatusCode::OK);
}

/**
 * @brief Test flight plan enhancement with terrain awareness
 */
TEST_F(NavigationDatabaseIntegrationTest, FlightPlanEnhancementTest) {
    // Initialize components
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(fms_interface_->initialize(), StatusCode::OK);
    ASSERT_EQ(integration_manager_->initialize(), StatusCode::OK);
    
    // Load navigation database
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Create test flight plan
    FlightPlan test_flight_plan;
    test_flight_plan.flight_plan_id = "TEST001";
    test_flight_plan.departure_airport = "KJFK";
    test_flight_plan.arrival_airport = "KLGA";
    test_flight_plan.is_active = true;
    test_flight_plan.is_valid = true;
    
    // Add waypoints to flight plan
    Waypoint departure_waypoint;
    departure_waypoint.identifier = "KJFK";
    departure_waypoint.position.latitude_degrees = 40.6413;
    departure_waypoint.position.longitude_degrees = -73.7781;
    departure_waypoint.position.position_valid = true;
    departure_waypoint.target_altitude = 1000.0;
    departure_waypoint.type = WaypointType::AIRPORT;
    test_flight_plan.waypoints.push_back(departure_waypoint);
    
    Waypoint arrival_waypoint;
    arrival_waypoint.identifier = "KLGA";
    arrival_waypoint.position.latitude_degrees = 40.7769;
    arrival_waypoint.position.longitude_degrees = -73.8740;
    arrival_waypoint.position.position_valid = true;
    arrival_waypoint.target_altitude = 1000.0;
    arrival_waypoint.type = WaypointType::AIRPORT;
    test_flight_plan.waypoints.push_back(arrival_waypoint);
    
    // Test flight plan enhancement
    FlightPlan enhanced_plan;
    StatusCode enhancement_result = integration_manager_->enhanceFlightPlanWithTerrain(
        test_flight_plan, enhanced_plan);
    
    EXPECT_EQ(enhancement_result, StatusCode::OK);
    EXPECT_EQ(enhanced_plan.waypoints.size(), test_flight_plan.waypoints.size());
    EXPECT_EQ(enhanced_plan.flight_plan_id, test_flight_plan.flight_plan_id);
    
    // Verify that altitudes may have been adjusted for terrain clearance
    for (size_t i = 0; i < enhanced_plan.waypoints.size(); ++i) {
        EXPECT_GE(enhanced_plan.waypoints[i].target_altitude, 
                 test_flight_plan.waypoints[i].target_altitude);
    }
}

/**
 * @brief Test terrain alerts for flight path
 */
TEST_F(NavigationDatabaseIntegrationTest, TerrainAlertsForFlightPathTest) {
    // Initialize components
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(fms_interface_->initialize(), StatusCode::OK);
    ASSERT_EQ(integration_manager_->initialize(), StatusCode::OK);
    
    // Load navigation database
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    
    // Create test flight plan
    FlightPlan test_flight_plan;
    test_flight_plan.flight_plan_id = "TEST002";
    test_flight_plan.is_active = true;
    
    // Test terrain alerts for flight path
    std::vector<TerrainAlert> terrain_alerts;
    StatusCode alerts_result = integration_manager_->getTerrainAlertsForFlightPath(
        test_aircraft_state_, test_flight_plan, terrain_alerts);
    
    EXPECT_EQ(alerts_result, StatusCode::OK);
    
    // Validate terrain alerts
    for (const auto& alert : terrain_alerts) {
        EXPECT_TRUE(alert.threat_position.position_valid);
        EXPECT_GE(alert.threat_elevation, -1000.0);
        EXPECT_LE(alert.threat_elevation, 30000.0);
        EXPECT_GE(alert.horizontal_distance_nm, 0.0);
        EXPECT_GE(alert.time_to_impact_seconds, 0.0);
        EXPECT_FALSE(alert.alert_message.empty());
    }
}

/**
 * @brief Test integration processing with real-time updates
 */
TEST_F(NavigationDatabaseIntegrationTest, IntegrationProcessingTest) {
    // Initialize components
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(fms_interface_->initialize(), StatusCode::OK);
    ASSERT_EQ(integration_manager_->initialize(), StatusCode::OK);
    
    // Load navigation database
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Test integration processing
    StatusCode processing_result = integration_manager_->processIntegration(test_aircraft_state_);
    EXPECT_EQ(processing_result, StatusCode::OK);
    
    // Test multiple updates to simulate real-time operation
    for (int i = 0; i < 10; ++i) {
        test_aircraft_state_.altitude += 100.0; // Simulate climb
        test_aircraft_state_.position.latitude += 0.001; // Simulate movement
        
        StatusCode update_result = integration_manager_->processIntegration(test_aircraft_state_);
        EXPECT_EQ(update_result, StatusCode::OK);
    }
}

/**
 * @brief Test error handling in integration scenarios
 */
TEST_F(NavigationDatabaseIntegrationTest, IntegrationErrorHandlingTest) {
    // Test initialization without proper setup
    auto incomplete_integration = std::make_unique<NavigationDatabaseIntegration>(
        nullptr, fms_interface_);
    
    StatusCode init_result = incomplete_integration->initialize();
    EXPECT_EQ(init_result, StatusCode::ERROR_INVALID_PARAMETER);
    
    // Test processing without initialization
    ASSERT_EQ(integration_manager_->initialize(), StatusCode::OK);
    
    StatusCode processing_result = integration_manager_->processIntegration(test_aircraft_state_);
    // Should handle gracefully even without loaded databases
    EXPECT_TRUE(processing_result == StatusCode::OK || 
                processing_result == StatusCode::ERROR_NOT_FOUND);
}

/**
 * @brief Test performance of integration operations
 */
TEST_F(NavigationDatabaseIntegrationTest, IntegrationPerformanceTest) {
    // Initialize components
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(fms_interface_->initialize(), StatusCode::OK);
    ASSERT_EQ(integration_manager_->initialize(), StatusCode::OK);
    
    // Load navigation database
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Measure integration processing time
    auto start_time = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < 100; ++i) {
        test_aircraft_state_.altitude += 10.0;
        test_aircraft_state_.position.latitude += 0.0001;
        
        StatusCode result = integration_manager_->processIntegration(test_aircraft_state_);
        EXPECT_EQ(result, StatusCode::OK);
    }
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Verify that 100 integration updates complete within reasonable time (< 1 second)
    EXPECT_LT(duration.count(), 1000);
    
    // Verify average processing time per update
    double avg_time_ms = duration.count() / 100.0;
    EXPECT_LT(avg_time_ms, 10.0); // Less than 10ms per update
}

} // namespace test
} // namespace ap