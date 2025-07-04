#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "navigation_database.h"
#include "aircraft_configuration.h"
#include "test_fixtures.h"
#include <chrono>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for Navigation Database Manager tests
 */
class NavigationDatabaseTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        test_config_ = std::make_unique<AircraftConfiguration>();
        test_config_->mass_kg = 45000.0; // Typical commercial aircraft
        test_config_->max_altitude_ft = 42000.0;
        test_config_->max_speed_knots = 350.0;
        test_config_->dal_level = DAL::A;
        
        // Create navigation database manager
        nav_db_manager_ = std::make_unique<NavigationDatabaseManager>(*test_config_);
        
        // Initialize test position
        test_position_.latitude_degrees = 40.6413; // JFK Airport
        test_position_.longitude_degrees = -73.7781;
        test_position_.altitude_msl = 1000.0;
        test_position_.position_valid = true;
        
        // Initialize test aircraft state
        test_aircraft_state_.position.latitude = test_position_.latitude_degrees;
        test_aircraft_state_.position.longitude = test_position_.longitude_degrees;
        test_aircraft_state_.altitude = test_position_.altitude_msl;
        test_aircraft_state_.airspeed = 250.0;
        test_aircraft_state_.attitude.yaw = 90.0; // East heading
    }
    
    void TearDown() override {
        nav_db_manager_.reset();
        test_config_.reset();
    }
    
    std::unique_ptr<AircraftConfiguration> test_config_;
    std::unique_ptr<NavigationDatabaseManager> nav_db_manager_;
    Position test_position_;
    AircraftState test_aircraft_state_;
};

/**
 * @brief Test navigation database manager initialization
 */
TEST_F(NavigationDatabaseTest, InitializationTest) {
    ASSERT_NE(nav_db_manager_, nullptr);
    
    // Test initialization
    StatusCode init_result = nav_db_manager_->initialize();
    EXPECT_EQ(init_result, StatusCode::OK);
    
    // Check initial database status
    auto db_status = nav_db_manager_->getDatabaseStatus();
    EXPECT_FALSE(db_status.terrain_database_loaded);
    EXPECT_FALSE(db_status.waypoint_database_loaded);
    EXPECT_FALSE(db_status.database_valid);
    EXPECT_EQ(db_status.terrain_points_count, 0u);
    EXPECT_EQ(db_status.waypoints_count, 0u);
}

/**
 * @brief Test terrain database loading and validation
 */
TEST_F(NavigationDatabaseTest, TerrainDatabaseLoadingTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    
    // Test terrain database loading
    StatusCode load_result = nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001);
    EXPECT_EQ(load_result, StatusCode::OK);
    
    // Check database status after loading
    auto db_status = nav_db_manager_->getDatabaseStatus();
    EXPECT_TRUE(db_status.terrain_database_loaded);
    EXPECT_GT(db_status.terrain_points_count, 0u);
    EXPECT_EQ(db_status.terrain_database_cycle, 2024001u);
    
    // Test terrain elevation query
    Feet elevation_result;
    StatusCode elevation_query = nav_db_manager_->getTerrainElevation(test_position_, elevation_result);
    EXPECT_EQ(elevation_query, StatusCode::OK);
    EXPECT_GE(elevation_result, -1000.0); // Reasonable elevation range
    EXPECT_LE(elevation_result, 30000.0);
}

/**
 * @brief Test waypoint database loading and validation
 */
TEST_F(NavigationDatabaseTest, WaypointDatabaseLoadingTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    
    // Test waypoint database loading
    StatusCode load_result = nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001);
    EXPECT_EQ(load_result, StatusCode::OK);
    
    // Check database status after loading
    auto db_status = nav_db_manager_->getDatabaseStatus();
    EXPECT_TRUE(db_status.waypoint_database_loaded);
    EXPECT_GT(db_status.waypoints_count, 0u);
    EXPECT_EQ(db_status.waypoint_database_cycle, 2024001u);
    
    // Test waypoint search
    std::vector<NavigationWaypoint> found_waypoints;
    StatusCode search_result = nav_db_manager_->findWaypoints(
        test_position_, 50.0, WaypointType::AIRPORT, found_waypoints);
    EXPECT_EQ(search_result, StatusCode::OK);
    EXPECT_GT(found_waypoints.size(), 0u);
    
    // Verify waypoint data validity
    for (const auto& waypoint : found_waypoints) {
        EXPECT_TRUE(waypoint.waypoint_valid);
        EXPECT_FALSE(waypoint.identifier.empty());
        EXPECT_TRUE(waypoint.position.position_valid);
        EXPECT_GE(waypoint.position.latitude_degrees, -90.0);
        EXPECT_LE(waypoint.position.latitude_degrees, 90.0);
        EXPECT_GE(waypoint.position.longitude_degrees, -180.0);
        EXPECT_LE(waypoint.position.longitude_degrees, 180.0);
    }
}

/**
 * @brief Test terrain threat assessment functionality
 */
TEST_F(NavigationDatabaseTest, TerrainThreatAssessmentTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    
    // Test terrain threat assessment at safe altitude
    std::vector<TerrainAlert> terrain_alerts;
    StatusCode assessment_result = nav_db_manager_->assessTerrainThreats(
        test_position_, 5000.0, // 5000 ft altitude - should be safe
        test_aircraft_state_.attitude.yaw, test_aircraft_state_.airspeed, terrain_alerts);
    
    EXPECT_EQ(assessment_result, StatusCode::OK);
    // At 5000 ft, there should be minimal or no terrain alerts in most areas
    EXPECT_LE(terrain_alerts.size(), 2u);
    
    // Test terrain threat assessment at low altitude
    StatusCode low_alt_assessment = nav_db_manager_->assessTerrainThreats(
        test_position_, 200.0, // 200 ft altitude - likely unsafe in many areas
        test_aircraft_state_.attitude.yaw, test_aircraft_state_.airspeed, terrain_alerts);
    
    EXPECT_EQ(low_alt_assessment, StatusCode::OK);
    
    // Validate terrain alert data
    for (const auto& alert : terrain_alerts) {
        EXPECT_TRUE(alert.threat_position.position_valid);
        EXPECT_GE(alert.threat_elevation, -1000.0);
        EXPECT_LE(alert.threat_elevation, 30000.0);
        EXPECT_GE(alert.horizontal_distance_nm, 0.0);
        EXPECT_LE(alert.horizontal_distance_nm, 100.0); // Within reasonable range
        EXPECT_GE(alert.time_to_impact_seconds, 0.0);
        EXPECT_FALSE(alert.alert_message.empty());
        
        // Check alert level consistency
        if (alert.vertical_clearance_ft < 100.0) {
            EXPECT_EQ(alert.alert_level, TerrainAlertLevel::CRITICAL);
        } else if (alert.vertical_clearance_ft < 300.0) {
            EXPECT_EQ(alert.alert_level, TerrainAlertLevel::WARNING);
        } else {
            EXPECT_EQ(alert.alert_level, TerrainAlertLevel::CAUTION);
        }
    }
}

/**
 * @brief Test terrain profile computation
 */
TEST_F(NavigationDatabaseTest, TerrainProfileTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    
    // Define start and end positions for terrain profile
    Position start_position = test_position_;
    Position end_position;
    end_position.latitude_degrees = test_position_.latitude_degrees + 0.1; // ~6 nm north
    end_position.longitude_degrees = test_position_.longitude_degrees;
    end_position.position_valid = true;
    
    // Test terrain profile computation
    std::vector<TerrainElevationPoint> elevation_profile;
    StatusCode profile_result = nav_db_manager_->getTerrainProfile(
        start_position, end_position, 20, elevation_profile);
    
    EXPECT_EQ(profile_result, StatusCode::OK);
    EXPECT_EQ(elevation_profile.size(), 20u);
    
    // Validate terrain profile data
    for (const auto& point : elevation_profile) {
        EXPECT_GE(point.latitude_degrees, -90.0);
        EXPECT_LE(point.latitude_degrees, 90.0);
        EXPECT_GE(point.longitude_degrees, -180.0);
        EXPECT_LE(point.longitude_degrees, 180.0);
        
        if (point.data_valid) {
            EXPECT_GE(point.elevation_msl, -1000.0);
            EXPECT_LE(point.elevation_msl, 30000.0);
            EXPECT_GE(point.accuracy_meters, 0.0);
        }
    }
}

/**
 * @brief Test waypoint search and filtering
 */
TEST_F(NavigationDatabaseTest, WaypointSearchTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Test search for airports
    std::vector<NavigationWaypoint> airports;
    StatusCode airport_search = nav_db_manager_->findWaypoints(
        test_position_, 100.0, WaypointType::AIRPORT, airports);
    
    EXPECT_EQ(airport_search, StatusCode::OK);
    for (const auto& airport : airports) {
        EXPECT_EQ(airport.type, WaypointType::AIRPORT);
    }
    
    // Test search for VOR stations
    std::vector<NavigationWaypoint> vors;
    StatusCode vor_search = nav_db_manager_->findWaypoints(
        test_position_, 100.0, WaypointType::VOR, vors);
    
    EXPECT_EQ(vor_search, StatusCode::OK);
    for (const auto& vor : vors) {
        EXPECT_EQ(vor.type, WaypointType::VOR);
    }
    
    // Test waypoint lookup by ID
    if (!airports.empty()) {
        NavigationWaypoint found_waypoint;
        StatusCode lookup_result = nav_db_manager_->findWaypointById(
            airports[0].identifier, found_waypoint);
        
        EXPECT_EQ(lookup_result, StatusCode::OK);
        EXPECT_EQ(found_waypoint.identifier, airports[0].identifier);
        EXPECT_EQ(found_waypoint.type, airports[0].type);
    }
}

/**
 * @brief Test navigation procedures search
 */
TEST_F(NavigationDatabaseTest, NavigationProceduresTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Test SID procedures search
    std::vector<NavigationProcedure> sids;
    StatusCode sid_search = nav_db_manager_->findProcedures(
        "KJFK", NavigationProcedure::Type::SID, sids);
    
    EXPECT_EQ(sid_search, StatusCode::OK);
    for (const auto& sid : sids) {
        EXPECT_EQ(sid.procedure_type, NavigationProcedure::Type::SID);
        EXPECT_EQ(sid.airport_icao, "KJFK");
        EXPECT_TRUE(sid.procedure_valid);
        EXPECT_FALSE(sid.procedure_id.empty());
        EXPECT_GT(sid.waypoints.size(), 0u);
    }
    
    // Test STAR procedures search
    std::vector<NavigationProcedure> stars;
    StatusCode star_search = nav_db_manager_->findProcedures(
        "KJFK", NavigationProcedure::Type::STAR, stars);
    
    EXPECT_EQ(star_search, StatusCode::OK);
    for (const auto& star : stars) {
        EXPECT_EQ(star.procedure_type, NavigationProcedure::Type::STAR);
        EXPECT_EQ(star.airport_icao, "KJFK");
    }
    
    // Test approach procedures search
    std::vector<NavigationProcedure> approaches;
    StatusCode approach_search = nav_db_manager_->findProcedures(
        "KJFK", NavigationProcedure::Type::APPROACH, approaches);
    
    EXPECT_EQ(approach_search, StatusCode::OK);
    for (const auto& approach : approaches) {
        EXPECT_EQ(approach.procedure_type, NavigationProcedure::Type::APPROACH);
        EXPECT_EQ(approach.airport_icao, "KJFK");
    }
}

/**
 * @brief Test database integrity validation
 */
TEST_F(NavigationDatabaseTest, DatabaseIntegrityTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Test database integrity validation
    StatusCode validation_result = nav_db_manager_->validateDatabaseIntegrity();
    EXPECT_EQ(validation_result, StatusCode::OK);
    
    // Check database status after validation
    auto db_status = nav_db_manager_->getDatabaseStatus();
    EXPECT_TRUE(db_status.database_valid);
    EXPECT_EQ(db_status.validation_errors.size(), 0u);
    
    // Test database currency check
    bool is_current = nav_db_manager_->isDatabaseCurrent();
    EXPECT_TRUE(is_current);
}

/**
 * @brief Test emergency terrain clearance functionality
 */
TEST_F(NavigationDatabaseTest, EmergencyTerrainClearanceTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    
    // Test emergency terrain clearance at safe altitude
    bool safe_clearance = nav_db_manager_->checkEmergencyTerrainClearance(
        test_position_, 10000.0, 1500.0, 1000.0);
    EXPECT_TRUE(safe_clearance);
    
    // Test emergency terrain clearance at low altitude
    bool low_clearance = nav_db_manager_->checkEmergencyTerrainClearance(
        test_position_, 500.0, 1500.0, 1000.0);
    // Result depends on terrain - may be true or false, but should not crash
    
    // Test maximum terrain elevation query
    Feet max_elevation;
    StatusCode max_terrain_result = nav_db_manager_->getMaxTerrainElevation(
        test_position_, 25.0, max_elevation);
    
    if (max_terrain_result == StatusCode::OK) {
        EXPECT_GE(max_elevation, -1000.0);
        EXPECT_LE(max_elevation, 30000.0);
    }
}

/**
 * @brief Test navigation database performance metrics
 */
TEST_F(NavigationDatabaseTest, PerformanceMetricsTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Perform several operations to generate metrics
    Feet elevation;
    nav_db_manager_->getTerrainElevation(test_position_, elevation);
    
    std::vector<NavigationWaypoint> waypoints;
    nav_db_manager_->findWaypoints(test_position_, 50.0, WaypointType::AIRPORT, waypoints);
    
    std::vector<TerrainAlert> alerts;
    nav_db_manager_->assessTerrainThreats(
        test_position_, test_aircraft_state_.altitude,
        test_aircraft_state_.attitude.yaw, test_aircraft_state_.airspeed, alerts);
    
    // Check timing metrics
    auto timing_metrics = nav_db_manager_->getTimingMetrics();
    EXPECT_GT(timing_metrics.size(), 0u);
    
    // Verify that timing metrics are reasonable (< 1 second for most operations)
    for (const auto& metric : timing_metrics) {
        EXPECT_GE(metric.second, 0.0);
        EXPECT_LT(metric.second, 1000.0); // Less than 1 second
    }
}

/**
 * @brief Test certification evidence generation
 */
TEST_F(NavigationDatabaseTest, CertificationEvidenceTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Generate certification evidence
    auto evidence = nav_db_manager_->generateCertificationEvidence();
    EXPECT_GT(evidence.size(), 0u);
    
    // Check required evidence fields
    EXPECT_NE(evidence.find("terrain_database_loaded"), evidence.end());
    EXPECT_NE(evidence.find("waypoint_database_loaded"), evidence.end());
    EXPECT_NE(evidence.find("database_valid"), evidence.end());
    EXPECT_NE(evidence.find("terrain_points_count"), evidence.end());
    EXPECT_NE(evidence.find("waypoints_count"), evidence.end());
    EXPECT_NE(evidence.find("validation_errors_count"), evidence.end());
    
    // Verify evidence content
    EXPECT_EQ(evidence["terrain_database_loaded"], "true");
    EXPECT_EQ(evidence["waypoint_database_loaded"], "true");
    EXPECT_EQ(evidence["database_valid"], "true");
    EXPECT_NE(evidence["terrain_points_count"], "0");
    EXPECT_NE(evidence["waypoints_count"], "0");
    EXPECT_EQ(evidence["validation_errors_count"], "0");
}

/**
 * @brief Test database updates and real-time processing
 */
TEST_F(NavigationDatabaseTest, DatabaseUpdatesTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    
    // Test database updates processing
    StatusCode update_result = nav_db_manager_->processUpdates(test_aircraft_state_);
    EXPECT_EQ(update_result, StatusCode::OK);
    
    // Verify timing metrics were updated
    auto timing_metrics = nav_db_manager_->getTimingMetrics();
    EXPECT_GT(timing_metrics.size(), 0u);
    
    // Test multiple updates to ensure stability
    for (int i = 0; i < 10; ++i) {
        test_aircraft_state_.altitude += 100.0; // Simulate climbing
        StatusCode result = nav_db_manager_->processUpdates(test_aircraft_state_);
        EXPECT_EQ(result, StatusCode::OK);
    }
}

/**
 * @brief Test error handling and edge cases
 */
TEST_F(NavigationDatabaseTest, ErrorHandlingTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    
    // Test operations on unloaded databases
    Feet elevation;
    StatusCode elevation_result = nav_db_manager_->getTerrainElevation(test_position_, elevation);
    EXPECT_EQ(elevation_result, StatusCode::ERROR_NOT_FOUND);
    
    std::vector<NavigationWaypoint> waypoints;
    StatusCode waypoint_result = nav_db_manager_->findWaypoints(
        test_position_, 50.0, WaypointType::AIRPORT, waypoints);
    EXPECT_EQ(waypoint_result, StatusCode::ERROR_NOT_FOUND);
    
    // Test invalid position data
    Position invalid_position;
    invalid_position.position_valid = false;
    
    StatusCode invalid_elevation = nav_db_manager_->getTerrainElevation(invalid_position, elevation);
    EXPECT_EQ(invalid_elevation, StatusCode::ERROR_INVALID_PARAMETER);
    
    // Test out-of-range coordinates
    Position out_of_range_position;
    out_of_range_position.latitude_degrees = 95.0; // Invalid latitude
    out_of_range_position.longitude_degrees = -73.7781;
    out_of_range_position.position_valid = true;
    
    StatusCode out_of_range_result = nav_db_manager_->getTerrainElevation(out_of_range_position, elevation);
    EXPECT_EQ(out_of_range_result, StatusCode::ERROR_INVALID_PARAMETER);
    
    // Test non-existent waypoint lookup
    NavigationWaypoint non_existent;
    StatusCode lookup_result = nav_db_manager_->findWaypointById("XXXXX", non_existent);
    EXPECT_EQ(lookup_result, StatusCode::ERROR_NOT_FOUND);
}

/**
 * @brief Test thread safety and concurrent access
 */
TEST_F(NavigationDatabaseTest, ThreadSafetyTest) {
    ASSERT_EQ(nav_db_manager_->initialize(), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadTerrainDatabase("/test/terrain_db.dat", 2024001), StatusCode::OK);
    ASSERT_EQ(nav_db_manager_->loadWaypointDatabase("/test/waypoint_db.dat", 2024001), StatusCode::OK);
    
    // Test concurrent terrain queries
    std::vector<std::thread> threads;
    std::atomic<int> successful_queries(0);
    
    for (int i = 0; i < 10; ++i) {
        threads.emplace_back([this, &successful_queries]() {
            for (int j = 0; j < 100; ++j) {
                Feet elevation;
                Position query_position = test_position_;
                query_position.latitude_degrees += (j * 0.001); // Vary position slightly
                
                StatusCode result = nav_db_manager_->getTerrainElevation(query_position, elevation);
                if (result == StatusCode::OK) {
                    successful_queries++;
                }
            }
        });
    }
    
    // Wait for all threads to complete
    for (auto& thread : threads) {
        thread.join();
    }
    
    // Verify that most queries were successful
    EXPECT_GT(successful_queries.load(), 500);
}

} // namespace test
} // namespace ap