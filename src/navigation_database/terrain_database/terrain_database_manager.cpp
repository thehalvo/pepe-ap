#include "navigation_database.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace ap {

/**
 * @brief Enhanced terrain database manager with advanced spatial indexing
 * 
 * Provides specialized terrain database management with:
 * - High-performance spatial queries
 * - Predictive terrain threat assessment
 * - Real-time terrain awareness alerts
 * - Integration with TAWS (Terrain Awareness Warning System)
 */
class TerrainDatabaseManager {
public:
    /**
     * @brief Constructor
     * @param parent_nav_db Reference to parent navigation database manager
     */
    explicit TerrainDatabaseManager(NavigationDatabaseManager& parent_nav_db)
        : parent_nav_db_(parent_nav_db)
        , terrain_alert_enabled_(true)
        , predictive_terrain_enabled_(true)
    {
        // Initialize TAWS parameters
        taws_config_.lookahead_time_seconds = 60.0;
        taws_config_.minimum_terrain_clearance_feet = 500.0;
        taws_config_.caution_threshold_feet = 1000.0;
        taws_config_.warning_threshold_feet = 500.0;
        taws_config_.critical_threshold_feet = 200.0;
        taws_config_.geometric_altitude_enabled = true;
        taws_config_.radio_altitude_enabled = true;
    }
    
    /**
     * @brief Process enhanced terrain threat assessment
     * @param current_state Current aircraft state
     * @param flight_plan Active flight plan
     * @param terrain_alerts Output vector of terrain alerts
     * @return Status code indicating success or failure
     */
    StatusCode processEnhancedTerrainAssessment(const AircraftState& current_state,
                                               const FlightPlan& flight_plan,
                                               std::vector<TerrainAlert>& terrain_alerts) {
        if (!terrain_alert_enabled_) {
            return StatusCode::OK;
        }
        
        // Clear previous alerts
        terrain_alerts.clear();
        
        // Current position assessment
        Position current_position;
        current_position.latitude_degrees = current_state.position.latitude;
        current_position.longitude_degrees = current_state.position.longitude;
        current_position.altitude_msl = current_state.altitude;
        current_position.position_valid = true;
        
        // Assess immediate terrain threats
        StatusCode immediate_result = assessImmediateTerrainThreats(
            current_position, current_state, terrain_alerts);
        
        if (immediate_result != StatusCode::OK) {
            return immediate_result;
        }
        
        // Predictive terrain assessment along flight plan
        if (predictive_terrain_enabled_ && !flight_plan.waypoints.empty()) {
            StatusCode predictive_result = assessPredictiveTerrainThreats(
                current_state, flight_plan, terrain_alerts);
            
            if (predictive_result != StatusCode::OK) {
                return predictive_result;
            }
        }
        
        // Sort alerts by severity and time to impact
        std::sort(terrain_alerts.begin(), terrain_alerts.end(),
                 [](const TerrainAlert& a, const TerrainAlert& b) {
                     if (a.alert_level != b.alert_level) {
                         return static_cast<uint8_t>(a.alert_level) > static_cast<uint8_t>(b.alert_level);
                     }
                     return a.time_to_impact_seconds < b.time_to_impact_seconds;
                 });
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Get terrain-safe emergency descent path
     * @param current_position Current aircraft position
     * @param current_altitude Current altitude
     * @param descent_rate Target descent rate (ft/min)
     * @param safe_descent_path Output vector of safe descent waypoints
     * @return Status code indicating success or failure
     */
    StatusCode computeTerrainSafeDescentPath(const Position& current_position,
                                            Feet current_altitude,
                                            double descent_rate,
                                            std::vector<Waypoint>& safe_descent_path) {
        safe_descent_path.clear();
        
        // Calculate descent profile over time
        const double descent_time_minutes = 30.0; // 30-minute descent profile
        const double sample_interval_minutes = 1.0; // Sample every minute
        
        for (double time_min = 0; time_min <= descent_time_minutes; time_min += sample_interval_minutes) {
            Waypoint descent_waypoint;
            
            // Position remains same for emergency descent (simplified)
            descent_waypoint.position = current_position;
            descent_waypoint.target_altitude = current_altitude - (descent_rate * time_min);
            
            // Ensure we don't descend below terrain + safety margin
            Feet terrain_elevation;
            StatusCode terrain_result = parent_nav_db_.getTerrainElevation(
                current_position, terrain_elevation);
            
            if (terrain_result == StatusCode::OK) {
                Feet minimum_safe_altitude = terrain_elevation + 
                    taws_config_.minimum_terrain_clearance_feet;
                
                descent_waypoint.target_altitude = std::max(
                    descent_waypoint.target_altitude, minimum_safe_altitude);
            }
            
            // Set waypoint metadata
            std::ostringstream waypoint_id;
            waypoint_id << "EMRG_" << std::setfill('0') << std::setw(3) 
                       << static_cast<int>(time_min);
            descent_waypoint.identifier = waypoint_id.str();
            descent_waypoint.type = WaypointType::USER_DEFINED;
            descent_waypoint.altitude_constraint = true;
            
            safe_descent_path.push_back(descent_waypoint);
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Check terrain clearance for specific flight path
     * @param flight_path Vector of waypoints defining flight path
     * @param minimum_clearance Required minimum terrain clearance
     * @param clearance_violations Output vector of clearance violations
     * @return Status code indicating success or failure
     */
    StatusCode checkFlightPathTerrainClearance(const std::vector<Waypoint>& flight_path,
                                              Feet minimum_clearance,
                                              std::vector<TerrainAlert>& clearance_violations) {
        clearance_violations.clear();
        
        for (size_t i = 0; i < flight_path.size() - 1; ++i) {
            const Waypoint& start_waypoint = flight_path[i];
            const Waypoint& end_waypoint = flight_path[i + 1];
            
            // Get terrain profile between waypoints
            std::vector<TerrainElevationPoint> terrain_profile;
            StatusCode profile_result = parent_nav_db_.getTerrainProfile(
                start_waypoint.position, end_waypoint.position, 50, terrain_profile);
            
            if (profile_result != StatusCode::OK) {
                continue;
            }
            
            // Check clearance along the path
            for (const auto& terrain_point : terrain_profile) {
                if (!terrain_point.data_valid) continue;
                
                // Interpolate aircraft altitude at this point
                double path_fraction = computeDistance(start_waypoint.position, 
                    {terrain_point.latitude_degrees, terrain_point.longitude_degrees, 0, true}) /
                    computeDistance(start_waypoint.position, end_waypoint.position);
                
                path_fraction = std::clamp(path_fraction, 0.0, 1.0);
                
                Feet aircraft_altitude = start_waypoint.target_altitude + 
                    path_fraction * (end_waypoint.target_altitude - start_waypoint.target_altitude);
                
                // Check terrain clearance
                double terrain_clearance = aircraft_altitude - terrain_point.elevation_msl;
                
                if (terrain_clearance < minimum_clearance) {
                    TerrainAlert violation;
                    violation.alert_level = TerrainAlertLevel::WARNING;
                    violation.threat_position.latitude_degrees = terrain_point.latitude_degrees;
                    violation.threat_position.longitude_degrees = terrain_point.longitude_degrees;
                    violation.threat_position.position_valid = true;
                    violation.threat_elevation = terrain_point.elevation_msl;
                    violation.vertical_clearance_ft = terrain_clearance;
                    violation.alert_message = "TERRAIN CLEARANCE VIOLATION";
                    violation.alert_time = std::chrono::steady_clock::now();
                    
                    clearance_violations.push_back(violation);
                }
            }
        }
        
        return StatusCode::OK;
    }

private:
    /**
     * @brief TAWS configuration parameters
     */
    struct TAWSConfiguration {
        double lookahead_time_seconds;
        Feet minimum_terrain_clearance_feet;
        Feet caution_threshold_feet;
        Feet warning_threshold_feet;
        Feet critical_threshold_feet;
        bool geometric_altitude_enabled;
        bool radio_altitude_enabled;
    };
    
    /**
     * @brief Assess immediate terrain threats around current position
     */
    StatusCode assessImmediateTerrainThreats(const Position& current_position,
                                            const AircraftState& current_state,
                                            std::vector<TerrainAlert>& terrain_alerts) {
        // Search for terrain within immediate vicinity
        Feet max_terrain_elevation;
        StatusCode max_terrain_result = parent_nav_db_.getMaxTerrainElevation(
            current_position, 5.0, max_terrain_elevation); // 5 nm radius
        
        if (max_terrain_result != StatusCode::OK) {
            return max_terrain_result;
        }
        
        // Check if current altitude provides adequate clearance
        double terrain_clearance = current_state.altitude - max_terrain_elevation;
        
        if (terrain_clearance < taws_config_.critical_threshold_feet) {
            TerrainAlert alert;
            alert.alert_level = TerrainAlertLevel::CRITICAL;
            alert.threat_position = current_position;
            alert.threat_elevation = max_terrain_elevation;
            alert.vertical_clearance_ft = terrain_clearance;
            alert.horizontal_distance_nm = 0.0;
            alert.time_to_impact_seconds = 0.0;
            alert.alert_message = "TERRAIN TERRAIN PULL UP";
            alert.alert_time = std::chrono::steady_clock::now();
            
            terrain_alerts.push_back(alert);
        } else if (terrain_clearance < taws_config_.warning_threshold_feet) {
            TerrainAlert alert;
            alert.alert_level = TerrainAlertLevel::WARNING;
            alert.threat_position = current_position;
            alert.threat_elevation = max_terrain_elevation;
            alert.vertical_clearance_ft = terrain_clearance;
            alert.horizontal_distance_nm = 0.0;
            alert.time_to_impact_seconds = 10.0;
            alert.alert_message = "TERRAIN AHEAD";
            alert.alert_time = std::chrono::steady_clock::now();
            
            terrain_alerts.push_back(alert);
        } else if (terrain_clearance < taws_config_.caution_threshold_feet) {
            TerrainAlert alert;
            alert.alert_level = TerrainAlertLevel::CAUTION;
            alert.threat_position = current_position;
            alert.threat_elevation = max_terrain_elevation;
            alert.vertical_clearance_ft = terrain_clearance;
            alert.horizontal_distance_nm = 0.0;
            alert.time_to_impact_seconds = 30.0;
            alert.alert_message = "TERRAIN CAUTION";
            alert.alert_time = std::chrono::steady_clock::now();
            
            terrain_alerts.push_back(alert);
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Assess predictive terrain threats along flight plan
     */
    StatusCode assessPredictiveTerrainThreats(const AircraftState& current_state,
                                             const FlightPlan& flight_plan,
                                             std::vector<TerrainAlert>& terrain_alerts) {
        // Analyze terrain along flight plan waypoints
        for (size_t i = flight_plan.active_waypoint_index; 
             i < flight_plan.waypoints.size() && i < flight_plan.active_waypoint_index + 5; ++i) {
            
            const Waypoint& waypoint = flight_plan.waypoints[i];
            
            // Get terrain elevation at waypoint
            Feet terrain_elevation;
            StatusCode terrain_result = parent_nav_db_.getTerrainElevation(
                waypoint.position, terrain_elevation);
            
            if (terrain_result != StatusCode::OK) {
                continue;
            }
            
            // Check if waypoint altitude provides adequate clearance
            double terrain_clearance = waypoint.target_altitude - terrain_elevation;
            
            if (terrain_clearance < taws_config_.minimum_terrain_clearance_feet) {
                TerrainAlert alert;
                
                if (terrain_clearance < taws_config_.critical_threshold_feet) {
                    alert.alert_level = TerrainAlertLevel::CRITICAL;
                    alert.alert_message = "FLIGHT PLAN TERRAIN CONFLICT";
                } else if (terrain_clearance < taws_config_.warning_threshold_feet) {
                    alert.alert_level = TerrainAlertLevel::WARNING;
                    alert.alert_message = "FLIGHT PLAN TERRAIN WARNING";
                } else {
                    alert.alert_level = TerrainAlertLevel::CAUTION;
                    alert.alert_message = "FLIGHT PLAN TERRAIN CAUTION";
                }
                
                alert.threat_position = waypoint.position;
                alert.threat_elevation = terrain_elevation;
                alert.vertical_clearance_ft = terrain_clearance;
                
                // Calculate distance and time to waypoint
                Position current_position;
                current_position.latitude_degrees = current_state.position.latitude;
                current_position.longitude_degrees = current_state.position.longitude;
                current_position.position_valid = true;
                
                alert.horizontal_distance_nm = computeDistance(current_position, waypoint.position);
                
                if (current_state.airspeed > 0) {
                    alert.time_to_impact_seconds = (alert.horizontal_distance_nm / current_state.airspeed) * 3600.0;
                } else {
                    alert.time_to_impact_seconds = std::numeric_limits<double>::infinity();
                }
                
                alert.alert_time = std::chrono::steady_clock::now();
                terrain_alerts.push_back(alert);
            }
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Compute distance between two positions
     */
    double computeDistance(const Position& pos1, const Position& pos2) const {
        const double EARTH_RADIUS_NM = 3440.065;
        const double DEG_TO_RAD = M_PI / 180.0;
        
        double lat1_rad = pos1.latitude_degrees * DEG_TO_RAD;
        double lon1_rad = pos1.longitude_degrees * DEG_TO_RAD;
        double lat2_rad = pos2.latitude_degrees * DEG_TO_RAD;
        double lon2_rad = pos2.longitude_degrees * DEG_TO_RAD;
        
        double dlat = lat2_rad - lat1_rad;
        double dlon = lon2_rad - lon1_rad;
        
        double a = std::sin(dlat/2) * std::sin(dlat/2) + 
                   std::cos(lat1_rad) * std::cos(lat2_rad) * 
                   std::sin(dlon/2) * std::sin(dlon/2);
        
        double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));
        
        return EARTH_RADIUS_NM * c;
    }
    
    NavigationDatabaseManager& parent_nav_db_;
    TAWSConfiguration taws_config_;
    bool terrain_alert_enabled_;
    bool predictive_terrain_enabled_;
};

} // namespace ap