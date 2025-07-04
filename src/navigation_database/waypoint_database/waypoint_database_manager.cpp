#include "navigation_database.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <regex>

namespace ap {

/**
 * @brief Enhanced waypoint database manager with ARINC-424 compliance
 * 
 * Provides specialized waypoint database management with:
 * - ARINC-424 navigation database standard compliance
 * - High-performance spatial queries and indexing
 * - Navigation procedure management (SID, STAR, Approach)
 * - Airway and route management
 * - Real-time waypoint validation and currency checking
 */
class WaypointDatabaseManager {
public:
    /**
     * @brief Constructor
     * @param parent_nav_db Reference to parent navigation database manager
     */
    explicit WaypointDatabaseManager(NavigationDatabaseManager& parent_nav_db)
        : parent_nav_db_(parent_nav_db)
        , arinc424_validation_enabled_(true)
        , procedure_validation_enabled_(true)
    {
        // Initialize ARINC-424 validation parameters
        arinc424_config_.max_waypoint_identifier_length = 5;
        arinc424_config_.max_procedure_identifier_length = 6;
        arinc424_config_.coordinate_precision_degrees = 0.00001; // ~1 meter precision
        arinc424_config_.altitude_precision_feet = 1.0;
        arinc424_config_.speed_precision_knots = 1.0;
        arinc424_config_.bearing_precision_degrees = 0.1;
        arinc424_config_.distance_precision_nm = 0.01;
    }
    
    /**
     * @brief Load ARINC-424 waypoint database
     * @param database_file_path Path to ARINC-424 database file
     * @param database_cycle Database cycle number
     * @return Status code indicating success or failure
     */
    StatusCode loadARINC424Database(const std::string& database_file_path,
                                   uint32_t database_cycle) {
        std::ifstream database_file(database_file_path);
        if (!database_file.is_open()) {
            return StatusCode::ERROR_NOT_FOUND;
        }
        
        waypoint_database_.clear();
        navigation_procedures_.clear();
        airways_database_.clear();
        
        std::string line;
        uint32_t line_number = 0;
        uint32_t parsed_waypoints = 0;
        uint32_t parsed_procedures = 0;
        uint32_t parsing_errors = 0;
        
        while (std::getline(database_file, line)) {
            ++line_number;
            
            if (line.length() < 132) { // ARINC-424 record length
                continue;
            }
            
            // Parse record type from position 5
            std::string record_type = line.substr(4, 1);
            
            if (record_type == "E") { // Waypoint record
                NavigationWaypoint waypoint;
                StatusCode parse_result = parseARINC424WaypointRecord(line, waypoint);
                
                if (parse_result == StatusCode::OK) {
                    waypoint.database_cycle = database_cycle;
                    waypoint_database_[waypoint.identifier] = waypoint;
                    ++parsed_waypoints;
                } else {
                    ++parsing_errors;
                }
            } else if (record_type == "D" || record_type == "F") { // Procedure records
                NavigationProcedure procedure;
                StatusCode parse_result = parseARINC424ProcedureRecord(line, procedure);
                
                if (parse_result == StatusCode::OK) {
                    procedure.database_cycle = database_cycle;
                    navigation_procedures_.push_back(procedure);
                    ++parsed_procedures;
                } else {
                    ++parsing_errors;
                }
            } else if (record_type == "R") { // Airway record
                StatusCode parse_result = parseARINC424AirwayRecord(line);
                if (parse_result != StatusCode::OK) {
                    ++parsing_errors;
                }
            }
        }
        
        database_file.close();
        
        // Build spatial index for efficient queries
        buildWaypointSpatialIndex();
        buildProcedureSpatialIndex();
        
        // Validate database integrity
        StatusCode validation_result = validateDatabaseIntegrity();
        
        std::ostringstream log_message;
        log_message << "ARINC-424 database loaded. Waypoints: " << parsed_waypoints
                   << ", Procedures: " << parsed_procedures
                   << ", Errors: " << parsing_errors
                   << ", Validation: " << (validation_result == StatusCode::OK ? "PASSED" : "FAILED");
        
        parent_nav_db_.logDatabaseOperation("LOAD_ARINC424_DB", 
                                          validation_result, log_message.str());
        
        return validation_result;
    }
    
    /**
     * @brief Find optimal route between two waypoints
     * @param departure_waypoint Departure waypoint
     * @param arrival_waypoint Arrival waypoint
     * @param route_preferences Route planning preferences
     * @param optimal_route Output vector of waypoints forming optimal route
     * @return Status code indicating success or failure
     */
    StatusCode findOptimalRoute(const NavigationWaypoint& departure_waypoint,
                               const NavigationWaypoint& arrival_waypoint,
                               const RoutePreferences& route_preferences,
                               std::vector<NavigationWaypoint>& optimal_route) {
        optimal_route.clear();
        
        // Start with departure waypoint
        optimal_route.push_back(departure_waypoint);
        
        // Simple direct route for now - in reality would use A* or Dijkstra
        // with airway network and route preferences
        
        // Find intermediate waypoints along great circle path
        double total_distance = computeDistance(departure_waypoint.position, 
                                              arrival_waypoint.position);
        
        if (total_distance > route_preferences.max_leg_distance_nm) {
            // Need intermediate waypoints
            uint32_t num_segments = static_cast<uint32_t>(
                std::ceil(total_distance / route_preferences.max_leg_distance_nm));
            
            for (uint32_t i = 1; i < num_segments; ++i) {
                double fraction = static_cast<double>(i) / num_segments;
                
                // Interpolate position along great circle
                Position intermediate_position = interpolateGreatCirclePosition(
                    departure_waypoint.position, arrival_waypoint.position, fraction);
                
                // Find nearest waypoint to interpolated position
                std::vector<NavigationWaypoint> nearby_waypoints;
                parent_nav_db_.findWaypoints(intermediate_position, 50.0, 
                                           WaypointType::GPS, nearby_waypoints);
                
                if (!nearby_waypoints.empty()) {
                    // Select best waypoint based on route preferences
                    NavigationWaypoint best_waypoint = selectBestWaypoint(
                        nearby_waypoints, intermediate_position, route_preferences);
                    optimal_route.push_back(best_waypoint);
                }
            }
        }
        
        // Add arrival waypoint
        optimal_route.push_back(arrival_waypoint);
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Validate procedure compliance for flight plan
     * @param flight_plan Flight plan to validate
     * @param procedure_violations Output vector of procedure violations
     * @return Status code indicating success or failure
     */
    StatusCode validateProcedureCompliance(const FlightPlan& flight_plan,
                                          std::vector<std::string>& procedure_violations) {
        procedure_violations.clear();
        
        if (!procedure_validation_enabled_) {
            return StatusCode::OK;
        }
        
        // Check departure procedures (SIDs)
        if (!flight_plan.departure_airport.empty()) {
            StatusCode sid_result = validateDepartureProcedures(
                flight_plan, procedure_violations);
            if (sid_result != StatusCode::OK) {
                return sid_result;
            }
        }
        
        // Check arrival procedures (STARs)
        if (!flight_plan.arrival_airport.empty()) {
            StatusCode star_result = validateArrivalProcedures(
                flight_plan, procedure_violations);
            if (star_result != StatusCode::OK) {
                return star_result;
            }
        }
        
        // Check waypoint sequence validity
        StatusCode sequence_result = validateWaypointSequence(
            flight_plan, procedure_violations);
        if (sequence_result != StatusCode::OK) {
            return sequence_result;
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Get navigation aids within range of position
     * @param position Center position for search
     * @param range_nm Search range in nautical miles
     * @param nav_aid_type Type of navigation aids to find
     * @param nav_aids Output vector of navigation aids
     * @return Status code indicating success or failure
     */
    StatusCode getNavigationAidsInRange(const Position& position,
                                       double range_nm,
                                       WaypointType nav_aid_type,
                                       std::vector<NavigationWaypoint>& nav_aids) {
        nav_aids.clear();
        
        // Search for navigation aids within range
        StatusCode search_result = parent_nav_db_.findWaypoints(
            position, range_nm, nav_aid_type, nav_aids);
        
        if (search_result != StatusCode::OK) {
            return search_result;
        }
        
        // Filter by navigation aid specific criteria
        nav_aids.erase(std::remove_if(nav_aids.begin(), nav_aids.end(),
            [this](const NavigationWaypoint& waypoint) {
                return !isNavigationAidUsable(waypoint);
            }), nav_aids.end());
        
        // Sort by distance and signal strength (approximated by distance)
        std::sort(nav_aids.begin(), nav_aids.end(),
                 [&position, this](const NavigationWaypoint& a, const NavigationWaypoint& b) {
                     double dist_a = computeDistance(position, a.position);
                     double dist_b = computeDistance(position, b.position);
                     return dist_a < dist_b;
                 });
        
        return StatusCode::OK;
    }

private:
    /**
     * @brief ARINC-424 configuration parameters
     */
    struct ARINC424Configuration {
        uint32_t max_waypoint_identifier_length;
        uint32_t max_procedure_identifier_length;
        double coordinate_precision_degrees;
        double altitude_precision_feet;
        double speed_precision_knots;
        double bearing_precision_degrees;
        double distance_precision_nm;
    };
    
    /**
     * @brief Route planning preferences
     */
    struct RoutePreferences {
        double max_leg_distance_nm = 200.0;
        bool prefer_airways = true;
        bool avoid_restricted_areas = true;
        bool prefer_navaids = true;
        double fuel_efficiency_weight = 0.7;
        double time_efficiency_weight = 0.3;
    };
    
    /**
     * @brief Parse ARINC-424 waypoint record
     */
    StatusCode parseARINC424WaypointRecord(const std::string& record,
                                          NavigationWaypoint& waypoint) {
        if (record.length() < 132) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        
        try {
            // Parse waypoint identifier (positions 14-18)
            waypoint.identifier = trimString(record.substr(13, 5));
            
            // Parse waypoint name (positions 94-123)
            waypoint.name = trimString(record.substr(93, 30));
            
            // Parse coordinates (positions 33-41 for latitude, 42-51 for longitude)
            waypoint.position.latitude_degrees = parseARINC424Coordinate(
                record.substr(32, 9), true); // true for latitude
            waypoint.position.longitude_degrees = parseARINC424Coordinate(
                record.substr(41, 10), false); // false for longitude
            
            waypoint.position.position_valid = true;
            
            // Parse waypoint type (position 27)
            char type_char = record[26];
            waypoint.type = parseWaypointType(type_char);
            
            // Parse country and region codes
            waypoint.country_code = trimString(record.substr(10, 2));
            waypoint.region_code = trimString(record.substr(12, 1));
            
            // Parse magnetic variation (positions 75-79)
            waypoint.magnetic_variation = parseARINC424MagVar(record.substr(74, 5));
            
            // Set validity and metadata
            waypoint.waypoint_valid = true;
            waypoint.effective_date = std::chrono::steady_clock::now();
            waypoint.expiry_date = std::chrono::steady_clock::now() + 
                                  std::chrono::hours(24 * 28); // 28 days
            
            return StatusCode::OK;
            
        } catch (const std::exception& e) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }
    
    /**
     * @brief Parse ARINC-424 coordinate
     */
    double parseARINC424Coordinate(const std::string& coord_str, bool is_latitude) {
        if (coord_str.empty()) {
            return 0.0;
        }
        
        // ARINC-424 coordinate format: DDMMSSSS for latitude, DDDMMSSSS for longitude
        // where DD/DDD = degrees, MM = minutes, SSSS = seconds * 100
        
        try {
            int degrees, minutes, seconds_hundredths;
            char hemisphere;
            
            if (is_latitude) {
                degrees = std::stoi(coord_str.substr(0, 2));
                minutes = std::stoi(coord_str.substr(2, 2));
                seconds_hundredths = std::stoi(coord_str.substr(4, 4));
                hemisphere = coord_str[8];
            } else {
                degrees = std::stoi(coord_str.substr(0, 3));
                minutes = std::stoi(coord_str.substr(3, 2));
                seconds_hundredths = std::stoi(coord_str.substr(5, 4));
                hemisphere = coord_str[9];
            }
            
            double decimal_degrees = degrees + minutes / 60.0 + 
                                   (seconds_hundredths / 100.0) / 3600.0;
            
            if (hemisphere == 'S' || hemisphere == 'W') {
                decimal_degrees = -decimal_degrees;
            }
            
            return decimal_degrees;
            
        } catch (const std::exception& e) {
            return 0.0;
        }
    }
    
    /**
     * @brief Parse waypoint type from ARINC-424 character
     */
    WaypointType parseWaypointType(char type_char) {
        switch (type_char) {
            case 'A': return WaypointType::AIRPORT;
            case 'H': return WaypointType::RUNWAY;
            case 'V': return WaypointType::VOR;
            case 'N': return WaypointType::NDB;
            case 'W': return WaypointType::GPS;
            case 'I': return WaypointType::INTERSECTION;
            case 'U': return WaypointType::USER_DEFINED;
            case 'M': return WaypointType::MISSED_APPROACH;
            case 'T': return WaypointType::HOLDING;
            default: return WaypointType::GPS;
        }
    }
    
    /**
     * @brief Trim whitespace from string
     */
    std::string trimString(const std::string& str) {
        size_t start = str.find_first_not_of(" \t");
        if (start == std::string::npos) return "";
        
        size_t end = str.find_last_not_of(" \t");
        return str.substr(start, end - start + 1);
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
    ARINC424Configuration arinc424_config_;
    bool arinc424_validation_enabled_;
    bool procedure_validation_enabled_;
    
    // Database storage
    std::unordered_map<std::string, NavigationWaypoint> waypoint_database_;
    std::vector<NavigationProcedure> navigation_procedures_;
    std::unordered_map<std::string, std::vector<NavigationWaypoint>> airways_database_;
    
    // Spatial indexing
    std::unordered_map<std::string, std::vector<NavigationWaypoint*>> waypoint_spatial_index_;
    std::unordered_map<std::string, std::vector<NavigationProcedure*>> procedure_spatial_index_;
};

} // namespace ap