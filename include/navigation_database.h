#ifndef NAVIGATION_DATABASE_H
#define NAVIGATION_DATABASE_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "fms_interface.h"
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <unordered_map>
#include <cstdint>
#include <functional>

namespace ap {

/**
 * @brief Terrain elevation data point with precision requirements
 */
struct TerrainElevationPoint {
    double latitude_degrees = 0.0;      // Latitude in decimal degrees (WGS-84)
    double longitude_degrees = 0.0;     // Longitude in decimal degrees (WGS-84)
    Feet elevation_msl = 0.0;           // Terrain elevation above mean sea level
    double accuracy_meters = 0.0;       // Elevation accuracy in meters
    bool data_valid = false;            // True if elevation data is valid
    std::chrono::steady_clock::time_point timestamp; // Data timestamp
};

/**
 * @brief Terrain database grid cell for efficient spatial queries
 */
struct TerrainGridCell {
    double min_latitude = 0.0;          // Minimum latitude of cell
    double max_latitude = 0.0;          // Maximum latitude of cell
    double min_longitude = 0.0;         // Minimum longitude of cell
    double max_longitude = 0.0;         // Maximum longitude of cell
    Feet min_elevation = 0.0;           // Minimum elevation in cell
    Feet max_elevation = 0.0;           // Maximum elevation in cell
    std::vector<TerrainElevationPoint> elevation_points; // Elevation data points
    bool cell_valid = false;            // True if cell data is valid
};

/**
 * @brief Terrain awareness alert levels per TAWS requirements
 */
enum class TerrainAlertLevel : uint8_t {
    NONE = 0,                           // No terrain threat
    CAUTION = 1,                        // Caution level alert
    WARNING = 2,                        // Warning level alert
    CRITICAL = 3                        // Critical terrain threat
};

/**
 * @brief Terrain awareness alert information
 */
struct TerrainAlert {
    TerrainAlertLevel alert_level;      // Alert severity level
    Position threat_position;           // Position of terrain threat
    Feet threat_elevation;              // Elevation of terrain threat
    double time_to_impact_seconds = 0.0; // Time to terrain impact
    double horizontal_distance_nm = 0.0; // Horizontal distance to threat
    double vertical_clearance_ft = 0.0;  // Vertical clearance above terrain
    std::string alert_message;          // Human-readable alert message
    std::chrono::steady_clock::time_point alert_time; // Time alert was generated
};

/**
 * @brief Navigation database waypoint with extended attributes
 */
struct NavigationWaypoint {
    std::string identifier;             // Waypoint identifier (ICAO standard)
    std::string name;                   // Full waypoint name
    Position position;                  // Geographic position
    WaypointType type;                  // Type of waypoint
    std::string country_code;           // Country code (ISO 3166-1 alpha-2)
    std::string region_code;            // Region/state code
    Feet magnetic_variation = 0.0;      // Magnetic variation at waypoint
    std::vector<std::string> associated_airways; // Associated airways
    std::vector<std::string> associated_procedures; // Associated procedures
    std::chrono::steady_clock::time_point effective_date; // Effective date
    std::chrono::steady_clock::time_point expiry_date; // Expiry date
    bool waypoint_valid = false;        // True if waypoint data is valid
    uint32_t database_cycle = 0;        // Database cycle number
};

/**
 * @brief Navigation procedure (SID, STAR, Approach)
 */
struct NavigationProcedure {
    std::string procedure_id;           // Procedure identifier
    std::string procedure_name;         // Full procedure name
    std::string airport_icao;           // Associated airport ICAO code
    std::string runway_identifier;      // Associated runway (if applicable)
    enum class Type : uint8_t {
        SID = 0,                        // Standard Instrument Departure
        STAR = 1,                       // Standard Terminal Arrival Route
        APPROACH = 2,                   // Instrument Approach Procedure
        MISSED_APPROACH = 3             // Missed Approach Procedure
    } procedure_type;
    std::vector<Waypoint> waypoints;    // Procedure waypoints
    std::vector<std::string> transitions; // Available transitions
    Feet minimum_altitude = 0.0;        // Minimum procedure altitude
    Feet maximum_altitude = 0.0;        // Maximum procedure altitude
    std::chrono::steady_clock::time_point effective_date; // Effective date
    std::chrono::steady_clock::time_point expiry_date; // Expiry date
    bool procedure_valid = false;       // True if procedure data is valid
};

/**
 * @brief Navigation database validation criteria per DO-178C
 */
struct NavigationDatabaseValidation {
    static constexpr double TERRAIN_GRID_RESOLUTION_DEGREES = 0.001; // 1 arc-second resolution
    static constexpr double MAX_TERRAIN_DATA_AGE_HOURS = 24.0;       // Maximum terrain data age
    static constexpr double MIN_TERRAIN_ACCURACY_METERS = 10.0;      // Minimum terrain accuracy
    static constexpr uint32_t MAX_WAYPOINTS_PER_QUERY = 1000;        // Maximum waypoints per query
    static constexpr auto MAX_DATABASE_QUERY_TIME = std::chrono::milliseconds(100); // Max query time
    static constexpr double TERRAIN_ALERT_LOOKAHEAD_TIME_SEC = 60.0; // Terrain alert lookahead
    static constexpr double MIN_TERRAIN_CLEARANCE_FT = 500.0;        // Minimum terrain clearance
};

/**
 * @brief Navigation Database Management System
 * 
 * Provides comprehensive navigation database management including:
 * - Terrain elevation database with spatial indexing
 * - Waypoint database with ARINC-424 compliance
 * - Navigation procedures (SID, STAR, Approach)
 * - Terrain awareness and warning system (TAWS)
 * - Database validation and integrity checking
 * - Real-time spatial queries for flight planning
 * 
 * DO-178C DAL B Compliance Features:
 * - Comprehensive input validation for all database operations
 * - Real-time terrain threat assessment with timing constraints
 * - Database integrity validation and corruption detection
 * - Thread-safe operations with mutex protection
 * - Comprehensive logging for certification evidence
 * - Spatial indexing for efficient real-time queries
 * 
 * Safety Features:
 * - Terrain awareness with predictive alerting
 * - Database currency validation with expiry checking
 * - Graceful degradation when database unavailable
 * - Integration with Flight Envelope Protection
 * - Comprehensive error detection and reporting
 * 
 * DAL: B (hazardous failure condition) - Navigation database failures can lead to 
 * controlled flight into terrain or navigation errors
 */
class NavigationDatabaseManager {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration for performance calculations
     */
    explicit NavigationDatabaseManager(const AircraftConfiguration& config);
    
    ~NavigationDatabaseManager();
    
    /**
     * @brief Initialize the navigation database manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Load terrain database from file
     * @param database_path Path to terrain database file
     * @param database_cycle Database cycle number
     * @return Status code indicating success or failure
     */
    StatusCode loadTerrainDatabase(const std::string& database_path, uint32_t database_cycle);
    
    /**
     * @brief Load waypoint database from file
     * @param database_path Path to waypoint database file
     * @param database_cycle Database cycle number
     * @return Status code indicating success or failure
     */
    StatusCode loadWaypointDatabase(const std::string& database_path, uint32_t database_cycle);
    
    /**
     * @brief Get terrain elevation at specific position
     * @param position Geographic position to query
     * @param elevation_result Interpolated elevation result
     * @return Status code indicating success or failure
     */
    virtual StatusCode getTerrainElevation(const Position& position, Feet& elevation_result) const;
    
    /**
     * @brief Get terrain elevation along flight path
     * @param start_position Starting position
     * @param end_position Ending position
     * @param sample_count Number of elevation samples along path
     * @param elevation_profile Vector of elevation points along path
     * @return Status code indicating success or failure
     */
    StatusCode getTerrainProfile(const Position& start_position, 
                                const Position& end_position, 
                                uint32_t sample_count,
                                std::vector<TerrainElevationPoint>& elevation_profile) const;
    
    /**
     * @brief Assess terrain threats for current flight path
     * @param current_position Current aircraft position
     * @param current_altitude Current aircraft altitude
     * @param track_angle Current ground track angle
     * @param ground_speed Current ground speed
     * @param terrain_alerts Vector of terrain alerts
     * @return Status code indicating success or failure
     */
    virtual StatusCode assessTerrainThreats(const Position& current_position,
                                   Feet current_altitude,
                                   Degrees track_angle,
                                   Knots ground_speed,
                                   std::vector<TerrainAlert>& terrain_alerts) const;
    
    /**
     * @brief Find waypoints within specified radius of position
     * @param center_position Center position for search
     * @param search_radius_nm Search radius in nautical miles
     * @param waypoint_type Type of waypoints to find (or all if not specified)
     * @param found_waypoints Vector of found waypoints
     * @return Status code indicating success or failure
     */
    StatusCode findWaypoints(const Position& center_position,
                            double search_radius_nm,
                            WaypointType waypoint_type,
                            std::vector<NavigationWaypoint>& found_waypoints) const;
    
    /**
     * @brief Find waypoint by identifier
     * @param waypoint_id Waypoint identifier to search for
     * @param found_waypoint Found waypoint data
     * @return Status code indicating success or failure
     */
    StatusCode findWaypointById(const std::string& waypoint_id,
                               NavigationWaypoint& found_waypoint) const;
    
    /**
     * @brief Find navigation procedures for airport
     * @param airport_icao Airport ICAO code
     * @param procedure_type Type of procedures to find
     * @param found_procedures Vector of found procedures
     * @return Status code indicating success or failure
     */
    StatusCode findProcedures(const std::string& airport_icao,
                             NavigationProcedure::Type procedure_type,
                             std::vector<NavigationProcedure>& found_procedures) const;
    
    /**
     * @brief Validate navigation database integrity
     * @return Status code indicating validation result
     */
    StatusCode validateDatabaseIntegrity();
    
    /**
     * @brief Check if navigation database is current and valid
     * @return True if database is current and valid
     */
    bool isDatabaseCurrent() const;
    
    /**
     * @brief Get database status information
     * @return Database status structure
     */
    struct DatabaseStatus {
        bool terrain_database_loaded = false;
        bool waypoint_database_loaded = false;
        bool database_valid = false;
        uint32_t terrain_database_cycle = 0;
        uint32_t waypoint_database_cycle = 0;
        std::chrono::steady_clock::time_point terrain_database_expiry;
        std::chrono::steady_clock::time_point waypoint_database_expiry;
        uint32_t terrain_points_count = 0;
        uint32_t waypoints_count = 0;
        uint32_t procedures_count = 0;
        std::vector<std::string> validation_errors;
    };
    
    DatabaseStatus getDatabaseStatus() const;
    
    /**
     * @brief Process real-time navigation database updates
     * @param current_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processUpdates(const AircraftState& current_state);
    
    /**
     * @brief Get timing performance metrics for certification
     * @return Map of timing metrics for validation
     */
    std::map<std::string, double> getTimingMetrics() const;
    
    /**
     * @brief Generate certification evidence for navigation database operations
     * @return Map of certification evidence and compliance data
     */
    std::map<std::string, std::string> generateCertificationEvidence() const;
    
    /**
     * @brief Emergency terrain clearance check
     * @param current_position Current aircraft position
     * @param current_altitude Current aircraft altitude
     * @param emergency_descent_rate Emergency descent rate (ft/min)
     * @param terrain_clearance_ft Required terrain clearance
     * @return True if emergency descent provides adequate terrain clearance
     */
    bool checkEmergencyTerrainClearance(const Position& current_position,
                                       Feet current_altitude,
                                       double emergency_descent_rate,
                                       Feet terrain_clearance_ft) const;
    
    /**
     * @brief Get highest terrain elevation in specified area
     * @param center_position Center of search area
     * @param search_radius_nm Search radius in nautical miles
     * @param max_elevation Maximum elevation found
     * @return Status code indicating success or failure
     */
    StatusCode getMaxTerrainElevation(const Position& center_position,
                                     double search_radius_nm,
                                     Feet& max_elevation) const;

private:
    /**
     * @brief Initialize terrain database spatial indexing
     */
    void initializeTerrainSpatialIndex();
    
    /**
     * @brief Initialize waypoint database spatial indexing
     */
    void initializeWaypointSpatialIndex();
    
    /**
     * @brief Load terrain data from file
     * @param file_path Path to terrain data file
     * @return Status code indicating success or failure
     */
    StatusCode loadTerrainData(const std::string& file_path);
    
    /**
     * @brief Load waypoint data from file
     * @param file_path Path to waypoint data file
     * @return Status code indicating success or failure
     */
    StatusCode loadWaypointData(const std::string& file_path);
    
    /**
     * @brief Interpolate terrain elevation using bilinear interpolation
     * @param position Position to interpolate elevation for
     * @param grid_cell Grid cell containing elevation data
     * @param interpolated_elevation Interpolated elevation result
     * @return Status code indicating success or failure
     */
    StatusCode interpolateTerrainElevation(const Position& position,
                                          const TerrainGridCell& grid_cell,
                                          Feet& interpolated_elevation) const;
    
    /**
     * @brief Get terrain grid cell for position
     * @param position Geographic position
     * @param grid_cell Grid cell containing position
     * @return Status code indicating success or failure
     */
    StatusCode getTerrainGridCell(const Position& position,
                                 TerrainGridCell& grid_cell) const;
    
    /**
     * @brief Validate terrain data point
     * @param terrain_point Terrain elevation point to validate
     * @return Status code indicating validation result
     */
    StatusCode validateTerrainPoint(const TerrainElevationPoint& terrain_point) const;
    
    /**
     * @brief Validate waypoint data
     * @param waypoint Waypoint to validate
     * @return Status code indicating validation result
     */
    StatusCode validateWaypoint(const NavigationWaypoint& waypoint) const;
    
    /**
     * @brief Compute distance between two positions
     * @param pos1 First position
     * @param pos2 Second position
     * @return Distance in nautical miles
     */
    double computeDistance(const Position& pos1, const Position& pos2) const;
    
    /**
     * @brief Compute grid cell key for spatial indexing
     * @param position Geographic position
     * @return Grid cell key string
     */
    std::string computeGridCellKey(const Position& position) const;
    
    /**
     * @brief Log navigation database operation for certification
     * @param operation Operation description
     * @param result Operation result
     * @param additional_data Additional data for audit
     */
    void logDatabaseOperation(const std::string& operation,
                             StatusCode result,
                             const std::string& additional_data = "") const;

    // Terrain database components
    std::unordered_map<std::string, TerrainGridCell> terrain_grid_cells_;
    std::vector<TerrainElevationPoint> terrain_elevation_points_;
    uint32_t terrain_database_cycle_;
    std::chrono::steady_clock::time_point terrain_database_expiry_;
    bool terrain_database_loaded_;
    
    // Waypoint database components
    std::unordered_map<std::string, NavigationWaypoint> waypoint_database_;
    std::vector<NavigationProcedure> navigation_procedures_;
    uint32_t waypoint_database_cycle_;
    std::chrono::steady_clock::time_point waypoint_database_expiry_;
    bool waypoint_database_loaded_;
    
    // Spatial indexing for performance
    std::unordered_map<std::string, std::vector<NavigationWaypoint*>> waypoint_spatial_index_;
    
    // System status and metrics
    DatabaseStatus database_status_;
    mutable std::map<std::string, double> timing_metrics_;
    mutable std::vector<std::string> certification_log_;
    
    // Configuration and validation
    AircraftConfiguration aircraft_config_;
    bool database_validation_enabled_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Performance monitoring
    std::chrono::steady_clock::time_point last_terrain_query_;
    std::chrono::steady_clock::time_point last_waypoint_query_;
    std::chrono::steady_clock::time_point last_validation_check_;
    
    // Alert management
    std::vector<TerrainAlert> active_terrain_alerts_;
    std::chrono::steady_clock::time_point last_terrain_assessment_;
};

/**
 * @brief Navigation Database Integration Manager
 * 
 * Integrates Navigation Database with existing FMS and autopilot systems.
 * Provides seamless integration for flight planning and navigation guidance.
 * 
 * DAL: B (hazardous failure condition)
 */
class NavigationDatabaseIntegration {
public:
    /**
     * @brief Constructor
     * @param nav_db_manager Navigation database manager
     * @param fms_interface FMS interface for integration
     */
    NavigationDatabaseIntegration(std::shared_ptr<NavigationDatabaseManager> nav_db_manager,
                                 std::shared_ptr<FMSInterface> fms_interface);
    
    ~NavigationDatabaseIntegration() = default;
    
    /**
     * @brief Initialize integration system
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process navigation database integration with FMS
     * @param current_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processIntegration(const AircraftState& current_state);
    
    /**
     * @brief Enhance flight plan with terrain awareness
     * @param flight_plan Flight plan to enhance
     * @param enhanced_plan Enhanced flight plan with terrain data
     * @return Status code indicating success or failure
     */
    StatusCode enhanceFlightPlanWithTerrain(const FlightPlan& flight_plan,
                                           FlightPlan& enhanced_plan);
    
    /**
     * @brief Get terrain alerts for current flight path
     * @param current_state Current aircraft state
     * @param active_flight_plan Active flight plan
     * @param terrain_alerts Vector of terrain alerts
     * @return Status code indicating success or failure
     */
    StatusCode getTerrainAlertsForFlightPath(const AircraftState& current_state,
                                            const FlightPlan& active_flight_plan,
                                            std::vector<TerrainAlert>& terrain_alerts);

private:
    std::shared_ptr<NavigationDatabaseManager> nav_db_manager_;
    std::shared_ptr<FMSInterface> fms_interface_;
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // NAVIGATION_DATABASE_H