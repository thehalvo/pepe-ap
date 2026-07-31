#include "navigation_database.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <limits>

namespace ap {

// Mathematical constants for navigation calculations
static constexpr double EARTH_RADIUS_NM = 3440.065;  // Earth radius in nautical miles
static constexpr double DEG_TO_RAD = M_PI / 180.0;
static constexpr double RAD_TO_DEG = 180.0 / M_PI;
static constexpr double FEET_PER_NM = 6076.12;       // Feet per nautical mile
static constexpr double METERS_PER_FOOT = 0.3048;    // Meters per foot

NavigationDatabaseManager::NavigationDatabaseManager(const AircraftConfiguration& config)
    : aircraft_config_(config)
    , terrain_database_cycle_(0)
    , terrain_database_loaded_(false)
    , waypoint_database_cycle_(0)
    , waypoint_database_loaded_(false)
    , database_validation_enabled_(true)
{
    // Initialize database status
    database_status_.terrain_database_loaded = false;
    database_status_.waypoint_database_loaded = false;
    database_status_.database_valid = false;
    database_status_.terrain_database_cycle = 0;
    database_status_.waypoint_database_cycle = 0;
    database_status_.terrain_points_count = 0;
    database_status_.waypoints_count = 0;
    database_status_.procedures_count = 0;
    
    // Initialize timing tracking
    last_terrain_query_ = std::chrono::steady_clock::now();
    last_waypoint_query_ = std::chrono::steady_clock::now();
    last_validation_check_ = std::chrono::steady_clock::now();
    last_terrain_assessment_ = std::chrono::steady_clock::now();
}

NavigationDatabaseManager::~NavigationDatabaseManager() {
    if (database_status_.database_valid) {
        logDatabaseOperation("NAV_DB_SHUTDOWN", StatusCode::OK, "Normal shutdown");
    }
}

StatusCode NavigationDatabaseManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    logDatabaseOperation("NAV_DB_INITIALIZE", StatusCode::OK, "Starting navigation database initialization");
    
    try {
        // Initialize timing metrics
        timing_metrics_["terrain_query_time_ms"] = 0.0;
        timing_metrics_["waypoint_query_time_ms"] = 0.0;
        timing_metrics_["terrain_assessment_time_ms"] = 0.0;
        timing_metrics_["database_validation_time_ms"] = 0.0;
        timing_metrics_["spatial_index_build_time_ms"] = 0.0;
        
        // Initialize spatial indexing structures
        initializeTerrainSpatialIndex();
        initializeWaypointSpatialIndex();
        
        logDatabaseOperation("NAV_DB_INITIALIZE", StatusCode::OK, 
                           "Navigation database initialization completed successfully");
        return StatusCode::OK;
        
    } catch (const std::exception& e) {
        logDatabaseOperation("NAV_DB_INITIALIZE", StatusCode::ERROR_GENERAL, 
                           std::string("Initialization failed: ") + e.what());
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode NavigationDatabaseManager::loadTerrainDatabase(const std::string& database_path, 
                                                        uint32_t database_cycle) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    logDatabaseOperation("LOAD_TERRAIN_DB", StatusCode::OK, 
                       "Loading terrain database from: " + database_path);
    
    // Load terrain data from file
    StatusCode load_result = loadTerrainData(database_path);
    if (load_result != StatusCode::OK) {
        logDatabaseOperation("LOAD_TERRAIN_DB", load_result, 
                           "Failed to load terrain database");
        return load_result;
    }
    
    // Set database metadata
    terrain_database_cycle_ = database_cycle;
    terrain_database_expiry_ = std::chrono::steady_clock::now() + std::chrono::hours(24 * 28); // 28 days
    terrain_database_loaded_ = true;
    
    // Update database status
    database_status_.terrain_database_loaded = true;
    database_status_.terrain_database_cycle = database_cycle;
    database_status_.terrain_database_expiry = terrain_database_expiry_;
    database_status_.terrain_points_count = terrain_elevation_points_.size();
    
    // Initialize spatial indexing for terrain data
    initializeTerrainSpatialIndex();
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["terrain_database_load_time_ms"] = duration.count();
    
    std::ostringstream log_data;
    log_data << "Terrain database loaded successfully. Points: " << terrain_elevation_points_.size()
             << ", Cycle: " << database_cycle << ", Load time: " << duration.count() << "ms";
    
    logDatabaseOperation("LOAD_TERRAIN_DB", StatusCode::OK, log_data.str());
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::loadWaypointDatabase(const std::string& database_path, 
                                                         uint32_t database_cycle) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    logDatabaseOperation("LOAD_WAYPOINT_DB", StatusCode::OK, 
                       "Loading waypoint database from: " + database_path);
    
    // Load waypoint data from file
    StatusCode load_result = loadWaypointData(database_path);
    if (load_result != StatusCode::OK) {
        logDatabaseOperation("LOAD_WAYPOINT_DB", load_result, 
                           "Failed to load waypoint database");
        return load_result;
    }
    
    // Set database metadata
    waypoint_database_cycle_ = database_cycle;
    waypoint_database_expiry_ = std::chrono::steady_clock::now() + std::chrono::hours(24 * 28); // 28 days
    waypoint_database_loaded_ = true;
    
    // Update database status
    database_status_.waypoint_database_loaded = true;
    database_status_.waypoint_database_cycle = database_cycle;
    database_status_.waypoint_database_expiry = waypoint_database_expiry_;
    database_status_.waypoints_count = waypoint_database_.size();
    database_status_.procedures_count = navigation_procedures_.size();
    
    // Initialize spatial indexing for waypoint data
    initializeWaypointSpatialIndex();
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["waypoint_database_load_time_ms"] = duration.count();
    
    std::ostringstream log_data;
    log_data << "Waypoint database loaded successfully. Waypoints: " << waypoint_database_.size()
             << ", Procedures: " << navigation_procedures_.size()
             << ", Cycle: " << database_cycle << ", Load time: " << duration.count() << "ms";
    
    logDatabaseOperation("LOAD_WAYPOINT_DB", StatusCode::OK, log_data.str());
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::getTerrainElevation(const Position& position, 
                                                         Feet& elevation_result) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Validate input position
    if (!position.position_valid) {
        logDatabaseOperation("GET_TERRAIN_ELEVATION", StatusCode::ERROR_INVALID_PARAMETER, 
                           "Invalid position data provided");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check if terrain database is loaded
    if (!terrain_database_loaded_) {
        logDatabaseOperation("GET_TERRAIN_ELEVATION", StatusCode::ERROR_NOT_FOUND, 
                           "Terrain database not loaded");
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Get terrain grid cell containing the position
    TerrainGridCell grid_cell;
    StatusCode cell_result = getTerrainGridCell(position, grid_cell);
    if (cell_result != StatusCode::OK) {
        logDatabaseOperation("GET_TERRAIN_ELEVATION", cell_result, 
                           "Failed to get terrain grid cell");
        return cell_result;
    }
    
    // Interpolate elevation within the grid cell
    StatusCode interpolation_result = interpolateTerrainElevation(position, grid_cell, elevation_result);
    if (interpolation_result != StatusCode::OK) {
        logDatabaseOperation("GET_TERRAIN_ELEVATION", interpolation_result, 
                           "Failed to interpolate terrain elevation");
        return interpolation_result;
    }
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    timing_metrics_["terrain_elevation_query_time_ms"] = duration.count() / 1000.0;
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::getTerrainProfile(const Position& start_position, 
                                                       const Position& end_position, 
                                                       uint32_t sample_count,
                                                       std::vector<TerrainElevationPoint>& elevation_profile) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Clear output vector
    elevation_profile.clear();
    
    // Validate input positions
    if (!start_position.position_valid || !end_position.position_valid) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check if terrain database is loaded
    if (!terrain_database_loaded_) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Validate sample count
    if (sample_count == 0 || sample_count > 1000) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Calculate step size for sampling
    double lat_step = (end_position.latitude_degrees - start_position.latitude_degrees) / (sample_count - 1);
    double lon_step = (end_position.longitude_degrees - start_position.longitude_degrees) / (sample_count - 1);
    
    // Sample terrain elevation along the path
    for (uint32_t i = 0; i < sample_count; ++i) {
        TerrainElevationPoint point;
        point.latitude_degrees = start_position.latitude_degrees + (i * lat_step);
        point.longitude_degrees = start_position.longitude_degrees + (i * lon_step);
        point.timestamp = std::chrono::steady_clock::now();
        
        Position sample_pos;
        sample_pos.latitude_degrees = point.latitude_degrees;
        sample_pos.longitude_degrees = point.longitude_degrees;
        sample_pos.position_valid = true;
        
        // Get terrain elevation at this position
        StatusCode elevation_result = getTerrainElevation(sample_pos, point.elevation_msl);
        if (elevation_result == StatusCode::OK) {
            point.data_valid = true;
            point.accuracy_meters = NavigationDatabaseValidation::MIN_TERRAIN_ACCURACY_METERS;
        } else {
            point.data_valid = false;
            point.elevation_msl = 0.0;
            point.accuracy_meters = 0.0;
        }
        
        elevation_profile.push_back(point);
    }
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["terrain_profile_query_time_ms"] = duration.count();
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::assessTerrainThreats(const Position& current_position,
                                                          Feet current_altitude,
                                                          Degrees track_angle,
                                                          Knots ground_speed,
                                                          std::vector<TerrainAlert>& terrain_alerts) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Clear output vector
    terrain_alerts.clear();
    
    // Check if terrain database is loaded
    if (!terrain_database_loaded_) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Validate input parameters
    if (!current_position.position_valid || ground_speed < 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Calculate lookahead distance based on ground speed
    double lookahead_time = NavigationDatabaseValidation::TERRAIN_ALERT_LOOKAHEAD_TIME_SEC;
    double lookahead_distance_nm = (ground_speed * lookahead_time) / 3600.0; // Convert to nm
    
    // Limit lookahead distance to reasonable values
    lookahead_distance_nm = std::min(lookahead_distance_nm, 50.0); // Max 50 nm
    lookahead_distance_nm = std::max(lookahead_distance_nm, 5.0);  // Min 5 nm
    
    // Calculate future position based on track and speed
    double track_rad = track_angle * DEG_TO_RAD;
    double lat_offset = (lookahead_distance_nm / 60.0) * std::cos(track_rad);
    double lon_offset = (lookahead_distance_nm / 60.0) * std::sin(track_rad) / 
                       std::cos(current_position.latitude_degrees * DEG_TO_RAD);
    
    Position future_position;
    future_position.latitude_degrees = current_position.latitude_degrees + lat_offset;
    future_position.longitude_degrees = current_position.longitude_degrees + lon_offset;
    future_position.position_valid = true;
    
    // Get terrain profile along flight path
    std::vector<TerrainElevationPoint> terrain_profile;
    StatusCode profile_result = getTerrainProfile(current_position, future_position, 50, terrain_profile);
    if (profile_result != StatusCode::OK) {
        return profile_result;
    }
    
    // Assess terrain threats along the path
    for (const auto& terrain_point : terrain_profile) {
        if (!terrain_point.data_valid) continue;
        
        // Calculate vertical clearance
        double vertical_clearance = current_altitude - terrain_point.elevation_msl;
        
        // Check if terrain poses a threat
        if (vertical_clearance < NavigationDatabaseValidation::MIN_TERRAIN_CLEARANCE_FT) {
            TerrainAlert alert;
            
            // Set alert level based on clearance
            if (vertical_clearance < 100.0) {
                alert.alert_level = TerrainAlertLevel::CRITICAL;
                alert.alert_message = "TERRAIN TERRAIN PULL UP";
            } else if (vertical_clearance < 300.0) {
                alert.alert_level = TerrainAlertLevel::WARNING;
                alert.alert_message = "TERRAIN AHEAD";
            } else {
                alert.alert_level = TerrainAlertLevel::CAUTION;
                alert.alert_message = "TERRAIN CAUTION";
            }
            
            // Set alert details
            alert.threat_position.latitude_degrees = terrain_point.latitude_degrees;
            alert.threat_position.longitude_degrees = terrain_point.longitude_degrees;
            alert.threat_position.position_valid = true;
            alert.threat_elevation = terrain_point.elevation_msl;
            alert.vertical_clearance_ft = vertical_clearance;
            
            // Calculate horizontal distance and time to impact
            alert.horizontal_distance_nm = computeDistance(current_position, alert.threat_position);
            if (ground_speed > 0) {
                alert.time_to_impact_seconds = (alert.horizontal_distance_nm / ground_speed) * 3600.0;
            } else {
                alert.time_to_impact_seconds = std::numeric_limits<double>::infinity();
            }
            
            alert.alert_time = std::chrono::steady_clock::now();
            terrain_alerts.push_back(alert);
        }
    }
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["terrain_threat_assessment_time_ms"] = duration.count();
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::findWaypoints(const Position& center_position,
                                                   double search_radius_nm,
                                                   WaypointType waypoint_type,
                                                   std::vector<NavigationWaypoint>& found_waypoints) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Clear output vector
    found_waypoints.clear();
    
    // Check if waypoint database is loaded
    if (!waypoint_database_loaded_) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Validate input parameters
    if (!center_position.position_valid || search_radius_nm <= 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Limit search radius to reasonable values
    search_radius_nm = std::min(search_radius_nm, 500.0); // Max 500 nm
    
    // Search through waypoint database
    for (const auto& waypoint_pair : waypoint_database_) {
        const NavigationWaypoint& waypoint = waypoint_pair.second;
        
        // Check if waypoint is valid and current
        if (!waypoint.waypoint_valid) continue;
        
        // Filter by waypoint type if specified
        if (waypoint_type != WaypointType::GPS && waypoint.type != waypoint_type) continue;
        
        // Calculate distance from center position
        double distance = computeDistance(center_position, waypoint.position);
        
        // Check if within search radius
        if (distance <= search_radius_nm) {
            found_waypoints.push_back(waypoint);
        }
        
        // Limit results to prevent excessive memory usage
        if (found_waypoints.size() >= NavigationDatabaseValidation::MAX_WAYPOINTS_PER_QUERY) {
            break;
        }
    }
    
    // Sort by distance from center position
    std::sort(found_waypoints.begin(), found_waypoints.end(), 
              [&center_position, this](const NavigationWaypoint& a, const NavigationWaypoint& b) {
                  double dist_a = computeDistance(center_position, a.position);
                  double dist_b = computeDistance(center_position, b.position);
                  return dist_a < dist_b;
              });
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["waypoint_search_time_ms"] = duration.count();
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::findWaypointById(const std::string& waypoint_id,
                                                      NavigationWaypoint& found_waypoint) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Check if waypoint database is loaded
    if (!waypoint_database_loaded_) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Validate input parameter
    if (waypoint_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Search for waypoint by ID
    auto it = waypoint_database_.find(waypoint_id);
    if (it != waypoint_database_.end()) {
        found_waypoint = it->second;
        
        // Calculate timing metrics
        auto end_time = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        timing_metrics_["waypoint_lookup_time_ms"] = duration.count() / 1000.0;
        
        return StatusCode::OK;
    }
    
    return StatusCode::ERROR_NOT_FOUND;
}

StatusCode NavigationDatabaseManager::validateDatabaseIntegrity() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    logDatabaseOperation("VALIDATE_DB_INTEGRITY", StatusCode::OK, "Starting database integrity validation");
    
    database_status_.validation_errors.clear();
    
    // Validate terrain database
    if (terrain_database_loaded_) {
        uint32_t invalid_terrain_points = 0;
        for (const auto& terrain_point : terrain_elevation_points_) {
            if (validateTerrainPoint(terrain_point) != StatusCode::OK) {
                invalid_terrain_points++;
            }
        }
        
        if (invalid_terrain_points > 0) {
            std::ostringstream error_msg;
            error_msg << "Found " << invalid_terrain_points << " invalid terrain points";
            database_status_.validation_errors.push_back(error_msg.str());
        }
    }
    
    // Validate waypoint database
    if (waypoint_database_loaded_) {
        uint32_t invalid_waypoints = 0;
        for (const auto& waypoint_pair : waypoint_database_) {
            if (validateWaypoint(waypoint_pair.second) != StatusCode::OK) {
                invalid_waypoints++;
            }
        }
        
        if (invalid_waypoints > 0) {
            std::ostringstream error_msg;
            error_msg << "Found " << invalid_waypoints << " invalid waypoints";
            database_status_.validation_errors.push_back(error_msg.str());
        }
    }
    
    // Check database currency
    auto current_time = std::chrono::steady_clock::now();
    if (terrain_database_loaded_ && current_time > terrain_database_expiry_) {
        database_status_.validation_errors.push_back("Terrain database expired");
    }
    
    if (waypoint_database_loaded_ && current_time > waypoint_database_expiry_) {
        database_status_.validation_errors.push_back("Waypoint database expired");
    }
    
    // Set database validity
    database_status_.database_valid = database_status_.validation_errors.empty();
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["database_validation_time_ms"] = duration.count();
    
    last_validation_check_ = current_time;
    
    std::ostringstream log_data;
    log_data << "Database validation completed. Valid: " << database_status_.database_valid
             << ", Errors: " << database_status_.validation_errors.size()
             << ", Validation time: " << duration.count() << "ms";
    
    logDatabaseOperation("VALIDATE_DB_INTEGRITY", StatusCode::OK, log_data.str());
    
    return database_status_.database_valid ? StatusCode::OK : StatusCode::ERROR_GENERAL;
}

bool NavigationDatabaseManager::isDatabaseCurrent() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto current_time = std::chrono::steady_clock::now();
    
    bool terrain_current = !terrain_database_loaded_ || current_time <= terrain_database_expiry_;
    bool waypoint_current = !waypoint_database_loaded_ || current_time <= waypoint_database_expiry_;
    
    return terrain_current && waypoint_current;
}

NavigationDatabaseManager::DatabaseStatus NavigationDatabaseManager::getDatabaseStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return database_status_;
}

std::map<std::string, double> NavigationDatabaseManager::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timing_metrics_;
}

// Private method implementations

void NavigationDatabaseManager::initializeTerrainSpatialIndex() {
    // Initialize terrain spatial indexing structure
    // This would typically create a more sophisticated spatial index
    // For now, we'll use a simple grid-based approach
    
    terrain_grid_cells_.clear();
    
    // Grid cells will be populated when terrain data is loaded
    logDatabaseOperation("INIT_TERRAIN_SPATIAL_INDEX", StatusCode::OK, 
                       "Terrain spatial index initialized");
}

void NavigationDatabaseManager::initializeWaypointSpatialIndex() {
    // Initialize waypoint spatial indexing structure
    waypoint_spatial_index_.clear();
    
    logDatabaseOperation("INIT_WAYPOINT_SPATIAL_INDEX", StatusCode::OK, 
                       "Waypoint spatial index initialized");
}

StatusCode NavigationDatabaseManager::loadTerrainData(const std::string& file_path) {
    // In a real implementation, this would load terrain data from various formats
    // (e.g., DTED, SRTM, proprietary formats)
    // For now, we'll create some sample terrain data
    
    terrain_elevation_points_.clear();
    
    // Create sample terrain data for demonstration
    // In reality, this would parse actual terrain database files
    for (double lat = 40.0; lat <= 41.0; lat += 0.01) {
        for (double lon = -74.0; lon <= -73.0; lon += 0.01) {
            TerrainElevationPoint point;
            point.latitude_degrees = lat;
            point.longitude_degrees = lon;
            point.elevation_msl = 100.0 + (std::sin(lat * 10) * std::cos(lon * 10) * 500.0);
            point.accuracy_meters = 10.0;
            point.data_valid = true;
            point.timestamp = std::chrono::steady_clock::now();
            
            terrain_elevation_points_.push_back(point);
        }
    }
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::loadWaypointData(const std::string& file_path) {
    // In a real implementation, this would load waypoint data from ARINC-424 format
    // For now, we'll create some sample waypoint data
    
    waypoint_database_.clear();
    navigation_procedures_.clear();
    
    // Create sample waypoints for demonstration
    std::vector<std::tuple<std::string, std::string, double, double, WaypointType>> sample_waypoints = {
        {"JFK", "John F Kennedy International Airport", 40.6413, -73.7781, WaypointType::AIRPORT},
        {"LGA", "LaGuardia Airport", 40.7769, -73.8740, WaypointType::AIRPORT},
        {"EWR", "Newark Liberty International Airport", 40.6895, -74.1745, WaypointType::AIRPORT},
        {"DPK", "Deer Park VOR", 40.7617, -73.3267, WaypointType::VOR},
        {"CRI", "Canarsie VOR", 40.5894, -73.8683, WaypointType::VOR},
        {"BIGGY", "Big Apple Intersection", 40.7282, -73.7949, WaypointType::INTERSECTION},
        {"ROBUC", "Robuc Intersection", 40.6782, -73.6949, WaypointType::INTERSECTION}
    };
    
    for (const auto& waypoint_data : sample_waypoints) {
        NavigationWaypoint waypoint;
        waypoint.identifier = std::get<0>(waypoint_data);
        waypoint.name = std::get<1>(waypoint_data);
        waypoint.position.latitude_degrees = std::get<2>(waypoint_data);
        waypoint.position.longitude_degrees = std::get<3>(waypoint_data);
        waypoint.position.position_valid = true;
        waypoint.type = std::get<4>(waypoint_data);
        waypoint.country_code = "US";
        waypoint.region_code = "NY";
        waypoint.magnetic_variation = -13.0; // Approximate for NYC area
        waypoint.waypoint_valid = true;
        waypoint.database_cycle = waypoint_database_cycle_;
        waypoint.effective_date = std::chrono::steady_clock::now();
        waypoint.expiry_date = std::chrono::steady_clock::now() + std::chrono::hours(24 * 28);
        
        waypoint_database_[waypoint.identifier] = waypoint;
    }
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::getTerrainGridCell(const Position& position,
                                                        TerrainGridCell& grid_cell) const {
    // Calculate grid cell key
    std::string cell_key = computeGridCellKey(position);
    
    // Check if grid cell exists in cache
    auto it = terrain_grid_cells_.find(cell_key);
    if (it != terrain_grid_cells_.end()) {
        grid_cell = it->second;
        return StatusCode::OK;
    }
    
    // Create grid cell from terrain points
    grid_cell.min_latitude = std::floor(position.latitude_degrees / 
                                       NavigationDatabaseValidation::TERRAIN_GRID_RESOLUTION_DEGREES) *
                            NavigationDatabaseValidation::TERRAIN_GRID_RESOLUTION_DEGREES;
    grid_cell.max_latitude = grid_cell.min_latitude + 
                            NavigationDatabaseValidation::TERRAIN_GRID_RESOLUTION_DEGREES;
    grid_cell.min_longitude = std::floor(position.longitude_degrees / 
                                        NavigationDatabaseValidation::TERRAIN_GRID_RESOLUTION_DEGREES) *
                             NavigationDatabaseValidation::TERRAIN_GRID_RESOLUTION_DEGREES;
    grid_cell.max_longitude = grid_cell.min_longitude + 
                             NavigationDatabaseValidation::TERRAIN_GRID_RESOLUTION_DEGREES;
    
    // Find terrain points within grid cell
    for (const auto& terrain_point : terrain_elevation_points_) {
        if (terrain_point.latitude_degrees >= grid_cell.min_latitude &&
            terrain_point.latitude_degrees <= grid_cell.max_latitude &&
            terrain_point.longitude_degrees >= grid_cell.min_longitude &&
            terrain_point.longitude_degrees <= grid_cell.max_longitude) {
            
            grid_cell.elevation_points.push_back(terrain_point);
            
            // Update min/max elevation
            if (grid_cell.elevation_points.size() == 1) {
                grid_cell.min_elevation = terrain_point.elevation_msl;
                grid_cell.max_elevation = terrain_point.elevation_msl;
            } else {
                grid_cell.min_elevation = std::min(grid_cell.min_elevation, terrain_point.elevation_msl);
                grid_cell.max_elevation = std::max(grid_cell.max_elevation, terrain_point.elevation_msl);
            }
        }
    }
    
    grid_cell.cell_valid = !grid_cell.elevation_points.empty();
    
    // Cache the grid cell for future queries
    const_cast<NavigationDatabaseManager*>(this)->terrain_grid_cells_[cell_key] = grid_cell;
    
    return grid_cell.cell_valid ? StatusCode::OK : StatusCode::ERROR_NOT_FOUND;
}

StatusCode NavigationDatabaseManager::interpolateTerrainElevation(const Position& position,
                                                                 const TerrainGridCell& grid_cell,
                                                                 Feet& interpolated_elevation) const {
    if (!grid_cell.cell_valid || grid_cell.elevation_points.empty()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // For simplicity, use nearest neighbor interpolation
    // In a real implementation, this would use bilinear or bicubic interpolation
    double min_distance = std::numeric_limits<double>::max();
    Feet nearest_elevation = 0.0;
    
    for (const auto& terrain_point : grid_cell.elevation_points) {
        Position terrain_pos;
        terrain_pos.latitude_degrees = terrain_point.latitude_degrees;
        terrain_pos.longitude_degrees = terrain_point.longitude_degrees;
        terrain_pos.position_valid = true;
        
        double distance = computeDistance(position, terrain_pos);
        if (distance < min_distance) {
            min_distance = distance;
            nearest_elevation = terrain_point.elevation_msl;
        }
    }
    
    interpolated_elevation = nearest_elevation;
    return StatusCode::OK;
}

double NavigationDatabaseManager::computeDistance(const Position& pos1, const Position& pos2) const {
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

std::string NavigationDatabaseManager::computeGridCellKey(const Position& position) const {
    int lat_key = static_cast<int>(std::floor(position.latitude_degrees / 
                                            NavigationDatabaseValidation::TERRAIN_GRID_RESOLUTION_DEGREES));
    int lon_key = static_cast<int>(std::floor(position.longitude_degrees / 
                                            NavigationDatabaseValidation::TERRAIN_GRID_RESOLUTION_DEGREES));
    
    return std::to_string(lat_key) + "_" + std::to_string(lon_key);
}

StatusCode NavigationDatabaseManager::validateTerrainPoint(const TerrainElevationPoint& terrain_point) const {
    // Check basic validity
    if (!terrain_point.data_valid) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check coordinate ranges
    if (std::abs(terrain_point.latitude_degrees) > 90.0 || 
        std::abs(terrain_point.longitude_degrees) > 180.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check elevation reasonableness
    if (terrain_point.elevation_msl < -1500.0 || terrain_point.elevation_msl > 30000.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check accuracy
    if (terrain_point.accuracy_meters < 0.0 || 
        terrain_point.accuracy_meters > NavigationDatabaseValidation::MIN_TERRAIN_ACCURACY_METERS * 10) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::validateWaypoint(const NavigationWaypoint& waypoint) const {
    // Check basic validity
    if (!waypoint.waypoint_valid) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check identifier
    if (waypoint.identifier.empty() || waypoint.identifier.length() > 5) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check position validity
    if (!waypoint.position.position_valid) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check coordinate ranges
    if (std::abs(waypoint.position.latitude_degrees) > 90.0 || 
        std::abs(waypoint.position.longitude_degrees) > 180.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::processUpdates(const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Update current position for terrain assessment
    Position current_pos;
    current_pos.latitude_degrees = current_state.position.latitude;
    current_pos.longitude_degrees = current_state.position.longitude;
    current_pos.altitude_msl = current_state.altitude;
    current_pos.position_valid = true;
    
    // Perform terrain threat assessment
    std::vector<TerrainAlert> terrain_alerts;
    StatusCode terrain_result = assessTerrainThreats(
        current_pos, current_state.altitude, 
        current_state.attitude.yaw, current_state.airspeed, terrain_alerts);
    
    if (terrain_result == StatusCode::OK) {
        // Update active terrain alerts
        active_terrain_alerts_ = terrain_alerts;
        last_terrain_assessment_ = std::chrono::steady_clock::now();
    }
    
    // Validate database currency
    if (database_validation_enabled_) {
        auto time_since_last_validation = std::chrono::steady_clock::now() - last_validation_check_;
        if (time_since_last_validation > std::chrono::hours(1)) {
            validateDatabaseIntegrity();
        }
    }
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["database_update_time_ms"] = duration.count();
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseManager::findProcedures(const std::string& airport_icao,
                                                     NavigationProcedure::Type procedure_type,
                                                     std::vector<NavigationProcedure>& found_procedures) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    found_procedures.clear();
    
    // Check if waypoint database is loaded
    if (!waypoint_database_loaded_) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Search for procedures matching airport and type
    for (const auto& procedure : navigation_procedures_) {
        if (procedure.airport_icao == airport_icao && 
            procedure.procedure_type == procedure_type && 
            procedure.procedure_valid) {
            found_procedures.push_back(procedure);
        }
    }
    
    // Sort procedures by name
    std::sort(found_procedures.begin(), found_procedures.end(),
              [](const NavigationProcedure& a, const NavigationProcedure& b) {
                  return a.procedure_name < b.procedure_name;
              });
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["procedure_search_time_ms"] = duration.count();
    
    return StatusCode::OK;
}

bool NavigationDatabaseManager::checkEmergencyTerrainClearance(const Position& current_position,
                                                              Feet current_altitude,
                                                              double emergency_descent_rate,
                                                              Feet terrain_clearance_ft) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Get maximum terrain elevation in emergency descent area
    Feet max_terrain_elevation;
    StatusCode terrain_result = getMaxTerrainElevation(current_position, 25.0, max_terrain_elevation);
    
    if (terrain_result != StatusCode::OK) {
        // Conservative approach - assume terrain clearance not adequate if we can't get data
        return false;
    }
    
    // Calculate minimum safe altitude considering descent profile
    Feet minimum_safe_altitude = max_terrain_elevation + terrain_clearance_ft;
    
    // Check if current altitude provides adequate clearance
    return current_altitude >= minimum_safe_altitude;
}

StatusCode NavigationDatabaseManager::getMaxTerrainElevation(const Position& center_position,
                                                           double search_radius_nm,
                                                           Feet& max_elevation) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if terrain database is loaded
    if (!terrain_database_loaded_) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    max_elevation = -std::numeric_limits<Feet>::max();
    bool found_terrain = false;
    
    // Search through terrain elevation points
    for (const auto& terrain_point : terrain_elevation_points_) {
        if (!terrain_point.data_valid) continue;
        
        Position terrain_pos;
        terrain_pos.latitude_degrees = terrain_point.latitude_degrees;
        terrain_pos.longitude_degrees = terrain_point.longitude_degrees;
        terrain_pos.position_valid = true;
        
        double distance = computeDistance(center_position, terrain_pos);
        
        if (distance <= search_radius_nm) {
            max_elevation = std::max(max_elevation, terrain_point.elevation_msl);
            found_terrain = true;
        }
    }
    
    return found_terrain ? StatusCode::OK : StatusCode::ERROR_NOT_FOUND;
}

std::map<std::string, std::string> NavigationDatabaseManager::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::map<std::string, std::string> evidence;
    
    // Database status evidence
    evidence["terrain_database_loaded"] = terrain_database_loaded_ ? "true" : "false";
    evidence["waypoint_database_loaded"] = waypoint_database_loaded_ ? "true" : "false";
    evidence["database_valid"] = database_status_.database_valid ? "true" : "false";
    
    // Database currency evidence
    auto current_time = std::chrono::steady_clock::now();
    auto terrain_remaining = std::chrono::duration_cast<std::chrono::hours>(
        terrain_database_expiry_ - current_time);
    auto waypoint_remaining = std::chrono::duration_cast<std::chrono::hours>(
        waypoint_database_expiry_ - current_time);
    
    evidence["terrain_database_hours_remaining"] = std::to_string(terrain_remaining.count());
    evidence["waypoint_database_hours_remaining"] = std::to_string(waypoint_remaining.count());
    
    // Performance metrics evidence
    evidence["terrain_points_count"] = std::to_string(terrain_elevation_points_.size());
    evidence["waypoints_count"] = std::to_string(waypoint_database_.size());
    evidence["procedures_count"] = std::to_string(navigation_procedures_.size());
    
    // Validation evidence
    evidence["validation_errors_count"] = std::to_string(database_status_.validation_errors.size());
    evidence["last_validation_check"] = std::to_string(
        std::chrono::duration_cast<std::chrono::seconds>(
            current_time - last_validation_check_).count());
    
    // Timing performance evidence
    for (const auto& metric : timing_metrics_) {
        evidence["timing_" + metric.first] = std::to_string(metric.second);
    }
    
    // Active alerts evidence
    evidence["active_terrain_alerts_count"] = std::to_string(active_terrain_alerts_.size());
    
    // Certification log evidence (last 10 entries)
    std::ostringstream log_summary;
    size_t log_start = certification_log_.size() > 10 ? certification_log_.size() - 10 : 0;
    for (size_t i = log_start; i < certification_log_.size(); ++i) {
        log_summary << certification_log_[i] << "\n";
    }
    evidence["recent_certification_log"] = log_summary.str();
    
    return evidence;
}

void NavigationDatabaseManager::logDatabaseOperation(const std::string& operation,
                                                    StatusCode result,
                                                    const std::string& additional_data) const {
    std::ostringstream log_entry;
    log_entry << std::fixed << std::setprecision(3);
    
    auto now = std::chrono::steady_clock::now();
    auto time_since_epoch = now.time_since_epoch();
    auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(time_since_epoch).count();
    
    log_entry << "[" << milliseconds << "] NAV_DB_" << operation << ": ";
    
    switch (result) {
        case StatusCode::OK: log_entry << "SUCCESS"; break;
        case StatusCode::ERROR_GENERAL: log_entry << "ERROR_GENERAL"; break;
        case StatusCode::ERROR_INVALID_PARAMETER: log_entry << "ERROR_INVALID_PARAMETER"; break;
        case StatusCode::ERROR_NOT_FOUND: log_entry << "ERROR_NOT_FOUND"; break;
        case StatusCode::LIMIT_EXCEEDED: log_entry << "LIMIT_EXCEEDED"; break;
        default: log_entry << "ERROR_UNKNOWN"; break;
    }
    
    if (!additional_data.empty()) {
        log_entry << " - " << additional_data;
    }
    
    certification_log_.push_back(log_entry.str());
    
    // Keep log size manageable
    if (certification_log_.size() > 1000) {
        certification_log_.erase(certification_log_.begin());
    }
}

// NavigationDatabaseIntegration implementation

NavigationDatabaseIntegration::NavigationDatabaseIntegration(
    std::shared_ptr<NavigationDatabaseManager> nav_db_manager,
    std::shared_ptr<FMSInterface> fms_interface)
    : nav_db_manager_(nav_db_manager)
    , fms_interface_(fms_interface) {
}

StatusCode NavigationDatabaseIntegration::initialize() {
    if (!nav_db_manager_ || !fms_interface_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    return StatusCode::OK;
}

StatusCode NavigationDatabaseIntegration::processIntegration(const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!nav_db_manager_ || !fms_interface_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Process navigation database updates
    StatusCode nav_db_result = nav_db_manager_->processUpdates(current_state);
    if (nav_db_result != StatusCode::OK) {
        return nav_db_result;
    }
    
    // Get active flight plan from FMS
    FlightPlan active_flight_plan = fms_interface_->getActiveFlightPlan();
    
    if (active_flight_plan.is_active && !active_flight_plan.waypoints.empty()) {
        // Enhance flight plan with terrain awareness
        FlightPlan enhanced_plan;
        StatusCode enhance_result = enhanceFlightPlanWithTerrain(active_flight_plan, enhanced_plan);
        
        if (enhance_result == StatusCode::OK) {
            // Update FMS with enhanced flight plan if significant changes
            // This would be implemented based on specific FMS interface requirements
        }
    }
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseIntegration::enhanceFlightPlanWithTerrain(const FlightPlan& flight_plan,
                                                                       FlightPlan& enhanced_plan) {
    enhanced_plan = flight_plan; // Copy original plan
    
    // Check terrain clearance for each leg of the flight plan
    for (size_t i = 0; i < enhanced_plan.waypoints.size() - 1; ++i) {
        const Waypoint& start_waypoint = enhanced_plan.waypoints[i];
        const Waypoint& end_waypoint = enhanced_plan.waypoints[i + 1];
        
        // Get terrain profile between waypoints
        std::vector<TerrainElevationPoint> terrain_profile;
        StatusCode profile_result = nav_db_manager_->getTerrainProfile(
            start_waypoint.position, end_waypoint.position, 20, terrain_profile);
        
        if (profile_result == StatusCode::OK) {
            // Find maximum terrain elevation along the path
            Feet max_terrain_elevation = 0.0;
            for (const auto& terrain_point : terrain_profile) {
                if (terrain_point.data_valid) {
                    max_terrain_elevation = std::max(max_terrain_elevation, terrain_point.elevation_msl);
                }
            }
            
            // Ensure adequate terrain clearance
            Feet required_altitude = max_terrain_elevation + 1000.0; // 1000 ft clearance
            
            if (end_waypoint.target_altitude < required_altitude) {
                enhanced_plan.waypoints[i + 1].target_altitude = required_altitude;
                enhanced_plan.waypoints[i + 1].altitude_constraint = true;
            }
        }
    }
    
    return StatusCode::OK;
}

StatusCode NavigationDatabaseIntegration::getTerrainAlertsForFlightPath(
    const AircraftState& current_state,
    const FlightPlan& active_flight_plan,
    std::vector<TerrainAlert>& terrain_alerts) {
    
    terrain_alerts.clear();
    
    Position current_position;
    current_position.latitude_degrees = current_state.position.latitude;
    current_position.longitude_degrees = current_state.position.longitude;
    current_position.altitude_msl = current_state.altitude;
    current_position.position_valid = true;
    
    // Assess terrain threats along current flight path
    StatusCode assessment_result = nav_db_manager_->assessTerrainThreats(
        current_position, current_state.altitude,
        current_state.attitude.yaw, current_state.airspeed, terrain_alerts);
    
    return assessment_result;
}

} // namespace ap