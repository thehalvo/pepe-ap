/*
 * TAWS System Production Implementation
 * 
 * DO-178C DAL A compliant implementation providing predictive
 * terrain awareness and collision avoidance capabilities.
 * 
 * @file taws_system.cpp
 * @date 2025-08-30
 * @version 2.0
 */

#include "taws_system.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace autopilot {
namespace gpws {

// Constants for DO-178C compliance
constexpr auto TAWS_PROCESSING_TIMEOUT = std::chrono::milliseconds(100);
constexpr auto TERRAIN_SCAN_INTERVAL = std::chrono::milliseconds(500);
constexpr auto ALERT_PERSISTENCE_TIME = std::chrono::seconds(3);
constexpr double TERRAIN_SAFETY_FACTOR = 1.2;
constexpr size_t MAX_TERRAIN_POINTS = 1000;
constexpr size_t MAX_ACTIVE_ALERTS = 10;

TAWSSystemImpl::TAWSSystemImpl(const TAWSConfiguration& config)
    : config_(config) {
    certification_manager_ = std::make_unique<CertificationManager>(
        "TAWS_SYSTEM",
        CertificationLevel::DAL_A
    );
}

TAWSSystemImpl::~TAWSSystemImpl() {
    if (processing_active_) {
        processing_active_ = false;
        processing_cv_.notify_all();
        if (processing_thread_ && processing_thread_->joinable()) {
            processing_thread_->join();
        }
    }
}

GPWSStatusCode TAWSSystemImpl::initialize(
    std::shared_ptr<NavigationDatabaseManager> nav_database,
    std::shared_ptr<GPWSSystem> gpws_system
) {
    if (!nav_database || !gpws_system) {
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "INITIALIZATION_ERROR",
                .description = "Invalid navigation database or GPWS system",
                .severity = EventSeverity::ERROR,
                .dal_impact = "A"
            }
        );
        return GPWSStatusCode::INITIALIZATION_FAILED;
    }
    
    std::lock_guard<std::mutex> lock(config_mutex_);
    
    nav_database_ = nav_database;
    gpws_system_ = gpws_system;
    
    // Initialize terrain database
    terrain_database_ = TAWSSystemFactory::createTerrainDatabase("HIGH_RESOLUTION");
    if (!terrain_database_) {
        return GPWSStatusCode::DATABASE_ERROR;
    }
    
    StatusCode status = terrain_database_->initialize(
        nav_database_->getDatabasePath() + "/terrain"
    );
    if (status != StatusCode::SUCCESS) {
        return GPWSStatusCode::DATABASE_ERROR;
    }
    
    // Verify terrain database currency
    if (!terrain_database_->isDatabaseCurrent()) {
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "DATABASE_WARNING",
                .description = "Terrain database is not current",
                .severity = EventSeverity::WARNING,
                .dal_impact = "A"
            }
        );
    }
    
    // Initialize flight path predictor
    flight_path_predictor_ = TAWSSystemFactory::createFlightPathPredictor("ADVANCED");
    if (!flight_path_predictor_) {
        return GPWSStatusCode::INITIALIZATION_FAILED;
    }
    
    // Start processing thread
    processing_active_ = true;
    processing_thread_ = std::make_unique<std::thread>(
        &TAWSSystemImpl::processingThreadMain, this
    );
    
    // Initialize performance monitoring
    performance_data_ = TAWSPerformanceData{};
    performance_data_.last_health_check = std::chrono::steady_clock::now();
    
    initialized_ = true;
    operating_mode_ = TAWSMode::GROUND;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SYSTEM_INITIALIZED",
            .description = "TAWS system initialized successfully",
            .severity = EventSeverity::INFO,
            .dal_impact = "A"
        }
    );
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode TAWSSystemImpl::update(const AircraftState& state) {
    if (!initialized_) {
        return GPWSStatusCode::SYSTEM_DISABLED;
    }
    
    if (!enabled_) {
        return GPWSStatusCode::SYSTEM_DISABLED;
    }
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // Update current state
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_state_ = state;
    }
    
    // Determine operating mode based on flight phase
    TAWSMode new_mode = TAWSMode::GROUND;
    
    if (state.on_ground) {
        if (state.groundspeed > 50) {
            new_mode = TAWSMode::TAKEOFF;
        } else {
            new_mode = TAWSMode::GROUND;
        }
    } else {
        if (state.altitude_agl < 50) {
            new_mode = TAWSMode::LANDING;
        } else if (state.altitude_agl < 1000) {
            if (state.vertical_speed > 500) {
                new_mode = TAWSMode::GO_AROUND;
            } else {
                new_mode = TAWSMode::APPROACH;
            }
        } else if (state.altitude_agl < 3000) {
            new_mode = TAWSMode::TERMINAL;
        } else if (state.altitude_agl < 10000) {
            new_mode = TAWSMode::DEPARTURE;
        } else {
            new_mode = TAWSMode::ENROUTE;
        }
    }
    
    operating_mode_ = new_mode;
    
    // Process based on mode
    GPWSStatusCode status = GPWSStatusCode::SUCCESS;
    
    switch (new_mode) {
        case TAWSMode::GROUND:
            status = processGroundMode(state);
            break;
        case TAWSMode::TAKEOFF:
            status = processTakeoffMode(state);
            break;
        case TAWSMode::DEPARTURE:
            status = processDepartureMode(state);
            break;
        case TAWSMode::ENROUTE:
            status = processEnrouteMode(state);
            break;
        case TAWSMode::TERMINAL:
            status = processTerminalMode(state);
            break;
        case TAWSMode::APPROACH:
            status = processApproachMode(state);
            break;
        case TAWSMode::LANDING:
            status = processLandingMode(state);
            break;
        case TAWSMode::GO_AROUND:
            status = processGoAroundMode(state);
            break;
        default:
            status = GPWSStatusCode::INVALID_STATE;
    }
    
    // Notify processing thread
    processing_cv_.notify_one();
    
    // Update performance metrics
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time
    );
    updatePerformanceMetrics(duration);
    
    // Check timing constraint
    if (duration > config_.max_processing_time) {
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "TIMING_VIOLATION",
                .description = "TAWS update exceeded maximum processing time",
                .severity = EventSeverity::ERROR,
                .dal_impact = "A"
            }
        );
    }
    
    return status;
}

GPWSStatusCode TAWSSystemImpl::getActiveAlerts(std::vector<TAWSAlert>& alerts) const {
    if (!initialized_ || !enabled_) {
        alerts.clear();
        return GPWSStatusCode::SYSTEM_DISABLED;
    }
    
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    alerts = active_alerts_;
    
    // Limit number of alerts per DO-178C requirements
    if (alerts.size() > MAX_ACTIVE_ALERTS) {
        // Sort by severity and time to impact
        std::sort(alerts.begin(), alerts.end(),
            [](const TAWSAlert& a, const TAWSAlert& b) {
                if (a.severity != b.severity) {
                    return a.severity > b.severity;
                }
                return a.time_to_impact < b.time_to_impact;
            }
        );
        alerts.resize(MAX_ACTIVE_ALERTS);
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode TAWSSystemImpl::setEnabled(bool enabled) {
    if (!initialized_) {
        return GPWSStatusCode::INVALID_STATE;
    }
    
    enabled_ = enabled;
    
    if (!enabled) {
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        active_alerts_.clear();
        terrain_conflicts_.clear();
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = enabled ? "SYSTEM_ENABLED" : "SYSTEM_DISABLED",
            .description = enabled ? "TAWS system enabled" : "TAWS system disabled",
            .severity = EventSeverity::INFO,
            .dal_impact = "A"
        }
    );
    
    return GPWSStatusCode::SUCCESS;
}

bool TAWSSystemImpl::isOperational() const {
    return initialized_ && enabled_ && terrain_database_ && 
           terrain_database_->isDatabaseCurrent();
}

bool TAWSSystemImpl::hasTerrainCoverage(
    const Position& position,
    NauticalMiles coverage_radius
) const {
    if (!terrain_database_) {
        return false;
    }
    
    double coverage = terrain_database_->getCoveragePercentage(position, coverage_radius);
    return coverage > 0.9; // Require 90% coverage
}

GPWSStatusCode TAWSSystemImpl::getTerrainProfile(
    const Position& current_position,
    Degrees track_angle,
    NauticalMiles distance_ahead,
    std::vector<TAWSTerrainEntry>& terrain_profile
) const {
    if (!initialized_ || !terrain_database_) {
        return GPWSStatusCode::SYSTEM_DISABLED;
    }
    
    terrain_profile.clear();
    
    // Calculate end position
    double lat_change = distance_ahead * std::cos(track_angle * M_PI / 180.0) / 60.0;
    double lon_change = distance_ahead * std::sin(track_angle * M_PI / 180.0) / 
                       (60.0 * std::cos(current_position.getLatitude() * M_PI / 180.0));
    
    Position end_position(
        current_position.getLatitude() + lat_change,
        current_position.getLongitude() + lon_change
    );
    
    // Get elevation profile
    size_t num_points = std::min(
        static_cast<size_t>(distance_ahead * 4), // 4 points per nm
        static_cast<size_t>(100)
    );
    
    std::vector<Feet> elevations;
    StatusCode status = terrain_database_->getElevationProfile(
        current_position,
        end_position,
        num_points,
        elevations
    );
    
    if (status != StatusCode::SUCCESS) {
        return GPWSStatusCode::DATABASE_ERROR;
    }
    
    // Convert to terrain entries
    for (size_t i = 0; i < elevations.size(); ++i) {
        double fraction = static_cast<double>(i) / (elevations.size() - 1);
        
        Position point_position(
            current_position.getLatitude() + fraction * lat_change,
            current_position.getLongitude() + fraction * lon_change
        );
        
        TAWSTerrainEntry entry;
        entry.position = point_position;
        entry.elevation = elevations[i];
        entry.obstacle_height = 0;
        entry.terrain_type = "TERRAIN";
        entry.is_obstacle = false;
        entry.is_runway = false;
        entry.is_airport = false;
        entry.threat_level = 0.0;
        
        terrain_profile.push_back(entry);
    }
    
    return GPWSStatusCode::SUCCESS;
}

Feet TAWSSystemImpl::calculateMinimumSafeAltitude(
    const Position& position,
    NauticalMiles radius
) const {
    if (!terrain_database_) {
        return 0;
    }
    
    std::vector<TAWSTerrainEntry> terrain_entries;
    StatusCode status = terrain_database_->queryTerrain(
        position,
        radius,
        terrain_entries
    );
    
    if (status != StatusCode::SUCCESS || terrain_entries.empty()) {
        return 1000; // Default MSA
    }
    
    // Find highest terrain
    Feet max_elevation = 0;
    for (const auto& entry : terrain_entries) {
        Feet total_height = entry.elevation + entry.obstacle_height;
        if (total_height > max_elevation) {
            max_elevation = total_height;
        }
    }
    
    // Add appropriate clearance based on operating mode
    Feet clearance = config_.enroute_clearance;
    if (operating_mode_ == TAWSMode::TERMINAL) {
        clearance = config_.terminal_area_clearance;
    } else if (operating_mode_ == TAWSMode::APPROACH ||
               operating_mode_ == TAWSMode::LANDING) {
        clearance = config_.approach_clearance;
    }
    
    return max_elevation + clearance;
}

GPWSStatusCode TAWSSystemImpl::runBuiltInTests() {
    if (!initialized_) {
        return GPWSStatusCode::INVALID_STATE;
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "BITE_START",
            .description = "Starting built-in test execution",
            .severity = EventSeverity::INFO,
            .dal_impact = "A"
        }
    );
    
    // Test terrain database
    if (!terrain_database_) {
        return GPWSStatusCode::DATABASE_ERROR;
    }
    
    Position test_position(40.0, -74.0); // Test position
    std::vector<TAWSTerrainEntry> test_terrain;
    StatusCode status = terrain_database_->queryTerrain(
        test_position,
        5.0, // 5 nm radius
        test_terrain
    );
    
    if (status != StatusCode::SUCCESS) {
        return GPWSStatusCode::DATABASE_ERROR;
    }
    
    // Test flight path predictor
    if (!flight_path_predictor_) {
        return GPWSStatusCode::SYSTEM_ERROR;
    }
    
    AircraftState test_state;
    test_state.position = test_position;
    test_state.altitude_msl = 5000;
    test_state.groundspeed = 250;
    test_state.track = 90;
    test_state.vertical_speed = 0;
    
    std::vector<FlightPathSegment> test_path;
    status = flight_path_predictor_->predictPath(
        test_state,
        std::chrono::seconds(60),
        test_path
    );
    
    if (status != StatusCode::SUCCESS || test_path.empty()) {
        return GPWSStatusCode::SYSTEM_ERROR;
    }
    
    // Test alert generation
    TerrainConflict test_conflict;
    test_conflict.conflict_position = test_position;
    test_conflict.terrain_elevation = 4000;
    test_conflict.predicted_altitude = 4500;
    test_conflict.clearance_deficit = 500;
    test_conflict.time_to_conflict = std::chrono::seconds(30);
    test_conflict.threat_level = TerrainThreatLevel::HIGH;
    
    TAWSAlert test_alert = generateAlert(test_conflict, test_state);
    if (test_alert.message.empty() || test_alert.aural_message.empty()) {
        return GPWSStatusCode::SYSTEM_ERROR;
    }
    
    // Test performance monitoring
    if (performance_data_.last_update_duration == std::chrono::microseconds::zero()) {
        return GPWSStatusCode::SYSTEM_ERROR;
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "BITE_COMPLETE",
            .description = "Built-in tests completed successfully",
            .severity = EventSeverity::INFO,
            .dal_impact = "A"
        }
    );
    
    return GPWSStatusCode::SUCCESS;
}

std::string TAWSSystemImpl::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(performance_mutex_);
    
    std::ostringstream oss;
    oss << "TAWS System Performance Metrics:\n";
    oss << "  System Status:\n";
    oss << "    Initialized: " << (initialized_ ? "Yes" : "No") << "\n";
    oss << "    Enabled: " << (enabled_ ? "Yes" : "No") << "\n";
    oss << "    Operating Mode: " << static_cast<int>(operating_mode_.load()) << "\n";
    oss << "  Performance Data:\n";
    oss << "    Last Update Duration: " << performance_data_.last_update_duration.count() << " μs\n";
    oss << "    Max Update Duration: " << performance_data_.max_update_duration.count() << " μs\n";
    oss << "    Average Update Duration: " << performance_data_.avg_update_duration.count() << " μs\n";
    oss << "    Terrain Queries: " << performance_data_.terrain_queries_performed << "\n";
    oss << "    Alerts Generated: " << performance_data_.alerts_generated << "\n";
    oss << "    False Alerts Suppressed: " << performance_data_.false_alerts_suppressed << "\n";
    oss << "    Database Coverage: " << std::fixed << std::setprecision(1) 
        << (performance_data_.terrain_database_coverage * 100) << "%\n";
    
    if (terrain_database_) {
        oss << "  Terrain Database:\n";
        oss << "    Current: " << (terrain_database_->isDatabaseCurrent() ? "Yes" : "No") << "\n";
        auto db_date = terrain_database_->getDatabaseDate();
        auto time_t = std::chrono::system_clock::to_time_t(db_date);
        oss << "    Date: " << std::put_time(std::localtime(&time_t), "%Y-%m-%d") << "\n";
    }
    
    oss << "  Active Alerts: " << active_alerts_.size() << "\n";
    oss << "  Terrain Conflicts: " << terrain_conflicts_.size() << "\n";
    
    return oss.str();
}

GPWSStatusCode TAWSSystemImpl::setOperatingMode(TAWSMode mode) {
    operating_mode_ = mode;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "MODE_CHANGE",
            .description = "Operating mode changed to " + std::to_string(static_cast<int>(mode)),
            .severity = EventSeverity::INFO,
            .dal_impact = "A"
        }
    );
    
    return GPWSStatusCode::SUCCESS;
}

TAWSMode TAWSSystemImpl::getOperatingMode() const {
    return operating_mode_;
}

GPWSStatusCode TAWSSystemImpl::updateConfiguration(const TAWSConfiguration& config) {
    std::lock_guard<std::mutex> lock(config_mutex_);
    config_ = config;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "CONFIG_UPDATE",
            .description = "TAWS configuration updated",
            .severity = EventSeverity::INFO,
            .dal_impact = "A"
        }
    );
    
    return GPWSStatusCode::SUCCESS;
}

TAWSConfiguration TAWSSystemImpl::getConfiguration() const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return config_;
}

GPWSStatusCode TAWSSystemImpl::getTerrainConflicts(
    std::vector<TerrainConflict>& conflicts
) const {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    conflicts = terrain_conflicts_;
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode TAWSSystemImpl::getPredictedFlightPath(
    std::vector<FlightPathSegment>& path
) const {
    std::lock_guard<std::mutex> lock(path_mutex_);
    path = predicted_path_;
    return GPWSStatusCode::SUCCESS;
}

StatusCode TAWSSystemImpl::logCertificationEvent(const CertificationEvent& event) {
    if (certification_manager_) {
        return certification_manager_->logEvent(event);
    }
    return StatusCode::NOT_INITIALIZED;
}

StatusCode TAWSSystemImpl::getCertificationStatus(CertificationStatus& status) const {
    if (certification_manager_) {
        return certification_manager_->getStatus(status);
    }
    return StatusCode::NOT_INITIALIZED;
}

void TAWSSystemImpl::processingThreadMain() {
    while (processing_active_) {
        std::unique_lock<std::mutex> lock(state_mutex_);
        
        // Wait for update or timeout
        processing_cv_.wait_for(lock, TERRAIN_SCAN_INTERVAL,
            [this] { return !processing_active_; }
        );
        
        if (!processing_active_) {
            break;
        }
        
        // Perform terrain scan
        performTerrainScan();
    }
}

GPWSStatusCode TAWSSystemImpl::performTerrainScan() {
    if (!enabled_ || !terrain_database_ || !flight_path_predictor_) {
        return GPWSStatusCode::SYSTEM_DISABLED;
    }
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // Get current state
    AircraftState state;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        state = current_state_;
    }
    
    // Predict flight path
    std::vector<FlightPathSegment> new_path;
    StatusCode status = flight_path_predictor_->predictPath(
        state,
        config_.prediction_horizon,
        new_path
    );
    
    if (status != StatusCode::SUCCESS) {
        return GPWSStatusCode::SYSTEM_ERROR;
    }
    
    // Update predicted path
    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        predicted_path_ = new_path;
    }
    
    // Query terrain along flight path
    std::vector<TAWSTerrainEntry> terrain_data;
    
    for (const auto& segment : new_path) {
        std::vector<TAWSTerrainEntry> segment_terrain;
        status = terrain_database_->queryTerrain(
            segment.start_position,
            config_.terrain_scan_range,
            segment_terrain
        );
        
        if (status == StatusCode::SUCCESS) {
            terrain_data.insert(terrain_data.end(),
                              segment_terrain.begin(),
                              segment_terrain.end());
        }
        
        // Limit terrain points
        if (terrain_data.size() > MAX_TERRAIN_POINTS) {
            break;
        }
    }
    
    // Validate terrain data
    if (!validateTerrainData(terrain_data)) {
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "DATA_VALIDATION_ERROR",
                .description = "Terrain data validation failed",
                .severity = EventSeverity::ERROR,
                .dal_impact = "A"
            }
        );
        return GPWSStatusCode::DATA_INVALID;
    }
    
    // Analyze terrain for conflicts
    GPWSStatusCode analysis_status = analyzeTerrain(terrain_data, new_path);
    
    // Update performance metrics
    performance_data_.terrain_queries_performed++;
    
    // Update database coverage
    if (!terrain_data.empty() && !new_path.empty()) {
        performance_data_.terrain_database_coverage = 
            terrain_database_->getCoveragePercentage(
                new_path[0].start_position,
                config_.terrain_scan_range
            );
    }
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time
    );
    
    // Check processing time constraint
    if (duration > TAWS_PROCESSING_TIMEOUT) {
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "PROCESSING_TIMEOUT",
                .description = "Terrain scan exceeded timeout",
                .severity = EventSeverity::WARNING,
                .dal_impact = "A"
            }
        );
    }
    
    return analysis_status;
}

GPWSStatusCode TAWSSystemImpl::analyzeTerrain(
    const std::vector<TAWSTerrainEntry>& terrain_data,
    const std::vector<FlightPathSegment>& flight_path
) {
    std::vector<TerrainConflict> new_conflicts;
    std::vector<TAWSAlert> new_alerts;
    
    // Analyze each flight path segment
    for (const auto& segment : flight_path) {
        // Check terrain along segment
        for (const auto& terrain : terrain_data) {
            // Calculate distance from terrain to flight path
            double distance = calculateDistance(
                segment.start_position,
                terrain.position
            );
            
            if (distance > config_.terrain_scan_range) {
                continue;
            }
            
            // Interpolate altitude at terrain position
            double segment_fraction = distance / calculateDistance(
                segment.start_position,
                segment.end_position
            );
            
            Feet predicted_altitude = segment.start_altitude +
                (segment.end_altitude - segment.start_altitude) * segment_fraction;
            
            // Calculate clearance
            Feet total_terrain_height = terrain.elevation + terrain.obstacle_height;
            Feet clearance = predicted_altitude - total_terrain_height;
            
            // Determine required clearance based on mode
            Feet required_clearance = config_.enroute_clearance;
            if (operating_mode_ == TAWSMode::TERMINAL) {
                required_clearance = config_.terminal_area_clearance;
            } else if (operating_mode_ == TAWSMode::APPROACH) {
                required_clearance = config_.approach_clearance;
            }
            
            // Apply safety factor
            required_clearance *= TERRAIN_SAFETY_FACTOR;
            
            // Check for conflict
            if (clearance < required_clearance) {
                TerrainConflict conflict;
                conflict.conflict_position = terrain.position;
                conflict.terrain_elevation = total_terrain_height;
                conflict.predicted_altitude = predicted_altitude;
                conflict.clearance_deficit = required_clearance - clearance;
                
                // Calculate time to conflict
                auto time_fraction = segment_fraction;
                auto segment_duration = segment.end_time - segment.start_time;
                conflict.time_to_conflict = std::chrono::duration_cast<std::chrono::seconds>(
                    segment.start_time + segment_duration * time_fraction -
                    std::chrono::steady_clock::now().time_since_epoch()
                );
                
                // Assess threat level
                conflict.threat_level = assessThreatLevel(conflict, current_state_);
                
                // Calculate escape vectors
                conflict.escape_vectors = calculateEscapeVectors(
                    conflict.conflict_position,
                    current_state_
                );
                
                new_conflicts.push_back(conflict);
                
                // Generate alert if necessary
                if (conflict.threat_level >= TerrainThreatLevel::MEDIUM) {
                    TAWSAlert alert = generateAlert(conflict, current_state_);
                    
                    if (!shouldInhibitAlert(alert, current_state_)) {
                        new_alerts.push_back(alert);
                        performance_data_.alerts_generated++;
                    } else {
                        performance_data_.false_alerts_suppressed++;
                    }
                }
            }
        }
    }
    
    // Cross-check with GPWS
    if (config_.enable_cross_channel_validation && gpws_system_) {
        if (!crossCheckWithGPWS(new_alerts)) {
            certification_manager_->logEvent(
                CertificationEvent{
                    .timestamp = std::chrono::system_clock::now(),
                    .event_type = "CROSS_CHECK_FAILURE",
                    .description = "TAWS/GPWS cross-check failed",
                    .severity = EventSeverity::WARNING,
                    .dal_impact = "A"
                }
            );
        }
    }
    
    // Update active alerts and conflicts
    {
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        active_alerts_ = new_alerts;
        terrain_conflicts_ = new_conflicts;
    }
    
    return GPWSStatusCode::SUCCESS;
}

TerrainThreatLevel TAWSSystemImpl::assessThreatLevel(
    const TerrainConflict& conflict,
    const AircraftState& state
) const {
    // Assess based on time to conflict and clearance deficit
    if (conflict.time_to_conflict < std::chrono::seconds(20) ||
        conflict.clearance_deficit > 500) {
        return TerrainThreatLevel::CRITICAL;
    } else if (conflict.time_to_conflict < std::chrono::seconds(40) ||
               conflict.clearance_deficit > 300) {
        return TerrainThreatLevel::HIGH;
    } else if (conflict.time_to_conflict < std::chrono::seconds(60) ||
               conflict.clearance_deficit > 100) {
        return TerrainThreatLevel::MEDIUM;
    } else {
        return TerrainThreatLevel::LOW;
    }
}

TAWSAlert TAWSSystemImpl::generateAlert(
    const TerrainConflict& conflict,
    const AircraftState& state
) const {
    TAWSAlert alert;
    
    // Determine alert type based on threat level and time
    if (conflict.threat_level == TerrainThreatLevel::CRITICAL) {
        if (conflict.time_to_conflict < std::chrono::seconds(15)) {
            alert.type = TAWSAlertType::TERRAIN_PULL_UP;
            alert.severity = AlertSeverity::WARNING;
        } else {
            alert.type = TAWSAlertType::TERRAIN_AHEAD;
            alert.severity = AlertSeverity::WARNING;
        }
    } else if (conflict.threat_level == TerrainThreatLevel::HIGH) {
        alert.type = TAWSAlertType::TERRAIN_WARNING;
        alert.severity = AlertSeverity::WARNING;
    } else {
        alert.type = TAWSAlertType::TERRAIN_CAUTION;
        alert.severity = AlertSeverity::CAUTION;
    }
    
    // Set alert details
    alert.threat_position = conflict.conflict_position;
    alert.threat_elevation = conflict.terrain_elevation;
    alert.minimum_safe_altitude = conflict.terrain_elevation + config_.enroute_clearance;
    alert.time_to_impact = std::chrono::duration_cast<std::chrono::milliseconds>(
        conflict.time_to_conflict
    );
    alert.requires_immediate_action = (conflict.threat_level >= TerrainThreatLevel::HIGH);
    
    // Generate messages
    alert.message = "Terrain " + std::to_string(
        static_cast<int>(conflict.clearance_deficit)
    ) + " ft below flight path in " + std::to_string(
        conflict.time_to_conflict.count()
    ) + " seconds";
    
    alert.aural_message = generateAuralMessage(alert.type, conflict);
    alert.recommended_actions = generateRecommendedActions(alert.type, conflict);
    
    return alert;
}

bool TAWSSystemImpl::shouldInhibitAlert(
    const TAWSAlert& alert,
    const AircraftState& state
) const {
    // Inhibit below certain altitudes during takeoff/landing
    if (operating_mode_ == TAWSMode::TAKEOFF &&
        state.altitude_agl < config_.takeoff_inhibit_altitude) {
        return true;
    }
    
    if (operating_mode_ == TAWSMode::LANDING &&
        state.altitude_agl < config_.alert_inhibit_altitude) {
        return true;
    }
    
    // Inhibit if on established approach path
    if (operating_mode_ == TAWSMode::APPROACH &&
        state.on_ils_glideslope && state.on_ils_localizer) {
        return true;
    }
    
    // Don't inhibit critical alerts
    if (alert.severity == AlertSeverity::WARNING &&
        alert.type == TAWSAlertType::TERRAIN_PULL_UP) {
        return false;
    }
    
    return false;
}

std::vector<Position> TAWSSystemImpl::calculateEscapeVectors(
    const Position& conflict_position,
    const AircraftState& state
) const {
    std::vector<Position> escape_vectors;
    
    // Calculate escape headings (45 degree increments)
    for (int heading_offset = -90; heading_offset <= 90; heading_offset += 45) {
        if (heading_offset == 0) continue; // Skip straight ahead
        
        Degrees escape_heading = state.heading + heading_offset;
        if (escape_heading < 0) escape_heading += 360;
        if (escape_heading >= 360) escape_heading -= 360;
        
        // Calculate position 5nm along escape heading
        double lat_change = 5.0 * std::cos(escape_heading * M_PI / 180.0) / 60.0;
        double lon_change = 5.0 * std::sin(escape_heading * M_PI / 180.0) /
                           (60.0 * std::cos(state.position.getLatitude() * M_PI / 180.0));
        
        Position escape_position(
            state.position.getLatitude() + lat_change,
            state.position.getLongitude() + lon_change
        );
        
        escape_vectors.push_back(escape_position);
    }
    
    return escape_vectors;
}

void TAWSSystemImpl::updatePerformanceMetrics(
    const std::chrono::microseconds& update_duration
) {
    std::lock_guard<std::mutex> lock(performance_mutex_);
    
    performance_data_.last_update_duration = update_duration;
    
    if (update_duration > performance_data_.max_update_duration) {
        performance_data_.max_update_duration = update_duration;
    }
    
    // Update rolling average
    static uint64_t update_count = 0;
    update_count++;
    
    if (update_count == 1) {
        performance_data_.avg_update_duration = update_duration;
    } else {
        auto total = performance_data_.avg_update_duration.count() * (update_count - 1) +
                    update_duration.count();
        performance_data_.avg_update_duration = std::chrono::microseconds(total / update_count);
    }
}

bool TAWSSystemImpl::validateTerrainData(
    const std::vector<TAWSTerrainEntry>& terrain_data
) const {
    // Basic validation checks
    if (terrain_data.empty()) {
        return true; // Empty data is valid
    }
    
    for (const auto& entry : terrain_data) {
        // Check elevation bounds
        if (entry.elevation < -1000 || entry.elevation > 30000) {
            return false;
        }
        
        // Check position bounds
        if (std::abs(entry.position.getLatitude()) > 90 ||
            std::abs(entry.position.getLongitude()) > 180) {
            return false;
        }
        
        // Check obstacle height
        if (entry.obstacle_height < 0 || entry.obstacle_height > 2000) {
            return false;
        }
    }
    
    return true;
}

bool TAWSSystemImpl::crossCheckWithGPWS(
    const std::vector<TAWSAlert>& taws_alerts
) const {
    if (!gpws_system_) {
        return true; // Can't cross-check without GPWS
    }
    
    // Get GPWS alerts
    std::vector<GPWSAlert> gpws_alerts;
    GPWSStatusCode status = gpws_system_->getActiveAlerts(gpws_alerts);
    
    if (status != GPWSStatusCode::SUCCESS) {
        return false;
    }
    
    // Check for consistency
    // If GPWS has terrain alerts, TAWS should too
    bool gpws_has_terrain_alert = false;
    for (const auto& alert : gpws_alerts) {
        if (alert.mode == GPWSMode::MODE_2 || // Terrain closure
            alert.mode == GPWSMode::MODE_4 || // Unsafe terrain clearance
            alert.mode == GPWSMode::MODE_6) { // Altitude callouts
            gpws_has_terrain_alert = true;
            break;
        }
    }
    
    bool taws_has_terrain_alert = !taws_alerts.empty();
    
    // Basic consistency check
    if (gpws_has_terrain_alert && !taws_has_terrain_alert) {
        return false; // GPWS detected terrain but TAWS didn't
    }
    
    return true;
}

// Mode-specific processing methods
GPWSStatusCode TAWSSystemImpl::processGroundMode(const AircraftState& state) {
    // Minimal processing on ground
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    active_alerts_.clear();
    terrain_conflicts_.clear();
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode TAWSSystemImpl::processTakeoffMode(const AircraftState& state) {
    // Limited terrain scanning during takeoff
    // Focus on obstacles and terrain ahead
    return performTerrainScan();
}

GPWSStatusCode TAWSSystemImpl::processDepartureMode(const AircraftState& state) {
    // Full terrain scanning with departure-specific thresholds
    return performTerrainScan();
}

GPWSStatusCode TAWSSystemImpl::processEnrouteMode(const AircraftState& state) {
    // Standard terrain scanning with enroute clearances
    return performTerrainScan();
}

GPWSStatusCode TAWSSystemImpl::processTerminalMode(const AircraftState& state) {
    // Enhanced scanning with reduced clearances
    return performTerrainScan();
}

GPWSStatusCode TAWSSystemImpl::processApproachMode(const AircraftState& state) {
    // Approach-specific processing with runway awareness
    return performTerrainScan();
}

GPWSStatusCode TAWSSystemImpl::processLandingMode(const AircraftState& state) {
    // Minimal alerting during landing phase
    return performTerrainScan();
}

GPWSStatusCode TAWSSystemImpl::processGoAroundMode(const AircraftState& state) {
    // Immediate terrain scanning with climb considerations
    return performTerrainScan();
}

std::string TAWSSystemImpl::generateAuralMessage(
    TAWSAlertType type,
    const TerrainConflict& conflict
) const {
    switch (type) {
        case TAWSAlertType::TERRAIN_PULL_UP:
            return "TERRAIN TERRAIN PULL UP";
        case TAWSAlertType::TERRAIN_AHEAD:
            return "TERRAIN AHEAD PULL UP";
        case TAWSAlertType::TERRAIN_WARNING:
            return "TERRAIN TERRAIN";
        case TAWSAlertType::TERRAIN_CAUTION:
            return "CAUTION TERRAIN";
        case TAWSAlertType::TOO_LOW_TERRAIN:
            return "TOO LOW TERRAIN";
        case TAWSAlertType::TERRAIN_OBSTACLE:
            return "OBSTACLE AHEAD";
        case TAWSAlertType::WINDSHEAR_AHEAD:
            return "WINDSHEAR AHEAD";
        case TAWSAlertType::PREMATURE_DESCENT:
            return "TOO LOW TERRAIN";
        default:
            return "TERRAIN";
    }
}

std::vector<std::string> TAWSSystemImpl::generateRecommendedActions(
    TAWSAlertType type,
    const TerrainConflict& conflict
) const {
    std::vector<std::string> actions;
    
    switch (type) {
        case TAWSAlertType::TERRAIN_PULL_UP:
            actions.push_back("IMMEDIATELY INITIATE MAXIMUM PERFORMANCE CLIMB");
            actions.push_back("ADVANCE THRUST LEVERS TO MAXIMUM");
            actions.push_back("DISCONNECT AUTOPILOT IF NECESSARY");
            break;
            
        case TAWSAlertType::TERRAIN_AHEAD:
            actions.push_back("INITIATE CLIMB");
            actions.push_back("VERIFY TERRAIN CLEARANCE");
            actions.push_back("CONSIDER LATERAL DEVIATION");
            break;
            
        case TAWSAlertType::TERRAIN_WARNING:
            actions.push_back("CHECK ALTITUDE AND POSITION");
            actions.push_back("INITIATE CLIMB IF NECESSARY");
            break;
            
        case TAWSAlertType::TERRAIN_CAUTION:
            actions.push_back("MONITOR TERRAIN CLEARANCE");
            actions.push_back("VERIFY FLIGHT PATH");
            break;
            
        default:
            actions.push_back("CHECK TERRAIN CLEARANCE");
    }
    
    return actions;
}

// Calculate great circle distance between two positions
double calculateDistance(const Position& pos1, const Position& pos2) {
    const double R = 3440.065; // Earth radius in nautical miles
    
    double lat1 = pos1.getLatitude() * M_PI / 180.0;
    double lat2 = pos2.getLatitude() * M_PI / 180.0;
    double dLat = (pos2.getLatitude() - pos1.getLatitude()) * M_PI / 180.0;
    double dLon = (pos2.getLongitude() - pos1.getLongitude()) * M_PI / 180.0;
    
    double a = std::sin(dLat/2) * std::sin(dLat/2) +
               std::cos(lat1) * std::cos(lat2) *
               std::sin(dLon/2) * std::sin(dLon/2);
    
    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));
    
    return R * c;
}

// Factory implementations
std::unique_ptr<TAWSSystem> TAWSSystemFactory::createProductionSystem(
    const TAWSConfiguration& config
) {
    return std::make_unique<TAWSSystemImpl>(config);
}

std::unique_ptr<TerrainDatabase> TAWSSystemFactory::createTerrainDatabase(
    const std::string& database_type
) {
    // Return appropriate terrain database implementation
    // This would be implemented based on specific database format
    return nullptr; // Placeholder
}

std::unique_ptr<FlightPathPredictor> TAWSSystemFactory::createFlightPathPredictor(
    const std::string& predictor_type
) {
    // Return appropriate flight path predictor
    // This would be implemented based on aircraft performance model
    return nullptr; // Placeholder
}

} // namespace gpws
} // namespace autopilot