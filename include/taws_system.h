/*
 * Terrain Awareness and Warning System (TAWS) Production Implementation
 * 
 * DO-178C DAL A compliant implementation of TAWS functionality providing
 * predictive terrain awareness, collision avoidance, and enhanced ground
 * proximity warning capabilities.
 * 
 * @file taws_system.h
 * @date 2025-08-30
 * @version 2.0
 */

#pragma once

#include <memory>
#include <vector>
#include <map>
#include <mutex>
#include <thread>
#include <atomic>
#include <chrono>
#include <queue>
#include <optional>

#include "taws_integration.h"
#include "navigation_database.h"
#include "certification.h"
#include "sensor_interface.h"

namespace autopilot {
namespace gpws {

using ap::StatusCode;
using ap::certification::CertificationManager;
using ap::NavigationDatabaseManager;

struct CertificationEvent {
    std::string event_type;
    std::string description;
    std::chrono::steady_clock::time_point timestamp;
};

struct CertificationStatus {
    bool certified = false;
    std::string certification_level;
    std::chrono::steady_clock::time_point last_verification;
};

struct AircraftPerformanceData {
    double max_climb_rate_fpm = 3000.0;
    double max_descent_rate_fpm = 3000.0;
    double max_bank_angle_deg = 30.0;
};

struct WindData {
    double wind_speed_kts = 0.0;
    double wind_direction_deg = 0.0;
};

class TerrainDatabase;
class FlightPathPredictor;

/**
 * @brief TAWS operating modes
 */
enum class TAWSMode : uint8_t {
    STANDBY = 0,
    GROUND = 1,
    TAKEOFF = 2,
    DEPARTURE = 3,
    ENROUTE = 4,
    TERMINAL = 5,
    APPROACH = 6,
    LANDING = 7,
    GO_AROUND = 8
};

/**
 * @brief Terrain threat level classification
 */
enum class TerrainThreatLevel : uint8_t {
    NONE = 0,
    LOW = 1,
    MEDIUM = 2,
    HIGH = 3,
    CRITICAL = 4
};

/**
 * @brief TAWS configuration parameters
 */
struct TAWSConfiguration {
    // Alert thresholds
    std::chrono::seconds terrain_ahead_lookahead{60};
    std::chrono::seconds terrain_warning_threshold{30};
    std::chrono::seconds terrain_caution_threshold{60};
    
    // Terrain clearance margins
    Feet terminal_area_clearance{500};
    Feet enroute_clearance{1000};
    Feet approach_clearance{300};
    
    // Performance limits
    std::chrono::milliseconds max_processing_time{50};
    std::chrono::milliseconds update_rate{100};
    
    // Alert inhibit altitudes
    Feet alert_inhibit_altitude{500};
    Feet takeoff_inhibit_altitude{50};
    
    // Terrain database parameters
    NauticalMiles terrain_scan_range{25};
    NauticalMiles obstacle_scan_range{15};
    Degrees scan_azimuth_range{90};
    
    // Flight path prediction
    std::chrono::seconds prediction_horizon{120};
    size_t prediction_points{20};
    
    // DO-178C DAL A requirements
    bool enable_redundancy_checking{true};
    bool enable_cross_channel_validation{true};
    std::chrono::milliseconds watchdog_timeout{200};
};

/**
 * @brief Terrain conflict data
 */
struct TerrainConflict {
    Position conflict_position;
    Feet terrain_elevation;
    Feet predicted_altitude;
    Feet clearance_deficit;
    std::chrono::seconds time_to_conflict;
    TerrainThreatLevel threat_level;
    TAWSAlertType recommended_alert;
    std::vector<Position> escape_vectors;
    
    TerrainConflict() : terrain_elevation(0), predicted_altitude(0),
                       clearance_deficit(0), time_to_conflict(0),
                       threat_level(TerrainThreatLevel::NONE),
                       recommended_alert(TAWSAlertType::TERRAIN_CAUTION) {}
};

/**
 * @brief Flight path segment for prediction
 */
struct FlightPathSegment {
    Position start_position;
    Position end_position;
    Feet start_altitude;
    Feet end_altitude;
    std::chrono::milliseconds start_time;
    std::chrono::milliseconds end_time;
    Knots groundspeed;
    Degrees track;
    FeetPerMinute vertical_rate;
};

/**
 * @brief TAWS performance monitoring data
 */
struct TAWSPerformanceData {
    std::chrono::microseconds last_update_duration;
    std::chrono::microseconds max_update_duration;
    std::chrono::microseconds avg_update_duration;
    uint64_t terrain_queries_performed;
    uint64_t alerts_generated;
    uint64_t false_alerts_suppressed;
    double terrain_database_coverage;
    std::chrono::steady_clock::time_point last_health_check;
};

/**
 * @brief Production TAWS System Implementation
 * 
 * Provides DO-178C DAL A compliant terrain awareness and warning
 * functionality with predictive collision avoidance.
 */
class TAWSSystemImpl : public TAWSSystem {
public:
    explicit TAWSSystemImpl(const TAWSConfiguration& config = TAWSConfiguration());
    virtual ~TAWSSystemImpl();
    
    // TAWSSystem interface implementation
    GPWSStatusCode initialize(
        std::shared_ptr<NavigationDatabaseManager> nav_database,
        std::shared_ptr<GPWSSystem> gpws_system
    ) override;
    
    GPWSStatusCode update(const AircraftState& state) override;
    
    GPWSStatusCode getActiveAlerts(std::vector<TAWSAlert>& alerts) const override;
    
    GPWSStatusCode setEnabled(bool enabled) override;
    
    bool isOperational() const override;
    
    bool hasTerrainCoverage(
        const Position& position,
        NauticalMiles coverage_radius
    ) const override;
    
    GPWSStatusCode getTerrainProfile(
        const Position& current_position,
        Degrees track_angle,
        NauticalMiles distance_ahead,
        std::vector<TAWSTerrainEntry>& terrain_profile
    ) const override;
    
    Feet calculateMinimumSafeAltitude(
        const Position& position,
        NauticalMiles radius
    ) const override;
    
    GPWSStatusCode runBuiltInTests() override;
    
    std::string getPerformanceMetrics() const override;
    
    // Extended functionality
    GPWSStatusCode setOperatingMode(TAWSMode mode);
    TAWSMode getOperatingMode() const;
    
    GPWSStatusCode updateConfiguration(const TAWSConfiguration& config);
    TAWSConfiguration getConfiguration() const;
    
    GPWSStatusCode getTerrainConflicts(std::vector<TerrainConflict>& conflicts) const;
    
    GPWSStatusCode getPredictedFlightPath(std::vector<FlightPathSegment>& path) const;
    
    // Certification support
    StatusCode logCertificationEvent(const CertificationEvent& event);
    StatusCode getCertificationStatus(CertificationStatus& status) const;
    
private:
    // Configuration
    TAWSConfiguration config_;
    mutable std::mutex config_mutex_;
    
    // System state
    std::atomic<bool> initialized_{false};
    std::atomic<bool> enabled_{false};
    std::atomic<TAWSMode> operating_mode_{TAWSMode::STANDBY};
    
    // Core components
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::shared_ptr<GPWSSystem> gpws_system_;
    
    // Current state
    AircraftState current_state_;
    mutable std::mutex state_mutex_;
    
    // Active alerts and conflicts
    std::vector<TAWSAlert> active_alerts_;
    std::vector<TerrainConflict> terrain_conflicts_;
    mutable std::mutex alerts_mutex_;
    
    // Predicted flight path
    std::vector<FlightPathSegment> predicted_path_;
    mutable std::mutex path_mutex_;
    
    // Performance monitoring
    TAWSPerformanceData performance_data_;
    mutable std::mutex performance_mutex_;
    
    // Processing thread
    std::unique_ptr<std::thread> processing_thread_;
    std::atomic<bool> processing_active_{false};
    std::condition_variable processing_cv_;
    
    // Internal methods
    void processingThreadMain();
    
    GPWSStatusCode performTerrainScan();
    
    GPWSStatusCode analyzeTerrain(
        const std::vector<TAWSTerrainEntry>& terrain_data,
        const std::vector<FlightPathSegment>& flight_path
    );
    
    TerrainThreatLevel assessThreatLevel(
        const TerrainConflict& conflict,
        const AircraftState& state
    ) const;
    
    TAWSAlert generateAlert(
        const TerrainConflict& conflict,
        const AircraftState& state
    ) const;
    
    bool shouldInhibitAlert(
        const TAWSAlert& alert,
        const AircraftState& state
    ) const;
    
    std::vector<Position> calculateEscapeVectors(
        const Position& conflict_position,
        const AircraftState& state
    ) const;
    
    void updatePerformanceMetrics(
        const std::chrono::microseconds& update_duration
    );
    
    // Redundancy and validation
    bool validateTerrainData(const std::vector<TAWSTerrainEntry>& terrain_data) const;
    bool crossCheckWithGPWS(const std::vector<TAWSAlert>& taws_alerts) const;
    
    // Mode-specific processing
    GPWSStatusCode processGroundMode(const AircraftState& state);
    GPWSStatusCode processTakeoffMode(const AircraftState& state);
    GPWSStatusCode processDepartureMode(const AircraftState& state);
    GPWSStatusCode processEnrouteMode(const AircraftState& state);
    GPWSStatusCode processTerminalMode(const AircraftState& state);
    GPWSStatusCode processApproachMode(const AircraftState& state);
    GPWSStatusCode processLandingMode(const AircraftState& state);
    GPWSStatusCode processGoAroundMode(const AircraftState& state);
    
    // Alert generation helpers
    std::string generateAuralMessage(TAWSAlertType type, const TerrainConflict& conflict) const;
    std::vector<std::string> generateRecommendedActions(
        TAWSAlertType type,
        const TerrainConflict& conflict
    ) const;
};

/**
 * @brief TAWS Terrain Database Interface
 * 
 * High-performance terrain database with DO-178C DAL A compliance
 * for terrain elevation queries and obstacle data.
 */
class TerrainDatabase {
public:
    virtual ~TerrainDatabase() = default;
    
    virtual StatusCode initialize(const std::string& database_path) = 0;
    
    virtual StatusCode queryTerrain(
        const Position& center,
        NauticalMiles radius,
        std::vector<TAWSTerrainEntry>& terrain_entries
    ) const = 0;
    
    virtual StatusCode queryObstacles(
        const Position& center,
        NauticalMiles radius,
        std::vector<TAWSTerrainEntry>& obstacle_entries
    ) const = 0;
    
    virtual StatusCode getElevationProfile(
        const Position& start,
        const Position& end,
        size_t num_points,
        std::vector<Feet>& elevations
    ) const = 0;
    
    virtual bool isDatabaseCurrent() const = 0;
    virtual std::chrono::system_clock::time_point getDatabaseDate() const = 0;
    virtual double getCoveragePercentage(const Position& center, NauticalMiles radius) const = 0;
};

/**
 * @brief Flight Path Predictor
 * 
 * Predicts future aircraft position based on current state and
 * performance characteristics.
 */
class FlightPathPredictor {
public:
    virtual ~FlightPathPredictor() = default;
    
    virtual StatusCode predictPath(
        const AircraftState& current_state,
        const std::chrono::seconds& prediction_horizon,
        std::vector<FlightPathSegment>& predicted_path
    ) = 0;
    
    virtual StatusCode setAircraftPerformance(
        const AircraftPerformanceData& performance_data
    ) = 0;
    
    virtual StatusCode setWindData(
        const WindData& wind_data
    ) = 0;
};

/**
 * @brief TAWS Factory with certification support
 */
class TAWSSystemFactory {
public:
    static std::unique_ptr<TAWSSystem> createProductionSystem(
        const TAWSConfiguration& config = TAWSConfiguration()
    );
    
    static std::unique_ptr<TerrainDatabase> createTerrainDatabase(
        const std::string& database_type
    );
    
    static std::unique_ptr<FlightPathPredictor> createFlightPathPredictor(
        const std::string& predictor_type
    );
};

} // namespace gpws
} // namespace autopilot