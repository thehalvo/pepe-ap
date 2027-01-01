#ifndef NAVIGATION_DISPLAY_H
#define NAVIGATION_DISPLAY_H

#include "ap_types.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include "tcas_interface.h"
#include "weather_radar_interface.h"
#include <cstdint>
#include <string>
#include <vector>
#include <memory>
#include <map>
#include <atomic>
#include <mutex>

namespace ap {
class AutopilotFlightDirector;
struct AutopilotState;
}

namespace pilot_interfaces {

using ap::FMSInterface;
using ap::AutopilotMode;
using ap::NavigationDatabaseManager;
using ap::TCASInterface;
using ap::TrafficAdvisoryType;
using ap::WeatherHazardSeverity;
using ap::WeatherRadarInterface;

enum class NDMode {
    MAP,        // Moving map mode
    PLAN,       // Flight plan mode
    NAV,        // Navigation mode
    VOR,        // VOR rose mode
    APP         // Approach mode
};

enum class NDRange {
    NM_5,       // 5 nautical miles
    NM_10,      // 10 nautical miles
    NM_20,      // 20 nautical miles
    NM_40,      // 40 nautical miles
    NM_80,      // 80 nautical miles
    NM_160,     // 160 nautical miles
    NM_320,     // 320 nautical miles
    NM_640      // 640 nautical miles
};

enum class NDSymbology {
    // Navigation elements
    AIRCRAFT_SYMBOL,
    HEADING_LINE,
    TRACK_LINE,
    RANGE_RINGS,
    COMPASS_ROSE,
    
    // Flight plan elements
    ACTIVE_ROUTE,
    MODIFIED_ROUTE,
    WAYPOINTS,
    WAYPOINT_LABELS,
    DISTANCE_LABELS,
    ETA_LABELS,
    
    // Navigation aids
    AIRPORTS,
    VORS,
    NDBS,
    INTERSECTIONS,
    AIRWAYS,
    
    // Traffic
    TCAS_TRAFFIC,
    TCAS_RA_ZONES,
    
    // Weather
    WEATHER_RADAR,
    WIND_VECTORS,
    
    // Terrain
    TERRAIN_DISPLAY,
    TERRAIN_WARNING,
    
    // Reference data
    FIR_BOUNDARIES,
    RESTRICTED_AREAS,
    
    // Status information
    GROUNDSPEED,
    TRUE_AIRSPEED,
    WIND_DATA,
    POSITION_DATA
};

struct NDConfiguration {
    NDMode mode{NDMode::MAP};
    NDRange range{NDRange::NM_40};
    
    // Display options
    bool show_weather{true};
    bool show_terrain{true};
    bool show_traffic{true};
    bool show_waypoint_labels{true};
    bool show_navigation_aids{true};
    bool show_airways{false};
    bool show_fir_boundaries{false};
    
    // Orientation
    bool track_up{false};  // false = heading up
    bool centered_mode{true};  // false = off-center
    
    // Weather radar settings
    uint8_t weather_gain{50};  // 0-100
    bool weather_test{false};
    
    // Update rates (Hz)
    uint8_t map_update_rate{4};
    uint8_t traffic_update_rate{1};
    uint8_t weather_update_rate{2};
};

struct Waypoint {
    std::string identifier;
    double latitude;
    double longitude;
    float altitude;  // feet
    std::string type;  // AIRPORT, VOR, NDB, INT, etc.
    float distance_nm;  // from current position
    float bearing_deg;  // from current position
    float eta_minutes;  // estimated time to waypoint
};

struct TrafficTarget {
    std::string id;
    double latitude;
    double longitude;
    float altitude;  // feet
    float relative_altitude;  // feet relative to own aircraft
    float ground_speed;  // knots
    float track;  // degrees
    float bearing;  // degrees from own aircraft
    float range;  // nautical miles
    TrafficAdvisoryType alert_level;
    bool is_proximate;
    bool is_threat;
};

struct WeatherCell {
    double latitude;
    double longitude;
    float intensity;  // 0.0-1.0
    float top_altitude;  // feet
    WeatherHazardSeverity level;
};

struct NDDisplayData {
    // Aircraft position and orientation
    struct {
        double latitude;
        double longitude;
        float altitude;
        float heading;
        float track;
        float ground_speed;
        float true_airspeed;
    } aircraft;
    
    // Wind data
    struct {
        float direction;  // degrees
        float speed;  // knots
        bool valid;
    } wind;
    
    // Active flight plan
    struct {
        std::vector<Waypoint> waypoints;
        uint32_t active_waypoint_index;
        float cross_track_error;  // nautical miles
        float track_angle_error;  // degrees
        bool valid;
    } flight_plan;
    
    // Modified/temporary flight plan
    struct {
        std::vector<Waypoint> waypoints;
        bool active;
    } modified_plan;
    
    // Traffic information
    std::vector<TrafficTarget> traffic_targets;
    
    // Weather radar data
    std::vector<WeatherCell> weather_cells;
    
    // Navigation aids in range
    std::vector<Waypoint> navigation_aids;
    
    // Terrain data (simplified for display)
    struct {
        bool terrain_warning;
        bool terrain_caution;
        float highest_terrain;  // feet within display range
    } terrain;

    struct {
        bool autopilot_engaged;
        bool flight_director_on;
        AutopilotMode lateral_mode;
        AutopilotMode vertical_mode;
        AutopilotMode armed_lateral_mode;
        AutopilotMode armed_vertical_mode;
        bool mode_status_valid{true};
        ap::TimePoint mode_status_timestamp{};
    } autopilot;
    
    // Display metrics
    struct {
        float pixels_per_nm;  // scale factor
        float center_x;  // display center
        float center_y;
        float rotation_angle;  // for track-up mode
    } display;
    
    // System status
    struct {
        bool fms_valid;
        bool tcas_valid;
        bool weather_valid;
        bool terrain_valid;
        uint32_t timestamp_ms;
    } status;
};

class NavigationDisplay {
public:
    NavigationDisplay();
    ~NavigationDisplay() = default;
    
    // Initialize with system references
    void initialize(FMSInterface* fms,
                   NavigationDatabaseManager* nav_db,
                   TCASInterface* tcas,
                   WeatherRadarInterface* weather_radar,
                   ap::AutopilotFlightDirector* afd = nullptr);

    void setAutopilotFlightDirector(ap::AutopilotFlightDirector* afd);
    
    // Configuration
    void setConfiguration(const NDConfiguration& config);
    const NDConfiguration& getConfiguration() const { return config_; }
    
    // Mode and range control
    void setMode(NDMode mode);
    void setRange(NDRange range);
    void cycleRange(bool increase);
    
    // Display options
    void setSymbolVisible(NDSymbology symbol, bool visible);
    bool isSymbolVisible(NDSymbology symbol) const;
    
    // Update display data
    void update(double dt);
    void update(double dt, const ap::AutopilotState& cockpit_state);
    
    // Get current display data
    const NDDisplayData& getDisplayData() const { return display_data_; }

    std::vector<std::string> getActiveModeAnnunciations() const;
    std::vector<std::string> getArmedModeAnnunciations() const;
    
    // Coordinate transformations
    void latLonToDisplay(double lat, double lon, float& x, float& y) const;
    void displayToLatLon(float x, float y, double& lat, double& lon) const;
    
    // Flight plan modification
    void startFlightPlanModification();
    void addModifiedWaypoint(const Waypoint& waypoint);
    void removeModifiedWaypoint(size_t index);
    void acceptModifiedPlan();
    void cancelModifiedPlan();
    
    // Display brightness
    void setBrightness(uint8_t brightness);
    uint8_t getBrightness() const { return brightness_; }
    
    // Test patterns
    void activateTestPattern(bool active);
    bool isTestPatternActive() const { return test_pattern_active_; }
    
    // DO-178C compliance
    bool isDataValid() const;
    uint32_t getDataAge() const;
    bool isUpdateRateCompliant() const;
    
    // Range conversions
    static float getRangeInNM(NDRange range);
    static std::string getRangeString(NDRange range);
    
private:
    // System references
    FMSInterface* fms_{nullptr};
    NavigationDatabaseManager* nav_db_{nullptr};
    TCASInterface* tcas_{nullptr};
    WeatherRadarInterface* weather_radar_{nullptr};
    ap::AutopilotFlightDirector* afd_{nullptr};
    
    // Configuration
    NDConfiguration config_;
    
    // Display data
    NDDisplayData display_data_;
    mutable std::mutex data_mutex_;
    
    // Symbol visibility
    std::map<NDSymbology, bool> symbol_visibility_;
    
    // Display settings
    std::atomic<uint8_t> brightness_{100};
    std::atomic<bool> test_pattern_active_{false};
    
    // Update timing
    uint32_t last_map_update_ms_{0};
    uint32_t last_traffic_update_ms_{0};
    uint32_t last_weather_update_ms_{0};
    
    // Update rate monitoring
    struct UpdateRateMonitor {
        uint32_t update_count{0};
        uint32_t window_start_ms{0};
        float current_rate_hz{0.0f};
        static constexpr uint32_t WINDOW_SIZE_MS = 1000;
    };
    UpdateRateMonitor map_rate_monitor_;
    UpdateRateMonitor traffic_rate_monitor_;
    UpdateRateMonitor weather_rate_monitor_;
    
    // Internal update methods
    void updateWithCockpitState(double dt, const ap::AutopilotState* cockpit_state);
    void updateMapData();
    void updateTrafficData();
    void updateWeatherData();
    void updateFlightPlanData();
    void updateNavigationAids();
    void updateTerrainData();
    void updateDisplayMetrics();
    void updateAutopilotData(const ap::AutopilotState* cockpit_state);
    
    // Data processing
    void processWaypoints(std::vector<Waypoint>& waypoints);
    void filterNavigationAids();
    void calculateRelativePositions();
    std::string formatMode(AutopilotMode mode) const;
    
    // Coordinate calculations
    float calculateBearing(double lat1, double lon1, double lat2, double lon2) const;
    float calculateDistance(double lat1, double lon1, double lat2, double lon2) const;
    void rotatePoint(float& x, float& y, float angle) const;
    
    // Utility functions
    uint32_t getCurrentTimeMs() const;
    void updateRateMonitor(UpdateRateMonitor& monitor);
    bool shouldUpdate(uint32_t& last_update_ms, uint8_t target_rate_hz);
    
    // Constants
    static constexpr float EARTH_RADIUS_NM = 3440.065f;  // nautical miles
    static constexpr uint32_t MAX_DATA_AGE_MS = 1000;
    static constexpr uint32_t MAX_TRAFFIC_TARGETS = 30;
    static constexpr uint32_t MAX_WAYPOINTS_DISPLAYED = 50;
    static constexpr uint32_t MAX_WEATHER_CELLS = 100;
};

} // namespace pilot_interfaces

#endif // NAVIGATION_DISPLAY_H
