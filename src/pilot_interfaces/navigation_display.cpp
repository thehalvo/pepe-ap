#include "navigation_display.h"
#include "autopilot_flight_director.h"
#include <chrono>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iostream>

namespace pilot_interfaces {

namespace {

Waypoint toDisplayWaypoint(const ap::Waypoint& source) {
    Waypoint waypoint{};
    waypoint.identifier = source.identifier;
    waypoint.latitude = source.position.latitude_degrees;
    waypoint.longitude = source.position.longitude_degrees;
    waypoint.altitude = static_cast<float>(source.position.altitude_msl);
    waypoint.type = std::to_string(static_cast<int>(source.type));
    waypoint.distance_nm = static_cast<float>(source.distance_nm);
    return waypoint;
}

ap::Waypoint toFMSWaypoint(const Waypoint& source) {
    ap::Waypoint waypoint{};
    waypoint.identifier = source.identifier;
    waypoint.position = ap::Position(source.latitude, source.longitude, source.altitude);
    waypoint.type = ap::WaypointType::USER_DEFINED;
    waypoint.leg_type = ap::LegType::DIRECT_TO_FIX;
    waypoint.distance_nm = source.distance_nm;
    return waypoint;
}

void projectRelativePosition(double latitude, double longitude, double range_nm,
                             double bearing_deg, double& projected_latitude,
                             double& projected_longitude) {
    const double bearing_rad = bearing_deg * M_PI / 180.0;
    projected_latitude = latitude + range_nm * std::cos(bearing_rad) / 60.0;
    const double longitude_scale = std::max(0.01, std::cos(latitude * M_PI / 180.0));
    projected_longitude = longitude + range_nm * std::sin(bearing_rad) /
                                      (60.0 * longitude_scale);
}

} // namespace

NavigationDisplay::NavigationDisplay() {
    // Initialize symbol visibility defaults
    symbol_visibility_[NDSymbology::AIRCRAFT_SYMBOL] = true;
    symbol_visibility_[NDSymbology::HEADING_LINE] = true;
    symbol_visibility_[NDSymbology::TRACK_LINE] = true;
    symbol_visibility_[NDSymbology::RANGE_RINGS] = true;
    symbol_visibility_[NDSymbology::COMPASS_ROSE] = true;
    symbol_visibility_[NDSymbology::ACTIVE_ROUTE] = true;
    symbol_visibility_[NDSymbology::MODIFIED_ROUTE] = true;
    symbol_visibility_[NDSymbology::WAYPOINTS] = true;
    symbol_visibility_[NDSymbology::WAYPOINT_LABELS] = true;
    symbol_visibility_[NDSymbology::DISTANCE_LABELS] = true;
    symbol_visibility_[NDSymbology::ETA_LABELS] = false;
    symbol_visibility_[NDSymbology::AIRPORTS] = true;
    symbol_visibility_[NDSymbology::VORS] = true;
    symbol_visibility_[NDSymbology::NDBS] = false;
    symbol_visibility_[NDSymbology::INTERSECTIONS] = false;
    symbol_visibility_[NDSymbology::AIRWAYS] = false;
    symbol_visibility_[NDSymbology::TCAS_TRAFFIC] = true;
    symbol_visibility_[NDSymbology::TCAS_RA_ZONES] = true;
    symbol_visibility_[NDSymbology::WEATHER_RADAR] = true;
    symbol_visibility_[NDSymbology::WIND_VECTORS] = true;
    symbol_visibility_[NDSymbology::TERRAIN_DISPLAY] = true;
    symbol_visibility_[NDSymbology::TERRAIN_WARNING] = true;
    symbol_visibility_[NDSymbology::FIR_BOUNDARIES] = false;
    symbol_visibility_[NDSymbology::RESTRICTED_AREAS] = true;
    symbol_visibility_[NDSymbology::GROUNDSPEED] = true;
    symbol_visibility_[NDSymbology::TRUE_AIRSPEED] = true;
    symbol_visibility_[NDSymbology::WIND_DATA] = true;
    symbol_visibility_[NDSymbology::POSITION_DATA] = true;
    
    // Clear display data
    display_data_ = {};
}

void NavigationDisplay::initialize(FMSInterface* fms,
                                 NavigationDatabaseManager* nav_db,
                                 TCASInterface* tcas,
                                 WeatherRadarInterface* weather_radar,
                                 ap::AutopilotFlightDirector* afd) {
    fms_ = fms;
    nav_db_ = nav_db;
    tcas_ = tcas;
    weather_radar_ = weather_radar;
    afd_ = afd;
}

void NavigationDisplay::setAutopilotFlightDirector(
    ap::AutopilotFlightDirector* afd) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    afd_ = afd;
}

void NavigationDisplay::setConfiguration(const NDConfiguration& config) {
    config_ = config;
    updateDisplayMetrics();
}

void NavigationDisplay::setMode(NDMode mode) {
    config_.mode = mode;
    updateDisplayMetrics();
}

void NavigationDisplay::setRange(NDRange range) {
    config_.range = range;
    updateDisplayMetrics();
}

void NavigationDisplay::cycleRange(bool increase) {
    int current = static_cast<int>(config_.range);
    if (increase) {
        if (current < static_cast<int>(NDRange::NM_640)) {
            config_.range = static_cast<NDRange>(current + 1);
        }
    } else {
        if (current > static_cast<int>(NDRange::NM_5)) {
            config_.range = static_cast<NDRange>(current - 1);
        }
    }
    updateDisplayMetrics();
}

void NavigationDisplay::setSymbolVisible(NDSymbology symbol, bool visible) {
    symbol_visibility_[symbol] = visible;
}

bool NavigationDisplay::isSymbolVisible(NDSymbology symbol) const {
    auto it = symbol_visibility_.find(symbol);
    return it != symbol_visibility_.end() ? it->second : false;
}

void NavigationDisplay::update(double dt) {
    ap::AutopilotState cockpit_state;
    const ap::AutopilotState* cockpit_state_ptr = nullptr;
    if (afd_) {
        cockpit_state = afd_->getCockpitState();
        cockpit_state_ptr = &cockpit_state;
    }
    updateWithCockpitState(dt, cockpit_state_ptr);
}

void NavigationDisplay::update(
    double dt, const ap::AutopilotState& cockpit_state) {
    updateWithCockpitState(dt, &cockpit_state);
}

void NavigationDisplay::updateWithCockpitState(
    double dt, const ap::AutopilotState* cockpit_state) {
    (void)dt;
    if (test_pattern_active_) {
        return; // Don't update data during test pattern
    }
    
    // Update different data groups at their specified rates
    if (shouldUpdate(last_map_update_ms_, config_.map_update_rate)) {
        updateMapData();
        updateRateMonitor(map_rate_monitor_);
    }
    
    if (shouldUpdate(last_traffic_update_ms_, config_.traffic_update_rate)) {
        updateTrafficData();
        updateRateMonitor(traffic_rate_monitor_);
    }
    
    if (shouldUpdate(last_weather_update_ms_, config_.weather_update_rate)) {
        updateWeatherData();
        updateRateMonitor(weather_rate_monitor_);
    }

    updateAutopilotData(cockpit_state);
    
    // Update timestamp
    display_data_.status.timestamp_ms = getCurrentTimeMs();
}

std::vector<std::string> NavigationDisplay::getActiveModeAnnunciations() const {
    std::vector<std::string> annunciations;

    if (display_data_.autopilot.autopilot_engaged) {
        annunciations.push_back("AP");
    }

    if (display_data_.autopilot.flight_director_on) {
        annunciations.push_back("FD");
    }

    const std::string lateral = formatMode(display_data_.autopilot.lateral_mode);
    if (!lateral.empty()) {
        annunciations.push_back(lateral);
    }

    const std::string vertical = formatMode(display_data_.autopilot.vertical_mode);
    if (!vertical.empty()) {
        annunciations.push_back(vertical);
    }

    return annunciations;
}

std::vector<std::string> NavigationDisplay::getArmedModeAnnunciations() const {
    std::vector<std::string> annunciations;

    const std::string lateral = formatMode(display_data_.autopilot.armed_lateral_mode);
    if (!lateral.empty()) {
        annunciations.push_back(lateral + " ARM");
    }

    const std::string vertical = formatMode(display_data_.autopilot.armed_vertical_mode);
    if (!vertical.empty()) {
        annunciations.push_back(vertical + " ARM");
    }

    return annunciations;
}

void NavigationDisplay::latLonToDisplay(double lat, double lon, float& x, float& y) const {
    // Calculate relative position from aircraft
    float distance = calculateDistance(display_data_.aircraft.latitude,
                                     display_data_.aircraft.longitude,
                                     lat, lon);
    float bearing = calculateBearing(display_data_.aircraft.latitude,
                                   display_data_.aircraft.longitude,
                                   lat, lon);
    
    // Convert to display coordinates
    float relative_bearing = bearing - display_data_.aircraft.heading;
    if (config_.track_up) {
        relative_bearing = bearing - display_data_.aircraft.track;
    }
    
    // Convert polar to cartesian
    float display_distance = distance * display_data_.display.pixels_per_nm;
    x = display_data_.display.center_x + 
        display_distance * std::sin(relative_bearing * M_PI / 180.0f);
    y = display_data_.display.center_y - 
        display_distance * std::cos(relative_bearing * M_PI / 180.0f);
    
    // Apply rotation for track-up mode
    if (config_.track_up) {
        float temp_x = x - display_data_.display.center_x;
        float temp_y = y - display_data_.display.center_y;
        rotatePoint(temp_x, temp_y, display_data_.display.rotation_angle);
        x = temp_x + display_data_.display.center_x;
        y = temp_y + display_data_.display.center_y;
    }
}

void NavigationDisplay::displayToLatLon(float x, float y, double& lat, double& lon) const {
    // Reverse the display transformation
    float dx = x - display_data_.display.center_x;
    float dy = display_data_.display.center_y - y;
    
    // Apply inverse rotation for track-up mode
    if (config_.track_up) {
        rotatePoint(dx, dy, -display_data_.display.rotation_angle);
    }
    
    // Convert to polar coordinates
    float display_distance = std::sqrt(dx * dx + dy * dy);
    float distance_nm = display_distance / display_data_.display.pixels_per_nm;
    float relative_bearing = std::atan2(dx, dy) * 180.0f / M_PI;
    
    // Convert to absolute bearing
    float bearing = relative_bearing + display_data_.aircraft.heading;
    if (config_.track_up) {
        bearing = relative_bearing + display_data_.aircraft.track;
    }
    
    // Calculate lat/lon from distance and bearing
    const float lat1 = display_data_.aircraft.latitude * M_PI / 180.0f;
    const float lon1 = display_data_.aircraft.longitude * M_PI / 180.0f;
    const float bearing_rad = bearing * M_PI / 180.0f;
    const float d_rad = distance_nm / EARTH_RADIUS_NM;
    
    lat = std::asin(std::sin(lat1) * std::cos(d_rad) +
                    std::cos(lat1) * std::sin(d_rad) * std::cos(bearing_rad));
    lon = lon1 + std::atan2(std::sin(bearing_rad) * std::sin(d_rad) * std::cos(lat1),
                           std::cos(d_rad) - std::sin(lat1) * std::sin(lat));
    
    lat = lat * 180.0f / M_PI;
    lon = lon * 180.0f / M_PI;
}

void NavigationDisplay::startFlightPlanModification() {
    display_data_.modified_plan.active = true;
    display_data_.modified_plan.waypoints = display_data_.flight_plan.waypoints;
}

void NavigationDisplay::addModifiedWaypoint(const Waypoint& waypoint) {
    if (display_data_.modified_plan.active) {
        display_data_.modified_plan.waypoints.push_back(waypoint);
        processWaypoints(display_data_.modified_plan.waypoints);
    }
}

void NavigationDisplay::removeModifiedWaypoint(size_t index) {
    if (display_data_.modified_plan.active && 
        index < display_data_.modified_plan.waypoints.size()) {
        display_data_.modified_plan.waypoints.erase(
            display_data_.modified_plan.waypoints.begin() + index);
        processWaypoints(display_data_.modified_plan.waypoints);
    }
}

void NavigationDisplay::acceptModifiedPlan() {
    if (display_data_.modified_plan.active && fms_) {
        ap::FlightPlan flight_plan = fms_->getActiveFlightPlan();
        flight_plan.waypoints.clear();
        for (const auto& waypoint : display_data_.modified_plan.waypoints) {
            flight_plan.waypoints.push_back(toFMSWaypoint(waypoint));
        }
        flight_plan.modification_time = std::chrono::steady_clock::now();
        fms_->loadFlightPlan(flight_plan);
        display_data_.modified_plan.active = false;
        display_data_.modified_plan.waypoints.clear();
    }
}

void NavigationDisplay::cancelModifiedPlan() {
    display_data_.modified_plan.active = false;
    display_data_.modified_plan.waypoints.clear();
}

void NavigationDisplay::setBrightness(uint8_t brightness) {
    brightness_ = std::min(brightness, uint8_t(100));
}

void NavigationDisplay::activateTestPattern(bool active) {
    test_pattern_active_ = active;
}

bool NavigationDisplay::isDataValid() const {
    return display_data_.status.fms_valid && 
           (getDataAge() < MAX_DATA_AGE_MS);
}

uint32_t NavigationDisplay::getDataAge() const {
    return getCurrentTimeMs() - display_data_.status.timestamp_ms;
}

bool NavigationDisplay::isUpdateRateCompliant() const {
    float map_tolerance = config_.map_update_rate * 0.9f;
    float traffic_tolerance = config_.traffic_update_rate * 0.9f;
    float weather_tolerance = config_.weather_update_rate * 0.9f;
    
    return map_rate_monitor_.current_rate_hz >= map_tolerance &&
           traffic_rate_monitor_.current_rate_hz >= traffic_tolerance &&
           weather_rate_monitor_.current_rate_hz >= weather_tolerance;
}

void NavigationDisplay::updateAutopilotData(
    const ap::AutopilotState* state) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!state || !state->mode_status_valid) {
        display_data_.autopilot = {};
        display_data_.autopilot.mode_status_valid = false;
        return;
    }

    display_data_.autopilot.mode_status_valid = true;
    display_data_.autopilot.mode_status_timestamp = state->mode_status_timestamp;
    display_data_.autopilot.autopilot_engaged = state->engaged;
    display_data_.autopilot.flight_director_on = state->flight_director_on;
    display_data_.autopilot.lateral_mode = state->lateral_mode;
    display_data_.autopilot.vertical_mode = state->vertical_mode;
    display_data_.autopilot.armed_lateral_mode = state->armed_lateral_mode;
    display_data_.autopilot.armed_vertical_mode = state->armed_vertical_mode;
}

std::string NavigationDisplay::formatMode(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD: return "ALT";
        case AutopilotMode::HEADING_HOLD: return "HDG";
        case AutopilotMode::APPROACH: return "APP";
        case AutopilotMode::GO_AROUND: return "GA";
        case AutopilotMode::CLIMB: return "CLB";
        case AutopilotMode::DESCENT: return "DES";
        case AutopilotMode::NAVIGATION: return "NAV";
        case AutopilotMode::VERTICAL_SPEED: return "VS";
        case AutopilotMode::FLIGHT_LEVEL_CHANGE: return "FLC";
        case AutopilotMode::VNAV: return "VNAV";
        case AutopilotMode::LNAV: return "LNAV";
        default: return "";
    }
}

float NavigationDisplay::getRangeInNM(NDRange range) {
    switch (range) {
        case NDRange::NM_5: return 5.0f;
        case NDRange::NM_10: return 10.0f;
        case NDRange::NM_20: return 20.0f;
        case NDRange::NM_40: return 40.0f;
        case NDRange::NM_80: return 80.0f;
        case NDRange::NM_160: return 160.0f;
        case NDRange::NM_320: return 320.0f;
        case NDRange::NM_640: return 640.0f;
        default: return 40.0f;
    }
}

std::string NavigationDisplay::getRangeString(NDRange range) {
    switch (range) {
        case NDRange::NM_5: return "5";
        case NDRange::NM_10: return "10";
        case NDRange::NM_20: return "20";
        case NDRange::NM_40: return "40";
        case NDRange::NM_80: return "80";
        case NDRange::NM_160: return "160";
        case NDRange::NM_320: return "320";
        case NDRange::NM_640: return "640";
        default: return "40";
    }
}

void NavigationDisplay::updateMapData() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (fms_) {
        const ap::FMSStatus status = fms_->getFMSStatus();
        display_data_.status.fms_valid = status.system_operational && status.position_valid;
    }
    
    updateFlightPlanData();
    updateNavigationAids();
    updateTerrainData();
    updateDisplayMetrics();
}

void NavigationDisplay::updateTrafficData() {
    if (!tcas_) {
        display_data_.status.tcas_valid = false;
        return;
    }
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Get TCAS targets
    std::vector<ap::TrafficTarget> tcas_targets = tcas_->getTrafficTargets();
    
    // Convert to display format
    display_data_.traffic_targets.clear();
    for (const auto& tcas_target : tcas_targets) {
        if (display_data_.traffic_targets.size() >= MAX_TRAFFIC_TARGETS) break;
        
        TrafficTarget target;
        target.id = std::to_string(tcas_target.transponder_code);
        target.relative_altitude = static_cast<float>(tcas_target.relative_altitude_ft);
        target.altitude = display_data_.aircraft.altitude + target.relative_altitude;
        target.ground_speed = static_cast<float>(tcas_target.closure_rate_kts);
        target.track = static_cast<float>(tcas_target.relative_bearing_deg);
        target.bearing = static_cast<float>(tcas_target.relative_bearing_deg);
        target.range = static_cast<float>(tcas_target.range_nm);
        target.alert_level = tcas_target.advisory_type;
        target.is_proximate = tcas_target.advisory_type != ap::TrafficAdvisoryType::NONE;
        target.is_threat = tcas_target.advisory_type == ap::TrafficAdvisoryType::RESOLUTION ||
                           tcas_target.advisory_type == ap::TrafficAdvisoryType::CORRECTIVE ||
                           tcas_target.advisory_type == ap::TrafficAdvisoryType::PREVENTIVE;
        projectRelativePosition(display_data_.aircraft.latitude,
                                display_data_.aircraft.longitude,
                                target.range, target.bearing,
                                target.latitude, target.longitude);
        
        // Only add targets within display range
        if (target.range <= getRangeInNM(config_.range)) {
            display_data_.traffic_targets.push_back(target);
        }
    }
    
    display_data_.status.tcas_valid = true;
}

void NavigationDisplay::updateWeatherData() {
    if (!weather_radar_ || !config_.show_weather) {
        if (!weather_radar_ && config_.show_weather) {
            std::cerr << "Navigation display weather interface is not connected" << std::endl;
        }
        display_data_.status.weather_valid = false;
        return;
    }
    
    display_data_.status.weather_valid = false;
}

void NavigationDisplay::updateFlightPlanData() {
    if (!fms_) {
        display_data_.status.fms_valid = false;
        return;
    }
    
    const ap::FlightPlan flight_plan = fms_->getActiveFlightPlan();
    display_data_.flight_plan.waypoints.clear();
    for (const auto& waypoint : flight_plan.waypoints) {
        display_data_.flight_plan.waypoints.push_back(toDisplayWaypoint(waypoint));
    }
    display_data_.flight_plan.active_waypoint_index = flight_plan.active_waypoint_index;
    display_data_.flight_plan.cross_track_error = fms_->getCrossTrackError();
    display_data_.flight_plan.track_angle_error = 0.0f;
    display_data_.flight_plan.valid = flight_plan.is_valid;
    
    // Process waypoints (calculate distances, bearings, ETAs)
    processWaypoints(display_data_.flight_plan.waypoints);
}

void NavigationDisplay::updateNavigationAids() {
    if (!nav_db_ || !config_.show_navigation_aids) {
        return;
    }
    
    display_data_.navigation_aids.clear();
    
    // Query navigation database for aids within range
    float range_nm = getRangeInNM(config_.range);
    
    // Get airports
    if (isSymbolVisible(NDSymbology::AIRPORTS)) {
        std::vector<ap::NavigationWaypoint> airports;
        nav_db_->findWaypoints(
            ap::Position(display_data_.aircraft.latitude,
                         display_data_.aircraft.longitude,
                         display_data_.aircraft.altitude),
            range_nm, ap::WaypointType::AIRPORT, airports);
        
        for (const auto& airport : airports) {
            Waypoint wpt;
            wpt.identifier = airport.identifier;
            wpt.latitude = airport.position.latitude_degrees;
            wpt.longitude = airport.position.longitude_degrees;
            wpt.altitude = static_cast<float>(airport.position.altitude_msl);
            wpt.type = "AIRPORT";
            display_data_.navigation_aids.push_back(wpt);
        }
    }
    
    // Get VORs
    if (isSymbolVisible(NDSymbology::VORS)) {
        std::vector<ap::NavigationWaypoint> vors;
        nav_db_->findWaypoints(
            ap::Position(display_data_.aircraft.latitude,
                         display_data_.aircraft.longitude,
                         display_data_.aircraft.altitude),
            range_nm, ap::WaypointType::VOR, vors);
        
        for (const auto& vor : vors) {
            Waypoint wpt;
            wpt.identifier = vor.identifier;
            wpt.latitude = vor.position.latitude_degrees;
            wpt.longitude = vor.position.longitude_degrees;
            wpt.altitude = 0;
            wpt.type = "VOR";
            display_data_.navigation_aids.push_back(wpt);
        }
    }
    
    // Calculate relative positions
    calculateRelativePositions();
}

void NavigationDisplay::updateTerrainData() {
    // Simplified terrain data update
    // In a real system, this would interface with a terrain database
    display_data_.terrain.terrain_warning = false;
    display_data_.terrain.terrain_caution = false;
    display_data_.terrain.highest_terrain = 0.0f;
    display_data_.status.terrain_valid = true;
}

void NavigationDisplay::updateDisplayMetrics() {
    // Calculate pixels per nautical mile based on display size and range
    float range_nm = getRangeInNM(config_.range);
    
    // Assuming a 1000x1000 pixel display area
    const float display_radius_pixels = 400.0f;
    display_data_.display.pixels_per_nm = display_radius_pixels / range_nm;
    
    // Set display center
    display_data_.display.center_x = 500.0f;
    display_data_.display.center_y = 500.0f;
    
    // Calculate rotation angle for track-up mode
    if (config_.track_up) {
        display_data_.display.rotation_angle = 
            display_data_.aircraft.track - display_data_.aircraft.heading;
    } else {
        display_data_.display.rotation_angle = 0.0f;
    }
}

void NavigationDisplay::processWaypoints(std::vector<Waypoint>& waypoints) {
    for (auto& wpt : waypoints) {
        wpt.distance_nm = calculateDistance(
            display_data_.aircraft.latitude,
            display_data_.aircraft.longitude,
            wpt.latitude,
            wpt.longitude);
        
        wpt.bearing_deg = calculateBearing(
            display_data_.aircraft.latitude,
            display_data_.aircraft.longitude,
            wpt.latitude,
            wpt.longitude);
        
        // Simple ETA calculation
        if (display_data_.aircraft.ground_speed > 0) {
            wpt.eta_minutes = (wpt.distance_nm / display_data_.aircraft.ground_speed) * 60.0f;
        } else {
            wpt.eta_minutes = 0.0f;
        }
    }
}

void NavigationDisplay::filterNavigationAids() {
    // Filter navigation aids based on current display settings
    if (!config_.show_navigation_aids) {
        display_data_.navigation_aids.clear();
        return;
    }
    
    // Limit number of displayed aids based on range
    float range_nm = getRangeInNM(config_.range);
    if (range_nm > 80) {
        // For large ranges, only show major airports and high-altitude VORs
        display_data_.navigation_aids.erase(
            std::remove_if(display_data_.navigation_aids.begin(),
                          display_data_.navigation_aids.end(),
                          [](const Waypoint& wpt) {
                              return wpt.type != "AIRPORT" && wpt.type != "VOR";
                          }),
            display_data_.navigation_aids.end());
    }
}

void NavigationDisplay::calculateRelativePositions() {
    for (auto& aid : display_data_.navigation_aids) {
        aid.distance_nm = calculateDistance(
            display_data_.aircraft.latitude,
            display_data_.aircraft.longitude,
            aid.latitude,
            aid.longitude);
        
        aid.bearing_deg = calculateBearing(
            display_data_.aircraft.latitude,
            display_data_.aircraft.longitude,
            aid.latitude,
            aid.longitude);
    }
}

float NavigationDisplay::calculateBearing(double lat1, double lon1, 
                                        double lat2, double lon2) const {
    double lat1_rad = lat1 * M_PI / 180.0;
    double lat2_rad = lat2 * M_PI / 180.0;
    double dlon_rad = (lon2 - lon1) * M_PI / 180.0;
    
    double y = std::sin(dlon_rad) * std::cos(lat2_rad);
    double x = std::cos(lat1_rad) * std::sin(lat2_rad) -
               std::sin(lat1_rad) * std::cos(lat2_rad) * std::cos(dlon_rad);
    
    double bearing_rad = std::atan2(y, x);
    double bearing_deg = bearing_rad * 180.0 / M_PI;
    
    // Normalize to 0-360
    if (bearing_deg < 0) bearing_deg += 360.0;
    
    return static_cast<float>(bearing_deg);
}

float NavigationDisplay::calculateDistance(double lat1, double lon1, 
                                         double lat2, double lon2) const {
    double lat1_rad = lat1 * M_PI / 180.0;
    double lat2_rad = lat2 * M_PI / 180.0;
    double dlat_rad = (lat2 - lat1) * M_PI / 180.0;
    double dlon_rad = (lon2 - lon1) * M_PI / 180.0;
    
    double a = std::sin(dlat_rad/2) * std::sin(dlat_rad/2) +
               std::cos(lat1_rad) * std::cos(lat2_rad) *
               std::sin(dlon_rad/2) * std::sin(dlon_rad/2);
    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));
    
    return static_cast<float>(EARTH_RADIUS_NM * c);
}

void NavigationDisplay::rotatePoint(float& x, float& y, float angle) const {
    float angle_rad = angle * M_PI / 180.0f;
    float cos_a = std::cos(angle_rad);
    float sin_a = std::sin(angle_rad);
    
    float new_x = x * cos_a - y * sin_a;
    float new_y = x * sin_a + y * cos_a;
    
    x = new_x;
    y = new_y;
}

uint32_t NavigationDisplay::getCurrentTimeMs() const {
    using namespace std::chrono;
    return static_cast<uint32_t>(
        duration_cast<milliseconds>(
            steady_clock::now().time_since_epoch()
        ).count()
    );
}

void NavigationDisplay::updateRateMonitor(UpdateRateMonitor& monitor) {
    uint32_t current_time_ms = getCurrentTimeMs();
    
    if (current_time_ms - monitor.window_start_ms >= UpdateRateMonitor::WINDOW_SIZE_MS) {
        monitor.current_rate_hz = static_cast<float>(monitor.update_count) * 
                                 1000.0f / UpdateRateMonitor::WINDOW_SIZE_MS;
        monitor.update_count = 0;
        monitor.window_start_ms = current_time_ms;
    }
    
    monitor.update_count++;
}

bool NavigationDisplay::shouldUpdate(uint32_t& last_update_ms, uint8_t target_rate_hz) {
    uint32_t current_time_ms = getCurrentTimeMs();
    uint32_t update_interval_ms = 1000 / target_rate_hz;
    
    if (current_time_ms - last_update_ms >= update_interval_ms) {
        last_update_ms = current_time_ms;
        return true;
    }
    
    return false;
}

} // namespace pilot_interfaces
