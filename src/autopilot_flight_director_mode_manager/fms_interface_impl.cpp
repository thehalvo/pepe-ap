#include "fms_interface.h"
#include <cmath>
#include <iostream>
#include <fstream>
#include <sstream>

namespace ap {

FMSInterface::FMSInterface(const AircraftConfiguration& config)
    : aircraft_config_(config),
      active_nav_mode_(FMSNavigationMode::NONE),
      nav_database_cycle_(0),
      cost_index_(0.0),
      performance_optimization_enabled_(false),
      emergency_navigation_active_(false) {

    // Initialize system status
    system_status_.system_operational = false;
    system_status_.navigation_database_valid = false;
    system_status_.flight_plan_active = false;
    system_status_.gps_primary = true;
    system_status_.position_valid = false;
    system_status_.database_cycle = 0;
    system_status_.horizontal_accuracy_nm = 0.1;
    system_status_.vertical_accuracy_ft = 50.0;

    // Initialize empty flight plan
    active_flight_plan_.is_active = false;
    active_flight_plan_.is_valid = false;
    active_flight_plan_.active_waypoint_index = 0;

    // Initialize performance data with typical cruise values
    performance_data_.cruise_speed = 250.0;
    performance_data_.cruise_altitude = 35000.0;
    performance_data_.fuel_flow_gph = 0.0;
    performance_data_.remaining_fuel_lbs = 0.0;
    performance_data_.cost_index = 0.0;
    performance_data_.distance_to_destination_nm = 0.0;

    // Initialize timing metrics
    timing_metrics_["guidance_computation_time_ms"] = 0.0;
    timing_metrics_["waypoint_sequencing_time_ms"] = 0.0;
    timing_metrics_["validation_time_ms"] = 0.0;
    timing_metrics_["position_update_age_ms"] = 0.0;
}

FMSInterface::~FMSInterface() {
    // Cleanup resources if needed
}

StatusCode FMSInterface::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Initialize navigation database
    initializeNavigationDatabase();

    // Set initial position update time
    last_position_update_ = std::chrono::steady_clock::now();
    last_guidance_computation_ = std::chrono::steady_clock::now();

    // Mark system as operational
    system_status_.system_operational = true;

    // Log initialization
    logFMSOperation("FMS_INITIALIZE", StatusCode::OK, "FMS initialized successfully");

    return StatusCode::OK;
}

StatusCode FMSInterface::loadFlightPlan(const FlightPlan& flight_plan) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto start_time = std::chrono::steady_clock::now();

    // Validate the flight plan
    StatusCode validation_result = validateFlightPlan(flight_plan);
    if (validation_result != StatusCode::OK) {
        logFMSOperation("LOAD_FLIGHT_PLAN", validation_result,
                       "Flight plan validation failed: " + flight_plan.validation_errors);
        return validation_result;
    }

    // Store the flight plan
    active_flight_plan_ = flight_plan;
    active_flight_plan_.is_active = true;
    active_flight_plan_.is_valid = true;
    active_flight_plan_.creation_time = std::chrono::steady_clock::now();
    active_flight_plan_.modification_time = active_flight_plan_.creation_time;

    // Compute vertical profile for VNAV
    computeVerticalProfile(active_flight_plan_);

    // Calculate total distance
    double total_distance = 0.0;
    for (const auto& waypoint : active_flight_plan_.waypoints) {
        total_distance += waypoint.distance_nm;
    }
    active_flight_plan_.total_distance_nm = total_distance;

    // Calculate estimated flight time using performance data cruise speed
    if (performance_data_.cruise_speed > 0) {
        double hours = total_distance / performance_data_.cruise_speed;
        active_flight_plan_.total_flight_time =
            std::chrono::milliseconds(static_cast<int64_t>(hours * 3600000));
    }

    // Update system status
    system_status_.flight_plan_active = true;

    // Update performance data
    performance_data_.distance_to_destination_nm = total_distance;
    performance_data_.time_to_destination = active_flight_plan_.total_flight_time;

    auto end_time = std::chrono::steady_clock::now();
    timing_metrics_["flight_plan_load_time_ms"] =
        std::chrono::duration<double, std::milli>(end_time - start_time).count();

    logFMSOperation("LOAD_FLIGHT_PLAN", StatusCode::OK,
                   "Flight plan loaded: " + flight_plan.flight_plan_id);

    return StatusCode::OK;
}

FlightPlan FMSInterface::getActiveFlightPlan() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_flight_plan_;
}

StatusCode FMSInterface::updateCurrentPosition(const Position& current_position) {
    std::lock_guard<std::mutex> lock(mutex_);

    return updateCurrentPositionUnlocked(current_position);
}

StatusCode FMSInterface::updateCurrentPositionUnlocked(const Position& current_position) {
    // Validate position
    if (!current_position.position_valid) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Check for reasonable position values
    if (std::abs(current_position.latitude_degrees) > 90.0 ||
        std::abs(current_position.longitude_degrees) > 180.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    current_position_ = current_position;
    last_position_update_ = std::chrono::steady_clock::now();
    system_status_.position_valid = true;

    // Update position age metric
    timing_metrics_["position_update_age_ms"] = 0.0;

    return StatusCode::OK;
}

LateralGuidanceCommand FMSInterface::computeLateralGuidance(const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto start_time = std::chrono::steady_clock::now();

    LateralGuidanceCommand guidance;
    guidance.guidance_valid = false;
    guidance.active_mode = active_nav_mode_;

    Position aircraft_pos;
    aircraft_pos.latitude_degrees = current_state.position.latitude;
    aircraft_pos.longitude_degrees = current_state.position.longitude;
    aircraft_pos.altitude_msl = current_state.altitude;
    const bool state_position_valid =
        std::isfinite(aircraft_pos.latitude_degrees) &&
        std::isfinite(aircraft_pos.longitude_degrees) &&
        std::abs(aircraft_pos.latitude_degrees) <= 90.0 &&
        std::abs(aircraft_pos.longitude_degrees) <= 180.0;

    // Check if we have a valid flight plan and at least one current position source.
    if (!active_flight_plan_.is_active ||
        (!system_status_.position_valid && !state_position_valid)) {
        current_lateral_guidance_ = guidance;
        return guidance;
    }

    // Prefer the aircraft state supplied for this computation. If it is not
    // available, use the most recent position received by the FMS.
    if (state_position_valid) {
        aircraft_pos.position_valid = true;
        current_position_ = aircraft_pos;
        last_position_update_ = std::chrono::steady_clock::now();
        system_status_.position_valid = true;
    } else {
        auto position_age = std::chrono::steady_clock::now() - last_position_update_;
        if (position_age > FMSValidationCriteria::MAX_POSITION_AGE) {
            guidance.guidance_valid = false;
            current_lateral_guidance_ = guidance;
            return guidance;
        }
        aircraft_pos = current_position_;
    }

    if (!aircraft_pos.position_valid) {
        guidance.guidance_valid = false;
        current_lateral_guidance_ = guidance;
        return guidance;
    }

    // Get active waypoint
    if (active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size()) {
        guidance.guidance_valid = false;
        current_lateral_guidance_ = guidance;
        return guidance;
    }

    const Waypoint& active_waypoint =
        active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];

    // Calculate navigation parameters
    double bearing_to_waypoint = computeBearing(aircraft_pos, active_waypoint.position);
    double distance_to_waypoint = computeDistance(aircraft_pos, active_waypoint.position);

    // Calculate cross-track error
    double cross_track_error = 0.0;
    double desired_track = bearing_to_waypoint; // Default: direct to waypoint

    if (active_flight_plan_.active_waypoint_index > 0) {
        // We have a previous waypoint - calculate cross-track from leg
        const Waypoint& prev_waypoint =
            active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index - 1];

        cross_track_error = computeCrossTrackError(
            aircraft_pos,
            prev_waypoint.position,
            active_waypoint.position);

        // Desired track is the course between waypoints
        desired_track = active_waypoint.course_to_waypoint;
    }

    // Calculate track angle error
    double track_angle_error = desired_track - current_state.attitude.yaw;

    // Normalize to -180 to +180
    while (track_angle_error > 180.0) track_angle_error -= 360.0;
    while (track_angle_error < -180.0) track_angle_error += 360.0;

    // Populate guidance command
    guidance.target_heading = desired_track;
    guidance.target_track = desired_track;
    guidance.cross_track_error_nm = cross_track_error;
    guidance.track_angle_error_deg = track_angle_error;
    guidance.guidance_valid = true;
    guidance.active_waypoint_id = active_waypoint.identifier;
    guidance.distance_to_waypoint_nm = distance_to_waypoint;

    // Update waypoint estimates
    updateWaypointEstimates(current_state);

    // Check for waypoint sequencing
    if (checkWaypointSequencing(aircraft_pos)) {
        proceedToNextWaypointUnlocked();
    }

    current_lateral_guidance_ = guidance;
    last_guidance_computation_ = std::chrono::steady_clock::now();

    auto end_time = std::chrono::steady_clock::now();
    timing_metrics_["guidance_computation_time_ms"] =
        std::chrono::duration<double, std::milli>(end_time - start_time).count();

    return guidance;
}

VerticalGuidanceCommand FMSInterface::computeVerticalGuidance(const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto start_time = std::chrono::steady_clock::now();

    VerticalGuidanceCommand guidance;
    guidance.guidance_valid = false;
    guidance.active_mode = active_nav_mode_;

    // Check if we have valid flight plan
    if (!active_flight_plan_.is_active || !system_status_.position_valid) {
        current_vertical_guidance_ = guidance;
        return guidance;
    }

    // Get active waypoint
    if (active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size()) {
        guidance.guidance_valid = false;
        current_vertical_guidance_ = guidance;
        return guidance;
    }

    const Waypoint& active_waypoint =
        active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];

    // Default: maintain current altitude
    guidance.target_altitude = current_state.altitude;
    guidance.target_vertical_speed = 0.0;

    // Check for altitude constraints
    if (active_waypoint.altitude_constraint) {
        guidance.target_altitude = active_waypoint.target_altitude;

        // Calculate required vertical speed
        double altitude_difference = active_waypoint.target_altitude - current_state.altitude;
        double time_to_waypoint_min = 0.0;

        if (current_state.airspeed > 0 && active_waypoint.distance_nm > 0) {
            time_to_waypoint_min = (active_waypoint.distance_nm / current_state.airspeed) * 60.0;
        }

        if (time_to_waypoint_min > 0.1) { // Avoid division by zero
            guidance.target_vertical_speed = altitude_difference / time_to_waypoint_min;

            // Limit vertical speed
            const double max_vs = 2500.0; // fpm
            const double min_vs = -3000.0; // fpm
            guidance.target_vertical_speed =
                std::max(min_vs, std::min(max_vs, guidance.target_vertical_speed));
        }
    }

    // Calculate vertical deviation from ideal path
    guidance.altitude_error_ft = guidance.target_altitude - current_state.altitude;

    // Check for top of descent
    guidance.top_of_descent_reached = false;
    guidance.distance_to_tod_nm = 0.0;

    // Scan ahead for descent requirements
    for (size_t i = active_flight_plan_.active_waypoint_index + 1;
         i < active_flight_plan_.waypoints.size(); i++) {
        const Waypoint& future_waypoint = active_flight_plan_.waypoints[i];

        if (future_waypoint.altitude_constraint &&
            future_waypoint.target_altitude < current_state.altitude - 500.0) {

            // Calculate distance to this waypoint
            double distance_to_descent_point = 0.0;
            for (size_t j = active_flight_plan_.active_waypoint_index; j < i; j++) {
                distance_to_descent_point += active_flight_plan_.waypoints[j].distance_nm;
            }

            // Calculate required descent distance (3 degree path)
            double altitude_to_lose = current_state.altitude - future_waypoint.target_altitude;
            double required_distance = altitude_to_lose / 318.0; // 3 degree descent

            guidance.distance_to_tod_nm = distance_to_descent_point - required_distance;

            if (guidance.distance_to_tod_nm <= 0.1) {
                guidance.top_of_descent_reached = true;
                guidance.target_altitude = future_waypoint.target_altitude;
                guidance.target_vertical_speed = -1500.0; // Standard descent rate
            }
            break;
        }
    }

    guidance.guidance_valid = true;
    guidance.vertical_deviation_ft = guidance.altitude_error_ft; // Simplified

    current_vertical_guidance_ = guidance;

    auto end_time = std::chrono::steady_clock::now();
    timing_metrics_["vertical_guidance_time_ms"] =
        std::chrono::duration<double, std::milli>(end_time - start_time).count();

    return guidance;
}

StatusCode FMSInterface::activateNavigationMode(FMSNavigationMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Validate mode activation
    if (!system_status_.system_operational || !system_status_.flight_plan_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Check for valid transitions
    switch (mode) {
        case FMSNavigationMode::LNAV:
        case FMSNavigationMode::VNAV:
        case FMSNavigationMode::LNAV_VNAV:
            if (!active_flight_plan_.is_active) {
                return StatusCode::ERROR_INVALID_STATE;
            }
            break;
        case FMSNavigationMode::APPROACH_LNAV:
        case FMSNavigationMode::APPROACH_VNAV:
            // Check if we're in approach phase
            if (active_flight_plan_.waypoints.empty()) {
                return StatusCode::ERROR_INVALID_STATE;
            }
            break;
        default:
            break;
    }

    active_nav_mode_ = mode;

    logFMSOperation("ACTIVATE_NAV_MODE", StatusCode::OK,
                   "Navigation mode activated: " + std::to_string(static_cast<int>(mode)));

    return StatusCode::OK;
}

StatusCode FMSInterface::deactivateNavigationMode(FMSNavigationMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (active_nav_mode_ == mode) {
        active_nav_mode_ = FMSNavigationMode::NONE;
    }

    return StatusCode::OK;
}

bool FMSInterface::isNavigationModeActive(FMSNavigationMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_nav_mode_ == mode;
}

Waypoint FMSInterface::getActiveWaypoint() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (active_flight_plan_.is_active &&
        active_flight_plan_.active_waypoint_index < active_flight_plan_.waypoints.size()) {
        return active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];
    }

    // Return empty waypoint if no active waypoint
    Waypoint empty_waypoint;
    empty_waypoint.position.position_valid = false;
    return empty_waypoint;
}

StatusCode FMSInterface::proceedToNextWaypoint() {
    std::lock_guard<std::mutex> lock(mutex_);

    return proceedToNextWaypointUnlocked();
}

StatusCode FMSInterface::proceedToNextWaypointUnlocked() {
    auto start_time = std::chrono::steady_clock::now();

    if (!active_flight_plan_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size() - 1) {
        // Already at last waypoint
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Advance to next waypoint
    active_flight_plan_.active_waypoint_index++;
    active_flight_plan_.modification_time = std::chrono::steady_clock::now();

    // Log waypoint sequence
    const Waypoint& new_waypoint =
        active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];

    logFMSOperation("WAYPOINT_SEQUENCE", StatusCode::OK,
                   "Advanced to waypoint: " + new_waypoint.identifier);

    auto end_time = std::chrono::steady_clock::now();
    timing_metrics_["waypoint_sequencing_time_ms"] =
        std::chrono::duration<double, std::milli>(end_time - start_time).count();

    return StatusCode::OK;
}

StatusCode FMSInterface::insertWaypoint(const Waypoint& waypoint, uint32_t insert_index) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!active_flight_plan_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (insert_index > active_flight_plan_.waypoints.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Validate waypoint
    StatusCode validation = validateWaypoint(waypoint);
    if (validation != StatusCode::OK) {
        return validation;
    }

    // Insert waypoint
    active_flight_plan_.waypoints.insert(
        active_flight_plan_.waypoints.begin() + insert_index, waypoint);

    // Update indices if needed
    if (insert_index <= active_flight_plan_.active_waypoint_index) {
        active_flight_plan_.active_waypoint_index++;
    }

    // Recompute flight plan parameters
    computeVerticalProfile(active_flight_plan_);

    active_flight_plan_.modification_time = std::chrono::steady_clock::now();

    logFMSOperation("INSERT_WAYPOINT", StatusCode::OK,
                   "Inserted waypoint: " + waypoint.identifier + " at index " +
                   std::to_string(insert_index));

    return StatusCode::OK;
}

StatusCode FMSInterface::deleteWaypoint(uint32_t waypoint_index) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!active_flight_plan_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (waypoint_index >= active_flight_plan_.waypoints.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Don't allow deletion of active waypoint
    if (waypoint_index == active_flight_plan_.active_waypoint_index) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Delete waypoint
    std::string deleted_id = active_flight_plan_.waypoints[waypoint_index].identifier;
    active_flight_plan_.waypoints.erase(
        active_flight_plan_.waypoints.begin() + waypoint_index);

    // Update active waypoint index if needed
    if (waypoint_index < active_flight_plan_.active_waypoint_index) {
        active_flight_plan_.active_waypoint_index--;
    }

    // Recompute flight plan parameters
    computeVerticalProfile(active_flight_plan_);

    active_flight_plan_.modification_time = std::chrono::steady_clock::now();

    logFMSOperation("DELETE_WAYPOINT", StatusCode::OK,
                   "Deleted waypoint: " + deleted_id);

    return StatusCode::OK;
}

StatusCode FMSInterface::validateFlightPlan(const FlightPlan& flight_plan) {
    std::stringstream errors;
    bool is_valid = true;

    // Check basic validity
    if (flight_plan.waypoints.empty()) {
        errors << "Flight plan has no waypoints; ";
        is_valid = false;
    }

    // Check waypoint count
    if (flight_plan.waypoints.size() > FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN) {
        errors << "Too many waypoints (max: " <<
                FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN << "); ";
        is_valid = false;
    }

    // Validate individual waypoints and sequence
    StatusCode waypoint_result = validateWaypointSequence(flight_plan.waypoints);
    if (waypoint_result != StatusCode::OK) {
        errors << "Waypoint sequence validation failed; ";
        is_valid = false;
    }

    // Check departure and arrival
    if (!flight_plan.waypoints.empty()) {
        if (flight_plan.waypoints.front().type != WaypointType::AIRPORT &&
            flight_plan.waypoints.front().type != WaypointType::RUNWAY) {
            errors << "First waypoint should be airport or runway; ";
        }

        if (flight_plan.waypoints.back().type != WaypointType::AIRPORT &&
            flight_plan.waypoints.back().type != WaypointType::RUNWAY) {
            errors << "Last waypoint should be airport or runway; ";
        }
    }

    if (!is_valid) {
        const_cast<FlightPlan&>(flight_plan).validation_errors = errors.str();
    }

    return is_valid ? StatusCode::OK : StatusCode::INVALID_PARAMETER;
}

FMSStatus FMSInterface::getFMSStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);

    // Update dynamic status fields
    FMSStatus status = system_status_;

    // Check position validity age
    auto position_age = std::chrono::steady_clock::now() - last_position_update_;
    if (position_age > FMSValidationCriteria::MAX_POSITION_AGE) {
        status.position_valid = false;
    }

    return status;
}

PerformanceData FMSInterface::getPerformanceData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return performance_data_;
}

StatusCode FMSInterface::updateNavigationDatabase(const std::string& database_path,
                                                 uint32_t cycle_number) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Validate database file exists
    std::ifstream db_file(database_path);
    if (!db_file.good()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    nav_database_path_ = database_path;
    nav_database_cycle_ = cycle_number;

    // Calculate expiry (28 days from cycle)
    nav_database_expiry_ = std::chrono::steady_clock::now() + std::chrono::hours(28 * 24);

    system_status_.navigation_database_valid = true;
    system_status_.database_cycle = cycle_number;
    system_status_.database_expiry = nav_database_expiry_;

    logFMSOperation("UPDATE_NAV_DATABASE", StatusCode::OK,
                   "Navigation database updated to cycle " + std::to_string(cycle_number));

    return StatusCode::OK;
}

StatusCode FMSInterface::validateNavigationDatabase() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Check if database is loaded
    if (nav_database_path_.empty() || nav_database_cycle_ == 0) {
        system_status_.navigation_database_valid = false;
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Check expiry
    if (std::chrono::steady_clock::now() > nav_database_expiry_) {
        system_status_.navigation_database_valid = false;
        return StatusCode::ERROR_DATA_STALE;
    }

    system_status_.navigation_database_valid = true;
    return StatusCode::OK;
}

StatusCode FMSInterface::processUpdates(const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Update position from aircraft state
    Position current_pos;
    current_pos.latitude_degrees = current_state.position.latitude;
    current_pos.longitude_degrees = current_state.position.longitude;
    current_pos.altitude_msl = current_state.altitude;
    current_pos.position_valid = true;

    StatusCode position_result = updateCurrentPositionUnlocked(current_pos);
    if (position_result != StatusCode::OK) {
        return position_result;
    }

    // Update waypoint estimates
    updateWaypointEstimates(current_state);

    // Performance data updated via separate fuel system interface if available

    // Check for automatic waypoint sequencing
    if (active_flight_plan_.is_active && system_status_.position_valid) {
        if (checkWaypointSequencing(current_position_)) {
            proceedToNextWaypointUnlocked();
        }
    }

    return StatusCode::OK;
}

std::map<std::string, double> FMSInterface::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    // Update position age metric
    auto position_age = std::chrono::steady_clock::now() - last_position_update_;
    timing_metrics_["position_update_age_ms"] =
        std::chrono::duration<double, std::milli>(position_age).count();

    return timing_metrics_;
}

std::map<std::string, std::string> FMSInterface::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, std::string> evidence;

    // System configuration
    evidence["system_operational"] = system_status_.system_operational ? "true" : "false";
    evidence["nav_database_valid"] = system_status_.navigation_database_valid ? "true" : "false";
    evidence["nav_database_cycle"] = std::to_string(nav_database_cycle_);

    // Performance metrics
    evidence["avg_guidance_computation_ms"] =
        std::to_string(timing_metrics_.at("guidance_computation_time_ms"));
    evidence["avg_waypoint_sequencing_ms"] =
        std::to_string(timing_metrics_.at("waypoint_sequencing_time_ms"));

    // Operational statistics
    evidence["total_operations"] = std::to_string(certification_log_.size());
    evidence["active_flight_plan"] = active_flight_plan_.is_active ? "true" : "false";
    evidence["active_nav_mode"] = std::to_string(static_cast<int>(active_nav_mode_));

    return evidence;
}

StatusCode FMSInterface::activateEmergencyNavigation(const std::string& emergency_airport) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Create direct-to waypoint
    Waypoint emergency_waypoint;
    emergency_waypoint.identifier = emergency_airport;
    emergency_waypoint.type = WaypointType::AIRPORT;
    emergency_waypoint.leg_type = LegType::DIRECT_TO_FIX;

    // Create emergency flight plan
    FlightPlan emergency_plan;
    emergency_plan.flight_plan_id = "EMERGENCY_" + emergency_airport;
    emergency_plan.waypoints.clear();
    emergency_plan.waypoints.push_back(emergency_waypoint);
    emergency_plan.departure_airport = "CURRENT_POSITION";
    emergency_plan.arrival_airport = emergency_airport;
    emergency_plan.active_waypoint_index = 0;

    // Activate emergency plan
    StatusCode result = loadFlightPlan(emergency_plan);
    if (result == StatusCode::OK) {
        emergency_navigation_active_ = true;
        emergency_target_ = emergency_airport;

        logFMSOperation("EMERGENCY_NAVIGATION", StatusCode::OK,
                       "Emergency navigation to " + emergency_airport);
    }

    return result;
}

StatusCode FMSInterface::activateDirectToNavigation(const Waypoint& target_waypoint) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!active_flight_plan_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Validate waypoint
    StatusCode validation = validateWaypoint(target_waypoint);
    if (validation != StatusCode::OK) {
        return validation;
    }

    // Create direct-to modification
    Waypoint direct_waypoint = target_waypoint;
    direct_waypoint.leg_type = LegType::DIRECT_TO_FIX;

    // Find if waypoint exists in current plan
    bool found = false;
    size_t target_index = 0;
    for (size_t i = active_flight_plan_.active_waypoint_index;
         i < active_flight_plan_.waypoints.size(); i++) {
        if (active_flight_plan_.waypoints[i].identifier == target_waypoint.identifier) {
            found = true;
            target_index = i;
            break;
        }
    }

    if (found) {
        // Skip intermediate waypoints
        active_flight_plan_.active_waypoint_index = target_index;
    } else {
        // Insert as next waypoint
        insertWaypoint(direct_waypoint, active_flight_plan_.active_waypoint_index + 1);
        proceedToNextWaypoint();
    }

    logFMSOperation("DIRECT_TO", StatusCode::OK,
                   "Direct to " + target_waypoint.identifier);

    return StatusCode::OK;
}

double FMSInterface::getCrossTrackError() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (current_lateral_guidance_.guidance_valid) {
        return current_lateral_guidance_.cross_track_error_nm;
    }

    return 0.0;
}

double FMSInterface::getAlongTrackDistance() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (current_lateral_guidance_.guidance_valid) {
        return current_lateral_guidance_.distance_to_waypoint_nm;
    }

    return 0.0;
}

bool FMSInterface::isFlightPlanModificationAllowed(FlightPhase current_phase) const {
    // Allow modifications in most phases except critical ones
    switch (current_phase) {
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::LANDING:
        case FlightPhase::EMERGENCY:
            return false;
        default:
            return true;
    }
}

// Private methods implementation

StatusCode FMSInterface::validateWaypoint(const Waypoint& waypoint) {
    // Check identifier
    if (waypoint.identifier.empty() || waypoint.identifier.length() > 5) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Check position validity
    if (!waypoint.position.position_valid) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Check latitude/longitude bounds
    if (std::abs(waypoint.position.latitude_degrees) > 90.0 ||
        std::abs(waypoint.position.longitude_degrees) > 180.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Check altitude bounds
    if (waypoint.altitude_constraint) {
        if (waypoint.target_altitude < -1000.0 || waypoint.target_altitude > 60000.0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }

    // Check speed bounds
    if (waypoint.speed_constraint) {
        if (waypoint.target_speed < 0.0 || waypoint.target_speed > 500.0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }

    return StatusCode::OK;
}

double FMSInterface::computeDistance(const Position& pos1, const Position& pos2) const {
    // Great circle distance using haversine formula
    const double R = 3440.065; // Earth radius in nautical miles

    double lat1_rad = pos1.latitude_degrees * M_PI / 180.0;
    double lat2_rad = pos2.latitude_degrees * M_PI / 180.0;
    double delta_lat = (pos2.latitude_degrees - pos1.latitude_degrees) * M_PI / 180.0;
    double delta_lon = (pos2.longitude_degrees - pos1.longitude_degrees) * M_PI / 180.0;

    double a = std::sin(delta_lat / 2.0) * std::sin(delta_lat / 2.0) +
               std::cos(lat1_rad) * std::cos(lat2_rad) *
               std::sin(delta_lon / 2.0) * std::sin(delta_lon / 2.0);

    double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));

    return R * c;
}

double FMSInterface::computeBearing(const Position& from_pos, const Position& to_pos) const {
    double lat1_rad = from_pos.latitude_degrees * M_PI / 180.0;
    double lat2_rad = to_pos.latitude_degrees * M_PI / 180.0;
    double lon1_rad = from_pos.longitude_degrees * M_PI / 180.0;
    double lon2_rad = to_pos.longitude_degrees * M_PI / 180.0;

    double delta_lon = lon2_rad - lon1_rad;

    double y = std::sin(delta_lon) * std::cos(lat2_rad);
    double x = std::cos(lat1_rad) * std::sin(lat2_rad) -
               std::sin(lat1_rad) * std::cos(lat2_rad) * std::cos(delta_lon);

    double bearing_rad = std::atan2(y, x);
    double bearing_deg = bearing_rad * 180.0 / M_PI;

    // Convert to 0-360 range
    if (bearing_deg < 0) {
        bearing_deg += 360.0;
    }

    return bearing_deg;
}

double FMSInterface::computeCrossTrackError(const Position& aircraft_pos,
                                          const Position& leg_start,
                                          const Position& leg_end) const {
    // Simplified cross-track error calculation
    // For production, use more accurate spherical geometry

    double track_bearing = computeBearing(leg_start, leg_end);
    double aircraft_bearing_from_start = computeBearing(leg_start, aircraft_pos);
    double bearing_difference = aircraft_bearing_from_start - track_bearing;

    // Normalize to -180 to +180
    while (bearing_difference > 180.0) bearing_difference -= 360.0;
    while (bearing_difference < -180.0) bearing_difference += 360.0;

    double distance_from_start = computeDistance(leg_start, aircraft_pos);

    // Cross-track error = distance * sin(bearing difference)
    // Positive = right of course, negative = left of course
    double xte = distance_from_start * std::sin(bearing_difference * M_PI / 180.0);

    return xte;
}

void FMSInterface::updateWaypointEstimates(const AircraftState& current_state) {
    if (!active_flight_plan_.is_active) {
        return;
    }

    // Update distances and ETAs for all waypoints
    Position aircraft_pos;
    aircraft_pos.latitude_degrees = current_state.position.latitude;
    aircraft_pos.longitude_degrees = current_state.position.longitude;
    aircraft_pos.altitude_msl = current_state.altitude;
    aircraft_pos.position_valid = true;

    double cumulative_distance = 0.0;
    auto current_time = std::chrono::steady_clock::now();

    for (size_t i = active_flight_plan_.active_waypoint_index;
         i < active_flight_plan_.waypoints.size(); i++) {
        Waypoint& waypoint = active_flight_plan_.waypoints[i];

        if (i == active_flight_plan_.active_waypoint_index) {
            // Distance from current position to active waypoint
            waypoint.distance_nm = computeDistance(aircraft_pos, waypoint.position);
        } else {
            // Distance from previous waypoint
            const Position& prev_pos = active_flight_plan_.waypoints[i-1].position;
            waypoint.distance_nm = computeDistance(prev_pos, waypoint.position);
        }

        cumulative_distance += waypoint.distance_nm;

        // Calculate ETA based on current ground speed
        if (current_state.airspeed > 0) {
            double hours_to_waypoint = cumulative_distance / current_state.airspeed;
            waypoint.eta = current_time +
                          std::chrono::milliseconds(static_cast<int64_t>(hours_to_waypoint * 3600000));
        }

        // Update course to waypoint
        if (i == active_flight_plan_.active_waypoint_index) {
            waypoint.course_to_waypoint = computeBearing(aircraft_pos, waypoint.position);
        } else {
            const Position& prev_pos = active_flight_plan_.waypoints[i-1].position;
            waypoint.course_to_waypoint = computeBearing(prev_pos, waypoint.position);
        }
    }
}

bool FMSInterface::checkWaypointSequencing(const Position& current_pos) {
    if (!active_flight_plan_.is_active) {
        return false;
    }

    if (active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size()) {
        return false;
    }

    const Waypoint& active_waypoint =
        active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];

    // Calculate distance to active waypoint
    double distance = computeDistance(current_pos, active_waypoint.position);

    // Basic capture criteria
    const double capture_radius = 0.5; // nm

    if (distance < capture_radius) {
        return true;
    }

    // Turn anticipation for next waypoint
    if (active_flight_plan_.active_waypoint_index < active_flight_plan_.waypoints.size() - 1) {
        const Waypoint& next_waypoint =
            active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index + 1];

        double current_track = active_waypoint.course_to_waypoint;
        double next_track = computeBearing(active_waypoint.position, next_waypoint.position);

        double track_change = std::abs(next_track - current_track);
        if (track_change > 180.0) {
            track_change = 360.0 - track_change;
        }

        // Calculate turn anticipation distance
        // Simplified: based on 3 deg/sec turn rate and typical cruise speed
        double ground_speed_nm_per_sec = 250.0 / 3600.0;
        double turn_time_sec = track_change / 3.0;
        double anticipation_distance = ground_speed_nm_per_sec * turn_time_sec * 0.5;

        if (distance < anticipation_distance) {
            return true;
        }
    }

    return false;
}

void FMSInterface::initializeNavigationDatabase() {
    // Placeholder for navigation database initialization
    // In production, this would load waypoint database, airways, procedures, etc.

    nav_database_cycle_ = 2301; // Example cycle
    nav_database_expiry_ = std::chrono::steady_clock::now() + std::chrono::hours(28 * 24);
    system_status_.navigation_database_valid = true;
    system_status_.database_cycle = nav_database_cycle_;
}

StatusCode FMSInterface::validateWaypointSequence(const std::vector<Waypoint>& waypoints) {
    if (waypoints.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Validate each waypoint
    for (const auto& waypoint : waypoints) {
        StatusCode result = validateWaypoint(waypoint);
        if (result != StatusCode::OK) {
            return result;
        }
    }

    // Check minimum distance between waypoints
    for (size_t i = 1; i < waypoints.size(); i++) {
        double distance = computeDistance(waypoints[i-1].position, waypoints[i].position);
        if (distance < FMSValidationCriteria::MIN_WAYPOINT_DISTANCE_NM) {
            return StatusCode::INVALID_PARAMETER;
        }
    }

    return StatusCode::OK;
}

void FMSInterface::computeVerticalProfile(FlightPlan& flight_plan) {
    // Compute optimal vertical profile for the flight plan
    // This is a simplified implementation

    if (flight_plan.waypoints.empty()) {
        return;
    }

    // Find top of climb and top of descent points using performance data
    double cruise_altitude = performance_data_.cruise_altitude;

    // Calculate climb distance (simplified: 2000 fpm climb)
    double climb_rate_fpm = 2000.0;
    double climb_speed_kts = performance_data_.cruise_speed * 0.8;
    double altitude_to_climb = cruise_altitude;
    double climb_time_min = altitude_to_climb / climb_rate_fpm;
    double climb_distance_nm = (climb_speed_kts / 60.0) * climb_time_min;

    // Calculate descent distance (3 degree path)
    double descent_distance_nm = cruise_altitude / 318.0;

    // Apply altitude constraints to waypoints
    double cumulative_distance = 0.0;
    for (auto& waypoint : flight_plan.waypoints) {
        cumulative_distance += waypoint.distance_nm;

        // Climb phase
        if (cumulative_distance < climb_distance_nm && !waypoint.altitude_constraint) {
            double progress = cumulative_distance / climb_distance_nm;
            waypoint.target_altitude = progress * cruise_altitude;
        }

        // Cruise phase
        else if (cumulative_distance < (flight_plan.total_distance_nm - descent_distance_nm) &&
                 !waypoint.altitude_constraint) {
            waypoint.target_altitude = cruise_altitude;
        }

        // Descent phase
        else if (!waypoint.altitude_constraint) {
            double remaining_distance = flight_plan.total_distance_nm - cumulative_distance;
            waypoint.target_altitude = remaining_distance * 318.0; // 3 degree descent
        }
    }
}

void FMSInterface::handleNavigationSourceFailure(const std::string& failed_source) {
    std::lock_guard<std::mutex> lock(mutex_);

    system_status_.active_alerts.push_back("NAV_SOURCE_FAILURE: " + failed_source);

    if (failed_source == "GPS") {
        system_status_.gps_primary = false;
    }

    logFMSOperation("NAV_SOURCE_FAILURE", StatusCode::WARNING,
                   "Navigation source failed: " + failed_source);
}

void FMSInterface::logFMSOperation(const std::string& operation,
                                  StatusCode result,
                                  const std::string& additional_data) {
    std::string log_entry = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                           " | " + operation +
                           " | " + std::to_string(static_cast<int>(result)) +
                           " | " + additional_data;

    certification_log_.push_back(log_entry);

    // Keep log size reasonable
    if (certification_log_.size() > 10000) {
        certification_log_.erase(certification_log_.begin());
    }
}

// FMSIntegrationManager implementation

FMSIntegrationManager::FMSIntegrationManager(std::shared_ptr<FMSInterface> fms_interface)
    : fms_interface_(fms_interface) {
}

StatusCode FMSIntegrationManager::initialize() {
    if (!fms_interface_) {
        return StatusCode::NULL_POINTER;
    }

    return fms_interface_->initialize();
}

StatusCode FMSIntegrationManager::processIntegration(const AircraftState& current_state,
                                                    AutopilotMode active_ap_mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fms_interface_) {
        return StatusCode::NULL_POINTER;
    }

    // Update FMS with current state
    StatusCode update_result = fms_interface_->processUpdates(current_state);
    if (update_result != StatusCode::OK) {
        return update_result;
    }

    // Check if FMS guidance is available for current mode
    switch (active_ap_mode) {
        case AutopilotMode::LNAV:
            if (!fms_interface_->isNavigationModeActive(FMSNavigationMode::LNAV) &&
                !fms_interface_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV)) {
                fms_interface_->activateNavigationMode(FMSNavigationMode::LNAV);
            }
            break;

        case AutopilotMode::VNAV:
            if (!fms_interface_->isNavigationModeActive(FMSNavigationMode::VNAV) &&
                !fms_interface_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV)) {
                fms_interface_->activateNavigationMode(FMSNavigationMode::VNAV);
            }
            break;

        case AutopilotMode::LNAV_VNAV:
            if (!fms_interface_->isNavigationModeActive(FMSNavigationMode::LNAV_VNAV)) {
                fms_interface_->activateNavigationMode(FMSNavigationMode::LNAV_VNAV);
            }
            break;

        default:
            // Other modes don't use FMS guidance
            break;
    }

    return StatusCode::OK;
}

double FMSIntegrationManager::getFMSTarget(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fms_interface_) {
        return 0.0;
    }

    AircraftState dummy_state{}; // Would need current state in production

    switch (mode) {
        case AutopilotMode::LNAV: {
            LateralGuidanceCommand lateral = fms_interface_->computeLateralGuidance(dummy_state);
            return lateral.target_heading;
        }

        case AutopilotMode::VNAV: {
            VerticalGuidanceCommand vertical = fms_interface_->computeVerticalGuidance(dummy_state);
            return vertical.target_altitude;
        }

        default:
            return 0.0;
    }
}

bool FMSIntegrationManager::isFMSGuidanceAvailable(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fms_interface_) {
        return false;
    }

    FMSStatus status = fms_interface_->getFMSStatus();
    if (!status.system_operational || !status.flight_plan_active) {
        return false;
    }

    switch (mode) {
        case AutopilotMode::LNAV:
        case AutopilotMode::VNAV:
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
            return true;

        default:
            return false;
    }
}

StatusCode FMSIntegrationManager::validateFMSGuidance(const LateralGuidanceCommand& lateral_guidance,
                                                     const VerticalGuidanceCommand& vertical_guidance,
                                                     const AircraftState& current_state) {
    // Validate lateral guidance
    if (lateral_guidance.guidance_valid &&
        lateral_guidance.active_mode != FMSNavigationMode::NONE) {
        if (std::abs(lateral_guidance.cross_track_error_nm) >
            FMSValidationCriteria::MAX_CROSS_TRACK_ERROR_NM) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }

    // Validate vertical guidance
    if (vertical_guidance.guidance_valid &&
        vertical_guidance.active_mode != FMSNavigationMode::NONE) {
        if (std::abs(vertical_guidance.altitude_error_ft) >
            FMSValidationCriteria::MAX_ALTITUDE_DEVIATION_FT) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }

    return StatusCode::OK;
}

} // namespace ap
