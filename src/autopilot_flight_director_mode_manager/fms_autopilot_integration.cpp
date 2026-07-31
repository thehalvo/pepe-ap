#include "fms_autopilot_integration.h"
#include "autopilot_flight_director.h"
#include <cmath>
#include <algorithm>
#include <iostream>

namespace ap {

FMSAutopilotIntegration::FMSAutopilotIntegration(
    std::shared_ptr<FMSInterface> fms,
    std::shared_ptr<NavigationDatabaseManager> nav_db)
    : fms_interface_(fms)
    , nav_database_(nav_db)
    , fms_validity_(FMSDataValidity::INITIALIZING) {
}

FMSAutopilotIntegration::~FMSAutopilotIntegration() {
}

StatusCode FMSAutopilotIntegration::initialize() {
    if (!fms_interface_ || !nav_database_) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Initialize FMS interface
    auto status = fms_interface_->initialize();
    if (status != StatusCode::OK) {
        fms_validity_ = FMSDataValidity::FAILED;
        return status;
    }
    
    // Initialize navigation database
    status = nav_database_->initialize();
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Set initial state
    fms_validity_ = FMSDataValidity::VALID;
    synchronized_ = true;
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

StatusCode FMSAutopilotIntegration::updateGuidance(
    const AircraftState& state,
    AutopilotFlightDirector& autopilot) {
    
    // Check FMS data validity
    if (!checkFMSDataValidity()) {
        fms_validity_ = FMSDataValidity::INVALID;
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    // Update navigation metrics
    updateNavigationMetrics(state);
    
    StatusCode status = StatusCode::OK;
    
    // Process LNAV guidance if enabled
    if (lnav_enabled_) {
        status = processLateralGuidance(state, autopilot);
        if (status != StatusCode::OK) {
            validation_failure_count_++;
        }
    }
    
    // Process VNAV guidance if enabled
    if (vnav_enabled_) {
        auto vnav_status = processVerticalGuidance(state, autopilot);
        if (vnav_status != StatusCode::OK) {
            validation_failure_count_++;
            status = vnav_status;
        }
    }
    
    // Check for waypoint sequencing
    if (checkWaypointSequencing(state)) {
        fms_interface_->proceedToNextWaypoint();
    }
    
    guidance_update_count_++;
    last_update_time_ = std::chrono::steady_clock::now();
    
    return status;
}

StatusCode FMSAutopilotIntegration::processLateralGuidance(
    const AircraftState& state,
    AutopilotFlightDirector& autopilot) {

    // Get lateral guidance from FMS
    LateralGuidanceCommand lateral_cmd = fms_interface_->computeLateralGuidance(state);
    if (!lateral_cmd.guidance_valid) {
        return StatusCode::INVALID_DATA;
    }

    current_lateral_cmd_ = lateral_cmd;

    // Validate command
    FMSCommandValidation validation;
    validation.lateral_command_valid = true;

    // Check heading rate limits
    double heading_change_rate = std::abs(lateral_cmd.target_heading - state.attitude.yaw) / 0.02;
    if (heading_change_rate > 3.0) {
        validation.lateral_command_valid = false;
        validation.validation_failure_reason = "Excessive heading rate";
    }

    // Check track limits
    if (std::abs(lateral_cmd.target_track) > 30.0) {
        validation.lateral_command_valid = false;
        validation.validation_failure_reason = "Track angle exceeds limit";
    }

    if (!validation.lateral_command_valid) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Convert FMS heading to autopilot target
    double target_heading = convertFMSHeadingToAutopilot(
        lateral_cmd.target_heading,
        state.attitude.yaw);

    // Engage appropriate mode if not already in LNAV
    if (autopilot.getActiveMode() != AutopilotMode::LNAV &&
        autopilot.getActiveMode() != AutopilotMode::LNAV_VNAV) {
        autopilot.engageMode(AutopilotMode::LNAV);
    }

    return StatusCode::OK;
}

StatusCode FMSAutopilotIntegration::processVerticalGuidance(
    const AircraftState& state,
    AutopilotFlightDirector& autopilot) {

    // Get vertical guidance from FMS
    VerticalGuidanceCommand vertical_cmd = fms_interface_->computeVerticalGuidance(state);
    if (!vertical_cmd.guidance_valid) {
        return StatusCode::INVALID_DATA;
    }

    current_vertical_cmd_ = vertical_cmd;

    // Validate command
    FMSCommandValidation validation;
    validation.vertical_command_valid = true;

    // Check vertical speed limits
    if (std::abs(vertical_cmd.target_vertical_speed) > 6000.0) {
        validation.vertical_command_valid = false;
        validation.validation_failure_reason = "Vertical speed exceeds limit";
    }

    // Check altitude rate of change
    double alt_change_rate = std::abs(vertical_cmd.target_altitude - state.altitude) / 0.02;
    if (alt_change_rate > 100.0) {
        validation.vertical_command_valid = false;
        validation.validation_failure_reason = "Altitude change rate too high";
    }

    // Terrain clearance check
    double terrain_clearance = getTerrainClearance(state);
    if (terrain_clearance < 500.0 && vertical_cmd.target_altitude < state.altitude) {
        validation.vertical_command_valid = false;
        validation.validation_failure_reason = "Insufficient terrain clearance";
    }

    if (!validation.vertical_command_valid) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Convert FMS altitude to autopilot target
    double target_altitude = convertFMSAltitudeToAutopilot(
        vertical_cmd.target_altitude,
        state.altitude);

    // Engage appropriate mode
    if (lnav_enabled_ && autopilot.getActiveMode() != AutopilotMode::LNAV_VNAV) {
        autopilot.engageMode(AutopilotMode::LNAV_VNAV);
    } else if (autopilot.getActiveMode() != AutopilotMode::VNAV) {
        autopilot.engageMode(AutopilotMode::VNAV);
    }

    return StatusCode::OK;
}

void FMSAutopilotIntegration::updateNavigationMetrics(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(metrics_mutex_);

    // Get current position
    Position current_pos;
    current_pos.latitude_degrees = state.position.latitude;
    current_pos.longitude_degrees = state.position.longitude;
    current_pos.altitude_msl = state.altitude;
    current_pos.position_valid = true;

    // Get active waypoint
    FlightPlan flight_plan = fms_interface_->getActiveFlightPlan();
    if (!flight_plan.is_valid || flight_plan.waypoints.empty()) {
        return;
    }

    // Update metrics from current lateral command if available
    if (current_lateral_cmd_) {
        nav_metrics_.cross_track_error_nm = current_lateral_cmd_->cross_track_error_nm;
        nav_metrics_.along_track_error_nm = current_lateral_cmd_->distance_to_waypoint_nm;
    }

    // Calculate vertical deviation
    if (current_vertical_cmd_ && current_vertical_cmd_->guidance_valid) {
        nav_metrics_.vertical_deviation_ft =
            state.altitude - current_vertical_cmd_->target_altitude;
    }

    // Calculate distance and time to waypoint
    if (current_waypoint_index_ && *current_waypoint_index_ < flight_plan.waypoints.size()) {
        const auto& waypoint = flight_plan.waypoints[*current_waypoint_index_];

        // Simple great circle distance calculation
        double lat1 = state.position.latitude * M_PI / 180.0;
        double lon1 = state.position.longitude * M_PI / 180.0;
        double lat2 = waypoint.position.latitude_degrees * M_PI / 180.0;
        double lon2 = waypoint.position.longitude_degrees * M_PI / 180.0;
        
        double dlat = lat2 - lat1;
        double dlon = lon2 - lon1;
        
        double a = sin(dlat/2) * sin(dlat/2) +
                   cos(lat1) * cos(lat2) * sin(dlon/2) * sin(dlon/2);
        double c = 2 * atan2(sqrt(a), sqrt(1-a));
        double distance_nm = 3440.0 * c; // Earth radius in nm
        
        nav_metrics_.distance_to_waypoint_nm = distance_nm;
        nav_metrics_.time_to_waypoint_sec = 
            (state.ground_speed > 0) ? (distance_nm / state.ground_speed * 3600.0) : 0.0;
    }
    
    // RNP monitoring
    nav_metrics_.required_navigation_performance = 1.0; // Default RNP-1
    nav_metrics_.rnp_containment_assured = 
        (nav_metrics_.cross_track_error_nm < nav_metrics_.required_navigation_performance);
}

bool FMSAutopilotIntegration::checkWaypointSequencing(const AircraftState& /* state */) {
    FlightPlan flight_plan = fms_interface_->getActiveFlightPlan();
    if (!flight_plan.is_valid || !current_waypoint_index_) {
        return false;
    }

    if (*current_waypoint_index_ >= flight_plan.waypoints.size()) {
        return false;
    }

    // Check if within capture radius of current waypoint
    return nav_metrics_.distance_to_waypoint_nm < waypoint_capture_radius_nm_;
}

bool FMSAutopilotIntegration::checkFMSDataValidity() {
    // Check data age
    auto now = std::chrono::steady_clock::now();
    auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_update_time_).count();

    if (age > 1000) {
        return false;
    }

    // Check if flight plan is valid and active
    FlightPlan flight_plan = fms_interface_->getActiveFlightPlan();
    if (!flight_plan.is_valid || !flight_plan.is_active) {
        return false;
    }

    // Check if current guidance commands are valid
    if (lnav_enabled_ && current_lateral_cmd_ && !current_lateral_cmd_->guidance_valid) {
        return false;
    }
    if (vnav_enabled_ && current_vertical_cmd_ && !current_vertical_cmd_->guidance_valid) {
        return false;
    }

    return true;
}

double FMSAutopilotIntegration::convertFMSHeadingToAutopilot(
    double fms_heading,
    double current_heading) const {
    
    // Normalize headings to 0-360
    while (fms_heading < 0) fms_heading += 360.0;
    while (fms_heading >= 360.0) fms_heading -= 360.0;
    while (current_heading < 0) current_heading += 360.0;
    while (current_heading >= 360.0) current_heading -= 360.0;
    
    // Calculate shortest turn direction
    double delta = fms_heading - current_heading;
    if (delta > 180.0) delta -= 360.0;
    if (delta < -180.0) delta += 360.0;
    
    // Apply rate limiting (3 deg/sec max)
    double max_change = 3.0 * 0.02; // 3 deg/sec * 20ms
    if (std::abs(delta) > max_change) {
        delta = (delta > 0) ? max_change : -max_change;
    }
    
    return current_heading + delta;
}

double FMSAutopilotIntegration::convertFMSAltitudeToAutopilot(
    double fms_altitude,
    double current_altitude) const {
    
    // Calculate altitude change
    double delta = fms_altitude - current_altitude;
    
    // Apply rate limiting (3000 fpm max)
    double max_change = 3000.0 / 60.0 * 0.02; // 3000 fpm * 20ms in feet
    if (std::abs(delta) > max_change) {
        delta = (delta > 0) ? max_change : -max_change;
    }
    
    return current_altitude + delta;
}

FMSDataValidity FMSAutopilotIntegration::getFMSDataValidity() const {
    return fms_validity_;
}

NavigationPerformanceMetrics FMSAutopilotIntegration::getNavigationPerformance() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return nav_metrics_;
}

StatusCode FMSAutopilotIntegration::setLNAVEnabled(bool enable) {
    if (enable && fms_validity_ != FMSDataValidity::VALID) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    lnav_enabled_ = enable;
    
    if (!enable) {
        current_lateral_cmd_.reset();
    }
    
    return StatusCode::OK;
}

StatusCode FMSAutopilotIntegration::setVNAVEnabled(bool enable) {
    if (enable && fms_validity_ != FMSDataValidity::VALID) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    vnav_enabled_ = enable;
    
    if (!enable) {
        current_vertical_cmd_.reset();
    }
    
    return StatusCode::OK;
}

FMSCommandValidation FMSAutopilotIntegration::validateFMSCommands(
    const LateralGuidanceCommand& lateral_cmd,
    const VerticalGuidanceCommand& vertical_cmd,
    const AircraftState& state) {
    
    FMSCommandValidation validation;
    validation.lateral_command_valid = true;
    validation.vertical_command_valid = true;
    validation.speed_command_valid = true;
    
    // Lateral command validation
    if (std::abs(lateral_cmd.track_angle_error_deg) > 30.0) {
        validation.lateral_command_valid = false;
        validation.validation_failure_reason += "Track angle error exceeds 30 degrees; ";
    }

    // Vertical command validation
    if (std::abs(vertical_cmd.target_vertical_speed) > 6000.0) {
        validation.vertical_command_valid = false;
        validation.validation_failure_reason += "Vertical speed exceeds 6000 fpm; ";
    }

    // Altitude validation
    if (vertical_cmd.target_altitude < 0 || vertical_cmd.target_altitude > 45000.0) {
        validation.vertical_command_valid = false;
        validation.validation_failure_reason += "Altitude outside valid range; ";
    }

    // Set limits
    validation.lateral_command_limit_deg = 30.0;
    validation.vertical_command_limit_fpm = 6000.0;
    validation.speed_command_limit_kts = 350.0;
    
    return validation;
}

std::optional<FlightPlan> FMSAutopilotIntegration::getCurrentFlightPlan() const {
    FlightPlan plan = fms_interface_->getActiveFlightPlan();
    if (plan.is_valid) {
        return plan;
    }
    return std::nullopt;
}

double FMSAutopilotIntegration::getTerrainClearance(const AircraftState& state) const {
    // Query terrain database
    Position current_pos;
    current_pos.latitude_degrees = state.position.latitude;
    current_pos.longitude_degrees = state.position.longitude;
    current_pos.altitude_msl = state.altitude;
    current_pos.position_valid = true;

    Feet terrain_elevation = 0.0;
    nav_database_->getTerrainElevation(current_pos, terrain_elevation);

    // Return clearance in feet
    return state.altitude - terrain_elevation;
}

bool FMSAutopilotIntegration::isSynchronized() const {
    return synchronized_.load();
}

StatusCode FMSAutopilotIntegration::resynchronize() {
    // Reset state
    current_lateral_cmd_.reset();
    current_vertical_cmd_.reset();
    current_waypoint_index_.reset();
    
    // Re-initialize FMS connection
    auto status = fms_interface_->initialize();
    if (status != StatusCode::OK) {
        synchronized_ = false;
        return status;
    }
    
    // Get current flight plan
    FlightPlan flight_plan = fms_interface_->getActiveFlightPlan();
    if (flight_plan.is_valid && !flight_plan.waypoints.empty()) {
        current_waypoint_index_ = 0;
    }
    
    synchronized_ = true;
    return StatusCode::OK;
}

std::map<std::string, double> FMSAutopilotIntegration::getCertificationMetrics() const {
    std::map<std::string, double> metrics;
    
    metrics["guidance_update_count"] = static_cast<double>(guidance_update_count_.load());
    metrics["validation_failure_count"] = static_cast<double>(validation_failure_count_.load());
    
    if (guidance_update_count_ > 0) {
        metrics["validation_failure_rate"] = 
            static_cast<double>(validation_failure_count_) / 
            static_cast<double>(guidance_update_count_);
    }
    
    // Navigation performance
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics["avg_cross_track_error_nm"] = nav_metrics_.cross_track_error_nm;
        metrics["avg_vertical_deviation_ft"] = nav_metrics_.vertical_deviation_ft;
        metrics["rnp_containment_percentage"] = 
            nav_metrics_.rnp_containment_assured ? 100.0 : 0.0;
    }
    
    // Synchronization metrics
    metrics["synchronized"] = synchronized_ ? 1.0 : 0.0;
    metrics["fms_validity"] = static_cast<double>(fms_validity_);
    
    return metrics;
}

} // namespace ap