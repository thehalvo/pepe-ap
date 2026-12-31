#include "fms_interface.h"
#include "approach_guidance.h"
#include "control_path_lock.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

// Mathematical constants for navigation calculations
static constexpr double EARTH_RADIUS_NM = 3440.065;  // Earth radius in nautical miles
static constexpr double DEG_TO_RAD = M_PI / 180.0;
static constexpr double RAD_TO_DEG = 180.0 / M_PI;

FMSInterface::FMSInterface(const AircraftConfiguration& config)
    : active_nav_mode_(FMSNavigationMode::NONE)
    , nav_database_cycle_(0)
    , aircraft_config_(config)
    , emergency_navigation_active_(false)
    , cost_index_(100.0)  // Default cost index
    , performance_optimization_enabled_(true)
{
    // Initialize current position to invalid state
    current_position_.position_valid = false;
    
    // Initialize system status
    system_status_.system_operational = false;
    system_status_.navigation_database_valid = false;
    system_status_.flight_plan_active = false;
    system_status_.gps_primary = false;
    system_status_.position_valid = false;
    
    // Initialize guidance commands to invalid state
    current_lateral_guidance_.guidance_valid = false;
    current_lateral_guidance_.active_mode = FMSNavigationMode::NONE;
    
    current_vertical_guidance_.guidance_valid = false;
    current_vertical_guidance_.active_mode = FMSNavigationMode::NONE;
    
    // Initialize timing tracking
    last_position_update_ = std::chrono::steady_clock::now();
    last_guidance_computation_ = std::chrono::steady_clock::now();
}

FMSInterface::~FMSInterface() {
    // Cleanup and ensure safe shutdown
    if (system_status_.system_operational) {
        logFMSOperation("FMS_SHUTDOWN", StatusCode::OK, "Normal shutdown");
    }
}

StatusCode FMSInterface::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    logFMSOperation("FMS_INITIALIZE", StatusCode::OK, "Starting FMS initialization");
    
    try {
        // Initialize navigation database
        initializeNavigationDatabase();
        
        // Initialize performance data
        performance_data_.cruise_speed = 250.0;  // Default cruise speed
        performance_data_.cruise_altitude = 10000.0;  // Default cruise altitude
        performance_data_.cost_index = cost_index_;
        
        // Set system as operational
        system_status_.system_operational = true;
        system_status_.gps_primary = true;  // Assume GPS is primary nav source
        
        // Initialize timing metrics
        timing_metrics_["initialization_time_ms"] = 0.0;
        timing_metrics_["guidance_computation_time_ms"] = 0.0;
        timing_metrics_["flight_plan_validation_time_ms"] = 0.0;
        timing_metrics_["position_update_time_ms"] = 0.0;
        
        logFMSOperation("FMS_INITIALIZE", StatusCode::OK, "FMS initialization completed successfully");
        return StatusCode::OK;
        
    } catch (const std::exception& e) {
        logFMSOperation("FMS_INITIALIZE", StatusCode::ERROR_GENERAL, 
                       std::string("Initialization failed: ") + e.what());
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode FMSInterface::loadFlightPlan(const FlightPlan& flight_plan) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (routeControlledExternallyUnlocked()) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    return loadFlightPlanUnlocked(flight_plan, 0);
}

StatusCode FMSInterface::loadExternalFlightPlan(
    const FlightPlan& flight_plan,
    uint16_t revision) {
    if (revision == 0) {
        return StatusCode::INVALID_PARAMETER;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_plan_is_external_) {
        const uint16_t revision_delta = static_cast<uint16_t>(
            revision - active_external_plan_revision_);
        if (revision_delta == 0 || revision_delta >= 0x8000U) {
            return StatusCode::ERROR_INVALID_STATE;
        }
    }
    return loadFlightPlanUnlocked(flight_plan, revision);
}

StatusCode FMSInterface::loadFlightPlanUnlocked(
    const FlightPlan& flight_plan,
    uint16_t external_revision) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Validate flight plan
    StatusCode validation_result = validateFlightPlan(flight_plan);
    if (validation_result != StatusCode::OK) {
        logFMSOperation("LOAD_FLIGHT_PLAN", validation_result, 
                       "Flight plan validation failed: " + flight_plan.validation_errors);
        return validation_result;
    }
    
    // Load the flight plan
    active_flight_plan_ = flight_plan;
    active_flight_plan_.is_active = true;
    active_flight_plan_.is_valid = true;
    active_flight_plan_.validation_errors.clear();
    active_flight_plan_.modification_time = std::chrono::steady_clock::now();

    active_plan_is_external_ = external_revision != 0;
    ++guidance_generation_;
    active_external_plan_revision_ = external_revision;
    external_lateral_guidance_received_ = false;
    external_vertical_guidance_received_ = false;
    external_guidance_plan_revision_ = 0;
    external_guidance_waypoint_index_ = 0;
    external_guidance_received_at_ = {};
    external_lateral_guidance_ = LateralGuidanceCommand{};
    external_vertical_guidance_ = VerticalGuidanceCommand{};
    
    // Compute vertical profile for the flight plan
    computeVerticalProfile(active_flight_plan_);
    
    // Update system status
    system_status_.flight_plan_active = true;
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["flight_plan_load_time_ms"] = duration.count();
    
    std::ostringstream log_data;
    log_data << "Flight plan loaded: " << flight_plan.flight_plan_id 
             << ", waypoints: " << flight_plan.waypoints.size()
             << ", distance: " << flight_plan.total_distance_nm << " nm";
    
    logFMSOperation("LOAD_FLIGHT_PLAN", StatusCode::OK, log_data.str());
    return StatusCode::OK;
}

StatusCode FMSInterface::configureExternalNavigationGuidance(
    bool enabled,
    std::chrono::milliseconds maximum_age) {
    if (enabled && maximum_age.count() <= 0) {
        return StatusCode::INVALID_PARAMETER;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    external_navigation_guidance_enabled_ = enabled;
    ++guidance_generation_;
    external_navigation_guidance_max_age_ = maximum_age;
    external_lateral_guidance_received_ = false;
    external_vertical_guidance_received_ = false;
    external_guidance_plan_revision_ = 0;
    external_guidance_waypoint_index_ = 0;
    external_guidance_received_at_ = {};
    external_lateral_guidance_ = LateralGuidanceCommand{};
    external_vertical_guidance_ = VerticalGuidanceCommand{};
    return StatusCode::OK;
}

StatusCode FMSInterface::publishExternalNavigationGuidance(
    const LateralGuidanceCommand& lateral,
    const VerticalGuidanceCommand& vertical,
    uint16_t plan_revision,
    uint8_t active_waypoint_index,
    std::chrono::steady_clock::time_point received_at) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool guidance_withdrawn =
        !lateral.guidance_valid && !vertical.guidance_valid;
    if (!external_navigation_guidance_enabled_ || !active_plan_is_external_ ||
        plan_revision == 0 || plan_revision != active_external_plan_revision_ ||
        active_waypoint_index >= active_flight_plan_.waypoints.size() ||
        active_waypoint_index < active_flight_plan_.active_waypoint_index ||
        active_waypoint_index > active_flight_plan_.active_waypoint_index + 1U ||
        (guidance_withdrawn &&
         active_waypoint_index != active_flight_plan_.active_waypoint_index)) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    const auto now = std::chrono::steady_clock::now();
    if (received_at <= TimePoint{} ||
        received_at > now + std::chrono::milliseconds(10) ||
        received_at < now - external_navigation_guidance_max_age_) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    if (external_guidance_received_at_ != TimePoint{} &&
        received_at <= external_guidance_received_at_) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    if (lateral.guidance_valid &&
        (!std::isfinite(lateral.target_heading) ||
         !std::isfinite(lateral.target_track) ||
         !std::isfinite(lateral.cross_track_error_nm) ||
         !std::isfinite(lateral.track_angle_error_deg) ||
         !std::isfinite(lateral.roll_steering_command_deg) ||
         !std::isfinite(lateral.distance_to_waypoint_nm) ||
         lateral.target_heading < 0.0 || lateral.target_heading >= 360.0 ||
         lateral.target_track < 0.0 || lateral.target_track >= 360.0 ||
         std::abs(lateral.cross_track_error_nm) > 5.0 ||
         std::abs(lateral.track_angle_error_deg) > 45.0 ||
         std::abs(lateral.roll_steering_command_deg) > 30.0 ||
         lateral.distance_to_waypoint_nm < 0.0 ||
         lateral.distance_to_waypoint_nm > 10000.0)) {
        return StatusCode::INVALID_DATA;
    }

    if (vertical.guidance_valid &&
        (!std::isfinite(vertical.target_altitude) ||
         !std::isfinite(vertical.target_vertical_speed) ||
         !std::isfinite(vertical.vertical_deviation_ft) ||
         !std::isfinite(vertical.flight_path_angle_deg) ||
         !std::isfinite(vertical.pitch_steering_command_deg) ||
         !std::isfinite(vertical.distance_to_tod_nm) ||
         vertical.target_altitude < -1000.0 ||
         vertical.target_altitude > 60000.0 ||
         std::abs(vertical.target_vertical_speed) > FMSValidationCriteria::MAX_VERTICAL_SPEED_FPM ||
         std::abs(vertical.vertical_deviation_ft) > 500.0 ||
         std::abs(vertical.flight_path_angle_deg) > FMSValidationCriteria::MAX_FLIGHT_PATH_ANGLE_DEG ||
         std::abs(vertical.pitch_steering_command_deg) > 15.0 ||
         vertical.distance_to_tod_nm < 0.0 ||
         vertical.distance_to_tod_nm > 10000.0)) {
        return StatusCode::INVALID_DATA;
    }

    const auto previous_approach = external_guidance_received_at_ != TimePoint{}
        ? approachGuidanceUnlocked(external_guidance_received_at_) : std::nullopt;
    const bool previous_basic_approach = previous_approach &&
        basicApproachReference(aircraft_config_, *previous_approach).has_value();
    const bool guidance_gap = previous_basic_approach &&
        received_at - previous_approach->timestamp > external_navigation_guidance_max_age_;
    const bool axis_withdrawn =
        (external_lateral_guidance_received_ && !lateral.guidance_valid) ||
        (external_vertical_guidance_received_ && !vertical.guidance_valid);

    // Commit the leg with its validated guidance. A route change needs a new revision.
    active_flight_plan_.active_waypoint_index = active_waypoint_index;
    external_lateral_guidance_ = lateral;
    external_vertical_guidance_ = vertical;
    external_lateral_guidance_.external_source = true;
    external_vertical_guidance_.external_source = true;
    external_lateral_guidance_.timestamp = received_at;
    external_vertical_guidance_.timestamp = received_at;
    external_lateral_guidance_.plan_version = activePlanVersionUnlocked();
    external_vertical_guidance_.plan_version = external_lateral_guidance_.plan_version;
    external_lateral_guidance_received_ = lateral.guidance_valid;
    external_vertical_guidance_received_ = vertical.guidance_valid;
    external_guidance_plan_revision_ = plan_revision;
    external_guidance_waypoint_index_ = active_waypoint_index;
    external_guidance_received_at_ = received_at;

    const auto current_approach = approachGuidanceUnlocked(received_at);
    const bool current_basic_approach = current_approach &&
        basicApproachReference(aircraft_config_, *current_approach).has_value();
    if (axis_withdrawn ||
        (previous_basic_approach && (!current_basic_approach || guidance_gap))) {
        ++guidance_generation_;
    }
    const auto version = activePlanVersionUnlocked();
    external_lateral_guidance_.plan_version = version;
    external_vertical_guidance_.plan_version = version;
    return StatusCode::OK;
}

StatusCode FMSInterface::invalidateExternalNavigationGuidance() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!external_navigation_guidance_enabled_) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    external_lateral_guidance_received_ = false;
    external_vertical_guidance_received_ = false;
    ++guidance_generation_;
    external_lateral_guidance_.guidance_valid = false;
    external_vertical_guidance_.guidance_valid = false;
    external_guidance_received_at_ = {};
    return StatusCode::OK;
}

bool FMSInterface::isExternalNavigationGuidanceEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return external_navigation_guidance_enabled_;
}

FlightPlan FMSInterface::getActiveFlightPlan() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_flight_plan_;
}

StatusCode FMSInterface::sampleNavigation(
    const AircraftState& state, TimePoint deadline, LateralGuidanceCommand& lateral,
    VerticalGuidanceCommand& vertical, FlightPlan& plan) {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock()) return StatusCode::ERROR_TIMEOUT;
    const auto position_status = updateCurrentPositionUnlocked(
        Position(state.position.latitude, state.position.longitude, state.position.altitude));
    if (position_status != StatusCode::OK) return position_status;
    const auto update_status = processUpdatesUnlocked(state);
    if (update_status != StatusCode::OK) return update_status;
    if (std::chrono::steady_clock::now() >= deadline) return StatusCode::ERROR_TIMEOUT;
    lateral = computeLateralGuidanceUnlocked(state);
    if (std::chrono::steady_clock::now() >= deadline) return StatusCode::ERROR_TIMEOUT;
    vertical = computeVerticalGuidanceUnlocked(state);
    if (std::chrono::steady_clock::now() >= deadline) return StatusCode::ERROR_TIMEOUT;
    plan = active_flight_plan_;
    return std::chrono::steady_clock::now() < deadline
        ? StatusCode::OK : StatusCode::ERROR_TIMEOUT;
}

std::optional<FMSPlanVersion> FMSInterface::getActivePlanVersion() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!hasActivePlanUnlocked()) {
        return std::nullopt;
    }
    return activePlanVersionUnlocked();
}

std::optional<ApproachGuidanceSample> FMSInterface::getApproachGuidance(
    bool& external_guidance_enabled) const {
    std::lock_guard<std::mutex> lock(mutex_);
    external_guidance_enabled = external_navigation_guidance_enabled_;
    return approachGuidanceUnlocked(std::chrono::steady_clock::now());
}

std::optional<ApproachGuidanceSample> FMSInterface::tryGetApproachGuidance(
    TimePoint deadline) const {
    auto lock = lockForControl(mutex_, deadline);
    if (!lock.owns_lock()) return std::nullopt;
    auto sample = approachGuidanceUnlocked(std::chrono::steady_clock::now());
    return std::chrono::steady_clock::now() < deadline ? sample : std::nullopt;
}

bool FMSInterface::isApproachGuidanceCurrent(
    const FMSPlanVersion& version,
    TimePoint sampled_at,
    TimePoint deadline) const {
    auto lock = lockForControl(mutex_, deadline);
    if (!lock.owns_lock()) return false;

    const auto now = std::chrono::steady_clock::now();
    if (sampled_at <= TimePoint{} || sampled_at > now ||
        sampled_at < now - external_navigation_guidance_max_age_ ||
        sampled_at > external_guidance_received_at_) {
        return false;
    }

    const auto latest = approachGuidanceUnlocked(now);
    return latest && latest->plan_version == version &&
           basicApproachReference(aircraft_config_, *latest).has_value() &&
           std::chrono::steady_clock::now() < deadline;
}

std::optional<ApproachGuidanceSample> FMSInterface::approachGuidanceUnlocked(
    TimePoint now) const {
    const auto timestamp = external_guidance_received_at_;
    if (!external_navigation_guidance_enabled_ ||
        !system_status_.system_operational || !system_status_.navigation_database_valid ||
        !hasActivePlanUnlocked() || timestamp > now ||
        !externalGuidanceCurrentUnlocked(FMSGuidanceAxis::LATERAL, timestamp, now) ||
        !externalGuidanceCurrentUnlocked(FMSGuidanceAxis::VERTICAL, timestamp, now)) {
        return std::nullopt;
    }

    const Waypoint& active_waypoint =
        active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];
    if (active_waypoint.type != WaypointType::RUNWAY) {
        return std::nullopt;
    }

    switch (active_waypoint.leg_type) {
        case LegType::TRACK_TO_FIX:
        case LegType::DIRECT_TO_FIX:
        case LegType::COURSE_TO_FIX:
        case LegType::ARC_TO_FIX:
        case LegType::RADIUS_TO_FIX:
        case LegType::VECTORS_TO_FINAL:
            break;
        default:
            return std::nullopt;
    }

    const auto& lateral = external_lateral_guidance_;
    const auto& vertical = external_vertical_guidance_;
    const auto version = activePlanVersionUnlocked();
    if (lateral.timestamp != timestamp || vertical.timestamp != timestamp ||
        !lateral.guidance_valid || !vertical.guidance_valid ||
        !lateral.external_source || !vertical.external_source ||
        lateral.plan_version != version || vertical.plan_version != version) {
        return std::nullopt;
    }

    return ApproachGuidanceSample{
        version, timestamp, lateral.cross_track_error_nm, lateral.track_angle_error_deg,
        vertical.vertical_deviation_ft, vertical.flight_path_angle_deg, lateral.capture_mode,
        vertical.vnav_path_mode, vertical.vnav_altitude_mode, lateral.target_heading,
        lateral.target_track, lateral.roll_steering_command_deg, vertical.target_altitude,
        vertical.target_vertical_speed, vertical.pitch_steering_command_deg};
}

bool FMSInterface::hasRequiredExternalGuidance(bool lateral, bool vertical) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!external_navigation_guidance_enabled_) {
        return true;
    }
    const auto now = std::chrono::steady_clock::now();
    return (!lateral || externalGuidanceCurrentUnlocked(
                          FMSGuidanceAxis::LATERAL, external_guidance_received_at_, now)) &&
           (!vertical || externalGuidanceCurrentUnlocked(
                           FMSGuidanceAxis::VERTICAL, external_guidance_received_at_, now));
}

bool FMSInterface::isGuidanceCurrent(
    const FMSPlanVersion& version,
    FMSGuidanceAxis axis,
    TimePoint sampled_at) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!hasActivePlanUnlocked() || version != activePlanVersionUnlocked()) {
        return false;
    }
    return !external_navigation_guidance_enabled_ ||
           externalGuidanceCurrentUnlocked(axis, sampled_at, std::chrono::steady_clock::now());
}

bool FMSInterface::externalGuidanceCurrentUnlocked(
    FMSGuidanceAxis axis, TimePoint sampled_at, TimePoint now) const {
    // A later frame on this leg must not extend the lifetime of a cached command.
    return routeControlledExternallyUnlocked() &&
           external_guidance_plan_revision_ == active_external_plan_revision_ &&
           external_guidance_waypoint_index_ == active_flight_plan_.active_waypoint_index &&
           sampled_at > TimePoint{} && sampled_at <= external_guidance_received_at_ &&
           sampled_at <= now + std::chrono::milliseconds(10) &&
           sampled_at >= now - external_navigation_guidance_max_age_ &&
           (axis == FMSGuidanceAxis::LATERAL ? external_lateral_guidance_received_
                                             : external_vertical_guidance_received_);
}

StatusCode FMSInterface::updateCurrentPosition(const Position& current_position) {
    std::lock_guard<std::mutex> lock(mutex_);
    return updateCurrentPositionUnlocked(current_position);
}

StatusCode FMSInterface::updateCurrentPositionUnlocked(const Position& current_position) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Validate position data
    if (!current_position.position_valid) {
        logFMSOperation("UPDATE_POSITION", StatusCode::ERROR_INVALID_PARAMETER, 
                       "Invalid position data provided");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check for reasonable position values
    if (std::abs(current_position.latitude_degrees) > 90.0 || 
        std::abs(current_position.longitude_degrees) > 180.0) {
        logFMSOperation("UPDATE_POSITION", StatusCode::ERROR_INVALID_PARAMETER, 
                       "Position coordinates out of valid range");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Update current position
    current_position_ = current_position;
    last_position_update_ = start_time;
    
    // Update system status
    system_status_.position_valid = true;
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    timing_metrics_["position_update_time_ms"] = duration.count() / 1000.0;
    
    return StatusCode::OK;
}

LateralGuidanceCommand FMSInterface::computeLateralGuidance(const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);
    return computeLateralGuidanceUnlocked(current_state);
}

LateralGuidanceCommand FMSInterface::computeLateralGuidanceUnlocked(const AircraftState& current_state) {
    auto start_time = std::chrono::steady_clock::now();
    
    LateralGuidanceCommand guidance;
    guidance.active_mode = active_nav_mode_ == FMSNavigationMode::NONE
                               ? FMSNavigationMode::LNAV
                               : active_nav_mode_;
    guidance.guidance_valid = false;
    guidance.timestamp = start_time;
    guidance.plan_version = activePlanVersionUnlocked();

    if (external_navigation_guidance_enabled_) {
        const bool fresh = externalGuidanceCurrentUnlocked(
            FMSGuidanceAxis::LATERAL, external_guidance_received_at_, start_time);
        guidance.external_source = true;
        guidance.timestamp = external_guidance_received_at_;
        if (fresh) {
            guidance = external_lateral_guidance_;
            guidance.active_mode = active_nav_mode_ == FMSNavigationMode::NONE
                ? FMSNavigationMode::LNAV
                : active_nav_mode_;
            if (active_flight_plan_.active_waypoint_index <
                active_flight_plan_.waypoints.size()) {
                guidance.active_waypoint_id = active_flight_plan_
                    .waypoints[active_flight_plan_.active_waypoint_index].identifier;
            }
        }
        current_lateral_guidance_ = guidance;
        return guidance;
    }

    const bool lateral_mode_available =
        active_nav_mode_ == FMSNavigationMode::NONE ||
        active_nav_mode_ == FMSNavigationMode::LNAV ||
        active_nav_mode_ == FMSNavigationMode::LNAV_VNAV ||
        active_nav_mode_ == FMSNavigationMode::APPROACH_LNAV ||
        active_nav_mode_ == FMSNavigationMode::APPROACH_VNAV;
    if (!lateral_mode_available) {
        return guidance;
    }
    
    const bool state_position_available =
        std::isfinite(current_state.position.latitude) &&
        std::isfinite(current_state.position.longitude) &&
        std::isfinite(current_state.altitude) &&
        std::abs(current_state.position.latitude) <= 90.0 &&
        std::abs(current_state.position.longitude) <= 180.0 &&
        (std::abs(current_state.position.latitude) > 1.0e-9 ||
         std::abs(current_state.position.longitude) > 1.0e-9 ||
         std::abs(current_state.altitude) > 1.0e-9);

    auto position_age = std::chrono::steady_clock::now() - last_position_update_;
    if ((!current_position_.position_valid ||
         position_age > FMSValidationCriteria::MAX_POSITION_AGE) &&
        state_position_available) {
        current_position_ = Position(current_state.position.latitude,
                                     current_state.position.longitude,
                                     current_state.altitude);
        last_position_update_ = std::chrono::steady_clock::now();
        system_status_.position_valid = true;
        position_age = std::chrono::steady_clock::now() - last_position_update_;
    }

    if (!current_position_.position_valid ||
        position_age > FMSValidationCriteria::MAX_POSITION_AGE) {
        logFMSOperation("COMPUTE_LATERAL_GUIDANCE", StatusCode::ERROR_INVALID_PARAMETER,
                       "Position data invalid or too old");
        return guidance;
    }
    
    // Check if flight plan is active
    if (!system_status_.flight_plan_active || active_flight_plan_.waypoints.empty()) {
        logFMSOperation("COMPUTE_LATERAL_GUIDANCE", StatusCode::ERROR_NOT_FOUND,
                       "No active flight plan available");
        return guidance;
    }
    
    // Get active waypoint
    if (active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size()) {
        logFMSOperation("COMPUTE_LATERAL_GUIDANCE", StatusCode::ERROR_INVALID_PARAMETER,
                       "Active waypoint index out of range");
        return guidance;
    }
    
    const Waypoint& active_waypoint = active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];
    
    {
        // Compute bearing to active waypoint
        guidance.target_heading = computeBearing(current_position_, active_waypoint.position);
        guidance.target_track = guidance.target_heading;  // Assume no wind for now
        
        // Compute distance to waypoint
        guidance.distance_to_waypoint_nm = computeDistance(current_position_, active_waypoint.position);
        
        // Compute cross-track error if we have a previous waypoint
        if (active_flight_plan_.active_waypoint_index > 0) {
            const Waypoint& previous_waypoint = 
                active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index - 1];
            guidance.cross_track_error_nm = computeCrossTrackError(
                current_position_, previous_waypoint.position, active_waypoint.position);
        } else {
            guidance.cross_track_error_nm = 0.0;
        }
        
        // Compute track angle error
        double current_track = current_state.attitude.yaw;  // Assume yaw approximates track
        guidance.track_angle_error_deg = guidance.target_track - current_track;
        
        // Normalize angle error to ±180°
        while (guidance.track_angle_error_deg > 180.0) guidance.track_angle_error_deg -= 360.0;
        while (guidance.track_angle_error_deg < -180.0) guidance.track_angle_error_deg += 360.0;
        
        // Set waypoint information
        guidance.active_waypoint_id = active_waypoint.identifier;
        
        // Validate guidance constraints
        if (std::abs(guidance.cross_track_error_nm) <= FMSValidationCriteria::MAX_CROSS_TRACK_ERROR_NM) {
            guidance.guidance_valid = true;
        } else {
            logFMSOperation("COMPUTE_LATERAL_GUIDANCE", StatusCode::LIMIT_EXCEEDED,
                           "Cross-track error exceeds maximum allowable limit");
        }
    }
    
    // Store computed guidance
    current_lateral_guidance_ = guidance;
    last_guidance_computation_ = std::chrono::steady_clock::now();
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    timing_metrics_["lateral_guidance_computation_time_ms"] = duration.count() / 1000.0;
    
    return guidance;
}

VerticalGuidanceCommand FMSInterface::computeVerticalGuidance(const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);
    return computeVerticalGuidanceUnlocked(current_state);
}

VerticalGuidanceCommand FMSInterface::computeVerticalGuidanceUnlocked(const AircraftState& current_state) {
    auto start_time = std::chrono::steady_clock::now();
    
    VerticalGuidanceCommand guidance;
    guidance.active_mode = active_nav_mode_ == FMSNavigationMode::NONE
                               ? FMSNavigationMode::VNAV
                               : active_nav_mode_;
    guidance.guidance_valid = false;
    guidance.timestamp = start_time;
    guidance.plan_version = activePlanVersionUnlocked();

    if (external_navigation_guidance_enabled_) {
        const bool fresh = externalGuidanceCurrentUnlocked(
            FMSGuidanceAxis::VERTICAL, external_guidance_received_at_, start_time);
        guidance.external_source = true;
        guidance.timestamp = external_guidance_received_at_;
        if (fresh) {
            guidance = external_vertical_guidance_;
            guidance.active_mode = active_nav_mode_ == FMSNavigationMode::NONE
                ? FMSNavigationMode::VNAV
                : active_nav_mode_;
        }
        current_vertical_guidance_ = guidance;
        return guidance;
    }

    const bool vertical_mode_available =
        active_nav_mode_ == FMSNavigationMode::NONE ||
        active_nav_mode_ == FMSNavigationMode::VNAV ||
        active_nav_mode_ == FMSNavigationMode::LNAV_VNAV ||
        active_nav_mode_ == FMSNavigationMode::APPROACH_VNAV;
    if (!vertical_mode_available) {
        return guidance;
    }
    
    // Check if flight plan is active and has vertical constraints
    if (!system_status_.flight_plan_active || active_flight_plan_.waypoints.empty()) {
        return guidance;
    }
    
    // Get active waypoint
    if (active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size()) {
        return guidance;
    }
    
    const Waypoint& active_waypoint = active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];
    
    {
        // Set target altitude from waypoint constraint
        if (active_waypoint.altitude_constraint) {
            guidance.target_altitude = active_waypoint.target_altitude;
            guidance.altitude_error_ft = guidance.target_altitude - current_state.altitude;
            
            // Compute target vertical speed based on distance and altitude error
            double distance_to_waypoint = computeDistance(current_position_, active_waypoint.position);
            if (distance_to_waypoint > 0.1 && current_state.airspeed > 0.0) {
                double time_to_waypoint_min = (distance_to_waypoint / (current_state.airspeed / 60.0));
                if (time_to_waypoint_min > 0.1) {
                    guidance.target_vertical_speed = guidance.altitude_error_ft / time_to_waypoint_min;
                }
            }
            
            // Limit vertical speed to reasonable values
            guidance.target_vertical_speed = std::max(-3000.0, 
                std::min(3000.0, guidance.target_vertical_speed));
            
            guidance.guidance_valid = std::isfinite(guidance.target_altitude) &&
                                      std::isfinite(guidance.altitude_error_ft);
        }
    }
    
    // Store computed guidance
    current_vertical_guidance_ = guidance;
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    timing_metrics_["vertical_guidance_computation_time_ms"] = duration.count() / 1000.0;
    
    return guidance;
}

StatusCode FMSInterface::activateNavigationMode(FMSNavigationMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Validate that we have required data for the mode
    if ((mode == FMSNavigationMode::LNAV || mode == FMSNavigationMode::LNAV_VNAV) && 
        !system_status_.flight_plan_active) {
        logFMSOperation("ACTIVATE_NAV_MODE", StatusCode::ERROR_NOT_FOUND,
                       "Cannot activate LNAV without active flight plan");
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    if (!current_position_.position_valid) {
        logFMSOperation("ACTIVATE_NAV_MODE", StatusCode::ERROR_INVALID_PARAMETER,
                       "Cannot activate navigation mode without valid position");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    active_nav_mode_ = mode;
    
    std::string mode_str;
    switch (mode) {
        case FMSNavigationMode::LNAV: mode_str = "LNAV"; break;
        case FMSNavigationMode::VNAV: mode_str = "VNAV"; break;
        case FMSNavigationMode::LNAV_VNAV: mode_str = "LNAV_VNAV"; break;
        case FMSNavigationMode::APPROACH_LNAV: mode_str = "APPROACH_LNAV"; break;
        case FMSNavigationMode::APPROACH_VNAV: mode_str = "APPROACH_VNAV"; break;
        default: mode_str = "NONE"; break;
    }
    
    logFMSOperation("ACTIVATE_NAV_MODE", StatusCode::OK, "Activated mode: " + mode_str);
    return StatusCode::OK;
}

StatusCode FMSInterface::deactivateNavigationMode(FMSNavigationMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (active_nav_mode_ == mode) {
        active_nav_mode_ = FMSNavigationMode::NONE;
        
        // Invalidate guidance
        current_lateral_guidance_.guidance_valid = false;
        current_vertical_guidance_.guidance_valid = false;
        
        logFMSOperation("DEACTIVATE_NAV_MODE", StatusCode::OK, "Navigation mode deactivated");
    }
    
    return StatusCode::OK;
}

bool FMSInterface::isNavigationModeActive(FMSNavigationMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_nav_mode_ == mode;
}

Waypoint FMSInterface::getActiveWaypoint() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!system_status_.flight_plan_active || 
        active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size()) {
        return Waypoint{};  // Return empty waypoint
    }
    
    return active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];
}

StatusCode FMSInterface::proceedToNextWaypoint() {
    std::lock_guard<std::mutex> lock(mutex_);

    return proceedToNextWaypointUnlocked();
}

StatusCode FMSInterface::proceedToNextWaypointUnlocked() {
    
    if (!system_status_.flight_plan_active) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    if (routeControlledExternallyUnlocked()) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    if (active_flight_plan_.active_waypoint_index + 1 >= active_flight_plan_.waypoints.size()) {
        logFMSOperation("PROCEED_NEXT_WAYPOINT", StatusCode::ERROR_NOT_FOUND,
                       "No more waypoints in flight plan");
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    active_flight_plan_.active_waypoint_index++;
    
    std::ostringstream log_data;
    log_data << "Proceeded to waypoint " << active_flight_plan_.active_waypoint_index 
             << ": " << active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index].identifier;
    
    logFMSOperation("PROCEED_NEXT_WAYPOINT", StatusCode::OK, log_data.str());
    return StatusCode::OK;
}

StatusCode FMSInterface::validateFlightPlan(const FlightPlan& flight_plan) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Check basic flight plan validity
    if (flight_plan.waypoints.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    if (flight_plan.waypoints.size() > FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Validate waypoint sequence
    StatusCode sequence_result = validateWaypointSequence(flight_plan.waypoints);
    if (sequence_result != StatusCode::OK) {
        return sequence_result;
    }
    
    // Validate individual waypoints
    for (const auto& waypoint : flight_plan.waypoints) {
        StatusCode waypoint_result = validateWaypoint(waypoint);
        if (waypoint_result != StatusCode::OK) {
            return waypoint_result;
        }
    }
    
    // Calculate timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    timing_metrics_["flight_plan_validation_time_ms"] = duration.count();
    
    return StatusCode::OK;
}

FMSStatus FMSInterface::getFMSStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return system_status_;
}

PerformanceData FMSInterface::getPerformanceData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return performance_data_;
}

StatusCode FMSInterface::processUpdates(const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);
    return processUpdatesUnlocked(current_state);
}

StatusCode FMSInterface::processUpdatesUnlocked(const AircraftState& current_state) {
    // Update waypoint estimates
    updateWaypointEstimates(current_state);
    
    // Check for waypoint sequencing
    if (!routeControlledExternallyUnlocked() &&
        current_position_.position_valid && checkWaypointSequencing(current_position_)) {
        proceedToNextWaypointUnlocked();
    }
    
    // Update performance data
    performance_data_.distance_to_destination_nm = 0.0;
    if (system_status_.flight_plan_active && 
        active_flight_plan_.active_waypoint_index < active_flight_plan_.waypoints.size()) {
        
        // Calculate remaining distance
        for (size_t i = active_flight_plan_.active_waypoint_index; 
             i < active_flight_plan_.waypoints.size(); ++i) {
            if (i == active_flight_plan_.active_waypoint_index) {
                performance_data_.distance_to_destination_nm += 
                    computeDistance(current_position_, active_flight_plan_.waypoints[i].position);
            } else {
                performance_data_.distance_to_destination_nm += 
                    active_flight_plan_.waypoints[i].distance_nm;
            }
        }
        
        // Estimate time to destination
        if (current_state.airspeed > 0) {
            double time_hours = performance_data_.distance_to_destination_nm / current_state.airspeed;
            performance_data_.time_to_destination = 
                std::chrono::milliseconds(static_cast<int64_t>(time_hours * 3600000));
        }
    }
    
    return StatusCode::OK;
}

std::map<std::string, double> FMSInterface::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timing_metrics_;
}

double FMSInterface::getCrossTrackError() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_lateral_guidance_.cross_track_error_nm;
}

double FMSInterface::getAlongTrackDistance() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_lateral_guidance_.distance_to_waypoint_nm;
}

// Private method implementations

double FMSInterface::computeDistance(const Position& pos1, const Position& pos2) const {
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

double FMSInterface::computeBearing(const Position& from_pos, const Position& to_pos) const {
    double lat1_rad = from_pos.latitude_degrees * DEG_TO_RAD;
    double lon1_rad = from_pos.longitude_degrees * DEG_TO_RAD;
    double lat2_rad = to_pos.latitude_degrees * DEG_TO_RAD;
    double lon2_rad = to_pos.longitude_degrees * DEG_TO_RAD;
    
    double dlon = lon2_rad - lon1_rad;
    
    double y = std::sin(dlon) * std::cos(lat2_rad);
    double x = std::cos(lat1_rad) * std::sin(lat2_rad) - 
               std::sin(lat1_rad) * std::cos(lat2_rad) * std::cos(dlon);
    
    double bearing_rad = std::atan2(y, x);
    double bearing_deg = bearing_rad * RAD_TO_DEG;
    
    // Normalize to 0-360°
    while (bearing_deg < 0) bearing_deg += 360.0;
    while (bearing_deg >= 360.0) bearing_deg -= 360.0;
    
    return bearing_deg;
}

double FMSInterface::computeCrossTrackError(const Position& aircraft_pos, 
                                           const Position& leg_start, 
                                           const Position& leg_end) const {
    
    double bearing_start_to_aircraft = computeBearing(leg_start, aircraft_pos);
    double bearing_start_to_end = computeBearing(leg_start, leg_end);
    double distance_start_to_aircraft = computeDistance(leg_start, aircraft_pos);
    
    double angle_diff = bearing_start_to_aircraft - bearing_start_to_end;
    while (angle_diff > 180.0) angle_diff -= 360.0;
    while (angle_diff < -180.0) angle_diff += 360.0;
    
    return distance_start_to_aircraft * std::sin(angle_diff * DEG_TO_RAD);
}

StatusCode FMSInterface::validateWaypoint(const Waypoint& waypoint) {
    // Check identifier
    if (waypoint.identifier.empty() || waypoint.identifier.length() > 5) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check position validity
    if (!waypoint.position.position_valid) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check position coordinates
    if (std::abs(waypoint.position.latitude_degrees) > 90.0 || 
        std::abs(waypoint.position.longitude_degrees) > 180.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check altitude constraints if present
    if (waypoint.altitude_constraint) {
        if (waypoint.target_altitude < -1000.0 || waypoint.target_altitude > 60000.0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }
    
    // Check speed constraints if present
    if (waypoint.speed_constraint) {
        if (waypoint.target_speed < 50.0 || waypoint.target_speed > 500.0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }
    
    return StatusCode::OK;
}

StatusCode FMSInterface::validateWaypointSequence(const std::vector<Waypoint>& waypoints) {
    for (size_t i = 1; i < waypoints.size(); ++i) {
        double distance = computeDistance(waypoints[i-1].position, waypoints[i].position);
        if (distance < FMSValidationCriteria::MIN_WAYPOINT_DISTANCE_NM) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }
    return StatusCode::OK;
}

void FMSInterface::updateWaypointEstimates(const AircraftState& current_state) {
    if (!system_status_.flight_plan_active || !current_position_.position_valid) {
        return;
    }
    
    for (size_t i = active_flight_plan_.active_waypoint_index; 
         i < active_flight_plan_.waypoints.size(); ++i) {
        
        Waypoint& waypoint = active_flight_plan_.waypoints[i];
        
        if (i == active_flight_plan_.active_waypoint_index) {
            waypoint.distance_nm = computeDistance(current_position_, waypoint.position);
        }
        
        // Update ETA if we have valid airspeed
        if (current_state.airspeed > 0 && waypoint.distance_nm > 0) {
            double time_hours = waypoint.distance_nm / current_state.airspeed;
            auto time_duration = std::chrono::milliseconds(static_cast<int64_t>(time_hours * 3600000));
            waypoint.eta = std::chrono::steady_clock::now() + time_duration;
        }
    }
}

bool FMSInterface::checkWaypointSequencing(const Position& current_pos) {
    if (!system_status_.flight_plan_active || 
        active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size()) {
        return false;
    }
    
    const Waypoint& active_waypoint = active_flight_plan_.waypoints[active_flight_plan_.active_waypoint_index];
    double distance_to_waypoint = computeDistance(current_pos, active_waypoint.position);
    
    // Sequence to next waypoint if within 0.1 nm
    return distance_to_waypoint < 0.1;
}

void FMSInterface::initializeNavigationDatabase() {
    // Initialize with current date for database expiry
    nav_database_expiry_ = std::chrono::steady_clock::now() + std::chrono::hours(24 * 28); // 28 days
    nav_database_cycle_ = 1;  // Default cycle
    system_status_.navigation_database_valid = true;
    system_status_.database_cycle = nav_database_cycle_;
}

void FMSInterface::computeVerticalProfile(FlightPlan& flight_plan) {
    // Simple vertical profile computation
    // In a real implementation, this would consider aircraft performance,
    // winds, temperature, and regulatory constraints
    
    for (auto& waypoint : flight_plan.waypoints) {
        if (!waypoint.altitude_constraint) {
            // Set default cruise altitude if no constraint
            waypoint.target_altitude = performance_data_.cruise_altitude;
            waypoint.altitude_constraint = false;  // Keep as advisory
        }
    }
}

void FMSInterface::logFMSOperation(const std::string& operation, 
                                  StatusCode result, 
                                  const std::string& additional_data) {
    std::ostringstream log_entry;
    log_entry << std::fixed << std::setprecision(3);
    
    auto now = std::chrono::steady_clock::now();
    auto time_since_epoch = now.time_since_epoch();
    auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(time_since_epoch).count();
    
    log_entry << "[" << milliseconds << "] FMS_" << operation << ": ";
    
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

// FMSIntegrationManager implementation

FMSIntegrationManager::FMSIntegrationManager(std::shared_ptr<FMSInterface> fms_interface)
    : fms_interface_(fms_interface) {
}

StatusCode FMSIntegrationManager::initialize() {
    if (!fms_interface_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    return StatusCode::OK;
}

StatusCode FMSIntegrationManager::processIntegration(const AircraftState& current_state, 
                                                    AutopilotMode active_ap_mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!fms_interface_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Process FMS updates
    StatusCode update_result = fms_interface_->processUpdates(current_state);
    if (update_result != StatusCode::OK) {
        return update_result;
    }
    
    FMSNavigationMode requested_mode = FMSNavigationMode::NONE;
    switch (active_ap_mode) {
        case AutopilotMode::LNAV:
        case AutopilotMode::HEADING_HOLD:
            requested_mode = FMSNavigationMode::LNAV;
            break;
        case AutopilotMode::VNAV:
        case AutopilotMode::ALTITUDE_HOLD:
            requested_mode = FMSNavigationMode::VNAV;
            break;
        case AutopilotMode::LNAV_VNAV:
            requested_mode = FMSNavigationMode::LNAV_VNAV;
            break;
        case AutopilotMode::APPROACH_LNAV:
            requested_mode = FMSNavigationMode::APPROACH_LNAV;
            break;
        case AutopilotMode::APPROACH_VNAV:
            requested_mode = FMSNavigationMode::APPROACH_VNAV;
            break;
        default:
            break;
    }

    if (requested_mode != FMSNavigationMode::NONE) {
        const FMSStatus status = fms_interface_->getFMSStatus();
        if (status.flight_plan_active && status.position_valid) {
            const StatusCode mode_result = fms_interface_->activateNavigationMode(requested_mode);
            if (mode_result != StatusCode::OK) {
                return mode_result;
            }
        }

        if (requested_mode == FMSNavigationMode::LNAV ||
            requested_mode == FMSNavigationMode::APPROACH_LNAV) {
            fms_interface_->computeLateralGuidance(current_state);
        } else if (requested_mode == FMSNavigationMode::VNAV ||
                   requested_mode == FMSNavigationMode::APPROACH_VNAV) {
            fms_interface_->computeVerticalGuidance(current_state);
        } else {
            fms_interface_->computeLateralGuidance(current_state);
            fms_interface_->computeVerticalGuidance(current_state);
        }
    }
    
    return StatusCode::OK;
}

double FMSIntegrationManager::getFMSTarget(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!fms_interface_) {
        return 0.0;
    }
    
    AircraftState guidance_state{};
    switch (mode) {
        case AutopilotMode::LNAV:
        case AutopilotMode::HEADING_HOLD:
        case AutopilotMode::APPROACH_LNAV: {
            const LateralGuidanceCommand guidance =
                fms_interface_->computeLateralGuidance(guidance_state);
            return guidance.guidance_valid ? guidance.target_heading : 0.0;
        }
        case AutopilotMode::VNAV:
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::APPROACH_VNAV: {
            const VerticalGuidanceCommand guidance =
                fms_interface_->computeVerticalGuidance(guidance_state);
            return guidance.guidance_valid ? guidance.target_altitude : 0.0;
        }
        case AutopilotMode::LNAV_VNAV: {
            const LateralGuidanceCommand guidance =
                fms_interface_->computeLateralGuidance(guidance_state);
            return guidance.guidance_valid ? guidance.target_heading : 0.0;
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
    if (!status.system_operational || !status.flight_plan_active ||
        !status.position_valid) {
        return false;
    }
    
    switch (mode) {
        case AutopilotMode::LNAV:
        case AutopilotMode::HEADING_HOLD:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::VNAV:
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::APPROACH_VNAV:
        case AutopilotMode::LNAV_VNAV:
            return true;
        default:
            return false;
    }
}

} // namespace ap
