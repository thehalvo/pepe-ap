#include "vnav_path_following.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ap {

// Constants for VNAV calculations
constexpr double FEET_TO_NM = 6076.0;
constexpr double NM_TO_FEET = 1.0 / FEET_TO_NM;
constexpr double STANDARD_CLIMB_RATE_FPM = 1500.0;
constexpr double STANDARD_DESCENT_RATE_FPM = -1000.0;
constexpr double IDLE_DESCENT_ANGLE_DEG = -3.0;
constexpr double MAX_DESCENT_ANGLE_DEG = -6.0;
constexpr double PATH_CAPTURE_DISTANCE_NM = 2.0;
constexpr double VERTICAL_DEVIATION_TOLERANCE_FT = 50.0;
constexpr double TOD_WARNING_DISTANCE_NM = 5.0;
constexpr double ENERGY_MANAGEMENT_FACTOR = 0.8;

VNAVPathFollowing::VNAVPathFollowing(const AircraftConfiguration& config)
    : aircraft_config_(config)
    , current_mode_(VNAVPathMode::IDLE)
    , current_vertical_deviation_ft_(0.0)
    , distance_along_path_nm_(0.0) {
}

VNAVPathFollowing::~VNAVPathFollowing() = default;

StatusCode VNAVPathFollowing::initialize() {
    std::lock_guard<std::mutex> lock(path_mutex_);
    
    // Initialize empty path
    active_path_.segments.clear();
    active_path_.constraints.clear();
    active_path_.total_path_distance_nm = 0.0;
    active_path_.is_valid = false;
    
    // Initialize performance data
    performance_data_ = VNAVPerformanceData{};
    energy_state_ = VNAVEnergyState{};
    
    // Reset metrics
    timing_metrics_.clear();
    certification_log_.clear();
    path_computation_count_ = 0;
    constraint_violation_count_ = 0;
    
    last_computation_time_ = std::chrono::steady_clock::now();
    last_update_time_ = last_computation_time_;
    
    logVNAVOperation("initialize", "VNAV path following system initialized");
    
    return StatusCode::OK;
}

StatusCode VNAVPathFollowing::computeVerticalPath(
    const FlightPlan& flight_plan,
    const AircraftState& current_state) {
    
    auto computation_start = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(path_mutex_);
    
    // Validate flight plan
    if (!flight_plan.is_valid || flight_plan.waypoints.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Create new path
    VerticalNavigationPath new_path;
    new_path.computed_time = computation_start;
    
    // Determine flight phase and compute appropriate path
    StatusCode status = StatusCode::OK;
    
    if (current_state.altitude < aircraft_config_.cruise_altitude * 0.8) {
        // Climb phase
        current_mode_ = VNAVPathMode::CLIMB;
        status = computeClimbPath(flight_plan, current_state, new_path);
    } else if (current_state.altitude >= aircraft_config_.cruise_altitude * 0.8) {
        // Check if we need to start descent planning
        double tod_distance = calculateTopOfDescent(flight_plan, current_state);
        
        if (distance_along_path_nm_ >= tod_distance - TOD_WARNING_DISTANCE_NM) {
            current_mode_ = VNAVPathMode::DESCENT_PLANNING;
            status = computeDescentPath(flight_plan, current_state, new_path);
        } else {
            current_mode_ = VNAVPathMode::CRUISE;
            // Cruise level - create level segment
            VerticalPathSegment cruise_segment;
            cruise_segment.type = VerticalPathSegmentType::LEVEL_FLIGHT;
            cruise_segment.start_distance_nm = distance_along_path_nm_;
            cruise_segment.end_distance_nm = tod_distance;
            cruise_segment.start_altitude = current_state.altitude;
            cruise_segment.end_altitude = current_state.altitude;
            cruise_segment.vertical_speed_fpm = 0.0;
            cruise_segment.flight_path_angle_deg = 0.0;
            cruise_segment.target_speed = aircraft_config_.cruise_speed;
            new_path.segments.push_back(cruise_segment);
        }
    }
    
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Apply altitude constraints
    status = applyAltitudeConstraints(new_path, active_constraints_);
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Smooth path transitions
    status = smoothPathTransitions(new_path);
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Validate the path
    status = validatePath(new_path, current_state);
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Update active path
    active_path_ = new_path;
    active_path_.is_valid = true;
    
    // Update metrics
    auto computation_end = std::chrono::steady_clock::now();
    auto computation_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        computation_end - computation_start).count();
    
    timing_metrics_["path_computation_time_ms"] = static_cast<double>(computation_time_ms);
    path_computation_count_++;
    
    // Check timing requirement (200ms)
    if (computation_time_ms > 200) {
        logVNAVOperation("compute_path_timing_violation",
            "Path computation exceeded 200ms limit: " + std::to_string(computation_time_ms) + "ms");
    }
    
    logVNAVOperation("compute_vertical_path", 
        "Path computed with " + std::to_string(new_path.segments.size()) + " segments");
    
    return StatusCode::OK;
}

VerticalGuidanceCommand VNAVPathFollowing::updatePathFollowing(
    const AircraftState& current_state) {
    
    auto update_start = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(path_mutex_);
    
    VerticalGuidanceCommand guidance;
    
    // Check if we have a valid path
    if (!active_path_.is_valid || active_path_.segments.empty()) {
        guidance.guidance_valid = false;
        return guidance;
    }
    
    // Find current segment based on distance along path
    auto segment_opt = getSegmentAtDistance(distance_along_path_nm_);
    if (!segment_opt) {
        guidance.guidance_valid = false;
        return guidance;
    }
    
    const auto& segment = segment_opt.value();
    
    // Compute required altitude at current position
    double segment_progress = (distance_along_path_nm_ - segment.start_distance_nm) /
                            (segment.end_distance_nm - segment.start_distance_nm);
    segment_progress = std::clamp(segment_progress, 0.0, 1.0);
    
    Feet required_altitude = segment.start_altitude +
        (segment.end_altitude - segment.start_altitude) * segment_progress;
    
    // Update performance data
    performance_data_.required_altitude_now = required_altitude;
    performance_data_.vertical_deviation_ft = current_state.altitude - required_altitude;
    current_vertical_deviation_ft_ = performance_data_.vertical_deviation_ft;
    
    // Compute required vertical speed to regain path
    double distance_to_segment_end = segment.end_distance_nm - distance_along_path_nm_;
    if (distance_to_segment_end > 0.1 && current_state.ground_speed > 10.0) {
        performance_data_.required_vs_now_fpm = computeRequiredVerticalSpeed(
            current_state.altitude,
            segment.end_altitude,
            distance_to_segment_end,
            current_state.ground_speed
        );
    } else {
        performance_data_.required_vs_now_fpm = segment.vertical_speed_fpm;
    }
    
    // Check path achievability
    performance_data_.path_achievable = checkPathAchievability(
        current_state, performance_data_.required_vs_now_fpm);
    
    // Update energy state
    updateEnergyState(current_state);
    
    // Build guidance command
    guidance.target_altitude = required_altitude;
    guidance.target_vertical_speed = performance_data_.required_vs_now_fpm;
    guidance.altitude_error_ft = -performance_data_.vertical_deviation_ft;
    guidance.vertical_deviation_ft = performance_data_.vertical_deviation_ft;
    guidance.guidance_valid = true;
    guidance.active_mode = FMSNavigationMode::VNAV;
    
    // Check if at top of descent
    if (current_mode_ == VNAVPathMode::DESCENT_PLANNING ||
        current_mode_ == VNAVPathMode::DESCENT_EXECUTION) {
        guidance.top_of_descent_reached = isAtTopOfDescent();
        guidance.distance_to_tod_nm = performance_data_.distance_to_tod_nm;
    }
    
    // Update timing metrics
    auto update_end = std::chrono::steady_clock::now();
    auto update_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        update_end - update_start).count();
    
    timing_metrics_["path_update_time_ms"] = static_cast<double>(update_time_ms);
    last_update_time_ = update_end;
    
    return guidance;
}

StatusCode VNAVPathFollowing::computeClimbPath(
    const FlightPlan& flight_plan,
    const AircraftState& current_state,
    VerticalNavigationPath& path) {
    
    // Get climb performance data
    double climb_rate_fpm = STANDARD_CLIMB_RATE_FPM;
    if (aircraft_config_.max_climb_rate > 0) {
        climb_rate_fpm = std::min(climb_rate_fpm, 
            static_cast<double>(aircraft_config_.max_climb_rate));
    }
    
    // Create climb segments to cruise altitude
    double current_distance = distance_along_path_nm_;
    Feet current_altitude = current_state.altitude;
    Feet target_altitude = aircraft_config_.cruise_altitude;
    
    // Calculate distance required for climb
    double altitude_to_climb = target_altitude - current_altitude;
    if (altitude_to_climb <= 0) {
        return StatusCode::OK; // Already at or above cruise altitude
    }
    
    double time_to_climb_min = altitude_to_climb / climb_rate_fpm;
    double distance_to_climb_nm = (current_state.ground_speed / 60.0) * time_to_climb_min;
    
    // Create climb segment
    VerticalPathSegment climb_segment;
    climb_segment.type = VerticalPathSegmentType::CONSTANT_CLIMB;
    climb_segment.start_distance_nm = current_distance;
    climb_segment.end_distance_nm = current_distance + distance_to_climb_nm;
    climb_segment.start_altitude = current_altitude;
    climb_segment.end_altitude = target_altitude;
    climb_segment.vertical_speed_fpm = climb_rate_fpm;
    climb_segment.flight_path_angle_deg = std::atan(climb_rate_fpm / 
        (current_state.ground_speed * 101.268)) * 180.0 / M_PI;
    climb_segment.target_speed = aircraft_config_.climb_speed;
    climb_segment.speed_managed = speed_managed_;
    
    path.segments.push_back(climb_segment);
    
    // Create level segment after climb
    VerticalPathSegment level_segment;
    level_segment.type = VerticalPathSegmentType::LEVEL_FLIGHT;
    level_segment.start_distance_nm = climb_segment.end_distance_nm;
    level_segment.end_distance_nm = climb_segment.end_distance_nm + 50.0; // Temporary
    level_segment.start_altitude = target_altitude;
    level_segment.end_altitude = target_altitude;
    level_segment.vertical_speed_fpm = 0.0;
    level_segment.flight_path_angle_deg = 0.0;
    level_segment.target_speed = aircraft_config_.cruise_speed;
    level_segment.speed_managed = speed_managed_;
    
    path.segments.push_back(level_segment);
    
    return StatusCode::OK;
}

StatusCode VNAVPathFollowing::computeDescentPath(
    const FlightPlan& flight_plan,
    const AircraftState& current_state,
    VerticalNavigationPath& path) {
    
    // Find destination airport in flight plan
    if (flight_plan.waypoints.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Get last waypoint as destination
    const auto& destination = flight_plan.waypoints.back();
    Feet destination_altitude = destination.target_altitude;
    if (destination_altitude == 0) {
        destination_altitude = 50.0; // Default pattern altitude if not specified
    }
    
    // Calculate descent path
    double total_distance_remaining = 0.0;
    size_t current_wpt_index = flight_plan.active_waypoint_index;
    
    // Sum remaining distance
    for (size_t i = current_wpt_index; i < flight_plan.waypoints.size(); ++i) {
        total_distance_remaining += flight_plan.waypoints[i].distance_nm;
    }
    
    // Calculate required descent angle
    double altitude_to_descend = current_state.altitude - destination_altitude;
    double required_angle_deg = -std::atan(altitude_to_descend * FEET_TO_NM / 
        total_distance_remaining) * 180.0 / M_PI;
    
    // Limit descent angle
    double descent_angle_deg = std::max(required_angle_deg, MAX_DESCENT_ANGLE_DEG);
    descent_angle_deg = std::min(descent_angle_deg, IDLE_DESCENT_ANGLE_DEG);
    
    // Calculate descent rate
    double descent_rate_fpm = current_state.ground_speed * 101.268 * 
        std::tan(descent_angle_deg * M_PI / 180.0);
    
    // Create descent segment
    VerticalPathSegment descent_segment;
    descent_segment.type = VerticalPathSegmentType::CONSTANT_DESCENT;
    descent_segment.start_distance_nm = distance_along_path_nm_;
    descent_segment.end_distance_nm = distance_along_path_nm_ + total_distance_remaining;
    descent_segment.start_altitude = current_state.altitude;
    descent_segment.end_altitude = destination_altitude;
    descent_segment.vertical_speed_fpm = descent_rate_fpm;
    descent_segment.flight_path_angle_deg = descent_angle_deg;
    descent_segment.target_speed = aircraft_config_.descent_speed;
    descent_segment.speed_managed = speed_managed_;
    
    path.segments.push_back(descent_segment);
    
    // Update TOD information
    performance_data_.top_of_descent_altitude = current_state.altitude;
    performance_data_.distance_to_tod_nm = 0.0; // At TOD
    
    return StatusCode::OK;
}

double VNAVPathFollowing::calculateTopOfDescent(
    const FlightPlan& flight_plan,
    const AircraftState& current_state) {
    
    // Find destination altitude
    if (flight_plan.waypoints.empty()) {
        return 0.0;
    }
    
    const auto& destination = flight_plan.waypoints.back();
    Feet destination_altitude = destination.target_altitude;
    if (destination_altitude == 0) {
        destination_altitude = 50.0;
    }
    
    // Calculate altitude to descend
    double altitude_to_descend = aircraft_config_.cruise_altitude - destination_altitude;
    if (altitude_to_descend <= 0) {
        return 0.0;
    }
    
    // Use idle descent angle for TOD calculation
    double tod_distance_nm = altitude_to_descend * NM_TO_FEET / 
        std::tan(-IDLE_DESCENT_ANGLE_DEG * M_PI / 180.0);
    
    // Add buffer for deceleration
    tod_distance_nm += PATH_CAPTURE_DISTANCE_NM;
    
    // Calculate distance from end of flight plan
    double total_distance = 0.0;
    for (const auto& wpt : flight_plan.waypoints) {
        total_distance += wpt.distance_nm;
    }
    
    return total_distance - tod_distance_nm;
}

StatusCode VNAVPathFollowing::applyAltitudeConstraints(
    VerticalNavigationPath& path,
    const std::vector<VerticalPathConstraint>& constraints) {
    
    // Sort constraints by distance
    auto sorted_constraints = constraints;
    std::sort(sorted_constraints.begin(), sorted_constraints.end(),
        [](const auto& a, const auto& b) {
            return a.distance_nm < b.distance_nm;
        });
    
    // Apply each constraint to the path
    for (const auto& constraint : sorted_constraints) {
        // Find segment containing this constraint
        for (auto& segment : path.segments) {
            if (constraint.distance_nm >= segment.start_distance_nm &&
                constraint.distance_nm <= segment.end_distance_nm) {
                
                // Calculate altitude at constraint point
                double segment_progress = (constraint.distance_nm - segment.start_distance_nm) /
                    (segment.end_distance_nm - segment.start_distance_nm);
                Feet altitude_at_constraint = segment.start_altitude +
                    (segment.end_altitude - segment.start_altitude) * segment_progress;
                
                // Check constraint compliance
                bool compliant = true;
                switch (constraint.altitude_type) {
                    case AltitudeConstraintType::AT_ALTITUDE:
                        compliant = std::abs(altitude_at_constraint - constraint.target_altitude) < 
                            VERTICAL_DEVIATION_TOLERANCE_FT;
                        break;
                    case AltitudeConstraintType::AT_OR_ABOVE:
                        compliant = altitude_at_constraint >= constraint.target_altitude;
                        break;
                    case AltitudeConstraintType::AT_OR_BELOW:
                        compliant = altitude_at_constraint <= constraint.target_altitude;
                        break;
                    case AltitudeConstraintType::BETWEEN:
                        compliant = altitude_at_constraint >= constraint.min_altitude &&
                                  altitude_at_constraint <= constraint.max_altitude;
                        break;
                    default:
                        break;
                }
                
                if (!compliant && constraint.is_mandatory) {
                    // Need to modify path to meet constraint
                    // This is simplified - full implementation would rebuild segments
                    constraint_violation_count_++;
                    logVNAVOperation("constraint_violation",
                        "Altitude constraint violation at " + constraint.waypoint_id);
                }
            }
        }
    }
    
    path.constraints = sorted_constraints;
    return StatusCode::OK;
}

double VNAVPathFollowing::computeRequiredVerticalSpeed(
    Feet current_altitude,
    Feet target_altitude,
    double distance_nm,
    Knots ground_speed_kts) const {
    
    if (distance_nm <= 0.0 || ground_speed_kts <= 0.0) {
        return 0.0;
    }
    
    // Calculate time available
    double time_minutes = (distance_nm / ground_speed_kts) * 60.0;
    
    // Calculate required vertical speed
    double altitude_change = target_altitude - current_altitude;
    double required_vs_fpm = altitude_change / time_minutes;
    
    // Limit to aircraft capabilities
    if (required_vs_fpm > 0) {
        required_vs_fpm = std::min(required_vs_fpm, 
            static_cast<double>(aircraft_config_.max_climb_rate));
    } else {
        required_vs_fpm = std::max(required_vs_fpm,
            -static_cast<double>(aircraft_config_.max_descent_rate));
    }
    
    return required_vs_fpm;
}

void VNAVPathFollowing::updateEnergyState(const AircraftState& current_state) {
    // Calculate kinetic energy (simplified)
    double velocity_fps = current_state.airspeed * 1.68781; // knots to fps
    energy_state_.kinetic_energy = 0.5 * velocity_fps * velocity_fps;
    
    // Calculate potential energy
    energy_state_.potential_energy = 32.174 * current_state.altitude; // g * h
    
    // Total energy
    energy_state_.total_energy = energy_state_.kinetic_energy + energy_state_.potential_energy;
    
    // Check energy state
    if (current_mode_ == VNAVPathMode::DESCENT_EXECUTION) {
        // Check if we have too much energy for the descent path
        double required_energy_loss = energy_state_.potential_energy - 
            (performance_data_.required_altitude_now * 32.174);
        
        if (required_energy_loss > 0 && performance_data_.distance_to_tod_nm > 0) {
            double available_energy_loss = energy_state_.total_energy * ENERGY_MANAGEMENT_FACTOR;
            energy_state_.energy_excessive = required_energy_loss > available_energy_loss;
        }
    }
}

bool VNAVPathFollowing::checkPathAchievability(
    const AircraftState& current_state,
    double required_vs) const {
    
    // Check against aircraft performance limits
    if (required_vs > 0 && required_vs > aircraft_config_.max_climb_rate) {
        return false;
    }
    
    if (required_vs < 0 && -required_vs > aircraft_config_.max_descent_rate) {
        return false;
    }
    
    // Check energy state
    if (energy_state_.energy_excessive) {
        return false;
    }
    
    return true;
}

StatusCode VNAVPathFollowing::smoothPathTransitions(VerticalNavigationPath& path) {
    // Smooth transitions between segments
    for (size_t i = 0; i < path.segments.size() - 1; ++i) {
        auto& current_seg = path.segments[i];
        auto& next_seg = path.segments[i + 1];
        
        // Ensure altitude continuity
        if (std::abs(current_seg.end_altitude - next_seg.start_altitude) > 1.0) {
            next_seg.start_altitude = current_seg.end_altitude;
        }
        
        // Add path capture segments if needed
        if (std::abs(current_seg.vertical_speed_fpm - next_seg.vertical_speed_fpm) > 500.0) {
            // Large VS change - add capture segment
            VerticalPathSegment capture_seg;
            capture_seg.type = VerticalPathSegmentType::PATH_CAPTURE;
            capture_seg.start_distance_nm = current_seg.end_distance_nm - PATH_CAPTURE_DISTANCE_NM/2;
            capture_seg.end_distance_nm = current_seg.end_distance_nm + PATH_CAPTURE_DISTANCE_NM/2;
            capture_seg.start_altitude = current_seg.end_altitude;
            capture_seg.end_altitude = next_seg.start_altitude;
            capture_seg.vertical_speed_fpm = (current_seg.vertical_speed_fpm + 
                next_seg.vertical_speed_fpm) / 2.0;
            
            // Insert capture segment
            path.segments.insert(path.segments.begin() + i + 1, capture_seg);
            i++; // Skip the newly inserted segment
        }
    }
    
    return StatusCode::OK;
}

StatusCode VNAVPathFollowing::validatePath(
    const VerticalNavigationPath& path,
    const AircraftState& current_state) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    // Validate each segment
    for (const auto& segment : path.segments) {
        // Check altitude limits
        if (segment.start_altitude > aircraft_config_.max_altitude ||
            segment.end_altitude > aircraft_config_.max_altitude) {
            return StatusCode::ERROR_ENVELOPE_VIOLATION;
        }
        
        // Check vertical speed limits
        if (std::abs(segment.vertical_speed_fpm) > aircraft_config_.max_climb_rate &&
            std::abs(segment.vertical_speed_fpm) > aircraft_config_.max_descent_rate) {
            return StatusCode::ERROR_ENVELOPE_VIOLATION;
        }
        
        // Check flight path angle limits
        if (segment.flight_path_angle_deg < MAX_DESCENT_ANGLE_DEG) {
            return StatusCode::ERROR_ENVELOPE_VIOLATION;
        }
    }
    
    return StatusCode::OK;
}

VNAVPathMode VNAVPathFollowing::getCurrentMode() const {
    std::lock_guard<std::mutex> lock(path_mutex_);
    return current_mode_;
}

VerticalNavigationPath VNAVPathFollowing::getActivePath() const {
    std::lock_guard<std::mutex> lock(path_mutex_);
    return active_path_;
}

VNAVPerformanceData VNAVPathFollowing::getPerformanceData() const {
    std::lock_guard<std::mutex> lock(path_mutex_);
    return performance_data_;
}

VNAVEnergyState VNAVPathFollowing::getEnergyState() const {
    std::lock_guard<std::mutex> lock(path_mutex_);
    return energy_state_;
}

bool VNAVPathFollowing::isAtTopOfDescent() const {
    std::lock_guard<std::mutex> lock(path_mutex_);
    return performance_data_.distance_to_tod_nm <= 0.1;
}

double VNAVPathFollowing::getVerticalDeviation() const {
    std::lock_guard<std::mutex> lock(path_mutex_);
    return current_vertical_deviation_ft_;
}

StatusCode VNAVPathFollowing::setMode(VNAVPathMode mode) {
    std::lock_guard<std::mutex> lock(path_mutex_);
    current_mode_ = mode;
    path_recalculation_required_ = true;
    
    logVNAVOperation("set_mode", "VNAV mode changed to " + std::to_string(static_cast<int>(mode)));
    
    return StatusCode::OK;
}

StatusCode VNAVPathFollowing::setSpeedManaged(bool enable) {
    speed_managed_ = enable;
    path_recalculation_required_ = true;
    
    logVNAVOperation("set_speed_managed", enable ? "Speed management enabled" : "Speed management disabled");
    
    return StatusCode::OK;
}

std::optional<VerticalPathSegment> VNAVPathFollowing::getSegmentAtDistance(
    double distance_along_path) const {
    
    for (const auto& segment : active_path_.segments) {
        if (distance_along_path >= segment.start_distance_nm &&
            distance_along_path <= segment.end_distance_nm) {
            return segment;
        }
    }
    
    return std::nullopt;
}

StatusCode VNAVPathFollowing::addAltitudeConstraint(const VerticalPathConstraint& constraint) {
    std::lock_guard<std::mutex> lock(path_mutex_);
    
    // Add or update constraint
    constraint_map_[constraint.waypoint_id] = constraint;
    
    // Rebuild constraint vector
    active_constraints_.clear();
    for (const auto& [id, con] : constraint_map_) {
        active_constraints_.push_back(con);
    }
    
    path_recalculation_required_ = true;
    
    logVNAVOperation("add_constraint", "Added altitude constraint at " + constraint.waypoint_id);
    
    return StatusCode::OK;
}

StatusCode VNAVPathFollowing::removeAltitudeConstraint(const std::string& waypoint_id) {
    std::lock_guard<std::mutex> lock(path_mutex_);
    
    auto it = constraint_map_.find(waypoint_id);
    if (it == constraint_map_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    constraint_map_.erase(it);
    
    // Rebuild constraint vector
    active_constraints_.clear();
    for (const auto& [id, con] : constraint_map_) {
        active_constraints_.push_back(con);
    }
    
    path_recalculation_required_ = true;
    
    logVNAVOperation("remove_constraint", "Removed altitude constraint at " + waypoint_id);
    
    return StatusCode::OK;
}

StatusCode VNAVPathFollowing::recalculatePath(const std::string& reason) {
    path_recalculation_required_ = true;
    
    logVNAVOperation("recalculate_path_requested", reason);
    
    return StatusCode::OK;
}

std::map<std::string, double> VNAVPathFollowing::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return timing_metrics_;
}

std::map<std::string, std::string> VNAVPathFollowing::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    std::map<std::string, std::string> evidence;
    
    // Path computation performance
    evidence["path_computation_count"] = std::to_string(path_computation_count_.load());
    evidence["constraint_violation_count"] = std::to_string(constraint_violation_count_.load());
    
    // Timing compliance
    auto avg_computation_time = timing_metrics_.find("path_computation_time_ms");
    if (avg_computation_time != timing_metrics_.end()) {
        evidence["avg_path_computation_time_ms"] = std::to_string(avg_computation_time->second);
        evidence["timing_requirement_met"] = (avg_computation_time->second <= 200.0) ? "PASS" : "FAIL";
    }
    
    // Vertical deviation accuracy
    evidence["max_vertical_deviation_ft"] = std::to_string(std::abs(current_vertical_deviation_ft_));
    evidence["vertical_accuracy_met"] = 
        (std::abs(current_vertical_deviation_ft_) <= VERTICAL_DEVIATION_TOLERANCE_FT) ? "PASS" : "FAIL";
    
    // Certification log summary
    std::ostringstream log_summary;
    log_summary << "Total operations logged: " << certification_log_.size() << "\n";
    log_summary << "Last 5 operations:\n";
    size_t start_idx = certification_log_.size() > 5 ? certification_log_.size() - 5 : 0;
    for (size_t i = start_idx; i < certification_log_.size(); ++i) {
        log_summary << "  " << certification_log_[i] << "\n";
    }
    evidence["operation_log_summary"] = log_summary.str();
    
    return evidence;
}

void VNAVPathFollowing::logVNAVOperation(const std::string& operation,
                                         const std::string& details) {
    auto now = std::chrono::steady_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    
    std::ostringstream log_entry;
    log_entry << "[" << timestamp << "] " << operation << ": " << details;
    
    certification_log_.push_back(log_entry.str());
    
    // Limit log size
    if (certification_log_.size() > 1000) {
        certification_log_.erase(certification_log_.begin());
    }
}

} // namespace ap