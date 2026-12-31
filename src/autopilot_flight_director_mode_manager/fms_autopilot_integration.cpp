#include "fms_autopilot_integration.h"
#include "autopilot_flight_director.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <limits>

namespace ap {

namespace {

bool isValidAircraftPosition(const AircraftState& state) {
    return std::isfinite(state.position.latitude) &&
           std::isfinite(state.position.longitude) &&
           std::isfinite(state.altitude) &&
           std::abs(state.position.latitude) <= 90.0 &&
           std::abs(state.position.longitude) <= 180.0;
}

bool isFMSLateralMode(AutopilotMode mode) noexcept {
    switch (mode) {
        case AutopilotMode::NAVIGATION:
        case AutopilotMode::LNAV:
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
            return true;
        default:
            return false;
    }
}

bool isFMSVerticalMode(AutopilotMode mode) noexcept {
    switch (mode) {
        case AutopilotMode::VNAV:
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::APPROACH_VNAV:
            return true;
        default:
            return false;
    }
}

bool fmsModeMatchesEnabledGuidance(
    AutopilotMode mode,
    bool lnav_enabled,
    bool vnav_enabled) noexcept {
    switch (mode) {
        case AutopilotMode::NAVIGATION:
        case AutopilotMode::LNAV:
        case AutopilotMode::APPROACH_LNAV:
            return lnav_enabled && !vnav_enabled;
        case AutopilotMode::VNAV:
            return vnav_enabled && !lnav_enabled;
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::APPROACH_VNAV:
            return lnav_enabled && vnav_enabled;
        default:
            return false;
    }
}

FMSNavigationMode navigationModeFor(
    AutopilotMode mode,
    bool lnav_enabled,
    bool vnav_enabled) noexcept {
    switch (mode) {
        case AutopilotMode::APPROACH_LNAV:
            return FMSNavigationMode::APPROACH_LNAV;
        case AutopilotMode::APPROACH_VNAV:
            return FMSNavigationMode::APPROACH_VNAV;
        case AutopilotMode::LNAV_VNAV:
            return FMSNavigationMode::LNAV_VNAV;
        case AutopilotMode::LNAV:
        case AutopilotMode::NAVIGATION:
            return FMSNavigationMode::LNAV;
        case AutopilotMode::VNAV:
            return FMSNavigationMode::VNAV;
        default:
            break;
    }

    if (lnav_enabled && vnav_enabled) {
        return FMSNavigationMode::LNAV_VNAV;
    }
    if (lnav_enabled) {
        return FMSNavigationMode::LNAV;
    }
    if (vnav_enabled) {
        return FMSNavigationMode::VNAV;
    }
    return FMSNavigationMode::NONE;
}

bool isFiniteLateralGuidance(const LateralGuidanceCommand& command) {
    return command.guidance_valid &&
           std::isfinite(command.target_heading) &&
           std::isfinite(command.target_track) &&
           std::isfinite(command.cross_track_error_nm) &&
           std::isfinite(command.track_angle_error_deg);
}

bool isFiniteVerticalGuidance(const VerticalGuidanceCommand& command) {
    return command.guidance_valid &&
           std::isfinite(command.target_altitude) &&
           std::isfinite(command.target_vertical_speed) &&
           std::isfinite(command.altitude_error_ft) &&
           std::isfinite(command.vertical_deviation_ft);
}

constexpr double EARTH_RADIUS_NM = 3440.065;
constexpr double DEG_TO_RAD = M_PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / M_PI;

}

FMSAutopilotIntegration::FMSAutopilotIntegration(
    std::shared_ptr<FMSInterface> fms,
    std::shared_ptr<NavigationDatabaseManager> nav_db)
    : fms_interface_(fms)
    , nav_database_(nav_db)
    , fms_validity_(FMSDataValidity::INITIALIZING)
    , nav_metrics_{} {
}

FMSAutopilotIntegration::~FMSAutopilotIntegration() {
}

void FMSAutopilotIntegration::clearGuidanceState() {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    current_lateral_cmd_.reset();
    current_vertical_cmd_.reset();
    nav_metrics_ = NavigationPerformanceMetrics{};
}

StatusCode FMSAutopilotIntegration::initialize() {
    if (!fms_interface_ || !nav_database_) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Initialize FMS interface
    auto status = fms_interface_->initialize();
    if (status != StatusCode::OK) {
        fms_validity_.store(FMSDataValidity::FAILED);
        return status;
    }
    
    // Initialize navigation database
    status = nav_database_->initialize();
    if (status != StatusCode::OK) {
        fms_validity_.store(FMSDataValidity::FAILED);
        synchronized_.store(false);
        return status;
    }

    clearGuidanceState();
    fms_validity_.store(FMSDataValidity::VALID);
    synchronized_.store(true);
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

StatusCode FMSAutopilotIntegration::updateGuidance(
    const AircraftState& state,
    AutopilotFlightDirector& autopilot) {

    if (!fms_interface_ || !nav_database_) {
        clearGuidanceState();
        synchronized_.store(false);
        fms_validity_.store(FMSDataValidity::FAILED);
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (!checkFMSDataValidity()) {
        clearGuidanceState();
        fms_validity_.store(FMSDataValidity::INVALID);
        synchronized_.store(false);
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (!isValidAircraftPosition(state)) {
        clearGuidanceState();
        fms_validity_.store(FMSDataValidity::INVALID);
        synchronized_.store(false);
        return StatusCode::INVALID_DATA;
    }

    const Position current_position(
        state.position.latitude,
        state.position.longitude,
        state.altitude,
        true);
    const StatusCode position_status =
        fms_interface_->updateCurrentPosition(current_position);
    if (position_status != StatusCode::OK) {
        clearGuidanceState();
        fms_validity_.store(FMSDataValidity::INVALID);
        synchronized_.store(false);
        return position_status;
    }

    const StatusCode update_status = fms_interface_->processUpdates(state);
    if (update_status != StatusCode::OK) {
        clearGuidanceState();
        fms_validity_.store(FMSDataValidity::INVALID);
        synchronized_.store(false);
        validation_failure_count_++;
        return update_status;
    }

    const bool lnav_enabled = lnav_enabled_.load();
    const bool vnav_enabled = vnav_enabled_.load();

    if (lnav_enabled || vnav_enabled) {
        AutopilotMode desired_mode = AutopilotMode::NONE;
        const AutopilotMode active_mode = autopilot.getActiveMode();

        if (fmsModeMatchesEnabledGuidance(
                active_mode, lnav_enabled, vnav_enabled)) {
            desired_mode = active_mode;
        } else if (fms_interface_->isExternalNavigationGuidanceEnabled()) {
            // An incoming route update cannot undo a pilot selection or disconnect.
            clearGuidanceState();
            synchronized_.store(false);
            return StatusCode::ERROR_INVALID_STATE;
        } else if (lnav_enabled && vnav_enabled) {
            desired_mode = active_mode == AutopilotMode::APPROACH_LNAV
                ? AutopilotMode::APPROACH_VNAV
                : AutopilotMode::LNAV_VNAV;
        } else if (lnav_enabled) {
            desired_mode = AutopilotMode::LNAV;
        } else {
            desired_mode = AutopilotMode::VNAV;
        }

        StatusCode mode_status = StatusCode::OK;
        AutopilotMode current_mode = active_mode;
        if (desired_mode == AutopilotMode::LNAV_VNAV) {
            if (current_mode != AutopilotMode::LNAV &&
                current_mode != AutopilotMode::VNAV &&
                current_mode != AutopilotMode::LNAV_VNAV) {
                mode_status = autopilot.engageMode(AutopilotMode::LNAV);
                current_mode = autopilot.getActiveMode();
            }
            if (mode_status == StatusCode::OK &&
                current_mode != AutopilotMode::LNAV_VNAV) {
                mode_status = autopilot.engageMode(AutopilotMode::LNAV_VNAV);
            }
        } else if (desired_mode != AutopilotMode::NONE &&
                   current_mode != desired_mode) {
            mode_status = autopilot.engageMode(desired_mode);
        }

        if (mode_status != StatusCode::OK) {
            clearGuidanceState();
            fms_validity_.store(FMSDataValidity::INVALID);
            synchronized_.store(false);
            validation_failure_count_++;
            return mode_status;
        }

        const FMSNavigationMode navigation_mode = navigationModeFor(
            autopilot.getActiveMode(), lnav_enabled, vnav_enabled);
        if (navigation_mode != FMSNavigationMode::NONE) {
            const StatusCode navigation_status =
                fms_interface_->activateNavigationMode(navigation_mode);
            if (navigation_status != StatusCode::OK) {
                clearGuidanceState();
                fms_validity_.store(FMSDataValidity::INVALID);
                synchronized_.store(false);
                validation_failure_count_++;
                return navigation_status;
            }
        }
    } else {
        clearGuidanceState();
    }

    StatusCode lateral_status = StatusCode::OK;
    if (lnav_enabled) {
        lateral_status = processLateralGuidance(state, autopilot);
    }

    StatusCode vertical_status = StatusCode::OK;
    if (vnav_enabled) {
        vertical_status = processVerticalGuidance(state, autopilot);
    }

    updateNavigationMetrics(state);

    const bool synchronized =
        (lateral_status == StatusCode::OK || !lnav_enabled) &&
        (vertical_status == StatusCode::OK || !vnav_enabled);
    synchronized_.store(synchronized);
    if (!synchronized) {
        validation_failure_count_++;
    }

    if (!lnav_enabled && !vnav_enabled) {
        fms_validity_.store(FMSDataValidity::VALID);
    } else if (synchronized) {
        fms_validity_.store(FMSDataValidity::VALID);
    } else if ((lnav_enabled && lateral_status == StatusCode::OK) ||
               (vnav_enabled && vertical_status == StatusCode::OK)) {
        fms_validity_.store(FMSDataValidity::PARTIAL_VALID);
    } else {
        fms_validity_.store(FMSDataValidity::INVALID);
    }
    guidance_update_count_++;
    last_update_time_ = std::chrono::steady_clock::now();

    if (lateral_status != StatusCode::OK) {
        return lateral_status;
    }
    return vertical_status;
}

StatusCode FMSAutopilotIntegration::processLateralGuidance(
    const AircraftState& state,
    AutopilotFlightDirector& autopilot) {

    LateralGuidanceCommand lateral_cmd = fms_interface_->computeLateralGuidance(state);
    if (!isFiniteLateralGuidance(lateral_cmd)) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_lateral_cmd_.reset();
        return StatusCode::INVALID_DATA;
    }

    if (std::abs(lateral_cmd.cross_track_error_nm) >
        FMSValidationCriteria::MAX_CROSS_TRACK_ERROR_NM ||
        std::abs(lateral_cmd.track_angle_error_deg) > 180.0) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_lateral_cmd_.reset();
        return StatusCode::LIMIT_EXCEEDED;
    }

    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_lateral_cmd_ = lateral_cmd;
    }

    const double target_heading = convertFMSHeadingToAutopilot(
        lateral_cmd.target_heading,
        state.attitude.yaw);
    const AutopilotMode active_mode = autopilot.getActiveMode();
    // Coupled modes store altitude as their primary target. Keep heading separate.
    const AutopilotMode target_mode =
        isFMSLateralMode(active_mode) && !isFMSVerticalMode(active_mode)
            ? active_mode : AutopilotMode::LNAV;
    if (lnav_enabled_.load()) {
        ModeTarget target;
        target.value = target_heading;
        target.source = ModeTargetSource::FMS;
        target.timestamp = lateral_cmd.external_source
            ? lateral_cmd.timestamp : state.timestamp;
        target.fms_plan_version = lateral_cmd.plan_version;
        const StatusCode target_status = autopilot.setModeTarget(target_mode, target);
        if (target_status != StatusCode::OK) {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            current_lateral_cmd_.reset();
            return target_status;
        }
    }

    return StatusCode::OK;
}

StatusCode FMSAutopilotIntegration::processVerticalGuidance(
    const AircraftState& state,
    AutopilotFlightDirector& autopilot) {

    VerticalGuidanceCommand vertical_cmd = fms_interface_->computeVerticalGuidance(state);
    if (!isFiniteVerticalGuidance(vertical_cmd)) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_vertical_cmd_.reset();
        return StatusCode::INVALID_DATA;
    }

    if (std::abs(vertical_cmd.target_vertical_speed) > 6000.0 ||
        vertical_cmd.target_altitude < 0.0 ||
        vertical_cmd.target_altitude > 45000.0) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_vertical_cmd_.reset();
        return StatusCode::LIMIT_EXCEEDED;
    }

    double terrain_clearance = getTerrainClearance(state);
    if (terrain_clearance < 500.0 &&
        vertical_cmd.target_altitude < state.altitude) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_vertical_cmd_.reset();
        return StatusCode::LIMIT_EXCEEDED;
    }

    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_vertical_cmd_ = vertical_cmd;
    }

    const double target_altitude = convertFMSAltitudeToAutopilot(
        vertical_cmd.target_altitude,
        state.altitude);
    const AutopilotMode active_mode = autopilot.getActiveMode();
    const AutopilotMode target_mode = isFMSVerticalMode(active_mode)
        ? active_mode : AutopilotMode::VNAV;
    if (vnav_enabled_.load()) {
        ModeTarget target;
        target.value = target_altitude;
        target.source = ModeTargetSource::FMS;
        target.timestamp = vertical_cmd.external_source
            ? vertical_cmd.timestamp : state.timestamp;
        target.fms_plan_version = vertical_cmd.plan_version;
        const StatusCode target_status = autopilot.setModeTarget(target_mode, target);
        if (target_status != StatusCode::OK) {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            current_vertical_cmd_.reset();
            return target_status;
        }
    }

    return StatusCode::OK;
}

void FMSAutopilotIntegration::updateNavigationMetrics(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(metrics_mutex_);

    nav_metrics_ = NavigationPerformanceMetrics{};
    const auto version = fms_interface_->getActivePlanVersion();
    if (!version ||
        (current_lateral_cmd_ && current_lateral_cmd_->plan_version != version) ||
        (current_vertical_cmd_ && current_vertical_cmd_->plan_version != version)) {
        return;
    }

    if (current_lateral_cmd_) {
        nav_metrics_.cross_track_error_nm = current_lateral_cmd_->cross_track_error_nm;
        nav_metrics_.along_track_error_nm =
            current_lateral_cmd_->distance_to_waypoint_nm;
        nav_metrics_.distance_to_waypoint_nm =
            current_lateral_cmd_->distance_to_waypoint_nm;
    }

    if (current_vertical_cmd_ && current_vertical_cmd_->guidance_valid) {
        nav_metrics_.vertical_deviation_ft =
            current_vertical_cmd_->vertical_deviation_ft;
    }

    if (!current_lateral_cmd_) {
        const auto waypoint = fms_interface_->getActiveWaypoint();
        Position current_position(
            state.position.latitude,
            state.position.longitude,
            state.altitude,
            true);
        nav_metrics_.distance_to_waypoint_nm =
            computeDistance(current_position, waypoint.position);
    }

    const double ground_speed = state.ground_speed > 0.0
        ? state.ground_speed : state.airspeed;
    nav_metrics_.time_to_waypoint_sec = ground_speed > 0.0
        ? nav_metrics_.distance_to_waypoint_nm / ground_speed * 3600.0
        : 0.0;
    nav_metrics_.required_navigation_performance = 1.0;
    nav_metrics_.rnp_containment_assured =
        std::abs(nav_metrics_.cross_track_error_nm) <=
        nav_metrics_.required_navigation_performance;
}

bool FMSAutopilotIntegration::checkWaypointSequencing(const AircraftState& /* state */) {
    FlightPlan flight_plan = fms_interface_->getActiveFlightPlan();
    if (!flight_plan.is_valid || !flight_plan.is_active ||
        flight_plan.waypoints.empty() ||
        flight_plan.active_waypoint_index >= flight_plan.waypoints.size()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return nav_metrics_.distance_to_waypoint_nm < waypoint_capture_radius_nm_;
}

bool FMSAutopilotIntegration::checkFMSDataValidity() {
    if (!fms_interface_ || !nav_database_) {
        return false;
    }

    const FMSStatus fms_status = fms_interface_->getFMSStatus();
    if (!fms_status.system_operational ||
        !fms_status.navigation_database_valid) {
        return false;
    }

    return fms_interface_->getActivePlanVersion().has_value();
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
    
    double target_heading = current_heading + delta;
    while (target_heading < 0.0) {
        target_heading += 360.0;
    }
    while (target_heading >= 360.0) {
        target_heading -= 360.0;
    }
    return target_heading;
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
    return fms_validity_.load();
}

NavigationPerformanceMetrics FMSAutopilotIntegration::getNavigationPerformance() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return nav_metrics_;
}

StatusCode FMSAutopilotIntegration::setLNAVEnabled(bool enable) {
    if (enable) {
        if (!checkFMSDataValidity()) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        fms_validity_.store(FMSDataValidity::VALID);
    }
    
    lnav_enabled_.store(enable);

    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        if (!enable) {
            current_lateral_cmd_.reset();
        }
    }

    if (!enable && !vnav_enabled_.load() && fms_interface_) {
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::LNAV);
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::VNAV);
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::LNAV_VNAV);
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::APPROACH_LNAV);
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::APPROACH_VNAV);
    }

    return StatusCode::OK;
}

StatusCode FMSAutopilotIntegration::setVNAVEnabled(bool enable) {
    if (enable) {
        if (!checkFMSDataValidity()) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        fms_validity_.store(FMSDataValidity::VALID);
    }

    vnav_enabled_.store(enable);

    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        if (!enable) {
            current_vertical_cmd_.reset();
        }
    }

    if (!enable && !lnav_enabled_.load() && fms_interface_) {
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::LNAV);
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::VNAV);
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::LNAV_VNAV);
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::APPROACH_LNAV);
        fms_interface_->deactivateNavigationMode(FMSNavigationMode::APPROACH_VNAV);
    }

    return StatusCode::OK;
}

std::optional<LateralGuidanceCommand>
FMSAutopilotIntegration::getCurrentLateralGuidance() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    if (current_lateral_cmd_ && current_lateral_cmd_->plan_version &&
        !isGuidanceCurrent(*current_lateral_cmd_->plan_version,
                           FMSGuidanceAxis::LATERAL, current_lateral_cmd_->timestamp)) {
        return std::nullopt;
    }
    return current_lateral_cmd_;
}

std::optional<VerticalGuidanceCommand>
FMSAutopilotIntegration::getCurrentVerticalGuidance() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    if (current_vertical_cmd_ && current_vertical_cmd_->plan_version &&
        !isGuidanceCurrent(*current_vertical_cmd_->plan_version,
                           FMSGuidanceAxis::VERTICAL, current_vertical_cmd_->timestamp)) {
        return std::nullopt;
    }
    return current_vertical_cmd_;
}

std::optional<FMSPlanVersion>
FMSAutopilotIntegration::getActivePlanVersion() const {
    return fms_interface_ ? fms_interface_->getActivePlanVersion() : std::nullopt;
}

std::optional<ApproachGuidanceSample>
FMSAutopilotIntegration::getApproachGuidance(bool& external_enabled) const {
    if (!fms_interface_) {
        external_enabled = true;
        return std::nullopt;
    }
    // Acquisition precedes mode selection, so the enabled LNAV and VNAV
    // command caches cannot establish capture.
    const auto sample = fms_interface_->getApproachGuidance(external_enabled);
    return getFMSDataValidity() == FMSDataValidity::VALID ? sample : std::nullopt;
}

bool FMSAutopilotIntegration::hasRequiredExternalGuidance(bool lateral, bool vertical) const {
    return fms_interface_ && fms_interface_->hasRequiredExternalGuidance(lateral, vertical);
}

bool FMSAutopilotIntegration::isGuidanceCurrent(
    const FMSPlanVersion& version,
    FMSGuidanceAxis axis,
    TimePoint sampled_at) const {
    return fms_interface_ && fms_interface_->isGuidanceCurrent(version, axis, sampled_at);
}

bool FMSAutopilotIntegration::isLNAVEnabled() const noexcept {
    return lnav_enabled_.load();
}

bool FMSAutopilotIntegration::isVNAVEnabled() const noexcept {
    return vnav_enabled_.load();
}

FMSCommandValidation FMSAutopilotIntegration::validateFMSCommands(
    const LateralGuidanceCommand& lateral_cmd,
    const VerticalGuidanceCommand& vertical_cmd,
    const AircraftState& state) {
    
    FMSCommandValidation validation;
    validation.lateral_command_valid = true;
    validation.vertical_command_valid = true;
    validation.speed_command_valid = true;
    
    if (!isFiniteLateralGuidance(lateral_cmd) ||
        !std::isfinite(state.attitude.yaw) ||
        std::abs(lateral_cmd.cross_track_error_nm) >
            FMSValidationCriteria::MAX_CROSS_TRACK_ERROR_NM ||
        std::abs(lateral_cmd.track_angle_error_deg) > 180.0) {
        validation.lateral_command_valid = false;
        validation.validation_failure_reason += "Lateral guidance is invalid; ";
    }

    if (!isFiniteVerticalGuidance(vertical_cmd) ||
        std::abs(vertical_cmd.target_vertical_speed) > 6000.0) {
        validation.vertical_command_valid = false;
        validation.validation_failure_reason += "Vertical guidance is invalid; ";
    }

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
    if (!fms_interface_) {
        return std::nullopt;
    }

    FlightPlan plan = fms_interface_->getActiveFlightPlan();
    if (plan.is_valid && plan.is_active && !plan.waypoints.empty()) {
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

    if (!nav_database_) {
        return -std::numeric_limits<double>::infinity();
    }

    Feet terrain_elevation = 0.0;
    if (nav_database_->getTerrainElevation(current_pos, terrain_elevation) !=
        StatusCode::OK) {
        return -std::numeric_limits<double>::infinity();
    }

    // Return clearance in feet
    return state.altitude - terrain_elevation;
}

bool FMSAutopilotIntegration::isSynchronized() const {
    return synchronized_.load();
}

StatusCode FMSAutopilotIntegration::resynchronize() {
    if (!fms_interface_ || !nav_database_) {
        synchronized_.store(false);
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_lateral_cmd_.reset();
        current_vertical_cmd_.reset();
        current_waypoint_index_.reset();
    }
    
    // Re-initialize FMS connection
    auto status = fms_interface_->initialize();
    if (status != StatusCode::OK) {
        synchronized_.store(false);
        fms_validity_.store(FMSDataValidity::FAILED);
        return status;
    }
    
    // Get current flight plan
    FlightPlan flight_plan = fms_interface_->getActiveFlightPlan();
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        if (flight_plan.is_valid && flight_plan.is_active &&
            !flight_plan.waypoints.empty()) {
            current_waypoint_index_ = flight_plan.active_waypoint_index;
        }
    }

    fms_validity_.store(FMSDataValidity::VALID);
    synchronized_.store(true);
    last_update_time_ = std::chrono::steady_clock::now();
    return StatusCode::OK;
}

double FMSAutopilotIntegration::computeDistance(
    const Position& pos1,
    const Position& pos2) const {
    const double latitude_one = pos1.latitude_degrees * DEG_TO_RAD;
    const double longitude_one = pos1.longitude_degrees * DEG_TO_RAD;
    const double latitude_two = pos2.latitude_degrees * DEG_TO_RAD;
    const double longitude_two = pos2.longitude_degrees * DEG_TO_RAD;
    const double delta_latitude = latitude_two - latitude_one;
    const double delta_longitude = longitude_two - longitude_one;

    const double haversine =
        std::sin(delta_latitude * 0.5) *
            std::sin(delta_latitude * 0.5) +
        std::cos(latitude_one) * std::cos(latitude_two) *
            std::sin(delta_longitude * 0.5) *
            std::sin(delta_longitude * 0.5);
    const double central_angle = 2.0 * std::atan2(
        std::sqrt(std::clamp(haversine, 0.0, 1.0)),
        std::sqrt(std::clamp(1.0 - haversine, 0.0, 1.0)));
    return EARTH_RADIUS_NM * central_angle;
}

double FMSAutopilotIntegration::computeBearing(
    const Position& from_pos,
    const Position& to_pos) const {
    const double latitude_one = from_pos.latitude_degrees * DEG_TO_RAD;
    const double longitude_one = from_pos.longitude_degrees * DEG_TO_RAD;
    const double latitude_two = to_pos.latitude_degrees * DEG_TO_RAD;
    const double longitude_two = to_pos.longitude_degrees * DEG_TO_RAD;
    const double delta_longitude = longitude_two - longitude_one;

    const double y = std::sin(delta_longitude) * std::cos(latitude_two);
    const double x = std::cos(latitude_one) * std::sin(latitude_two) -
        std::sin(latitude_one) * std::cos(latitude_two) *
            std::cos(delta_longitude);
    double bearing = std::atan2(y, x) * RAD_TO_DEG;
    bearing = std::fmod(bearing + 360.0, 360.0);
    if (bearing < 0.0) {
        bearing += 360.0;
    }
    return bearing;
}

double FMSAutopilotIntegration::computeCrossTrackError(
    const Position& aircraft_pos,
    const Position& leg_start,
    const Position& leg_end) const {
    const double leg_distance = computeDistance(leg_start, leg_end);
    if (leg_distance < 0.01) {
        return 0.0;
    }

    const double leg_bearing = computeBearing(leg_start, leg_end);
    const double aircraft_bearing = computeBearing(leg_start, aircraft_pos);
    const double bearing_difference =
        (aircraft_bearing - leg_bearing) * DEG_TO_RAD;
    const double distance_from_start =
        computeDistance(leg_start, aircraft_pos);
    const double sine_term = std::sin(distance_from_start / EARTH_RADIUS_NM) *
        std::sin(bearing_difference);
    return std::asin(std::clamp(sine_term, -1.0, 1.0)) * EARTH_RADIUS_NM;
}

std::map<std::string, double> FMSAutopilotIntegration::getCertificationMetrics() const {
    std::map<std::string, double> metrics;
    
    metrics["guidance_update_count"] = static_cast<double>(guidance_update_count_.load());
    metrics["validation_failure_count"] = static_cast<double>(validation_failure_count_.load());

    const uint32_t guidance_update_count = guidance_update_count_.load();
    const uint32_t validation_failure_count = validation_failure_count_.load();
    if (guidance_update_count > 0) {
        metrics["validation_failure_rate"] = 
            static_cast<double>(validation_failure_count) /
            static_cast<double>(guidance_update_count);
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
    metrics["synchronized"] = synchronized_.load() ? 1.0 : 0.0;
    metrics["fms_validity"] = static_cast<double>(fms_validity_.load());
    
    return metrics;
}

} // namespace ap
