#include "fms_interface.h"
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>

namespace ap {

StatusCode FMSInterface::insertWaypoint(const Waypoint& waypoint, uint32_t insert_index) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (routeControlledExternallyUnlocked()) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (!active_flight_plan_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (insert_index > active_flight_plan_.waypoints.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    const StatusCode validation = validateWaypoint(waypoint);
    if (validation != StatusCode::OK) {
        return validation;
    }

    active_flight_plan_.waypoints.insert(
        active_flight_plan_.waypoints.begin() + insert_index, waypoint);
    if (insert_index <= active_flight_plan_.active_waypoint_index) {
        ++active_flight_plan_.active_waypoint_index;
    }
    computeVerticalProfile(active_flight_plan_);
    active_flight_plan_.modification_time = std::chrono::steady_clock::now();
    logFMSOperation("INSERT_WAYPOINT", StatusCode::OK, waypoint.identifier);
    return StatusCode::OK;
}

StatusCode FMSInterface::deleteWaypoint(uint32_t waypoint_index) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (routeControlledExternallyUnlocked()) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (!active_flight_plan_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (waypoint_index >= active_flight_plan_.waypoints.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (waypoint_index == active_flight_plan_.active_waypoint_index) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    const std::string deleted_identifier =
        active_flight_plan_.waypoints[waypoint_index].identifier;
    active_flight_plan_.waypoints.erase(
        active_flight_plan_.waypoints.begin() + waypoint_index);
    if (waypoint_index < active_flight_plan_.active_waypoint_index) {
        --active_flight_plan_.active_waypoint_index;
    }
    computeVerticalProfile(active_flight_plan_);
    active_flight_plan_.modification_time = std::chrono::steady_clock::now();
    logFMSOperation("DELETE_WAYPOINT", StatusCode::OK, deleted_identifier);
    return StatusCode::OK;
}

StatusCode FMSInterface::updateNavigationDatabase(
    const std::string& database_path, uint32_t cycle_number) {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ifstream database_file(database_path);
    if (!database_file.good()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    nav_database_path_ = database_path;
    nav_database_cycle_ = cycle_number;
    nav_database_expiry_ = std::chrono::steady_clock::now() +
                           std::chrono::hours(28 * 24);
    system_status_.navigation_database_valid = true;
    system_status_.database_cycle = cycle_number;
    system_status_.database_expiry = nav_database_expiry_;
    logFMSOperation("UPDATE_NAV_DATABASE", StatusCode::OK,
                    std::to_string(cycle_number));
    return StatusCode::OK;
}

StatusCode FMSInterface::validateNavigationDatabase() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (nav_database_path_.empty() || nav_database_cycle_ == 0) {
        system_status_.navigation_database_valid = false;
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (std::chrono::steady_clock::now() > nav_database_expiry_) {
        system_status_.navigation_database_valid = false;
        return StatusCode::ERROR_DATA_STALE;
    }

    system_status_.navigation_database_valid = true;
    return StatusCode::OK;
}

std::map<std::string, std::string> FMSInterface::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);

    const auto metric = [this](const std::string& name) {
        const auto iterator = timing_metrics_.find(name);
        return iterator == timing_metrics_.end() ? std::string("0") :
               std::to_string(iterator->second);
    };

    return {
        {"system_operational", system_status_.system_operational ? "true" : "false"},
        {"nav_database_valid", system_status_.navigation_database_valid ? "true" : "false"},
        {"nav_database_cycle", std::to_string(nav_database_cycle_)},
        {"avg_guidance_computation_ms", metric("guidance_computation_time_ms")},
        {"avg_waypoint_sequencing_ms", metric("waypoint_sequencing_time_ms")},
        {"total_operations", std::to_string(certification_log_.size())},
        {"active_flight_plan", active_flight_plan_.is_active ? "true" : "false"},
        {"active_nav_mode", std::to_string(static_cast<int>(active_nav_mode_))}
    };
}

StatusCode FMSInterface::activateEmergencyNavigation(const std::string& emergency_airport) {
    if (emergency_airport.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    Position fallback_position;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!system_status_.system_operational) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        fallback_position = current_position_;
        if (!fallback_position.position_valid && !active_flight_plan_.waypoints.empty()) {
            fallback_position = active_flight_plan_.waypoints.front().position;
        }
    }

    if (!fallback_position.position_valid) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    Waypoint emergency_waypoint;
    emergency_waypoint.identifier = emergency_airport;
    emergency_waypoint.position = fallback_position;
    emergency_waypoint.type = WaypointType::AIRPORT;
    emergency_waypoint.leg_type = LegType::DIRECT_TO_FIX;

    FlightPlan emergency_plan;
    emergency_plan.flight_plan_id = "EMERGENCY_" + emergency_airport;
    emergency_plan.waypoints.push_back(emergency_waypoint);
    emergency_plan.departure_airport = "CURRENT_POSITION";
    emergency_plan.arrival_airport = emergency_airport;
    emergency_plan.active_waypoint_index = 0;

    const StatusCode result = loadFlightPlan(emergency_plan);
    if (result == StatusCode::OK) {
        std::lock_guard<std::mutex> lock(mutex_);
        emergency_navigation_active_ = true;
        emergency_target_ = emergency_airport;
        logFMSOperation("EMERGENCY_NAVIGATION", StatusCode::OK, emergency_airport);
    }
    return result;
}

StatusCode FMSInterface::activateDirectToNavigation(const Waypoint& target_waypoint) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (routeControlledExternallyUnlocked()) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (!active_flight_plan_.is_active ||
        active_flight_plan_.active_waypoint_index >= active_flight_plan_.waypoints.size()) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    const StatusCode validation = validateWaypoint(target_waypoint);
    if (validation != StatusCode::OK) {
        return validation;
    }

    for (size_t index = active_flight_plan_.active_waypoint_index;
         index < active_flight_plan_.waypoints.size(); ++index) {
        if (active_flight_plan_.waypoints[index].identifier == target_waypoint.identifier) {
            active_flight_plan_.active_waypoint_index = static_cast<uint32_t>(index);
            active_flight_plan_.modification_time = std::chrono::steady_clock::now();
            logFMSOperation("DIRECT_TO", StatusCode::OK, target_waypoint.identifier);
            return StatusCode::OK;
        }
    }

    const size_t insert_index = active_flight_plan_.active_waypoint_index + 1;
    active_flight_plan_.waypoints.insert(
        active_flight_plan_.waypoints.begin() + insert_index, target_waypoint);
    active_flight_plan_.active_waypoint_index = static_cast<uint32_t>(insert_index);
    computeVerticalProfile(active_flight_plan_);
    active_flight_plan_.modification_time = std::chrono::steady_clock::now();
    logFMSOperation("DIRECT_TO", StatusCode::OK, target_waypoint.identifier);
    return StatusCode::OK;
}

bool FMSInterface::isFlightPlanModificationAllowed(FlightPhase current_phase) const {
    switch (current_phase) {
        case FlightPhase::TAKEOFF_ROLL:
        case FlightPhase::LANDING:
        case FlightPhase::EMERGENCY:
            return false;
        default:
            return true;
    }
}

StatusCode FMSIntegrationManager::validateFMSGuidance(
    const LateralGuidanceCommand& lateral_guidance,
    const VerticalGuidanceCommand& vertical_guidance,
    const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fms_interface_) {
        std::cerr << "[FMS] Guidance validation requested without an FMS interface" << std::endl;
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (!std::isfinite(current_state.airspeed) ||
        !std::isfinite(current_state.altitude)) {
        std::cerr << "[FMS] Guidance validation rejected nonfinite aircraft state" << std::endl;
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (lateral_guidance.guidance_valid &&
        lateral_guidance.active_mode != FMSNavigationMode::NONE &&
        (!std::isfinite(lateral_guidance.cross_track_error_nm) ||
         std::abs(lateral_guidance.cross_track_error_nm) >
             FMSValidationCriteria::MAX_CROSS_TRACK_ERROR_NM)) {
        std::cerr << "[FMS] Guidance validation rejected lateral guidance" << std::endl;
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (vertical_guidance.guidance_valid &&
        vertical_guidance.active_mode != FMSNavigationMode::NONE &&
        (!std::isfinite(vertical_guidance.vertical_deviation_ft) ||
         std::abs(vertical_guidance.vertical_deviation_ft) >
             FMSValidationCriteria::MAX_ALTITUDE_DEVIATION_FT)) {
        std::cerr << "[FMS] Guidance validation rejected vertical guidance" << std::endl;
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    return StatusCode::OK;
}

}
