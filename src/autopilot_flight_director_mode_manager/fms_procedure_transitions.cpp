#include "fms_interface.h"
#include "autopilot_flight_director.h"
#include "mode_command_structure.h"
#include <iostream>
#include <algorithm>

namespace ap {

/**
 * @brief FMS Procedure Transition Manager
 *
 * Manages transitions between different flight procedures:
 * - SID (Standard Instrument Departure)
 * - STAR (Standard Terminal Arrival Route)
 * - Approach procedures (ILS, RNAV, VOR, etc.)
 * - Missed approach procedures
 *
 * Implements DO-178C compliant procedure sequencing and validation
 *
 * DAL: B (hazardous failure condition)
 */
class FMSProcedureTransitionManager {
public:
    /**
     * @brief Procedure types
     */
    enum class ProcedureType : uint8_t {
        NONE = 0,
        SID,          // Standard Instrument Departure
        ENROUTE,      // Enroute phase
        STAR,         // Standard Terminal Arrival Route
        APPROACH,     // Approach procedure
        MISSED        // Missed approach
    };

    /**
     * @brief Procedure transition state
     */
    struct ProcedureTransitionState {
        ProcedureType current_procedure;
        ProcedureType next_procedure;
        std::string current_procedure_name;
        std::string next_procedure_name;
        bool transition_in_progress;
        bool transition_armed;
        std::chrono::steady_clock::time_point transition_start_time;
        double transition_distance_nm;
        std::string transition_waypoint_id;
        bool pilot_confirmation_required;
    };

    /**
     * @brief Constructor
     * @param fms_interface FMS interface
     * @param autopilot Autopilot flight director
     */
    FMSProcedureTransitionManager(
        std::shared_ptr<FMSInterface> fms_interface,
        AutopilotFlightDirector& autopilot)
        : fms_interface_(fms_interface),
          autopilot_(autopilot) {

        // Initialize state
        transition_state_.current_procedure = ProcedureType::NONE;
        transition_state_.next_procedure = ProcedureType::NONE;
        transition_state_.transition_in_progress = false;
        transition_state_.transition_armed = false;
        transition_state_.pilot_confirmation_required = false;
    }

    /**
     * @brief Update procedure transitions
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode updateProcedureTransitions(const AircraftState& state) {
        if (!fms_interface_) {
            return StatusCode::NULL_POINTER;
        }

        // Get current flight plan
        FlightPlan flight_plan = fms_interface_->getActiveFlightPlan();
        if (!flight_plan.is_active) {
            return StatusCode::ERROR_INVALID_STATE;
        }

        // Determine current procedure from waypoint
        ProcedureType current_proc = determineProcedureFromWaypoint(
            flight_plan, flight_plan.active_waypoint_index);

        // Check if procedure has changed
        if (current_proc != transition_state_.current_procedure) {
            // Initiate procedure transition
            return initiateProcedureTransition(current_proc, state, flight_plan);
        }

        // Check for armed transitions
        if (transition_state_.transition_armed) {
            return checkArmedTransition(state, flight_plan);
        }

        // Monitor current procedure
        return monitorCurrentProcedure(state, flight_plan);
    }

    /**
     * @brief Get current procedure transition state
     * @return Procedure transition state
     */
    ProcedureTransitionState getTransitionState() const {
        return transition_state_;
    }

    /**
     * @brief Handle SID (Standard Instrument Departure) procedure
     * @param state Current aircraft state
     * @param sid_name SID procedure name
     * @return Status code
     */
    StatusCode executeSIDProcedure(
        const AircraftState& state,
        const std::string& sid_name) {

        std::cout << "Executing SID procedure: " << sid_name << std::endl;

        // SID-specific mode settings
        if (state.altitude < 1000.0) {
            // Initial climb - wings level, positive pitch
            autopilot_.setModeTarget(
                AutopilotMode::CLIMB,
                2000.0,
                ModeTargetSource::FMS,
                state.timestamp);
        } else {
            // Enable LNAV for lateral navigation
            autopilot_.requestModeEngagement(AutopilotMode::LNAV);

            // Enable VNAV for vertical navigation if altitude constraints exist
            if (hasAltitudeConstraints(sid_name)) {
                autopilot_.requestModeEngagement(AutopilotMode::VNAV);
            }
        }

        // Monitor SID constraints
        return monitorSIDConstraints(state, sid_name);
    }

    /**
     * @brief Handle STAR (Standard Terminal Arrival Route) procedure
     * @param state Current aircraft state
     * @param star_name STAR procedure name
     * @return Status code
     */
    StatusCode executeSTARProcedure(
        const AircraftState& state,
        const std::string& star_name) {

        std::cout << "Executing STAR procedure: " << star_name << std::endl;

        // STAR typically involves descent and speed restrictions
        autopilot_.requestModeEngagement(AutopilotMode::VNAV);

        // Ensure LNAV is active for lateral path
        if (autopilot_.getActiveMode() != AutopilotMode::LNAV_VNAV) {
            autopilot_.requestModeEngagement(AutopilotMode::LNAV);
        }

        // Check for speed restrictions
        double star_speed_limit = getSTARSpeedLimit(star_name, state.altitude);
        if (state.airspeed > star_speed_limit + 10.0) {
            // Alert pilot to reduce speed
            std::cout << "STAR speed restriction: " << star_speed_limit << " kts" << std::endl;
        }

        return StatusCode::OK;
    }

    /**
     * @brief Handle approach procedure
     * @param state Current aircraft state
     * @param approach_type Type of approach
     * @param runway_id Target runway
     * @return Status code
     */
    StatusCode executeApproachProcedure(
        const AircraftState& state,
        ApproachModeCommand::ApproachType approach_type,
        const std::string& runway_id) {

        std::cout << "Executing approach to runway: " << runway_id << std::endl;

        // Configure autopilot for approach
        switch (approach_type) {
            case ApproachModeCommand::ApproachType::ILS:
                return configureILSApproach(state, runway_id);

            case ApproachModeCommand::ApproachType::RNAV:
                return configureRNAVApproach(state, runway_id);

            case ApproachModeCommand::ApproachType::VOR:
                return configureVORApproach(state, runway_id);

            case ApproachModeCommand::ApproachType::VISUAL:
                return configureVisualApproach(state, runway_id);

            case ApproachModeCommand::ApproachType::CIRCLING:
                return configureCirclingApproach(state, runway_id);

            default:
                return StatusCode::INVALID_PARAMETER;
        }
    }

    /**
     * @brief Arm approach mode
     * @param approach_waypoint_id Waypoint where approach begins
     * @return Status code
     */
    StatusCode armApproachMode(const std::string& approach_waypoint_id) {
        transition_state_.next_procedure = ProcedureType::APPROACH;
        transition_state_.transition_armed = true;
        transition_state_.transition_waypoint_id = approach_waypoint_id;

        std::cout << "Approach armed at waypoint: " << approach_waypoint_id << std::endl;

        // Arm approach modes in autopilot
        autopilot_.armMode(AutopilotMode::APPROACH);

        return StatusCode::OK;
    }

private:
    /**
     * @brief Determine procedure type from waypoint
     * @param flight_plan Active flight plan
     * @param waypoint_index Current waypoint index
     * @return Procedure type
     */
    ProcedureType determineProcedureFromWaypoint(
        const FlightPlan& flight_plan,
        size_t waypoint_index) {

        if (waypoint_index >= flight_plan.waypoints.size()) {
            return ProcedureType::NONE;
        }

        const Waypoint& wpt = flight_plan.waypoints[waypoint_index];

        // Check procedure name
        if (!wpt.procedure_name.empty()) {
            if (wpt.procedure_name.find("SID") != std::string::npos) {
                return ProcedureType::SID;
            } else if (wpt.procedure_name.find("STAR") != std::string::npos) {
                return ProcedureType::STAR;
            } else if (wpt.procedure_name.find("APP") != std::string::npos ||
                      wpt.procedure_name.find("ILS") != std::string::npos ||
                      wpt.procedure_name.find("RNAV") != std::string::npos) {
                return ProcedureType::APPROACH;
            } else if (wpt.procedure_name.find("MISS") != std::string::npos) {
                return ProcedureType::MISSED;
            }
        }

        // Check waypoint type
        switch (wpt.type) {
            case WaypointType::RUNWAY:
                // Near runway typically means approach
                return ProcedureType::APPROACH;

            case WaypointType::MISSED_APPROACH:
                return ProcedureType::MISSED;

            default:
                // Default to enroute
                return ProcedureType::ENROUTE;
        }
    }

    /**
     * @brief Initiate procedure transition
     * @param new_procedure New procedure type
     * @param state Current aircraft state
     * @param flight_plan Active flight plan
     * @return Status code
     */
    StatusCode initiateProcedureTransition(
        ProcedureType new_procedure,
        const AircraftState& state,
        const FlightPlan& flight_plan) {

        std::cout << "Initiating transition from "
                  << procedureTypeToString(transition_state_.current_procedure)
                  << " to " << procedureTypeToString(new_procedure) << std::endl;

        // Record transition start
        transition_state_.next_procedure = new_procedure;
        transition_state_.transition_in_progress = true;
        transition_state_.transition_start_time = std::chrono::steady_clock::now();

        // Get procedure name from waypoint
        if (flight_plan.active_waypoint_index < flight_plan.waypoints.size()) {
            transition_state_.next_procedure_name =
                flight_plan.waypoints[flight_plan.active_waypoint_index].procedure_name;
        }

        // Execute transition based on procedure types
        StatusCode result = StatusCode::OK;

        switch (new_procedure) {
            case ProcedureType::SID:
                result = transitionToSID(state);
                break;

            case ProcedureType::STAR:
                result = transitionToSTAR(state);
                break;

            case ProcedureType::APPROACH:
                result = transitionToApproach(state);
                break;

            case ProcedureType::MISSED:
                result = transitionToMissedApproach(state);
                break;

            case ProcedureType::ENROUTE:
                result = transitionToEnroute(state);
                break;

            default:
                break;
        }

        if (result == StatusCode::OK) {
            // Complete transition
            transition_state_.current_procedure = new_procedure;
            transition_state_.current_procedure_name = transition_state_.next_procedure_name;
            transition_state_.transition_in_progress = false;
        }

        return result;
    }

    /**
     * @brief Transition to SID procedure
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode transitionToSID(const AircraftState& state) {
        // SID is typically engaged shortly after takeoff
        if (state.altitude < 50.0) {
            return StatusCode::ERROR_INVALID_STATE; // Too low for SID
        }

        // Enable appropriate modes
        if (state.altitude < 400.0) {
            // Initial climb out
            autopilot_.engageMode(AutopilotMode::CLIMB);
        } else {
            // Normal SID navigation
            autopilot_.engageMode(AutopilotMode::LNAV);
        }

        return StatusCode::OK;
    }

    /**
     * @brief Transition to STAR procedure
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode transitionToSTAR(const AircraftState& state) {
        // STAR typically begins descent phase
        std::cout << "Transitioning to STAR procedure" << std::endl;

        // Ensure VNAV is active for descent management
        if (autopilot_.getActiveMode() != AutopilotMode::VNAV &&
            autopilot_.getActiveMode() != AutopilotMode::LNAV_VNAV) {
            autopilot_.engageMode(AutopilotMode::VNAV);
        }

        return StatusCode::OK;
    }

    /**
     * @brief Transition to approach procedure
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode transitionToApproach(const AircraftState& state) {
        // Approach transition requires specific configuration
        std::cout << "Transitioning to approach procedure" << std::endl;

        // Check altitude for approach
        if (state.altitude > 10000.0) {
            std::cout << "Warning: High altitude for approach transition" << std::endl;
        }

        // Switch to approach-specific modes
        if (fms_interface_->isNavigationModeActive(FMSNavigationMode::LNAV)) {
            autopilot_.engageMode(AutopilotMode::APPROACH_LNAV);
        }

        if (fms_interface_->isNavigationModeActive(FMSNavigationMode::VNAV)) {
            autopilot_.engageMode(AutopilotMode::APPROACH_VNAV);
        }

        return StatusCode::OK;
    }

    /**
     * @brief Transition to missed approach procedure
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode transitionToMissedApproach(const AircraftState& state) {
        std::cout << "MISSED APPROACH - Executing go-around" << std::endl;

        // Immediate go-around
        autopilot_.engageMode(AutopilotMode::GO_AROUND);

        // Alert pilot
        transition_state_.pilot_confirmation_required = true;

        return StatusCode::OK;
    }

    /**
     * @brief Transition to enroute phase
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode transitionToEnroute(const AircraftState& state) {
        // Standard enroute navigation
        autopilot_.engageMode(AutopilotMode::LNAV_VNAV);

        return StatusCode::OK;
    }

    /**
     * @brief Configure ILS approach
     * @param state Current aircraft state
     * @param runway_id Target runway
     * @return Status code
     */
    StatusCode configureILSApproach(
        const AircraftState& state,
        const std::string& runway_id) {

        std::cout << "Configuring ILS approach for runway " << runway_id << std::endl;

        // ILS approach uses standard approach mode
        autopilot_.engageMode(AutopilotMode::APPROACH);

        // Set ILS frequency (would interface with radio in real system)
        // setILSFrequency(getILSFrequency(runway_id));

        return StatusCode::OK;
    }

    /**
     * @brief Configure RNAV approach
     * @param state Current aircraft state
     * @param runway_id Target runway
     * @return Status code
     */
    StatusCode configureRNAVApproach(
        const AircraftState& state,
        const std::string& runway_id) {

        std::cout << "Configuring RNAV approach for runway " << runway_id << std::endl;

        // RNAV uses FMS-based approach modes
        autopilot_.engageMode(AutopilotMode::APPROACH_LNAV);
        autopilot_.engageMode(AutopilotMode::APPROACH_VNAV);

        return StatusCode::OK;
    }

    /**
     * @brief Configure VOR approach
     * @param state Current aircraft state
     * @param runway_id Target runway
     * @return Status code
     */
    StatusCode configureVORApproach(
        const AircraftState& state,
        const std::string& runway_id) {

        std::cout << "Configuring VOR approach for runway " << runway_id << std::endl;

        // VOR approach typically uses heading mode with manual descent
        // Pilot would tune VOR and follow radial

        return StatusCode::OK;
    }

    /**
     * @brief Configure visual approach
     * @param state Current aircraft state
     * @param runway_id Target runway
     * @return Status code
     */
    StatusCode configureVisualApproach(
        const AircraftState& state,
        const std::string& runway_id) {

        std::cout << "Configuring visual approach for runway " << runway_id << std::endl;

        // Visual approach may use basic modes
        // Pilot has primary control

        return StatusCode::OK;
    }

    /**
     * @brief Configure circling approach
     * @param state Current aircraft state
     * @param runway_id Target runway
     * @return Status code
     */
    StatusCode configureCirclingApproach(
        const AircraftState& state,
        const std::string& runway_id) {

        std::cout << "Configuring circling approach for runway " << runway_id << std::endl;

        // Circling requires special handling
        // Usually flown manually or with heading mode

        return StatusCode::OK;
    }

    /**
     * @brief Check if armed transition should activate
     * @param state Current aircraft state
     * @param flight_plan Active flight plan
     * @return Status code
     */
    StatusCode checkArmedTransition(
        const AircraftState& state,
        const FlightPlan& flight_plan) {

        // Check if we've reached transition waypoint
        if (flight_plan.active_waypoint_index < flight_plan.waypoints.size()) {
            const Waypoint& current_wpt =
                flight_plan.waypoints[flight_plan.active_waypoint_index];

            if (current_wpt.identifier == transition_state_.transition_waypoint_id) {
                // Activate armed transition
                return initiateProcedureTransition(
                    transition_state_.next_procedure, state, flight_plan);
            }
        }

        return StatusCode::OK;
    }

    /**
     * @brief Monitor current procedure constraints
     * @param state Current aircraft state
     * @param flight_plan Active flight plan
     * @return Status code
     */
    StatusCode monitorCurrentProcedure(
        const AircraftState& state,
        const FlightPlan& flight_plan) {

        switch (transition_state_.current_procedure) {
            case ProcedureType::SID:
                return monitorSIDConstraints(state,
                    transition_state_.current_procedure_name);

            case ProcedureType::STAR:
                return monitorSTARConstraints(state,
                    transition_state_.current_procedure_name);

            case ProcedureType::APPROACH:
                return monitorApproachProgress(state, flight_plan);

            default:
                break;
        }

        return StatusCode::OK;
    }

    /**
     * @brief Monitor SID constraints
     * @param state Current aircraft state
     * @param sid_name SID procedure name
     * @return Status code
     */
    StatusCode monitorSIDConstraints(
        const AircraftState& state,
        const std::string& sid_name) {

        // Check minimum climb gradient (typically 200 ft/nm)
        double ground_speed_nm_per_min = state.airspeed / 60.0;
        double required_climb_rate = 200.0 * ground_speed_nm_per_min;

        if (state.vertical_speed < required_climb_rate) {
            std::cout << "Warning: Below minimum climb gradient for SID" << std::endl;
        }

        return StatusCode::OK;
    }

    /**
     * @brief Monitor STAR constraints
     * @param state Current aircraft state
     * @param star_name STAR procedure name
     * @return Status code
     */
    StatusCode monitorSTARConstraints(
        const AircraftState& state,
        const std::string& star_name) {

        // Monitor speed and altitude restrictions
        // These would be loaded from navigation database

        return StatusCode::OK;
    }

    /**
     * @brief Monitor approach progress
     * @param state Current aircraft state
     * @param flight_plan Active flight plan
     * @return Status code
     */
    StatusCode monitorApproachProgress(
        const AircraftState& state,
        const FlightPlan& flight_plan) {

        // Check for stabilized approach criteria
        if (state.altitude < 1000.0) {
            bool stabilized = checkStabilizedApproach(state);
            if (!stabilized) {
                std::cout << "Warning: Unstabilized approach" << std::endl;
            }
        }

        return StatusCode::OK;
    }

    /**
     * @brief Check if procedure has altitude constraints
     * @param procedure_name Procedure name
     * @return True if altitude constraints exist
     */
    bool hasAltitudeConstraints(const std::string& procedure_name) {
        // Would check navigation database
        // For now, assume all procedures have constraints
        return true;
    }

    /**
     * @brief Get STAR speed limit
     * @param star_name STAR procedure name
     * @param altitude Current altitude
     * @return Speed limit in knots
     */
    double getSTARSpeedLimit(const std::string& star_name, double altitude) {
        // Simplified speed limits
        if (altitude < 10000.0) {
            return 250.0; // Below 10,000 ft
        } else {
            return 280.0; // Above 10,000 ft
        }
    }

    /**
     * @brief Check stabilized approach criteria
     * @param state Current aircraft state
     * @return True if approach is stabilized
     */
    bool checkStabilizedApproach(const AircraftState& state) {
        // Stabilized approach criteria (simplified)
        bool speed_stable = std::abs(state.airspeed - 140.0) < 10.0;
        bool vs_stable = state.vertical_speed > -1000.0 &&
                        state.vertical_speed < -300.0;
        bool attitude_stable = std::abs(state.attitude.pitch) < 5.0 &&
                             std::abs(state.attitude.roll) < 10.0;

        return speed_stable && vs_stable && attitude_stable;
    }

    /**
     * @brief Convert procedure type to string
     * @param type Procedure type
     * @return String representation
     */
    std::string procedureTypeToString(ProcedureType type) {
        switch (type) {
            case ProcedureType::SID: return "SID";
            case ProcedureType::ENROUTE: return "ENROUTE";
            case ProcedureType::STAR: return "STAR";
            case ProcedureType::APPROACH: return "APPROACH";
            case ProcedureType::MISSED: return "MISSED";
            default: return "NONE";
        }
    }

    // Member variables
    std::shared_ptr<FMSInterface> fms_interface_;
    AutopilotFlightDirector& autopilot_;
    ProcedureTransitionState transition_state_;
};

/**
 * @brief Create procedure transition manager
 * @param fms_interface FMS interface
 * @param autopilot Autopilot flight director
 * @return Shared pointer to manager
 */
std::shared_ptr<FMSProcedureTransitionManager> createProcedureTransitionManager(
    std::shared_ptr<FMSInterface> fms_interface,
    AutopilotFlightDirector& autopilot) {
    return std::make_shared<FMSProcedureTransitionManager>(fms_interface, autopilot);
}

} // namespace ap
