#include "fms_waypoint_sequencing.h"
#include "fms_autopilot_integration.h"
#include "timing_requirements_verification.h"
#include "certification_evidence_database.h"
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace ap {

constexpr double EARTH_RADIUS_NM = 3440.065;
constexpr double DEG_TO_RAD = M_PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / M_PI;
constexpr double MIN_TURN_RADIUS_NM = 0.5;
constexpr double MAX_BANK_ANGLE_DEG = 25.0;
constexpr double WAYPOINT_CAPTURE_RADIUS_NM = 0.5;
constexpr double TURN_ANTICIPATION_FACTOR = 0.9;
constexpr auto SEQUENCING_INTERVAL = std::chrono::milliseconds(100);
constexpr auto MAX_SEQUENCING_LATENCY = std::chrono::milliseconds(200);

FMSWaypointSequencing::FMSWaypointSequencing(
    std::shared_ptr<FMSInterface> fms_interface,
    std::shared_ptr<TimingRequirementsVerification> timing_verifier) :
    fms_interface_(std::move(fms_interface)),
    timing_verifier_(std::move(timing_verifier)),
    sequencing_active_(false),
    auto_sequence_enabled_(true),
    waypoint_sequence_count_(0),
    missed_sequence_count_(0),
    last_sequence_time_(std::chrono::steady_clock::now()) {

    current_sequence_state_ = SequenceState::TRACKING_TO_WAYPOINT;
    sequence_history_.reserve(100);
}

FMSWaypointSequencing::~FMSWaypointSequencing() {
    if (sequencing_active_) {
        stop();
    }
}

StatusCode FMSWaypointSequencing::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fms_interface_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Register timing requirements
    if (timing_verifier_) {
        timing_verifier_->registerRequirement(
            "FMS_WAYPOINT_SEQUENCING",
            RequirementType::LATENCY,
            200.0,  // 200ms max latency
            "FMS waypoint sequencing decision latency"
        );
    }

    // Initialize performance metrics
    performance_metrics_["sequence_success_rate"] = 0.0;
    performance_metrics_["average_capture_distance_nm"] = 0.0;
    performance_metrics_["average_turn_anticipation_nm"] = 0.0;
    performance_metrics_["max_cross_track_error_nm"] = 0.0;

    logCertificationEvent("FMS_WAYPOINT_SEQUENCING_INIT", "System initialized");

    return StatusCode::OK;
}

StatusCode FMSWaypointSequencing::start() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sequencing_active_) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    sequencing_active_ = true;
    sequence_thread_ = std::thread(&FMSWaypointSequencing::sequencingThreadFunction, this);

    logCertificationEvent("FMS_WAYPOINT_SEQUENCING_START", "Sequencing started");

    return StatusCode::OK;
}

StatusCode FMSWaypointSequencing::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        sequencing_active_ = false;
    }

    if (sequence_thread_.joinable()) {
        sequence_thread_.join();
    }

    logCertificationEvent("FMS_WAYPOINT_SEQUENCING_STOP", "Sequencing stopped");

    return StatusCode::OK;
}

StatusCode FMSWaypointSequencing::processWaypointSequencing(
    const AircraftState& aircraft_state,
    AutopilotFlightDirector& autopilot) {

    auto start_time = std::chrono::steady_clock::now();

    // Get current flight plan
    auto flight_plan = fms_interface_->getActiveFlightPlan();
    if (!flight_plan.is_valid || flight_plan.waypoints.empty()) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Update current aircraft position
    Position current_pos;
    current_pos.latitude_degrees = aircraft_state.position.latitude;
    current_pos.longitude_degrees = aircraft_state.position.longitude;
    current_pos.altitude_msl = aircraft_state.altitude;
    current_pos.position_valid = true;

    // Get active waypoint
    if (flight_plan.active_waypoint_index >= flight_plan.waypoints.size()) {
        return StatusCode::ERROR_OUT_OF_RANGE;
    }

    auto& active_waypoint = flight_plan.waypoints[flight_plan.active_waypoint_index];

    // Calculate sequencing parameters
    SequencingParameters params;
    auto status = calculateSequencingParameters(
        aircraft_state, flight_plan, active_waypoint, params);

    if (status != StatusCode::OK) {
        return status;
    }

    // Determine if sequencing is required
    bool should_sequence = false;
    SequenceReason sequence_reason = SequenceReason::NONE;

    status = evaluateSequencingCriteria(
        aircraft_state, params, should_sequence, sequence_reason);

    if (status != StatusCode::OK) {
        return status;
    }

    // Execute waypoint sequencing if required
    if (should_sequence && auto_sequence_enabled_) {
        status = executeWaypointSequence(
            aircraft_state, flight_plan, sequence_reason, autopilot);

        if (status != StatusCode::OK) {
            missed_sequence_count_++;
            return status;
        }

        waypoint_sequence_count_++;
        updatePerformanceMetrics(params);
    }

    // Update sequence state
    updateSequenceState(params, should_sequence);

    // Record timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time).count() / 1000.0;

    if (timing_verifier_) {
        timing_verifier_->recordMeasurement(
            "FMS_WAYPOINT_SEQUENCING",
            processing_time
        );
    }

    return StatusCode::OK;
}

StatusCode FMSWaypointSequencing::calculateSequencingParameters(
    const AircraftState& aircraft_state,
    const FlightPlan& flight_plan,
    const Waypoint& active_waypoint,
    SequencingParameters& params) {

    // Current position
    Position current_pos;
    current_pos.latitude_degrees = aircraft_state.position.latitude;
    current_pos.longitude_degrees = aircraft_state.position.longitude;
    current_pos.altitude_msl = aircraft_state.altitude;

    // Calculate distance and bearing to active waypoint
    params.distance_to_waypoint = computeGreatCircleDistance(
        current_pos, active_waypoint.position);

    params.bearing_to_waypoint = computeBearing(
        current_pos, active_waypoint.position);

    // Calculate cross-track and along-track distances
    if (flight_plan.active_waypoint_index > 0) {
        auto& prev_waypoint = flight_plan.waypoints[flight_plan.active_waypoint_index - 1];

        params.cross_track_distance = computeCrossTrackDistance(
            current_pos, prev_waypoint.position, active_waypoint.position);

        params.along_track_distance = computeAlongTrackDistance(
            current_pos, prev_waypoint.position, active_waypoint.position);
    } else {
        params.cross_track_distance = 0.0;
        params.along_track_distance = params.distance_to_waypoint;
    }

    // Calculate ground speed and track
    params.ground_speed = aircraft_state.ground_speed;
    params.current_track = aircraft_state.attitude.yaw;

    // Calculate track angle error
    params.track_angle_error = params.bearing_to_waypoint - params.current_track;
    while (params.track_angle_error > 180.0) params.track_angle_error -= 360.0;
    while (params.track_angle_error < -180.0) params.track_angle_error += 360.0;

    // Calculate time to waypoint
    if (params.ground_speed > 0.0) {
        params.time_to_waypoint = (params.distance_to_waypoint / params.ground_speed) * 3600.0;
    } else {
        params.time_to_waypoint = std::numeric_limits<double>::max();
    }

    // Calculate turn anticipation distance
    params.turn_anticipation_distance = calculateTurnAnticipationDistance(
        aircraft_state, flight_plan, active_waypoint);

    // Determine if we're abeam the waypoint
    params.is_abeam_waypoint = isAbeamWaypoint(
        current_pos, active_waypoint.position, params.current_track);

    return StatusCode::OK;
}

StatusCode FMSWaypointSequencing::evaluateSequencingCriteria(
    const AircraftState& aircraft_state,
    const SequencingParameters& params,
    bool& should_sequence,
    SequenceReason& reason) {

    should_sequence = false;
    reason = SequenceReason::NONE;

    // Criterion 1: Within capture radius
    double capture_radius = calculateDynamicCaptureRadius(aircraft_state);
    if (params.distance_to_waypoint <= capture_radius) {
        should_sequence = true;
        reason = SequenceReason::CAPTURE_RADIUS;
        return StatusCode::OK;
    }

    // Criterion 2: Abeam waypoint with excessive cross-track error
    if (params.is_abeam_waypoint &&
        std::abs(params.cross_track_distance) > capture_radius) {
        should_sequence = true;
        reason = SequenceReason::ABEAM_WAYPOINT;
        return StatusCode::OK;
    }

    // Criterion 3: Turn anticipation for next leg
    if (params.distance_to_waypoint <= params.turn_anticipation_distance &&
        params.turn_anticipation_distance > 0.1) {
        should_sequence = true;
        reason = SequenceReason::TURN_ANTICIPATION;
        return StatusCode::OK;
    }

    // Criterion 4: Overfly waypoint type
    if (current_sequence_state_ == SequenceState::OVERFLY_WAYPOINT &&
        params.distance_to_waypoint > capture_radius * 1.5) {
        should_sequence = true;
        reason = SequenceReason::OVERFLY_COMPLETE;
        return StatusCode::OK;
    }

    // Criterion 5: Manual sequence command
    if (manual_sequence_pending_) {
        should_sequence = true;
        reason = SequenceReason::MANUAL_SEQUENCE;
        manual_sequence_pending_ = false;
        return StatusCode::OK;
    }

    return StatusCode::OK;
}

StatusCode FMSWaypointSequencing::executeWaypointSequence(
    const AircraftState& aircraft_state,
    const FlightPlan& flight_plan,
    SequenceReason reason,
    AutopilotFlightDirector& autopilot) {

    // Record sequence event
    WaypointSequenceEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.waypoint_id = flight_plan.waypoints[flight_plan.active_waypoint_index].identifier;
    event.sequence_reason = reason;
    event.aircraft_position.latitude_degrees = aircraft_state.position.latitude;
    event.aircraft_position.longitude_degrees = aircraft_state.position.longitude;
    event.aircraft_position.altitude_msl = aircraft_state.altitude;
    event.ground_speed = aircraft_state.ground_speed;
    event.sequence_successful = false;

    // Execute sequence through FMS interface
    auto status = fms_interface_->proceedToNextWaypoint();

    if (status != StatusCode::OK) {
        event.error_message = "Failed to sequence waypoint";
        sequence_history_.push_back(event);
        return status;
    }

    event.sequence_successful = true;

    // Update autopilot if LNAV mode is active
    if (autopilot.isModeActive(AutopilotMode::LNAV) ||
        autopilot.isModeActive(AutopilotMode::LNAV_VNAV)) {

        // Get new active waypoint
        auto new_flight_plan = fms_interface_->getActiveFlightPlan();
        if (new_flight_plan.is_valid &&
            new_flight_plan.active_waypoint_index < new_flight_plan.waypoints.size()) {

            auto& new_waypoint = new_flight_plan.waypoints[new_flight_plan.active_waypoint_index];

            // Notify autopilot of waypoint change
            std::ostringstream notification;
            notification << "Waypoint sequenced: " << event.waypoint_id
                        << " -> " << new_waypoint.identifier;

            // Trigger waypoint change alert if available
            if (autopilot.aural_alert_system_) {
                std::map<std::string, std::string> context;
                context["previous_waypoint"] = event.waypoint_id;
                context["new_waypoint"] = new_waypoint.identifier;
                context["reason"] = sequenceReasonToString(reason);

                autopilot.aural_alert_system_->triggerCustomAlert(
                    "waypoint_sequenced",
                    AuralAlertPriority::ADVISORY,
                    notification.str()
                );
            }
        }
    }

    // Store sequence event
    sequence_history_.push_back(event);
    if (sequence_history_.size() > 100) {
        sequence_history_.erase(sequence_history_.begin());
    }

    // Log for certification
    std::ostringstream log_msg;
    log_msg << "Waypoint " << event.waypoint_id << " sequenced. "
            << "Reason: " << sequenceReasonToString(reason);
    logCertificationEvent("WAYPOINT_SEQUENCE", log_msg.str());

    last_sequence_time_ = std::chrono::steady_clock::now();

    return StatusCode::OK;
}

double FMSWaypointSequencing::calculateTurnAnticipationDistance(
    const AircraftState& aircraft_state,
    const FlightPlan& flight_plan,
    const Waypoint& active_waypoint) {

    // Check if there's a next waypoint
    if (flight_plan.active_waypoint_index + 1 >= flight_plan.waypoints.size()) {
        return 0.0;
    }

    // Get current and next leg bearings
    double current_leg_bearing = active_waypoint.course_to_waypoint;
    auto& next_waypoint = flight_plan.waypoints[flight_plan.active_waypoint_index + 1];

    Position active_pos = active_waypoint.position;
    Position next_pos = next_waypoint.position;

    double next_leg_bearing = computeBearing(active_pos, next_pos);

    // Calculate turn angle
    double turn_angle = next_leg_bearing - current_leg_bearing;
    while (turn_angle > 180.0) turn_angle -= 360.0;
    while (turn_angle < -180.0) turn_angle += 360.0;

    // No turn anticipation needed for small angles
    if (std::abs(turn_angle) < 5.0) {
        return 0.0;
    }

    // Calculate turn radius based on ground speed and bank angle
    double ground_speed_fps = aircraft_state.ground_speed * 1.68781;  // knots to fps
    double bank_angle_rad = MAX_BANK_ANGLE_DEG * DEG_TO_RAD;
    double turn_radius_ft = (ground_speed_fps * ground_speed_fps) /
                           (11.26 * std::tan(bank_angle_rad));
    double turn_radius_nm = turn_radius_ft / 6076.0;

    // Ensure minimum turn radius
    turn_radius_nm = std::max(turn_radius_nm, MIN_TURN_RADIUS_NM);

    // Calculate turn anticipation distance
    double ta_distance = turn_radius_nm * std::tan(std::abs(turn_angle) * DEG_TO_RAD / 2.0);

    // Apply turn anticipation factor
    ta_distance *= TURN_ANTICIPATION_FACTOR;

    // Limit turn anticipation to reasonable values
    ta_distance = std::min(ta_distance, 5.0);  // Max 5 nm
    ta_distance = std::max(ta_distance, 0.0);

    return ta_distance;
}

double FMSWaypointSequencing::calculateDynamicCaptureRadius(
    const AircraftState& aircraft_state) {

    // Base capture radius
    double capture_radius = WAYPOINT_CAPTURE_RADIUS_NM;

    // Adjust for ground speed
    if (aircraft_state.ground_speed > 250.0) {
        capture_radius = WAYPOINT_CAPTURE_RADIUS_NM * (1.0 + (aircraft_state.ground_speed - 250.0) / 500.0);
    }

    // Limit capture radius
    capture_radius = std::min(capture_radius, 2.0);  // Max 2 nm
    capture_radius = std::max(capture_radius, 0.3);  // Min 0.3 nm

    return capture_radius;
}

bool FMSWaypointSequencing::isAbeamWaypoint(
    const Position& aircraft_pos,
    const Position& waypoint_pos,
    double current_track) {

    // Calculate bearing from waypoint to aircraft
    double bearing_from_wpt = computeBearing(waypoint_pos, aircraft_pos);

    // Calculate perpendicular bearings to current track
    double perpendicular1 = std::fmod(current_track + 90.0, 360.0);
    double perpendicular2 = std::fmod(current_track - 90.0 + 360.0, 360.0);

    // Check if bearing from waypoint is within 45 degrees of perpendicular
    double angle_diff1 = std::abs(bearing_from_wpt - perpendicular1);
    if (angle_diff1 > 180.0) angle_diff1 = 360.0 - angle_diff1;

    double angle_diff2 = std::abs(bearing_from_wpt - perpendicular2);
    if (angle_diff2 > 180.0) angle_diff2 = 360.0 - angle_diff2;

    return (angle_diff1 < 45.0 || angle_diff2 < 45.0);
}

void FMSWaypointSequencing::updateSequenceState(
    const SequencingParameters& params,
    bool sequenced) {

    std::lock_guard<std::mutex> lock(state_mutex_);

    if (sequenced) {
        current_sequence_state_ = SequenceState::TRACKING_TO_WAYPOINT;
        return;
    }

    // Update state based on current parameters
    switch (current_sequence_state_) {
        case SequenceState::TRACKING_TO_WAYPOINT:
            if (params.distance_to_waypoint < params.turn_anticipation_distance &&
                params.turn_anticipation_distance > 0.1) {
                current_sequence_state_ = SequenceState::TURN_ANTICIPATION;
            } else if (params.distance_to_waypoint < WAYPOINT_CAPTURE_RADIUS_NM) {
                current_sequence_state_ = SequenceState::CAPTURING_WAYPOINT;
            }
            break;

        case SequenceState::TURN_ANTICIPATION:
            if (params.distance_to_waypoint < WAYPOINT_CAPTURE_RADIUS_NM / 2.0) {
                current_sequence_state_ = SequenceState::CAPTURING_WAYPOINT;
            }
            break;

        case SequenceState::CAPTURING_WAYPOINT:
            // Check if waypoint requires overfly
            // This would be determined by waypoint type in real implementation
            if (false) {  // Placeholder for overfly check
                current_sequence_state_ = SequenceState::OVERFLY_WAYPOINT;
            }
            break;

        case SequenceState::OVERFLY_WAYPOINT:
            // Handled in sequencing criteria
            break;
    }
}

void FMSWaypointSequencing::updatePerformanceMetrics(
    const SequencingParameters& params) {

    std::lock_guard<std::mutex> lock(metrics_mutex_);

    // Update success rate
    double success_rate = static_cast<double>(waypoint_sequence_count_) /
                         static_cast<double>(waypoint_sequence_count_ + missed_sequence_count_);
    performance_metrics_["sequence_success_rate"] = success_rate;

    // Update average capture distance (rolling average)
    double current_avg = performance_metrics_["average_capture_distance_nm"];
    performance_metrics_["average_capture_distance_nm"] =
        (current_avg * (waypoint_sequence_count_ - 1) + params.distance_to_waypoint) /
        waypoint_sequence_count_;

    // Update average turn anticipation distance
    if (params.turn_anticipation_distance > 0.0) {
        double ta_avg = performance_metrics_["average_turn_anticipation_nm"];
        performance_metrics_["average_turn_anticipation_nm"] =
            (ta_avg * (waypoint_sequence_count_ - 1) + params.turn_anticipation_distance) /
            waypoint_sequence_count_;
    }

    // Update maximum cross-track error
    performance_metrics_["max_cross_track_error_nm"] =
        std::max(performance_metrics_["max_cross_track_error_nm"],
                std::abs(params.cross_track_distance));
}

double FMSWaypointSequencing::computeGreatCircleDistance(
    const Position& pos1,
    const Position& pos2) const {

    double lat1 = pos1.latitude_degrees * DEG_TO_RAD;
    double lon1 = pos1.longitude_degrees * DEG_TO_RAD;
    double lat2 = pos2.latitude_degrees * DEG_TO_RAD;
    double lon2 = pos2.longitude_degrees * DEG_TO_RAD;

    double dlat = lat2 - lat1;
    double dlon = lon2 - lon1;

    double a = std::sin(dlat/2) * std::sin(dlat/2) +
               std::cos(lat1) * std::cos(lat2) *
               std::sin(dlon/2) * std::sin(dlon/2);

    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));

    return EARTH_RADIUS_NM * c;
}

double FMSWaypointSequencing::computeBearing(
    const Position& from_pos,
    const Position& to_pos) const {

    double lat1 = from_pos.latitude_degrees * DEG_TO_RAD;
    double lon1 = from_pos.longitude_degrees * DEG_TO_RAD;
    double lat2 = to_pos.latitude_degrees * DEG_TO_RAD;
    double lon2 = to_pos.longitude_degrees * DEG_TO_RAD;

    double dlon = lon2 - lon1;

    double y = std::sin(dlon) * std::cos(lat2);
    double x = std::cos(lat1) * std::sin(lat2) -
               std::sin(lat1) * std::cos(lat2) * std::cos(dlon);

    double bearing = std::atan2(y, x) * RAD_TO_DEG;

    return std::fmod(bearing + 360.0, 360.0);
}

double FMSWaypointSequencing::computeCrossTrackDistance(
    const Position& aircraft_pos,
    const Position& leg_start,
    const Position& leg_end) const {

    double distance_start_end = computeGreatCircleDistance(leg_start, leg_end);
    if (distance_start_end < 0.01) {
        return 0.0;
    }

    double bearing_start_end = computeBearing(leg_start, leg_end);
    double bearing_start_aircraft = computeBearing(leg_start, aircraft_pos);

    double angle_diff = (bearing_start_aircraft - bearing_start_end) * DEG_TO_RAD;
    double distance_start_aircraft = computeGreatCircleDistance(leg_start, aircraft_pos);

    double cross_track = std::asin(std::sin(distance_start_aircraft / EARTH_RADIUS_NM) *
                                  std::sin(angle_diff)) * EARTH_RADIUS_NM;

    return cross_track;
}

double FMSWaypointSequencing::computeAlongTrackDistance(
    const Position& aircraft_pos,
    const Position& leg_start,
    const Position& leg_end) const {

    double distance_start_aircraft = computeGreatCircleDistance(leg_start, aircraft_pos);
    double cross_track = computeCrossTrackDistance(aircraft_pos, leg_start, leg_end);

    double along_track = std::acos(std::cos(distance_start_aircraft / EARTH_RADIUS_NM) /
                                  std::cos(cross_track / EARTH_RADIUS_NM)) * EARTH_RADIUS_NM;

    return along_track;
}

void FMSWaypointSequencing::sequencingThreadFunction() {
    while (sequencing_active_) {
        auto start_time = std::chrono::steady_clock::now();

        // Process sequencing logic would go here in a real-time system
        // This is a placeholder for the background processing thread

        // Maintain sequencing interval
        auto elapsed = std::chrono::steady_clock::now() - start_time;
        auto sleep_time = SEQUENCING_INTERVAL - elapsed;

        if (sleep_time.count() > 0) {
            std::this_thread::sleep_for(sleep_time);
        }
    }
}

void FMSWaypointSequencing::logCertificationEvent(
    const std::string& event_type,
    const std::string& details) {

    CertificationLogEntry entry;
    entry.timestamp = std::chrono::steady_clock::now();
    entry.system = "FMS_WAYPOINT_SEQUENCING";
    entry.event_type = event_type;
    entry.details = details;
    entry.criticality = LogCriticality::INFO;

    if (timing_verifier_ && timing_verifier_->getCertificationDatabase()) {
        timing_verifier_->getCertificationDatabase()->logEvent(entry);
    }
}

std::string FMSWaypointSequencing::sequenceReasonToString(SequenceReason reason) const {
    switch (reason) {
        case SequenceReason::NONE: return "NONE";
        case SequenceReason::CAPTURE_RADIUS: return "CAPTURE_RADIUS";
        case SequenceReason::ABEAM_WAYPOINT: return "ABEAM_WAYPOINT";
        case SequenceReason::TURN_ANTICIPATION: return "TURN_ANTICIPATION";
        case SequenceReason::OVERFLY_COMPLETE: return "OVERFLY_COMPLETE";
        case SequenceReason::MANUAL_SEQUENCE: return "MANUAL_SEQUENCE";
        default: return "UNKNOWN";
    }
}

StatusCode FMSWaypointSequencing::manualWaypointSequence() {
    std::lock_guard<std::mutex> lock(mutex_);
    manual_sequence_pending_ = true;
    return StatusCode::OK;
}

StatusCode FMSWaypointSequencing::setAutoSequencing(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto_sequence_enabled_ = enabled;

    logCertificationEvent("AUTO_SEQUENCING_CONFIG",
                         enabled ? "Auto-sequencing enabled" : "Auto-sequencing disabled");

    return StatusCode::OK;
}

bool FMSWaypointSequencing::isAutoSequencingEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return auto_sequence_enabled_;
}

SequenceState FMSWaypointSequencing::getCurrentSequenceState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_sequence_state_;
}

std::vector<WaypointSequenceEvent> FMSWaypointSequencing::getSequenceHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sequence_history_;
}

std::map<std::string, double> FMSWaypointSequencing::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return performance_metrics_;
}

} // namespace ap