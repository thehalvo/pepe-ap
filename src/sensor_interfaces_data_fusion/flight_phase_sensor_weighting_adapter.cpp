#include "flight_phase_sensor_weighting_adapter.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ap {

FlightPhaseSensorWeightingAdapter::FlightPhaseSensorWeightingAdapter()
    : FlightPhaseSensorWeightingAdapter(Configuration{}) {
}

FlightPhaseSensorWeightingAdapter::FlightPhaseSensorWeightingAdapter(const Configuration& config)
    : config_(config) {
    // Initialize cached weights to default values
    cached_weights_.weights.fill(1.0);
    cached_weights_.current_phase = FlightPhase::CRUISE;
    cached_weights_.transition_active = false;
    cached_weights_.transition_progress = 1.0;
    cached_weights_.computation_time = std::chrono::steady_clock::now();

    // Initialize transition state
    transition_state_.from_phase = FlightPhase::CRUISE;
    transition_state_.to_phase = FlightPhase::CRUISE;
    transition_state_.transition_progress = 1.0;
    transition_state_.transition_active = false;

    // Reserve space for history
    weight_change_history_.reserve(MAX_HISTORY_SIZE);
    computation_times_.reserve(MAX_TIMING_SAMPLES);
}

StatusCode FlightPhaseSensorWeightingAdapter::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    // Initialize default weight profiles for all flight phases
    initializeDefaultProfiles();

    // Validate profiles
    if (!validateWeightProfiles()) {
        return StatusCode::VALIDATION_FAILED;
    }

    initialized_ = true;
    weights_dirty_ = true;

    return StatusCode::SUCCESS;
}

void FlightPhaseSensorWeightingAdapter::initializeDefaultProfiles() {
    initializeTaxiProfile();
    initializeTakeoffProfile();
    initializeClimbProfile();
    initializeCruiseProfile();
    initializeDescentProfile();
    initializeApproachProfile();
    initializeLandingProfile();
    initializeEmergencyProfile();

    // Also map TAKEOFF_ROLL to takeoff, INITIAL_CLIMB to climb, ROLLOUT to landing
    phase_profiles_[FlightPhase::TAKEOFF_ROLL] = phase_profiles_[FlightPhase::TAXI];
    phase_profiles_[FlightPhase::TAKEOFF_ROLL].phase = FlightPhase::TAKEOFF_ROLL;
    phase_profiles_[FlightPhase::TAKEOFF_ROLL].rationale =
        "Takeoff roll uses taxi profile with high ground reference emphasis";

    phase_profiles_[FlightPhase::INITIAL_CLIMB] = phase_profiles_[FlightPhase::CLIMB];
    phase_profiles_[FlightPhase::INITIAL_CLIMB].phase = FlightPhase::INITIAL_CLIMB;
    phase_profiles_[FlightPhase::INITIAL_CLIMB].rationale =
        "Initial climb uses climb profile with additional INS trust";

    phase_profiles_[FlightPhase::ROLLOUT] = phase_profiles_[FlightPhase::LANDING];
    phase_profiles_[FlightPhase::ROLLOUT].phase = FlightPhase::ROLLOUT;
    phase_profiles_[FlightPhase::ROLLOUT].rationale =
        "Rollout uses landing profile with ground reference emphasis";
}

void FlightPhaseSensorWeightingAdapter::initializeTaxiProfile() {
    FlightPhaseWeightProfile profile;
    profile.phase = FlightPhase::TAXI;
    profile.transition_time_sec = 1.0;
    profile.rationale = "TAXI: High GPS position weight for ground tracking, "
                       "radar altimeter primary for height reference, "
                       "reduced INS integration due to low dynamics";

    // Initialize all weights to default
    for (auto& weight : profile.sensor_weights) {
        weight.base_weight = 1.0;
        weight.min_weight = 0.1;
        weight.max_weight = 1.0;
        weight.enabled = true;
    }

    // GPS dominant for position during ground operations
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_POSITION)].base_weight = 0.95;
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_VELOCITY)].base_weight = 0.90;

    // INS reduced during low dynamics ground operations
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_POSITION)].base_weight = 0.50;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_VELOCITY)].base_weight = 0.50;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ATTITUDE)].base_weight = 0.80;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)].base_weight = 0.70;

    // Air data sensors have reduced utility on ground
    profile.sensor_weights[static_cast<size_t>(SensorType::PITOT_AIRSPEED)].base_weight = 0.40;
    profile.sensor_weights[static_cast<size_t>(SensorType::STATIC_ALTITUDE)].base_weight = 0.85;

    // AoA/sideslip not reliable at low speed
    profile.sensor_weights[static_cast<size_t>(SensorType::AOA_VANE)].base_weight = 0.20;
    profile.sensor_weights[static_cast<size_t>(SensorType::SIDESLIP_VANE)].base_weight = 0.20;

    // Radar altimeter excellent for ground reference
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].base_weight = 0.98;

    // Magnetometer good for heading on ground
    profile.sensor_weights[static_cast<size_t>(SensorType::MAGNETOMETER)].base_weight = 0.85;

    // Accelerometer reliable
    profile.sensor_weights[static_cast<size_t>(SensorType::ACCELEROMETER)].base_weight = 0.90;

    // Barometric rate low utility on ground
    profile.sensor_weights[static_cast<size_t>(SensorType::BAROMETRIC_RATE)].base_weight = 0.30;

    // Temperature sensor standard
    profile.sensor_weights[static_cast<size_t>(SensorType::TOTAL_AIR_TEMPERATURE)].base_weight = 0.85;

    phase_profiles_[FlightPhase::TAXI] = profile;
}

void FlightPhaseSensorWeightingAdapter::initializeTakeoffProfile() {
    FlightPhaseWeightProfile profile;
    profile.phase = FlightPhase::TAKEOFF_ROLL;
    profile.transition_time_sec = 1.5;
    profile.rationale = "TAKEOFF: Increased INS weight for rapid dynamics, "
                       "pitot airspeed critical for V-speed monitoring, "
                       "reduced GPS velocity reliance due to high acceleration";

    for (auto& weight : profile.sensor_weights) {
        weight.base_weight = 1.0;
        weight.min_weight = 0.1;
        weight.max_weight = 1.0;
        weight.enabled = true;
    }

    // GPS reduced during high acceleration
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_POSITION)].base_weight = 0.75;
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_VELOCITY)].base_weight = 0.60;

    // INS increased for rapid dynamics
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_POSITION)].base_weight = 0.70;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_VELOCITY)].base_weight = 0.80;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ATTITUDE)].base_weight = 0.95;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)].base_weight = 0.95;

    // Air data critical for V-speeds
    profile.sensor_weights[static_cast<size_t>(SensorType::PITOT_AIRSPEED)].base_weight = 0.98;
    profile.sensor_weights[static_cast<size_t>(SensorType::STATIC_ALTITUDE)].base_weight = 0.90;

    // AoA becomes important as speed increases
    profile.sensor_weights[static_cast<size_t>(SensorType::AOA_VANE)].base_weight = 0.85;
    profile.sensor_weights[static_cast<size_t>(SensorType::SIDESLIP_VANE)].base_weight = 0.70;

    // Radar altimeter important until rotation
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].base_weight = 0.95;

    // Magnetometer can be affected by runway infrastructure
    profile.sensor_weights[static_cast<size_t>(SensorType::MAGNETOMETER)].base_weight = 0.70;

    // Accelerometer critical for takeoff dynamics
    profile.sensor_weights[static_cast<size_t>(SensorType::ACCELEROMETER)].base_weight = 0.95;

    // Barometric rate useful
    profile.sensor_weights[static_cast<size_t>(SensorType::BAROMETRIC_RATE)].base_weight = 0.85;

    profile.sensor_weights[static_cast<size_t>(SensorType::TOTAL_AIR_TEMPERATURE)].base_weight = 0.90;

    phase_profiles_[FlightPhase::TAKEOFF_ROLL] = profile;
}

void FlightPhaseSensorWeightingAdapter::initializeClimbProfile() {
    FlightPhaseWeightProfile profile;
    profile.phase = FlightPhase::CLIMB;
    profile.transition_time_sec = 2.0;
    profile.rationale = "CLIMB: Balanced GPS/INS blend for position, "
                       "high pitot/static weight for performance monitoring, "
                       "AoA important for climb optimization";

    for (auto& weight : profile.sensor_weights) {
        weight.base_weight = 1.0;
        weight.min_weight = 0.1;
        weight.max_weight = 1.0;
        weight.enabled = true;
    }

    // Balanced GPS/INS
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_POSITION)].base_weight = 0.85;
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_VELOCITY)].base_weight = 0.80;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_POSITION)].base_weight = 0.75;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_VELOCITY)].base_weight = 0.80;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ATTITUDE)].base_weight = 0.92;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)].base_weight = 0.90;

    // Air data important for performance
    profile.sensor_weights[static_cast<size_t>(SensorType::PITOT_AIRSPEED)].base_weight = 0.95;
    profile.sensor_weights[static_cast<size_t>(SensorType::STATIC_ALTITUDE)].base_weight = 0.95;

    // AoA important for climb performance
    profile.sensor_weights[static_cast<size_t>(SensorType::AOA_VANE)].base_weight = 0.90;
    profile.sensor_weights[static_cast<size_t>(SensorType::SIDESLIP_VANE)].base_weight = 0.80;

    // Radar altimeter useful at lower altitudes only
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].base_weight = 0.70;

    // Magnetometer standard
    profile.sensor_weights[static_cast<size_t>(SensorType::MAGNETOMETER)].base_weight = 0.85;

    // Accelerometer useful
    profile.sensor_weights[static_cast<size_t>(SensorType::ACCELEROMETER)].base_weight = 0.88;

    // Barometric rate important for climb
    profile.sensor_weights[static_cast<size_t>(SensorType::BAROMETRIC_RATE)].base_weight = 0.92;

    profile.sensor_weights[static_cast<size_t>(SensorType::TOTAL_AIR_TEMPERATURE)].base_weight = 0.90;

    phase_profiles_[FlightPhase::CLIMB] = profile;
}

void FlightPhaseSensorWeightingAdapter::initializeCruiseProfile() {
    FlightPhaseWeightProfile profile;
    profile.phase = FlightPhase::CRUISE;
    profile.transition_time_sec = 3.0;
    profile.rationale = "CRUISE: Optimal GPS/INS blend for navigation, "
                       "standard air data weights for fuel efficiency, "
                       "magnetometer reliable at altitude";

    for (auto& weight : profile.sensor_weights) {
        weight.base_weight = 1.0;
        weight.min_weight = 0.1;
        weight.max_weight = 1.0;
        weight.enabled = true;
    }

    // Optimal GPS/INS blend for cruise
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_POSITION)].base_weight = 0.90;
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_VELOCITY)].base_weight = 0.88;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_POSITION)].base_weight = 0.70;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_VELOCITY)].base_weight = 0.75;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ATTITUDE)].base_weight = 0.88;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)].base_weight = 0.85;

    // Standard air data
    profile.sensor_weights[static_cast<size_t>(SensorType::PITOT_AIRSPEED)].base_weight = 0.92;
    profile.sensor_weights[static_cast<size_t>(SensorType::STATIC_ALTITUDE)].base_weight = 0.95;

    // AoA standard
    profile.sensor_weights[static_cast<size_t>(SensorType::AOA_VANE)].base_weight = 0.85;
    profile.sensor_weights[static_cast<size_t>(SensorType::SIDESLIP_VANE)].base_weight = 0.80;

    // Radar altimeter not useful at cruise altitude
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].base_weight = 0.30;
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].enabled = false;

    // Magnetometer reliable at altitude
    profile.sensor_weights[static_cast<size_t>(SensorType::MAGNETOMETER)].base_weight = 0.90;

    profile.sensor_weights[static_cast<size_t>(SensorType::ACCELEROMETER)].base_weight = 0.85;
    profile.sensor_weights[static_cast<size_t>(SensorType::BAROMETRIC_RATE)].base_weight = 0.88;
    profile.sensor_weights[static_cast<size_t>(SensorType::TOTAL_AIR_TEMPERATURE)].base_weight = 0.92;

    phase_profiles_[FlightPhase::CRUISE] = profile;
}

void FlightPhaseSensorWeightingAdapter::initializeDescentProfile() {
    FlightPhaseWeightProfile profile;
    profile.phase = FlightPhase::DESCENT;
    profile.transition_time_sec = 2.5;
    profile.rationale = "DESCENT: Similar to climb with altitude emphasis, "
                       "increasing radar altimeter relevance as altitude decreases, "
                       "air data critical for descent management";

    for (auto& weight : profile.sensor_weights) {
        weight.base_weight = 1.0;
        weight.min_weight = 0.1;
        weight.max_weight = 1.0;
        weight.enabled = true;
    }

    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_POSITION)].base_weight = 0.88;
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_VELOCITY)].base_weight = 0.82;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_POSITION)].base_weight = 0.72;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_VELOCITY)].base_weight = 0.78;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ATTITUDE)].base_weight = 0.90;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)].base_weight = 0.88;

    profile.sensor_weights[static_cast<size_t>(SensorType::PITOT_AIRSPEED)].base_weight = 0.94;
    profile.sensor_weights[static_cast<size_t>(SensorType::STATIC_ALTITUDE)].base_weight = 0.96;

    profile.sensor_weights[static_cast<size_t>(SensorType::AOA_VANE)].base_weight = 0.88;
    profile.sensor_weights[static_cast<size_t>(SensorType::SIDESLIP_VANE)].base_weight = 0.80;

    // Radar altimeter becomes more relevant
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].base_weight = 0.75;

    profile.sensor_weights[static_cast<size_t>(SensorType::MAGNETOMETER)].base_weight = 0.85;
    profile.sensor_weights[static_cast<size_t>(SensorType::ACCELEROMETER)].base_weight = 0.86;
    profile.sensor_weights[static_cast<size_t>(SensorType::BAROMETRIC_RATE)].base_weight = 0.94;
    profile.sensor_weights[static_cast<size_t>(SensorType::TOTAL_AIR_TEMPERATURE)].base_weight = 0.88;

    phase_profiles_[FlightPhase::DESCENT] = profile;
}

void FlightPhaseSensorWeightingAdapter::initializeApproachProfile() {
    FlightPhaseWeightProfile profile;
    profile.phase = FlightPhase::APPROACH;
    profile.transition_time_sec = 2.0;
    profile.rationale = "APPROACH: Increased INS for precision tracking, "
                       "radar altimeter critical for terrain awareness, "
                       "high air data weight for speed control";

    for (auto& weight : profile.sensor_weights) {
        weight.base_weight = 1.0;
        weight.min_weight = 0.1;
        weight.max_weight = 1.0;
        weight.enabled = true;
    }

    // INS increased for precision
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_POSITION)].base_weight = 0.82;
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_VELOCITY)].base_weight = 0.75;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_POSITION)].base_weight = 0.85;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_VELOCITY)].base_weight = 0.88;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ATTITUDE)].base_weight = 0.95;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)].base_weight = 0.94;

    // Air data critical for approach speed
    profile.sensor_weights[static_cast<size_t>(SensorType::PITOT_AIRSPEED)].base_weight = 0.97;
    profile.sensor_weights[static_cast<size_t>(SensorType::STATIC_ALTITUDE)].base_weight = 0.95;

    // AoA very important for approach
    profile.sensor_weights[static_cast<size_t>(SensorType::AOA_VANE)].base_weight = 0.95;
    profile.sensor_weights[static_cast<size_t>(SensorType::SIDESLIP_VANE)].base_weight = 0.85;

    // Radar altimeter critical
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].base_weight = 0.96;

    profile.sensor_weights[static_cast<size_t>(SensorType::MAGNETOMETER)].base_weight = 0.82;
    profile.sensor_weights[static_cast<size_t>(SensorType::ACCELEROMETER)].base_weight = 0.90;
    profile.sensor_weights[static_cast<size_t>(SensorType::BAROMETRIC_RATE)].base_weight = 0.92;
    profile.sensor_weights[static_cast<size_t>(SensorType::TOTAL_AIR_TEMPERATURE)].base_weight = 0.85;

    phase_profiles_[FlightPhase::APPROACH] = profile;
}

void FlightPhaseSensorWeightingAdapter::initializeLandingProfile() {
    FlightPhaseWeightProfile profile;
    profile.phase = FlightPhase::LANDING;
    profile.transition_time_sec = 1.5;
    profile.rationale = "LANDING: Radar altimeter dominant for height, "
                       "INS primary for attitude, reduced GPS due to potential multipath, "
                       "pitot critical until touchdown";

    for (auto& weight : profile.sensor_weights) {
        weight.base_weight = 1.0;
        weight.min_weight = 0.1;
        weight.max_weight = 1.0;
        weight.enabled = true;
    }

    // Reduced GPS due to multipath near ground
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_POSITION)].base_weight = 0.70;
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_VELOCITY)].base_weight = 0.65;

    // INS primary for precision
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_POSITION)].base_weight = 0.88;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_VELOCITY)].base_weight = 0.90;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ATTITUDE)].base_weight = 0.98;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)].base_weight = 0.97;

    // Pitot critical until touchdown
    profile.sensor_weights[static_cast<size_t>(SensorType::PITOT_AIRSPEED)].base_weight = 0.98;
    profile.sensor_weights[static_cast<size_t>(SensorType::STATIC_ALTITUDE)].base_weight = 0.90;

    // AoA critical for landing
    profile.sensor_weights[static_cast<size_t>(SensorType::AOA_VANE)].base_weight = 0.97;
    profile.sensor_weights[static_cast<size_t>(SensorType::SIDESLIP_VANE)].base_weight = 0.88;

    // Radar altimeter dominant
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].base_weight = 0.99;

    // Magnetometer may be affected near runway
    profile.sensor_weights[static_cast<size_t>(SensorType::MAGNETOMETER)].base_weight = 0.70;

    profile.sensor_weights[static_cast<size_t>(SensorType::ACCELEROMETER)].base_weight = 0.95;
    profile.sensor_weights[static_cast<size_t>(SensorType::BAROMETRIC_RATE)].base_weight = 0.90;
    profile.sensor_weights[static_cast<size_t>(SensorType::TOTAL_AIR_TEMPERATURE)].base_weight = 0.80;

    phase_profiles_[FlightPhase::LANDING] = profile;
}

void FlightPhaseSensorWeightingAdapter::initializeEmergencyProfile() {
    FlightPhaseWeightProfile profile;
    profile.phase = FlightPhase::EMERGENCY;
    profile.transition_time_sec = 0.5;  // Fast transition for emergency
    profile.rationale = "EMERGENCY: Conservative weights with redundancy emphasis, "
                       "high weight on most reliable sensors, "
                       "reduced trust in any single sensor type";

    for (auto& weight : profile.sensor_weights) {
        weight.base_weight = 0.85;  // Conservative default
        weight.min_weight = 0.2;    // Higher minimum for redundancy
        weight.max_weight = 0.95;   // Lower maximum to not over-rely
        weight.enabled = true;
    }

    // Balanced redundancy focus
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_POSITION)].base_weight = 0.80;
    profile.sensor_weights[static_cast<size_t>(SensorType::GPS_VELOCITY)].base_weight = 0.75;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_POSITION)].base_weight = 0.85;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_VELOCITY)].base_weight = 0.85;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ATTITUDE)].base_weight = 0.92;
    profile.sensor_weights[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)].base_weight = 0.90;

    // Critical air data sensors
    profile.sensor_weights[static_cast<size_t>(SensorType::PITOT_AIRSPEED)].base_weight = 0.95;
    profile.sensor_weights[static_cast<size_t>(SensorType::STATIC_ALTITUDE)].base_weight = 0.95;

    // AoA important for envelope protection
    profile.sensor_weights[static_cast<size_t>(SensorType::AOA_VANE)].base_weight = 0.95;
    profile.sensor_weights[static_cast<size_t>(SensorType::SIDESLIP_VANE)].base_weight = 0.85;

    // Radar altimeter high weight
    profile.sensor_weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)].base_weight = 0.95;

    profile.sensor_weights[static_cast<size_t>(SensorType::MAGNETOMETER)].base_weight = 0.80;
    profile.sensor_weights[static_cast<size_t>(SensorType::ACCELEROMETER)].base_weight = 0.92;
    profile.sensor_weights[static_cast<size_t>(SensorType::BAROMETRIC_RATE)].base_weight = 0.90;
    profile.sensor_weights[static_cast<size_t>(SensorType::TOTAL_AIR_TEMPERATURE)].base_weight = 0.85;

    phase_profiles_[FlightPhase::EMERGENCY] = profile;
}

StatusCode FlightPhaseSensorWeightingAdapter::setPhaseWeightProfile(const FlightPhaseWeightProfile& profile) {
    std::lock_guard<std::mutex> lock(mutex_);

    phase_profiles_[profile.phase] = profile;
    weights_dirty_ = true;

    if (config_.enable_certification_logging) {
        // Record all weight changes from this profile update
        for (size_t i = 0; i < static_cast<size_t>(SensorType::COUNT); ++i) {
            recordWeightChange(static_cast<SensorType>(i),
                             0.0, profile.sensor_weights[i].base_weight,
                             "Profile update for phase: " + std::to_string(static_cast<int>(profile.phase)));
        }
    }

    return StatusCode::SUCCESS;
}

FlightPhaseWeightProfile FlightPhaseSensorWeightingAdapter::getPhaseWeightProfile(FlightPhase phase) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = phase_profiles_.find(phase);
    if (it != phase_profiles_.end()) {
        return it->second;
    }

    // Return cruise profile as default
    it = phase_profiles_.find(FlightPhase::CRUISE);
    if (it != phase_profiles_.end()) {
        return it->second;
    }

    // Return empty profile if nothing found
    FlightPhaseWeightProfile empty;
    empty.phase = phase;
    return empty;
}

void FlightPhaseSensorWeightingAdapter::setCurrentFlightPhase(FlightPhase new_phase, bool immediate) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (current_phase_ == new_phase && !transition_state_.transition_active) {
        return;  // No change needed
    }

    metrics_.phase_transitions++;

    if (immediate || !config_.enable_smooth_transitions) {
        // Apply immediately
        current_phase_ = new_phase;
        transition_state_.from_phase = new_phase;
        transition_state_.to_phase = new_phase;
        transition_state_.transition_progress = 1.0;
        transition_state_.transition_active = false;
    } else {
        // Start smooth transition
        if (transition_state_.transition_active) {
            // Already transitioning, start new transition from current blended state
            transition_state_.from_phase = current_phase_;
        } else {
            transition_state_.from_phase = current_phase_;
        }
        transition_state_.to_phase = new_phase;
        transition_state_.transition_progress = 0.0;
        transition_state_.transition_start = std::chrono::steady_clock::now();

        // Get transition time from target phase profile
        auto it = phase_profiles_.find(new_phase);
        if (it != phase_profiles_.end()) {
            transition_state_.transition_duration_sec = it->second.transition_time_sec;
        } else {
            transition_state_.transition_duration_sec = config_.default_transition_time_sec;
        }

        transition_state_.transition_active = true;
    }

    weights_dirty_ = true;
}

void FlightPhaseSensorWeightingAdapter::updateFlightDynamics(const FlightDynamicsState& dynamics) {
    std::lock_guard<std::mutex> lock(mutex_);

    current_dynamics_ = dynamics;
    weights_dirty_ = true;

    if (config_.enable_dynamic_adjustment) {
        metrics_.dynamics_adjustments++;
    }
}

void FlightPhaseSensorWeightingAdapter::updateFromSensorData(const SensorData& sensor_data) {
    FlightDynamicsState dynamics = createFlightDynamicsFromSensorData(sensor_data);
    updateFlightDynamics(dynamics);

    // Also auto-detect flight phase from sensor data
    FlightPhase detected_phase = detectFlightPhaseFromState(sensor_data.state);
    setCurrentFlightPhase(detected_phase, false);
}

EffectiveSensorWeights FlightPhaseSensorWeightingAdapter::getEffectiveWeights() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto start_time = std::chrono::steady_clock::now();

    // Update transition progress if active
    const_cast<FlightPhaseSensorWeightingAdapter*>(this)->updateTransition();

    if (!weights_dirty_ && !transition_state_.transition_active) {
        // Return cached weights
        return cached_weights_;
    }

    EffectiveSensorWeights result;
    result.current_phase = current_phase_;
    result.transition_active = transition_state_.transition_active;
    result.transition_progress = transition_state_.transition_progress;
    result.computation_time = std::chrono::steady_clock::now();

    // Get base weights from current phase profile
    std::array<double, static_cast<size_t>(SensorType::COUNT)> base_weights;
    base_weights.fill(1.0);

    auto it = phase_profiles_.find(transition_state_.transition_active ?
                                   transition_state_.to_phase : current_phase_);
    if (it != phase_profiles_.end()) {
        for (size_t i = 0; i < static_cast<size_t>(SensorType::COUNT); ++i) {
            base_weights[i] = it->second.sensor_weights[i].base_weight;
        }
    }

    // Handle transition blending
    if (transition_state_.transition_active) {
        std::array<double, static_cast<size_t>(SensorType::COUNT)> from_weights;
        from_weights.fill(1.0);

        auto from_it = phase_profiles_.find(transition_state_.from_phase);
        if (from_it != phase_profiles_.end()) {
            for (size_t i = 0; i < static_cast<size_t>(SensorType::COUNT); ++i) {
                from_weights[i] = from_it->second.sensor_weights[i].base_weight;
            }
        }

        base_weights = blendWeights(from_weights, base_weights, transition_state_.transition_progress);
        result.adjustment_notes = "Transitioning from phase " +
                                 std::to_string(static_cast<int>(transition_state_.from_phase)) +
                                 " to " + std::to_string(static_cast<int>(transition_state_.to_phase)) +
                                 " (" + std::to_string(transition_state_.transition_progress * 100.0) + "%)";
    }

    // Apply flight dynamics adjustments
    if (config_.enable_dynamic_adjustment) {
        result.weights = applyDynamicsAdjustment(base_weights);
        if (!result.adjustment_notes.empty()) {
            result.adjustment_notes += "; ";
        }
        result.adjustment_notes += "Dynamics adjustment applied";
    } else {
        result.weights = base_weights;
    }

    // Update cache
    cached_weights_ = result;
    weights_dirty_ = false;

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    double computation_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    const_cast<FlightPhaseSensorWeightingAdapter*>(this)->updateMetrics(computation_time_us);

    return result;
}

double FlightPhaseSensorWeightingAdapter::getSensorWeight(SensorType sensor_type) const {
    EffectiveSensorWeights weights = getEffectiveWeights();
    size_t index = static_cast<size_t>(sensor_type);
    if (index < weights.weights.size()) {
        return weights.weights[index];
    }
    return 1.0;  // Default weight
}

std::map<std::string, double> FlightPhaseSensorWeightingAdapter::getWeightsAsMap() const {
    EffectiveSensorWeights weights = getEffectiveWeights();
    std::map<std::string, double> result;

    for (size_t i = 0; i < static_cast<size_t>(SensorType::COUNT); ++i) {
        result[sensorTypeToString(static_cast<SensorType>(i))] = weights.weights[i];
    }

    return result;
}

std::string FlightPhaseSensorWeightingAdapter::sensorTypeToString(SensorType type) {
    switch (type) {
        case SensorType::GPS_POSITION: return "gps_position";
        case SensorType::GPS_VELOCITY: return "gps_velocity";
        case SensorType::INS_POSITION: return "ins_position";
        case SensorType::INS_VELOCITY: return "ins_velocity";
        case SensorType::INS_ATTITUDE: return "ins_attitude";
        case SensorType::INS_ANGULAR_RATES: return "ins_angular_rates";
        case SensorType::PITOT_AIRSPEED: return "pitot_airspeed";
        case SensorType::STATIC_ALTITUDE: return "static_altitude";
        case SensorType::AOA_VANE: return "aoa_vane";
        case SensorType::SIDESLIP_VANE: return "sideslip_vane";
        case SensorType::RADAR_ALTITUDE: return "radar_altitude";
        case SensorType::MAGNETOMETER: return "magnetometer";
        case SensorType::ACCELEROMETER: return "accelerometer";
        case SensorType::BAROMETRIC_RATE: return "barometric_rate";
        case SensorType::TOTAL_AIR_TEMPERATURE: return "total_air_temperature";
        default: return "unknown";
    }
}

SensorType FlightPhaseSensorWeightingAdapter::stringToSensorType(const std::string& name) {
    if (name == "gps_position") return SensorType::GPS_POSITION;
    if (name == "gps_velocity") return SensorType::GPS_VELOCITY;
    if (name == "ins_position") return SensorType::INS_POSITION;
    if (name == "ins_velocity") return SensorType::INS_VELOCITY;
    if (name == "ins_attitude") return SensorType::INS_ATTITUDE;
    if (name == "ins_angular_rates") return SensorType::INS_ANGULAR_RATES;
    if (name == "pitot_airspeed" || name == "airspeed") return SensorType::PITOT_AIRSPEED;
    if (name == "static_altitude" || name == "altitude") return SensorType::STATIC_ALTITUDE;
    if (name == "aoa_vane" || name == "aoa") return SensorType::AOA_VANE;
    if (name == "sideslip_vane" || name == "sideslip") return SensorType::SIDESLIP_VANE;
    if (name == "radar_altitude" || name == "radio_altitude") return SensorType::RADAR_ALTITUDE;
    if (name == "magnetometer") return SensorType::MAGNETOMETER;
    if (name == "accelerometer") return SensorType::ACCELEROMETER;
    if (name == "barometric_rate" || name == "vertical_speed") return SensorType::BAROMETRIC_RATE;
    if (name == "total_air_temperature" || name == "temperature") return SensorType::TOTAL_AIR_TEMPERATURE;
    return SensorType::GPS_POSITION;  // Default
}

bool FlightPhaseSensorWeightingAdapter::isInitialized() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_;
}

FlightPhase FlightPhaseSensorWeightingAdapter::getCurrentPhase() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_phase_;
}

WeightTransitionState FlightPhaseSensorWeightingAdapter::getTransitionState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return transition_state_;
}

FlightPhaseSensorWeightingAdapter::PerformanceMetrics
FlightPhaseSensorWeightingAdapter::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

std::vector<FlightPhaseSensorWeightingAdapter::WeightChangeRecord>
FlightPhaseSensorWeightingAdapter::getWeightChangeHistory(size_t max_records) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (weight_change_history_.size() <= max_records) {
        return weight_change_history_;
    }

    return std::vector<WeightChangeRecord>(
        weight_change_history_.end() - max_records,
        weight_change_history_.end());
}

std::string FlightPhaseSensorWeightingAdapter::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(4);

    report << "{\n";
    report << "  \"report_type\": \"Flight Phase Sensor Weighting Certification Evidence\",\n";
    report << "  \"timestamp\": \"" << std::chrono::system_clock::now().time_since_epoch().count() << "\",\n";
    report << "  \"requirement_trace\": [\n";
    report << "    {\"id\": \"DR-SIF-03\", \"description\": \"Configurable sensor weighting for fusion algorithms\"},\n";
    report << "    {\"id\": \"FR-SIF-05\", \"description\": \"Data fusion using Kalman filtering or equivalent\"},\n";
    report << "    {\"id\": \"PR-SIF-01\", \"description\": \"Process sensor data at minimum 40 Hz\"}\n";
    report << "  ],\n";

    report << "  \"configuration\": {\n";
    report << "    \"enable_dynamic_adjustment\": " << (config_.enable_dynamic_adjustment ? "true" : "false") << ",\n";
    report << "    \"enable_smooth_transitions\": " << (config_.enable_smooth_transitions ? "true" : "false") << ",\n";
    report << "    \"default_transition_time_sec\": " << config_.default_transition_time_sec << ",\n";
    report << "    \"min_weight_floor\": " << config_.min_weight_floor << "\n";
    report << "  },\n";

    report << "  \"performance_metrics\": {\n";
    report << "    \"total_weight_computations\": " << metrics_.total_weight_computations << ",\n";
    report << "    \"phase_transitions\": " << metrics_.phase_transitions << ",\n";
    report << "    \"dynamics_adjustments\": " << metrics_.dynamics_adjustments << ",\n";
    report << "    \"avg_computation_time_us\": " << metrics_.avg_computation_time_us << ",\n";
    report << "    \"max_computation_time_us\": " << metrics_.max_computation_time_us << ",\n";
    report << "    \"timing_compliance\": " << (metrics_.timing_compliance ? "true" : "false") << "\n";
    report << "  },\n";

    report << "  \"current_state\": {\n";
    report << "    \"current_phase\": " << static_cast<int>(current_phase_) << ",\n";
    report << "    \"transition_active\": " << (transition_state_.transition_active ? "true" : "false") << ",\n";
    report << "    \"transition_progress\": " << transition_state_.transition_progress << "\n";
    report << "  },\n";

    report << "  \"phase_profiles\": {\n";
    bool first_profile = true;
    for (const auto& [phase, profile] : phase_profiles_) {
        if (!first_profile) report << ",\n";
        first_profile = false;
        report << "    \"" << static_cast<int>(phase) << "\": {\n";
        report << "      \"rationale\": \"" << profile.rationale << "\",\n";
        report << "      \"transition_time_sec\": " << profile.transition_time_sec << "\n";
        report << "    }";
    }
    report << "\n  },\n";

    report << "  \"weight_change_count\": " << weight_change_history_.size() << "\n";
    report << "}\n";

    return report.str();
}

void FlightPhaseSensorWeightingAdapter::clearHistory() {
    std::lock_guard<std::mutex> lock(mutex_);
    weight_change_history_.clear();
    computation_times_.clear();
    metrics_.weight_change_records = 0;
}

void FlightPhaseSensorWeightingAdapter::setConfiguration(const Configuration& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
    weights_dirty_ = true;
}

FlightPhaseSensorWeightingAdapter::Configuration
FlightPhaseSensorWeightingAdapter::getConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_;
}

bool FlightPhaseSensorWeightingAdapter::validateWeightProfiles() const {
    // Validate that all profiles have reasonable weights
    for (const auto& [phase, profile] : phase_profiles_) {
        for (size_t i = 0; i < static_cast<size_t>(SensorType::COUNT); ++i) {
            const auto& weight = profile.sensor_weights[i];
            if (weight.base_weight < 0.0 || weight.base_weight > 1.0) {
                return false;
            }
            if (weight.min_weight < 0.0 || weight.min_weight > weight.max_weight) {
                return false;
            }
            if (weight.max_weight > 1.0) {
                return false;
            }
        }
        if (profile.transition_time_sec < 0.0) {
            return false;
        }
    }
    return true;
}

void FlightPhaseSensorWeightingAdapter::updateTransition() {
    if (!transition_state_.transition_active) {
        return;
    }

    auto now = std::chrono::steady_clock::now();
    double elapsed_sec = std::chrono::duration<double>(now - transition_state_.transition_start).count();

    if (elapsed_sec >= transition_state_.transition_duration_sec) {
        // Transition complete
        transition_state_.transition_progress = 1.0;
        transition_state_.transition_active = false;
        current_phase_ = transition_state_.to_phase;
    } else {
        // Use smooth easing function (ease-in-out)
        double t = elapsed_sec / transition_state_.transition_duration_sec;
        // Smoothstep easing: 3t^2 - 2t^3
        transition_state_.transition_progress = t * t * (3.0 - 2.0 * t);
    }

    weights_dirty_ = true;
}

std::array<double, static_cast<size_t>(SensorType::COUNT)>
FlightPhaseSensorWeightingAdapter::applyDynamicsAdjustment(
    const std::array<double, static_cast<size_t>(SensorType::COUNT)>& base_weights) const {

    std::array<double, static_cast<size_t>(SensorType::COUNT)> adjusted = base_weights;

    // GPS degradation adjustment
    if (current_dynamics_.gps_dilution_of_precision > config_.gps_degradation_threshold ||
        !current_dynamics_.gps_available) {
        double gps_reduction = current_dynamics_.gps_available ?
            std::min(0.5, (current_dynamics_.gps_dilution_of_precision - config_.gps_degradation_threshold) * 0.1) :
            0.7;
        adjusted[static_cast<size_t>(SensorType::GPS_POSITION)] *= (1.0 - gps_reduction);
        adjusted[static_cast<size_t>(SensorType::GPS_VELOCITY)] *= (1.0 - gps_reduction);
        // Compensate with increased INS weight
        adjusted[static_cast<size_t>(SensorType::INS_POSITION)] =
            std::min(1.0, adjusted[static_cast<size_t>(SensorType::INS_POSITION)] * 1.2);
        adjusted[static_cast<size_t>(SensorType::INS_VELOCITY)] =
            std::min(1.0, adjusted[static_cast<size_t>(SensorType::INS_VELOCITY)] * 1.2);
    }

    // High dynamics adjustment
    if (current_dynamics_.acceleration_g > config_.high_dynamics_threshold_g) {
        // Increase INS trust during high dynamics
        double dynamics_boost = std::min(0.15,
            (current_dynamics_.acceleration_g - config_.high_dynamics_threshold_g) * 0.3);
        adjusted[static_cast<size_t>(SensorType::INS_ATTITUDE)] =
            std::min(1.0, adjusted[static_cast<size_t>(SensorType::INS_ATTITUDE)] + dynamics_boost);
        adjusted[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)] =
            std::min(1.0, adjusted[static_cast<size_t>(SensorType::INS_ANGULAR_RATES)] + dynamics_boost);
        adjusted[static_cast<size_t>(SensorType::ACCELEROMETER)] =
            std::min(1.0, adjusted[static_cast<size_t>(SensorType::ACCELEROMETER)] + dynamics_boost);
    }

    // Turbulence adjustment
    if (current_dynamics_.turbulence_detected) {
        double reduction = config_.turbulence_weight_reduction;
        // Reduce trust in pressure based sensors during turbulence
        adjusted[static_cast<size_t>(SensorType::PITOT_AIRSPEED)] *= (1.0 - reduction * 0.5);
        adjusted[static_cast<size_t>(SensorType::STATIC_ALTITUDE)] *= (1.0 - reduction * 0.3);
        adjusted[static_cast<size_t>(SensorType::AOA_VANE)] *= (1.0 - reduction * 0.4);
        adjusted[static_cast<size_t>(SensorType::SIDESLIP_VANE)] *= (1.0 - reduction * 0.4);
        // Increase GPS weight as backup
        adjusted[static_cast<size_t>(SensorType::GPS_VELOCITY)] =
            std::min(1.0, adjusted[static_cast<size_t>(SensorType::GPS_VELOCITY)] * 1.1);
    }

    // High alpha regime adjustment
    if (current_dynamics_.high_alpha_regime) {
        // AoA becomes more critical
        adjusted[static_cast<size_t>(SensorType::AOA_VANE)] =
            std::min(1.0, adjusted[static_cast<size_t>(SensorType::AOA_VANE)] * 1.1);
        // Pitot may become less reliable at high alpha
        adjusted[static_cast<size_t>(SensorType::PITOT_AIRSPEED)] *= 0.95;
    }

    // Low altitude adjustment (radar altimeter boost)
    if (current_dynamics_.altitude_ft < 2500.0 && current_dynamics_.altitude_ft > 0.0) {
        double alt_boost = std::min(0.2, (2500.0 - current_dynamics_.altitude_ft) / 10000.0);
        adjusted[static_cast<size_t>(SensorType::RADAR_ALTITUDE)] =
            std::min(1.0, adjusted[static_cast<size_t>(SensorType::RADAR_ALTITUDE)] + alt_boost);
    }

    // Enforce minimum weight floor
    for (auto& weight : adjusted) {
        weight = std::max(config_.min_weight_floor, weight);
    }

    return adjusted;
}

std::array<double, static_cast<size_t>(SensorType::COUNT)>
FlightPhaseSensorWeightingAdapter::blendWeights(
    const std::array<double, static_cast<size_t>(SensorType::COUNT)>& from_weights,
    const std::array<double, static_cast<size_t>(SensorType::COUNT)>& to_weights,
    double progress) const {

    std::array<double, static_cast<size_t>(SensorType::COUNT)> blended;

    for (size_t i = 0; i < static_cast<size_t>(SensorType::COUNT); ++i) {
        blended[i] = from_weights[i] + progress * (to_weights[i] - from_weights[i]);
    }

    return blended;
}

void FlightPhaseSensorWeightingAdapter::recordWeightChange(
    SensorType sensor, double previous_weight, double new_weight, const std::string& reason) {

    if (!config_.enable_certification_logging) {
        return;
    }

    WeightChangeRecord record;
    record.timestamp = std::chrono::steady_clock::now();
    record.phase = current_phase_;
    record.sensor = sensor;
    record.previous_weight = previous_weight;
    record.new_weight = new_weight;
    record.reason = reason;
    record.dynamics = current_dynamics_;

    weight_change_history_.push_back(record);
    metrics_.weight_change_records++;

    // Limit history size
    if (weight_change_history_.size() > MAX_HISTORY_SIZE) {
        weight_change_history_.erase(weight_change_history_.begin());
    }
}

void FlightPhaseSensorWeightingAdapter::updateMetrics(double computation_time_us) {
    metrics_.total_weight_computations++;

    computation_times_.push_back(computation_time_us);
    if (computation_times_.size() > MAX_TIMING_SAMPLES) {
        computation_times_.erase(computation_times_.begin());
    }

    // Update max
    if (computation_time_us > metrics_.max_computation_time_us) {
        metrics_.max_computation_time_us = computation_time_us;
    }

    // Update average
    double sum = 0.0;
    for (double t : computation_times_) {
        sum += t;
    }
    metrics_.avg_computation_time_us = sum / computation_times_.size();

    // Check timing compliance (must support 40 Hz = 25ms budget)
    // Allow 1ms for weight computation (4% of budget)
    metrics_.timing_compliance = metrics_.max_computation_time_us < 1000.0;
}

// Factory and utility functions

std::unique_ptr<FlightPhaseSensorWeightingAdapter> createDefaultWeightingAdapter() {
    auto adapter = std::make_unique<FlightPhaseSensorWeightingAdapter>();
    adapter->initialize();
    return adapter;
}

FlightPhase detectFlightPhaseFromState(const AircraftState& state) {
    // Ground operations
    if (state.on_ground || state.altitude < 100.0) {
        if (state.airspeed < 30.0) {
            return FlightPhase::TAXI;
        } else if (state.airspeed < 80.0) {
            return FlightPhase::TAKEOFF_ROLL;
        } else {
            return FlightPhase::ROLLOUT;
        }
    }

    // Emergency check
    if (state.flight_phase == FlightPhase::EMERGENCY) {
        return FlightPhase::EMERGENCY;
    }

    // Low altitude phases
    if (state.altitude < 1500.0) {
        if (state.vertical_speed > 500.0) {
            return FlightPhase::INITIAL_CLIMB;
        } else if (state.vertical_speed < -300.0) {
            if (state.gear_down || state.flaps_configured) {
                return FlightPhase::LANDING;
            }
            return FlightPhase::APPROACH;
        }
    }

    // Approach/landing detection
    if (state.altitude < 3000.0 && state.vertical_speed < -200.0) {
        if (state.gear_down) {
            if (state.altitude < 500.0) {
                return FlightPhase::LANDING;
            }
            return FlightPhase::APPROACH;
        }
    }

    // High altitude phases
    if (state.altitude > 5000.0) {
        if (std::abs(state.vertical_speed) < 200.0) {
            return FlightPhase::CRUISE;
        } else if (state.vertical_speed > 200.0) {
            return FlightPhase::CLIMB;
        } else {
            return FlightPhase::DESCENT;
        }
    }

    // Default to cruise
    return FlightPhase::CRUISE;
}

FlightDynamicsState createFlightDynamicsFromSensorData(const SensorData& sensor_data) {
    FlightDynamicsState dynamics;

    dynamics.airspeed_kts = sensor_data.state.airspeed;
    dynamics.altitude_ft = sensor_data.state.altitude;
    dynamics.vertical_speed_fpm = sensor_data.state.vertical_speed;
    dynamics.bank_angle_deg = sensor_data.state.attitude.roll;
    dynamics.pitch_angle_deg = sensor_data.state.attitude.pitch;
    dynamics.load_factor_g = sensor_data.state.load_factor_g;
    dynamics.heading_rate_dps = sensor_data.state.yaw_rate;

    // Calculate acceleration magnitude
    dynamics.acceleration_g = std::sqrt(
        sensor_data.state.nx * sensor_data.state.nx +
        sensor_data.state.ny * sensor_data.state.ny +
        (sensor_data.state.nz - 1.0) * (sensor_data.state.nz - 1.0)  // Remove 1g gravity
    );

    dynamics.on_ground = sensor_data.state.on_ground;
    dynamics.gear_down = sensor_data.state.gear_down;
    dynamics.high_alpha_regime = sensor_data.state.angle_of_attack > 12.0;
    dynamics.turbulence_detected = sensor_data.state.gust_intensity > 0.3;
    dynamics.gps_available = sensor_data.gps_valid;
    dynamics.gps_dilution_of_precision = 1.0;  // Default if not available
    dynamics.timestamp = sensor_data.timestamp;

    return dynamics;
}

} // namespace ap
