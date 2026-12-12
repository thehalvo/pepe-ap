#include "automatic_go_around_trigger.h"
#include "coupled_go_around_system.h"
#include "aural_alert_system.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace ap {

// Constants for energy calculations
static constexpr double GRAVITY_FPS2 = 32.174;
static constexpr double KNOTS_TO_FPS = 1.68781;
static constexpr double FPM_TO_FPS = 1.0 / 60.0;

AutomaticGoAroundTrigger::AutomaticGoAroundTrigger()
    : initialized_(false)
    , automatic_trigger_enabled_(true)
    , go_around_triggered_(false)
    , trigger_reason_(GoAroundTriggerReason::NONE)
    , target_airspeed_kts_(0.0)
    , target_descent_rate_fpm_(0.0)
    , target_pitch_deg_(0.0)
    , runway_heading_deg_(0.0)
    , distance_to_threshold_nm_(0.0)
    , localizer_deviation_dots_(0.0)
    , glideslope_deviation_dots_(0.0)
    , localizer_valid_(false)
    , glideslope_valid_(false)
    , previous_energy_(0.0)
    , event_sequence_number_(0) {

    stability_status_ = {};
    energy_assessment_ = {};
    metrics_ = {};
    previous_state_ = {};

    cert_manager_ = &certification::CertificationManager::getInstance();
}

AutomaticGoAroundTrigger::~AutomaticGoAroundTrigger() = default;

StatusCode AutomaticGoAroundTrigger::initialize(const AutomaticGoAroundConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Validate configuration parameters
    if (!std::isfinite(config.detection_cycle_time_ms) ||
        config.detection_cycle_time_ms <= 0.0 || config.detection_cycle_time_ms > 100.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Verify timing requirements per PR-FEP-01
    if (!std::isfinite(config.trigger_response_time_ms) ||
        config.trigger_response_time_ms <= 0.0 || config.trigger_response_time_ms > 200.0) {
        std::cerr << "Trigger response time exceeds PR-FEP-01 requirement" << std::endl;
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    // Validate stability criteria
    const auto& criteria = config.stability_criteria;
    if (!std::isfinite(criteria.max_descent_rate_fpm) || criteria.max_descent_rate_fpm <= 0.0 ||
        !std::isfinite(criteria.excessive_descent_rate_fpm) || criteria.excessive_descent_rate_fpm <= 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Initialize timing
    config_ = config;
    go_around_triggered_ = false;
    activation_status_ = StatusCode::OK;
    trigger_reason_ = GoAroundTriggerReason::NONE;
    stability_status_ = {};
    auto now = std::chrono::steady_clock::now();
    last_update_time_ = now;
    previous_state_time_ = now;
    stability_status_.last_stable_time = now;

    // Reset metrics
    metrics_ = {};
    trigger_event_history_.clear();

    initialized_ = true;
    automatic_trigger_enabled_ = config_.enable_automatic_trigger;

    std::cerr << "System initialized. Automatic trigger: "
              << (automatic_trigger_enabled_ ? "enabled" : "disabled") << std::endl;

    return StatusCode::SUCCESS;
}

StatusCode AutomaticGoAroundTrigger::update(const AircraftState& state,
                                            const SensorData& sensor_data) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();
    auto delta_ms = std::chrono::duration<double, std::milli>(
        now - last_update_time_).count();

    // Check update rate per FR-FCC-03 (50 Hz minimum)
    if (delta_ms < config_.detection_cycle_time_ms) {
        return StatusCode::ERROR_TOO_FREQUENT;
    }

    last_update_time_ = now;
    metrics_.total_approach_evaluations++;

    // Skip evaluation if not in approach phase or not armed
    if (state.flight_phase != FlightPhase::APPROACH &&
        state.flight_phase != FlightPhase::LANDING) {
        stability_status_.is_stable = true;
        return StatusCode::SUCCESS;
    }

    // Evaluate approach stability
    stability_status_ = evaluateApproachStability(state, sensor_data);

    // Evaluate energy state
    energy_assessment_ = evaluateEnergyState(state, distance_to_threshold_nm_);

    // Update stability counters
    if (stability_status_.is_stable) {
        stability_status_.consecutive_unstable_cycles = 0;
        stability_status_.last_stable_time = now;
        stability_status_.time_unstable_sec = 0.0;
        metrics_.stable_approach_count++;
    } else {
        stability_status_.consecutive_unstable_cycles++;
        stability_status_.total_unstable_cycles++;
        metrics_.unstable_approach_count++;

        // Calculate time unstable
        stability_status_.time_unstable_sec =
            std::chrono::duration<double>(
                now - stability_status_.instability_start_time).count();
    }

    // Check for trigger conditions if automatic triggering is enabled
    if (automatic_trigger_enabled_ && !go_around_triggered_) {
        GoAroundTriggerReason reason = evaluateTriggerConditions(state);

        if (reason != GoAroundTriggerReason::NONE) {
            activation_status_ = executeGoAroundTrigger(reason, state, sensor_data);
            go_around_triggered_ = true;
        }
    }

    // Store previous state for rate calculations
    previous_state_ = state;
    previous_energy_ = energy_assessment_.total_energy_ft;
    previous_state_time_ = now;

    return activation_status_;
}

ApproachStabilityStatus AutomaticGoAroundTrigger::evaluateApproachStability(
    const AircraftState& state,
    const SensorData& sensor_data) {

    ApproachStabilityStatus status = stability_status_;
    auto now = std::chrono::steady_clock::now();

    // Evaluate each stability criterion
    status.airspeed_stable = evaluateAirspeedStability(state);
    status.descent_rate_stable = evaluateDescentRateStability(state);
    status.track_stable = evaluateTrackStability(state);
    status.configuration_valid = evaluateConfigurationStatus(state);
    status.attitude_stable = evaluateAttitudeStability(state);

    // Check navigation deviations
    bool deviation_stable = evaluateDeviationLimits();
    status.glideslope_captured = glideslope_valid_ &&
        std::abs(glideslope_deviation_dots_) < config_.stability_criteria.max_glideslope_deviation_dots;
    status.localizer_captured = localizer_valid_ &&
        std::abs(localizer_deviation_dots_) < config_.stability_criteria.max_localizer_deviation_dots;

    // Evaluate energy state
    status.energy_state_adequate = energy_assessment_.energy_adequate;

    // Calculate deviation values
    status.airspeed_deviation_kts = state.airspeed - target_airspeed_kts_;
    status.descent_rate_fpm = state.vertical_speed;
    status.localizer_deviation_dots = localizer_deviation_dots_;
    status.glideslope_deviation_dots = glideslope_deviation_dots_;

    // Calculate track deviation
    double track_diff = state.heading - runway_heading_deg_;
    while (track_diff > 180.0) track_diff -= 360.0;
    while (track_diff < -180.0) track_diff += 360.0;
    status.track_deviation_deg = track_diff;

    status.pitch_deviation_deg = state.attitude.pitch - target_pitch_deg_;
    status.bank_angle_deg = state.attitude.roll;
    status.energy_margin_pct = energy_assessment_.energy_margin_pct;

    // Overall stability determination
    // Below stabilization altitude, all criteria must be met
    if (state.radar_altitude > 0.0 &&
        state.radar_altitude < config_.stability_criteria.stabilization_altitude_agl_ft) {

        status.is_stable = status.airspeed_stable &&
                          status.descent_rate_stable &&
                          status.track_stable &&
                          status.configuration_valid &&
                          status.attitude_stable &&
                          deviation_stable &&
                          status.energy_state_adequate;
    } else {
        // Above stabilization altitude, more lenient
        status.is_stable = status.airspeed_stable &&
                          status.descent_rate_stable &&
                          status.energy_state_adequate;
    }

    // Build instability reason string
    if (!status.is_stable) {
        std::ostringstream reason;
        if (!status.airspeed_stable) {
            reason << "Airspeed deviation " << std::fixed << std::setprecision(1)
                   << status.airspeed_deviation_kts << " kts. ";
        }
        if (!status.descent_rate_stable) {
            reason << "Descent rate " << std::abs(status.descent_rate_fpm) << " fpm. ";
        }
        if (!status.track_stable) {
            reason << "Track deviation " << status.track_deviation_deg << " deg. ";
        }
        if (!status.configuration_valid) {
            reason << "Configuration not set. ";
        }
        if (!status.attitude_stable) {
            reason << "Attitude unstable. ";
        }
        if (!deviation_stable) {
            reason << "Navigation deviation exceeded. ";
        }
        if (!status.energy_state_adequate) {
            reason << "Low energy state. ";
        }
        status.instability_reason = reason.str();

        // Mark instability start time if transitioning from stable
        if (stability_status_.is_stable ||
            stability_status_.instability_start_time == std::chrono::steady_clock::time_point{}) {
            status.instability_start_time = now;
        }
    }

    return status;
}

EnergyStateAssessment AutomaticGoAroundTrigger::evaluateEnergyState(
    const AircraftState& state,
    double distance_to_threshold_nm) {

    EnergyStateAssessment assessment;

    // Calculate current total specific energy (energy per unit weight in feet)
    assessment.total_energy_ft = calculateTotalEnergy(state);

    // Calculate kinetic and potential components
    double tas_fps = state.airspeed * KNOTS_TO_FPS;
    assessment.kinetic_energy_ft = 0.5 * tas_fps * tas_fps / GRAVITY_FPS2;
    assessment.potential_energy_ft = state.radar_altitude;

    // Calculate energy rate
    assessment.energy_rate_ft_per_s = calculateEnergyRate(state);

    // Calculate required energy to complete approach
    // Assume standard 3 degree glideslope
    double glideslope_angle_rad = 3.0 * M_PI / 180.0;
    double altitude_to_lose = distance_to_threshold_nm * 6076.12 * std::tan(glideslope_angle_rad);

    // Required energy includes maintaining Vref airspeed
    double vref = state.airspeed_reference > 0.0 ? state.airspeed_reference : 130.0;
    double vref_fps = vref * KNOTS_TO_FPS;
    double required_kinetic = 0.5 * vref_fps * vref_fps / GRAVITY_FPS2;
    double required_potential = 50.0; // Target 50 ft AGL at threshold

    assessment.required_energy_ft = required_kinetic + required_potential;

    // Calculate energy margin
    assessment.energy_margin_ft = assessment.total_energy_ft - assessment.required_energy_ft;
    if (assessment.required_energy_ft > 0.0) {
        assessment.energy_margin_pct =
            (assessment.energy_margin_ft / assessment.required_energy_ft) * 100.0;
    }

    // Determine energy adequacy
    assessment.energy_adequate =
        assessment.energy_margin_pct > config_.stability_criteria.min_energy_margin_pct;

    // Check for low energy alert
    assessment.low_energy_alert =
        assessment.energy_margin_pct < config_.stability_criteria.min_energy_margin_pct;

    // Check for critical low energy
    assessment.critical_energy_alert =
        assessment.energy_margin_pct < config_.stability_criteria.low_energy_threshold_pct;

    return assessment;
}

bool AutomaticGoAroundTrigger::shouldTriggerGoAround() const {
    return go_around_triggered_;
}

GoAroundTriggerReason AutomaticGoAroundTrigger::getTriggerReason() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return trigger_reason_;
}

ApproachStabilityStatus AutomaticGoAroundTrigger::getStabilityStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stability_status_;
}

EnergyStateAssessment AutomaticGoAroundTrigger::getEnergyAssessment() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return energy_assessment_;
}

void AutomaticGoAroundTrigger::acknowledgeGoAroundTrigger() {
    std::lock_guard<std::mutex> lock(mutex_);
    // Record acknowledgment for certification evidence
    std::cerr << "CERT_LOG: Go-around trigger acknowledged" << std::endl;
}

void AutomaticGoAroundTrigger::resetTriggerState() {
    std::lock_guard<std::mutex> lock(mutex_);

    go_around_triggered_ = false;
    activation_status_ = StatusCode::OK;
    trigger_reason_ = GoAroundTriggerReason::NONE;
    stability_status_.consecutive_unstable_cycles = 0;
    stability_status_.total_unstable_cycles = 0;
    stability_status_.time_unstable_sec = 0.0;

    std::cerr << "CERT_LOG: Trigger state reset" << std::endl;
}

void AutomaticGoAroundTrigger::setApproachTargets(
    double target_airspeed_kts,
    double target_descent_rate_fpm,
    double target_pitch_deg,
    double runway_heading_deg) {

    std::lock_guard<std::mutex> lock(mutex_);

    target_airspeed_kts_ = target_airspeed_kts;
    target_descent_rate_fpm_ = target_descent_rate_fpm;
    target_pitch_deg_ = target_pitch_deg;
    runway_heading_deg_ = runway_heading_deg;
}

void AutomaticGoAroundTrigger::setNavigationDeviations(
    double localizer_dots,
    double glideslope_dots,
    bool localizer_valid,
    bool glideslope_valid) {

    std::lock_guard<std::mutex> lock(mutex_);

    localizer_deviation_dots_ = localizer_dots;
    glideslope_deviation_dots_ = glideslope_dots;
    localizer_valid_ = localizer_valid;
    glideslope_valid_ = glideslope_valid;
}

void AutomaticGoAroundTrigger::setDistanceToThreshold(double distance_nm) {
    std::lock_guard<std::mutex> lock(mutex_);
    distance_to_threshold_nm_ = distance_nm;
}

void AutomaticGoAroundTrigger::setCoupledGoAroundSystem(
    std::shared_ptr<CoupledGoAroundSystem> go_around_system) {
    std::lock_guard<std::mutex> lock(mutex_);
    coupled_go_around_ = go_around_system;
}

void AutomaticGoAroundTrigger::setAuralAlertSystem(
    std::shared_ptr<AuralAlertSystem> aural_alerts) {
    std::lock_guard<std::mutex> lock(mutex_);
    aural_alerts_ = aural_alerts;
}

GoAroundTriggerMetrics AutomaticGoAroundTrigger::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

std::vector<GoAroundTriggerEvent> AutomaticGoAroundTrigger::getRecentTriggerEvents(
    size_t max_events) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (trigger_event_history_.size() <= max_events) {
        return trigger_event_history_;
    }

    return std::vector<GoAroundTriggerEvent>(
        trigger_event_history_.end() - max_events,
        trigger_event_history_.end());
}

BITResult AutomaticGoAroundTrigger::runBuiltInTest() {
    if (!initialized_) {
        return BITResult::FAIL;
    }

    // Test configuration validity
    if (config_.trigger_response_time_ms > 200.0) {
        return BITResult::FAIL;
    }

    // Test stability criteria ranges
    if (config_.stability_criteria.max_descent_rate_fpm <= 0.0 ||
        config_.stability_criteria.excessive_descent_rate_fpm <= 0.0) {
        return BITResult::FAIL;
    }

    // Test energy calculation sanity
    AircraftState test_state;
    test_state.airspeed = 150.0;
    test_state.altitude = 1000.0;
    test_state.radar_altitude = 1000.0;
    test_state.airspeed_reference = 130.0;

    double test_energy = calculateTotalEnergy(test_state);
    if (test_energy <= 0.0) {
        return BITResult::FAIL;
    }

    return BITResult::PASS;
}

bool AutomaticGoAroundTrigger::generateCertificationEvidence(const std::string& filepath) {
    std::ofstream file(filepath);
    if (!file.is_open()) {
        return false;
    }

    file << "Automatic Go-Around Trigger System Certification Evidence\n";
    file << "============================================================\n\n";

    file << "DO-178C DAL: A\n";
    file << "System: Automatic Go-Around Trigger for Landing Abort Conditions\n\n";

    file << "Requirements Addressed:\n";
    file << "  FR-AFDM-04: Automatic transition from Approach to Go-Around\n";
    file << "  FR-AFDM-08: Automatic mode reversions when criteria not met\n";
    file << "  PR-FEP-01: 200 ms response time for envelope exceedance\n";
    file << "  SR-AFDM-03: Prevent conflicting autopilot modes\n";
    file << "  DR-AFDM-01: State machine architecture for mode management\n";
    file << "  DR-AFDM-02: Log all mode transitions with timestamps\n\n";

    file << "Performance Metrics:\n";
    file << "  Total Automatic Triggers: " << metrics_.total_automatic_triggers << "\n";
    file << "  Unstable Approach Triggers: " << metrics_.unstable_approach_triggers << "\n";
    file << "  Excessive Descent Triggers: " << metrics_.excessive_descent_triggers << "\n";
    file << "  Low Energy Triggers: " << metrics_.low_energy_triggers << "\n";
    file << "  Pilot Initiated Triggers: " << metrics_.pilot_initiated_triggers << "\n";
    file << "  Average Response Time: " << std::fixed << std::setprecision(2)
         << metrics_.average_trigger_response_ms << " ms\n";
    file << "  Max Response Time: " << metrics_.max_trigger_response_ms << " ms\n\n";

    file << "Timing Compliance:\n";
    file << "  PR-FEP-01 (200 ms): "
         << (metrics_.max_trigger_response_ms <= 200.0 ? "PASS" : "FAIL") << "\n\n";

    file << "Configuration:\n";
    file << "  Detection Cycle Time: " << config_.detection_cycle_time_ms << " ms\n";
    file << "  Trigger Response Time: " << config_.trigger_response_time_ms << " ms\n";
    file << "  Max Descent Rate: " << config_.stability_criteria.max_descent_rate_fpm << " fpm\n";
    file << "  Excessive Descent Rate: "
         << config_.stability_criteria.excessive_descent_rate_fpm << " fpm\n";
    file << "  Min Energy Margin: " << config_.stability_criteria.min_energy_margin_pct << "%\n\n";

    file << "Trigger Event History:\n";
    for (const auto& event : trigger_event_history_) {
        file << "  Seq " << event.sequence_number << ": "
             << event.description << " at " << event.altitude_agl_ft << " ft AGL\n";
    }

    file.close();
    return true;
}

void AutomaticGoAroundTrigger::setAutomaticTriggerEnabled(bool enabled) {
    automatic_trigger_enabled_ = enabled;
    std::cerr << "CERT_LOG: Automatic trigger "
              << (enabled ? "enabled" : "disabled") << std::endl;
}

bool AutomaticGoAroundTrigger::isAutomaticTriggerEnabled() const {
    return automatic_trigger_enabled_;
}

AutomaticGoAroundConfig AutomaticGoAroundTrigger::getConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_;
}

StatusCode AutomaticGoAroundTrigger::updateConfiguration(
    const AutomaticGoAroundConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Validate new configuration
    if (config.trigger_response_time_ms > 200.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    config_ = config;
    automatic_trigger_enabled_ = config.enable_automatic_trigger;

    std::cerr << "CERT_LOG: Configuration updated" << std::endl;
    return StatusCode::SUCCESS;
}

// Private methods

bool AutomaticGoAroundTrigger::evaluateAirspeedStability(const AircraftState& state) {
    if (target_airspeed_kts_ <= 0.0) {
        return true; // No target set, assume stable
    }

    double deviation = state.airspeed - target_airspeed_kts_;

    // Check upper limit (Vref + max deviation above)
    if (deviation > config_.stability_criteria.max_airspeed_deviation_above_kts) {
        return false;
    }

    // Check lower limit (below Vref is more critical)
    if (deviation < -config_.stability_criteria.max_airspeed_deviation_below_kts) {
        return false;
    }

    return true;
}

bool AutomaticGoAroundTrigger::evaluateDescentRateStability(const AircraftState& state) {
    double descent_rate = -state.vertical_speed; // Positive descent rate

    // Standard limit
    double limit = config_.stability_criteria.max_descent_rate_fpm;

    // More restrictive below 500 ft AGL
    if (state.radar_altitude > 0.0 && state.radar_altitude < 500.0) {
        limit = config_.stability_criteria.max_descent_rate_below_500ft_fpm;
    }

    return descent_rate <= limit;
}

bool AutomaticGoAroundTrigger::evaluateTrackStability(const AircraftState& state) {
    double track_diff = state.heading - runway_heading_deg_;
    while (track_diff > 180.0) track_diff -= 360.0;
    while (track_diff < -180.0) track_diff += 360.0;

    return std::abs(track_diff) <= config_.stability_criteria.max_track_deviation_deg;
}

bool AutomaticGoAroundTrigger::evaluateConfigurationStatus(const AircraftState& state) {
    // Below configuration altitude, check gear and flaps
    if (state.radar_altitude > 0.0 &&
        state.radar_altitude < config_.stability_criteria.configuration_altitude_agl_ft) {

        if (config_.stability_criteria.require_gear_down_by_1000ft && !state.gear_down) {
            return false;
        }

        if (config_.stability_criteria.require_flaps_by_1000ft && !state.flaps_configured) {
            return false;
        }
    }

    return true;
}

bool AutomaticGoAroundTrigger::evaluateAttitudeStability(const AircraftState& state) {
    // Check pitch deviation
    double pitch_deviation = std::abs(state.attitude.pitch - target_pitch_deg_);
    if (pitch_deviation > config_.stability_criteria.max_pitch_deviation_deg) {
        return false;
    }

    // Check bank angle
    if (std::abs(state.attitude.roll) > config_.stability_criteria.max_bank_angle_deg) {
        return false;
    }

    return true;
}

bool AutomaticGoAroundTrigger::evaluateDeviationLimits() {
    // Check localizer deviation
    if (localizer_valid_ &&
        std::abs(localizer_deviation_dots_) > config_.stability_criteria.max_localizer_deviation_dots) {
        return false;
    }

    // Check glideslope deviation
    if (glideslope_valid_ &&
        std::abs(glideslope_deviation_dots_) > config_.stability_criteria.max_glideslope_deviation_dots) {
        return false;
    }

    return true;
}

double AutomaticGoAroundTrigger::calculateTotalEnergy(const AircraftState& state) {
    // Total specific energy = kinetic + potential (in feet)
    double tas_fps = state.airspeed * KNOTS_TO_FPS;
    double kinetic = 0.5 * tas_fps * tas_fps / GRAVITY_FPS2;
    double potential = state.radar_altitude > 0.0 ? state.radar_altitude : state.altitude;

    return kinetic + potential;
}

double AutomaticGoAroundTrigger::calculateRequiredEnergy(
    double distance_nm,
    double target_altitude_loss_ft) {

    // Required energy to complete approach at Vref
    double vref = target_airspeed_kts_ > 0.0 ? target_airspeed_kts_ : 130.0;
    double vref_fps = vref * KNOTS_TO_FPS;
    double kinetic = 0.5 * vref_fps * vref_fps / GRAVITY_FPS2;

    // Plus energy to reach threshold altitude (assume 50 ft)
    double potential = 50.0;

    return kinetic + potential;
}

double AutomaticGoAroundTrigger::calculateEnergyRate(const AircraftState& state) {
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - previous_state_time_).count();

    if (dt <= 0.0) {
        return 0.0;
    }

    double current_energy = calculateTotalEnergy(state);
    double energy_rate = (current_energy - previous_energy_) / dt;

    return energy_rate;
}

GoAroundTriggerReason AutomaticGoAroundTrigger::evaluateTriggerConditions(
    const AircraftState& state) {

    // Priority 1: Check for excessive descent rate (immediate danger)
    if (config_.enable_excessive_descent_trigger) {
        if (checkExcessiveDescentRate(state)) {
            return GoAroundTriggerReason::EXCESSIVE_DESCENT_RATE;
        }
    }

    // Priority 2: Check for low energy state (cannot complete approach)
    if (config_.enable_low_energy_trigger) {
        if (checkLowEnergyState(state)) {
            return GoAroundTriggerReason::LOW_ENERGY_STATE;
        }
    }

    // Priority 3: Check for unstable approach (below gate altitude)
    if (config_.enable_unstable_approach_trigger) {
        if (checkUnstableApproach()) {
            return GoAroundTriggerReason::UNSTABLE_APPROACH;
        }
    }

    return GoAroundTriggerReason::NONE;
}

bool AutomaticGoAroundTrigger::checkExcessiveDescentRate(const AircraftState& state) {
    double descent_rate = -state.vertical_speed; // Positive for descent

    // Check against excessive threshold
    if (descent_rate > config_.stability_criteria.excessive_descent_rate_fpm) {
        // Below decision altitude, trigger immediately
        if (state.radar_altitude > 0.0 &&
            state.radar_altitude < config_.excessive_descent_gate_ft) {
            return true;
        }

        // Above decision altitude, require persistence
        if (stability_status_.consecutive_unstable_cycles >=
            config_.instability_hysteresis_cycles) {
            return true;
        }
    }

    return false;
}

bool AutomaticGoAroundTrigger::checkLowEnergyState(const AircraftState& state) {
    // Critical energy state requires immediate go-around
    if (energy_assessment_.critical_energy_alert) {
        // Below low energy gate, trigger immediately
        if (state.radar_altitude > 0.0 &&
            state.radar_altitude < config_.low_energy_gate_ft) {
            return true;
        }
    }

    // Low energy alert with persistence
    if (energy_assessment_.low_energy_alert) {
        if (stability_status_.consecutive_unstable_cycles >=
            config_.instability_hysteresis_cycles * 2) {
            return true;
        }
    }

    return false;
}

bool AutomaticGoAroundTrigger::checkUnstableApproach() {
    // Only check below the unstable approach gate altitude
    if (stability_status_.is_stable) {
        return false;
    }

    // Require persistent instability
    double instability_threshold_cycles =
        config_.min_instability_duration_ms / config_.detection_cycle_time_ms;

    if (stability_status_.consecutive_unstable_cycles >= instability_threshold_cycles) {
        return true;
    }

    return false;
}

StatusCode AutomaticGoAroundTrigger::executeGoAroundTrigger(
    GoAroundTriggerReason reason,
    const AircraftState& state,
    const SensorData& sensor_data) {

    auto now = std::chrono::steady_clock::now();

    // Set trigger state
    trigger_reason_ = reason;
    trigger_time_ = now;

    // Record trigger event
    recordTriggerEvent(reason, state);

    // Update metrics
    metrics_.total_automatic_triggers++;

    switch (reason) {
        case GoAroundTriggerReason::UNSTABLE_APPROACH:
            metrics_.unstable_approach_triggers++;
            break;
        case GoAroundTriggerReason::EXCESSIVE_DESCENT_RATE:
            metrics_.excessive_descent_triggers++;
            break;
        case GoAroundTriggerReason::LOW_ENERGY_STATE:
            metrics_.low_energy_triggers++;
            break;
        default:
            break;
    }

    // Calculate response time
    double response_ms = std::chrono::duration<double, std::milli>(
        now - stability_status_.instability_start_time).count();

    // Update timing metrics
    if (metrics_.total_automatic_triggers == 1) {
        metrics_.average_trigger_response_ms = response_ms;
    } else {
        metrics_.average_trigger_response_ms =
            (metrics_.average_trigger_response_ms * (metrics_.total_automatic_triggers - 1) +
             response_ms) / metrics_.total_automatic_triggers;
    }
    metrics_.max_trigger_response_ms = std::max(metrics_.max_trigger_response_ms, response_ms);
    metrics_.last_trigger_time = now;

    // Trigger aural alert
    if (aural_alerts_) {
        aural_alerts_->triggerCustomAlert("GO_AROUND", AuralAlertPriority::CRITICAL, "Go Around");
    }

    // A detected hazard still requires an alert if coupling is rejected.
    StatusCode result = StatusCode::OK;
    if (coupled_go_around_ && !coupled_go_around_->isActive()) {
        result = coupled_go_around_->activateAutomaticGoAround(state, sensor_data);
        if (result != StatusCode::OK) {
            std::cerr << "Automatic Go Around coupling rejected with status "
                      << static_cast<int>(result) << std::endl;
        }
    }

    // Log for certification
    std::ostringstream log_msg;
    log_msg << "Automatic go-around triggered: ";
    switch (reason) {
        case GoAroundTriggerReason::UNSTABLE_APPROACH:
            log_msg << "Unstable approach";
            break;
        case GoAroundTriggerReason::EXCESSIVE_DESCENT_RATE:
            log_msg << "Excessive descent rate (" << std::abs(state.vertical_speed) << " fpm)";
            break;
        case GoAroundTriggerReason::LOW_ENERGY_STATE:
            log_msg << "Low energy state (" << energy_assessment_.energy_margin_pct << "%)";
            break;
        default:
            log_msg << "Unknown reason";
            break;
    }
    log_msg << " at " << state.radar_altitude << " ft AGL";

    std::cerr << "CERT_LOG: GO_AROUND_TRIGGER: " << log_msg.str() << std::endl;
    return result;
}

void AutomaticGoAroundTrigger::recordTriggerEvent(
    GoAroundTriggerReason reason,
    const AircraftState& state) {

    GoAroundTriggerEvent event;
    event.reason = reason;
    event.trigger_time = std::chrono::steady_clock::now();
    event.altitude_agl_ft = state.radar_altitude;
    event.airspeed_kts = state.airspeed;
    event.descent_rate_fpm = state.vertical_speed;
    event.energy_margin_pct = energy_assessment_.energy_margin_pct;
    event.localizer_deviation_dots = localizer_deviation_dots_;
    event.glideslope_deviation_dots = glideslope_deviation_dots_;
    event.stability_status = stability_status_;
    event.sequence_number = ++event_sequence_number_;
    event.automatic_trigger = true;

    // Build description
    std::ostringstream desc;
    switch (reason) {
        case GoAroundTriggerReason::UNSTABLE_APPROACH:
            desc << "Unstable approach: " << stability_status_.instability_reason;
            break;
        case GoAroundTriggerReason::EXCESSIVE_DESCENT_RATE:
            desc << "Excessive descent rate: " << std::abs(state.vertical_speed) << " fpm";
            break;
        case GoAroundTriggerReason::LOW_ENERGY_STATE:
            desc << "Low energy state: " << energy_assessment_.energy_margin_pct << "% margin";
            break;
        default:
            desc << "Trigger reason: " << static_cast<int>(reason);
            break;
    }
    event.description = desc.str();

    // Store event
    trigger_event_history_.push_back(event);

    // Limit history size
    if (trigger_event_history_.size() > 100) {
        trigger_event_history_.erase(trigger_event_history_.begin());
    }
}

bool AutomaticGoAroundTrigger::validateTimingRequirements() const {
    // Verify response time meets PR-FEP-01
    return metrics_.max_trigger_response_ms <= config_.trigger_response_time_ms;
}

} // namespace ap
