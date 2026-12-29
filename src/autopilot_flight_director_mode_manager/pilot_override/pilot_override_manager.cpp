#include "pilot_override_manager.h"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace ap {

namespace {
constexpr double kNeutralLimit = 0.05;

std::chrono::duration<double, std::milli> releaseObservationLimit(const OverrideDetectionConfig& config) {
    using Duration = std::chrono::duration<double, std::milli>;
    return std::min(Duration{config.detection_timeout}, Duration{PilotInputSample::maximum_age_ms});
}
}

PilotOverrideManager::PilotOverrideManager(const AircraftConfiguration& config)
    : aircraft_config_(config),
      override_active_(false),
      last_update_time_(std::chrono::steady_clock::now()) {
    
    // Initialize default detection configuration
    detection_config_.detection_timeout = std::chrono::milliseconds(100);
    detection_config_.confirmation_time = std::chrono::milliseconds(50);
    detection_config_.hysteresis_time = std::chrono::milliseconds(200);
    
    // Default force thresholds by flight phase
    detection_config_.elevator_force_thresholds[FlightPhase::CRUISE] = 0.2;
    detection_config_.elevator_force_thresholds[FlightPhase::APPROACH] = 0.15;
    detection_config_.elevator_force_thresholds[FlightPhase::LANDING] = 0.1;
    detection_config_.elevator_force_thresholds[FlightPhase::CLIMB] = 0.25;
    detection_config_.elevator_force_thresholds[FlightPhase::DESCENT] = 0.25;
    
    detection_config_.aileron_force_thresholds[FlightPhase::CRUISE] = 0.2;
    detection_config_.aileron_force_thresholds[FlightPhase::APPROACH] = 0.15;
    detection_config_.aileron_force_thresholds[FlightPhase::LANDING] = 0.1;
    detection_config_.aileron_force_thresholds[FlightPhase::CLIMB] = 0.25;
    detection_config_.aileron_force_thresholds[FlightPhase::DESCENT] = 0.25;
    
    detection_config_.rudder_force_thresholds[FlightPhase::CRUISE] = 0.3;
    detection_config_.rudder_force_thresholds[FlightPhase::APPROACH] = 0.2;
    detection_config_.rudder_force_thresholds[FlightPhase::LANDING] = 0.15;
    detection_config_.rudder_force_thresholds[FlightPhase::CLIMB] = 0.3;
    detection_config_.rudder_force_thresholds[FlightPhase::DESCENT] = 0.3;
    
    // Rate thresholds (per second)
    detection_config_.elevator_rate_threshold = 0.5;
    detection_config_.aileron_rate_threshold = 0.5;
    detection_config_.rudder_rate_threshold = 0.4;
    
    // Multi-input detection
    detection_config_.require_multiple_axes = false;
    detection_config_.simultaneous_input_window_ms = 100.0;
    
    // Advanced features
    detection_config_.enable_predictive_detection = true;
    detection_config_.enable_tactile_feedback = true;
    
    // Initialize default transition configuration
    transition_config_.fade_out_duration = std::chrono::milliseconds(500);
    transition_config_.ramp_down_duration = std::chrono::milliseconds(300);
    transition_config_.hysteresis_duration = std::chrono::milliseconds(2000);
    
    transition_config_.enable_smooth_handover = true;
    transition_config_.preserve_trim_state = true;
    transition_config_.enable_command_blending = true;
    
    transition_config_.auto_resume_capability = false;  // Require explicit re-engagement
    transition_config_.min_manual_time = std::chrono::milliseconds(5000);
    
    transition_config_.max_attitude_deviation_deg = 5.0;
    transition_config_.max_control_rate_change = 0.1;  // Per second
    
    // Initialize override state
    current_state_.is_active = false;
    current_state_.is_confirmed = false;
    current_state_.detection_method = OverrideDetectionMethod::CONTROL_FORCE;
    current_state_.transition_in_progress = false;
    current_state_.transition_progress = 0.0;
    current_state_.timing_requirements_met = true;
    
    // Initialize performance metrics
    performance_metrics_["detection_time_ms"] = 0.0;
    performance_metrics_["transition_time_ms"] = 0.0;
    performance_metrics_["override_count"] = 0.0;
    performance_metrics_["avg_detection_time_ms"] = 0.0;
    performance_metrics_["avg_transition_time_ms"] = 0.0;
    performance_metrics_["timing_violations"] = 0.0;
    
    // Reserve space for input history
    input_history_.reserve(INPUT_HISTORY_SIZE);
}

PilotOverrideManager::~PilotOverrideManager() = default;

StatusCode PilotOverrideManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset all state
    override_active_.store(false);
    
    current_state_ = {};
    current_state_.timing_requirements_met = true;
    release_axes_ = {};

    // Clear history
    input_history_.clear();
    override_events_.clear();
    
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

StatusCode PilotOverrideManager::configure(const OverrideDetectionConfig& detection_config,
                                          const OverrideTransitionConfig& transition_config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    detection_config_ = detection_config;
    transition_config_ = transition_config;
    for (auto& axis : release_axes_) axis.neutral_since = {};
    
    return StatusCode::OK;
}

StatusCode PilotOverrideManager::processInputs(const AircraftState& state,
                                              const ControlCommands& pilot_input,
                                              FlightPhase current_phase,
                                              AutopilotMode active_mode) {
    auto sample = PilotInputSample::simultaneous(pilot_input, std::chrono::steady_clock::now());
    sample.commands.valid = true;
    return processInputSample(state, sample, current_phase, active_mode);
}

StatusCode PilotOverrideManager::processInputSample(const AircraftState& state,
                                                   const PilotInputSample& sample,
                                                   FlightPhase current_phase,
                                                   AutopilotMode active_mode) {
    std::function<void(const OverrideState&)> callback;
    OverrideState callback_state{};

    {
        std::lock_guard<std::mutex> lock(mutex_);
    
    auto processing_start = std::chrono::steady_clock::now();
    synchronizeTransitionStateUnlocked(processing_start);
    detection_start_time_ = processing_start;
    
    // Preserve the observation time of each axis through scheduled reads.
    auto observation = sample;
    observation.commands = sample.current(processing_start);
    if (!observation.commands.valid) {
        for (auto& axis : release_axes_) axis.neutral_since = {};
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    for (auto& received : observation.received_at) {
        if (!PilotInputSample::fresh(received, processing_start)) received = {};
    }
    const auto& pilot_input = observation.commands;
    updateInputHistory(observation);
    
    // Multiple detection methods for robust override detection
    bool override_detected = false;
    OverrideDetectionMethod detection_method = OverrideDetectionMethod::CONTROL_FORCE;
    
    // Method 1: Force/displacement threshold detection
    if (detectForceOverride(pilot_input, current_phase)) {
        override_detected = true;
        detection_method = OverrideDetectionMethod::CONTROL_FORCE;
        current_state_.force_threshold_exceeded = true;
    }
    
    // Method 2: Rate of change detection
    if (detectRateOverride(pilot_input)) {
        override_detected = true;
        detection_method = OverrideDetectionMethod::CONTROL_RATE;
        current_state_.rate_threshold_exceeded = true;
    }
    
    // Method 3: Multiple simultaneous input detection
    if (detectMultipleInputOverride(pilot_input)) {
        override_detected = true;
        detection_method = OverrideDetectionMethod::MULTIPLE_INPUTS;
        current_state_.multiple_axes_active = true;
    }
    
    // Method 4: Predictive detection (if enabled)
    if (detection_config_.enable_predictive_detection && 
        detectPredictiveOverride(pilot_input, state)) {
        override_detected = true;
        detection_method = OverrideDetectionMethod::FLIGHT_PHASE_ADAPTIVE;
    }

    if (detection_config_.require_multiple_axes &&
        !detectMultipleInputOverride(pilot_input)) {
        override_detected = false;
    }
    
    // Process override state changes
    if (override_detected && !current_state_.is_active) {
        // New override detected
        if (validateDetectionTiming(processing_start)) {
            StatusCode result = startGracefulTransition(detection_method, active_mode);
            if (result == StatusCode::OK) {
                const auto detection_completed = std::chrono::steady_clock::now();
                const auto detection_time = detection_completed - observation.latest();
                current_state_.detection_time_ms = 
                    std::chrono::duration<double, std::milli>(detection_time).count();
                current_state_.timing_requirements_met = 
                    (detection_time <= detection_config_.detection_timeout);
                recordOverrideEvent(detection_method, state, pilot_input);
                
                callback = state_change_callback_;
                callback_state = current_state_;
            }
        } else {
            // Timing violation
            performance_metrics_["timing_violations"]++;
            std::cerr << "ERROR: Pilot override detection timing violation" << std::endl;
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
    }

    if (current_state_.is_active && !current_state_.disconnect_switch_pressed) {
        updateReleaseEvidence(observation, processing_start, override_detected);
    }

    if (override_detected) {
        updatePerformanceMetrics();
    }

    last_update_time_ = std::chrono::steady_clock::now();
    
    }

    if (callback) {
        callback(callback_state);
    }

    return StatusCode::OK;
}

bool PilotOverrideManager::isOverrideActive() const {
    return override_active_.load();
}

bool PilotOverrideManager::isTransitionInProgress() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return transitionStateAtUnlocked(std::chrono::steady_clock::now()).transition_in_progress;
}

OverrideState PilotOverrideManager::getOverrideState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return transitionStateAtUnlocked(std::chrono::steady_clock::now());
}

double PilotOverrideManager::getTransitionProgress() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return transitionStateAtUnlocked(std::chrono::steady_clock::now()).transition_progress;
}

ControlCommands PilotOverrideManager::processGracefulTransition(
    const ControlCommands& autopilot_commands,
    const ControlCommands& pilot_commands) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!transition_config_.enable_command_blending || !current_state_.transition_in_progress) {
        // No blending or not in transition - return appropriate commands
        return current_state_.is_active ? pilot_commands : autopilot_commands;
    }
    
    return updateTransitionProgress(autopilot_commands, pilot_commands);
}

StatusCode PilotOverrideManager::forceOverride(const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (current_state_.disconnect_switch_pressed) return StatusCode::OK;
    current_state_.disconnect_switch_pressed = true;

    // Immediate override with minimal transition time
    current_state_.is_active = true;
    current_state_.is_confirmed = true;
    current_state_.detection_method = OverrideDetectionMethod::DISCONNECT_SWITCH;
    current_state_.start_time = std::chrono::steady_clock::now();
    current_state_.transition_start = current_state_.start_time;
    current_state_.transition_time_ms = 0.0;
    current_state_.transition_in_progress = false;
    current_state_.transition_progress = 1.0;  // Immediately full manual
    release_axes_.fill(AxisRelease{true, current_state_.start_time, {}});
    
    override_active_.store(true);
    
    // Log forced override event
    OverrideEvent event;
    event.timestamp = current_state_.start_time;
    event.method = OverrideDetectionMethod::DISCONNECT_SWITCH;
    event.reason = "Forced override: " + reason;
    event.detection_time_ms = 0.0;  // Immediate
    event.transition_time_ms = 0.0;  // Immediate
    
    override_events_.push_back(event);
    if (override_events_.size() > MAX_EVENT_HISTORY) {
        override_events_.erase(override_events_.begin());
    }
    
    std::cout << "FORCED AUTOPILOT OVERRIDE: " << reason << std::endl;
    
    return StatusCode::OK;
}

void PilotOverrideManager::releaseDisconnectSwitch() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!current_state_.disconnect_switch_pressed) return;
    current_state_.disconnect_switch_pressed = false;
    release_axes_.fill(AxisRelease{true, std::chrono::steady_clock::now(), {}});
}

StatusCode PilotOverrideManager::clearOverride(const PilotInputSample* latest_sample) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    synchronizeTransitionStateUnlocked(now);
    if (!canReengageAutopilotUnlocked(now, latest_sample)) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (!current_state_.is_active) return StatusCode::OK;

    release_axes_ = {};
    current_state_.is_active = false;
    current_state_.is_confirmed = false;
    current_state_.end_time = now;
    
    // Reset detection flags
    current_state_.force_threshold_exceeded = false;
    current_state_.rate_threshold_exceeded = false;
    current_state_.disconnect_switch_pressed = false;
    current_state_.multiple_axes_active = false;
    
    override_active_.store(false);
    beginTransition(now);
    
    return StatusCode::OK;
}

OverrideState PilotOverrideManager::transitionStateAtUnlocked(TimePoint now) const {
    OverrideState state = current_state_;
    if (!state.transition_in_progress) return state;

    const double target = state.is_active ? 1.0 : 0.0;
    const double elapsed_ms = now >= state.transition_start
        ? std::chrono::duration<double, std::milli>(now - state.transition_start).count()
        : 0.0;
    const double fraction = std::min(elapsed_ms / transition_duration_ms_, 1.0);
    // The quintic curve has zero velocity and acceleration at each endpoint.
    const double shaped_fraction = transition_config_.enable_smooth_handover
        ? fraction * fraction * fraction * (10.0 + fraction * (-15.0 + 6.0 * fraction))
        : fraction;
    state.transition_progress = std::clamp(
        transition_start_progress_ + (target - transition_start_progress_) * shaped_fraction,
        0.0, 1.0);
    if (fraction >= 1.0) {
        state.transition_progress = target;
        state.transition_in_progress = false;
        state.is_confirmed = state.is_active;
        state.transition_time_ms = elapsed_ms;
    }
    return state;
}

void PilotOverrideManager::synchronizeTransitionStateUnlocked(TimePoint now) {
    if (current_state_.transition_in_progress) {
        current_state_ = transitionStateAtUnlocked(now);
    }
}

void PilotOverrideManager::updateReleaseEvidence(
    const PilotInputSample& sample, TimePoint now, bool override_detected) {
    // Only a new observation of the intervening axis advances its release time.
    // Expired axes read as zero in the scheduler and cannot prove release.
    const auto max_gap = releaseObservationLimit(detection_config_);
    for (std::size_t i = 0; i < release_axes_.size(); ++i) {
        auto& axis = release_axes_[i];
        const auto received = sample.received_at[i];
        const double value = sample.commands.*PilotInputSample::axes[i];
        const bool held = !std::isfinite(value) || std::abs(value) > kNeutralLimit ||
                          (override_detected && value != 0.0);
        if (held) axis.required = true;
        if (!axis.required) continue;

        if (held || !PilotInputSample::fresh(received, now, max_gap.count()) ||
            received < axis.last_sample) {
            axis.neutral_since = {};
        } else if (received > axis.last_sample &&
                   (axis.neutral_since == TimePoint{} || received - axis.last_sample >= max_gap)) {
            axis.neutral_since = received;
        }
        axis.last_sample = std::max(axis.last_sample, received);
    }
}

bool PilotOverrideManager::canReengageAutopilot(const PilotInputSample* latest_sample) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return canReengageAutopilotUnlocked(std::chrono::steady_clock::now(), latest_sample);
}

bool PilotOverrideManager::canReengageAutopilotUnlocked(
    TimePoint now, const PilotInputSample* latest_sample) const {
    if (!current_state_.is_active) return true;
    if (transitionStateAtUnlocked(now).transition_in_progress ||
        current_state_.disconnect_switch_pressed ||
        now - current_state_.start_time < transition_config_.min_manual_time ||
        (latest_sample && !latest_sample->commands.valid)) {
        return false;
    }

    const auto max_age = releaseObservationLimit(detection_config_).count();
    bool observed_intervention = false;
    for (std::size_t i = 0; i < release_axes_.size(); ++i) {
        const auto& axis = release_axes_[i];
        if (axis.required) {
            observed_intervention = true;
            if (axis.neutral_since == TimePoint{} ||
                axis.last_sample - axis.neutral_since < detection_config_.hysteresis_time ||
                !PilotInputSample::fresh(axis.last_sample, now, max_age)) {
                return false;
            }
        }

        if (latest_sample && axis.required) {
            const auto received = latest_sample->received_at[i];
            const auto value = latest_sample->commands.*PilotInputSample::axes[i];
            if (!PilotInputSample::fresh(received, now, max_age) ||
                received < axis.last_sample || !std::isfinite(value) ||
                std::abs(value) > kNeutralLimit) {
                return false;
            }
        } else if (latest_sample && latest_sample->received_at[i] > axis.last_sample) {
            const auto value = latest_sample->commands.*PilotInputSample::axes[i];
            if (!std::isfinite(value) || std::abs(value) > kNeutralLimit) {
                return false;
            }
        }
    }
    return observed_intervention;
}

std::map<std::string, double> PilotOverrideManager::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return performance_metrics_;
}

std::vector<OverrideEvent> PilotOverrideManager::getOverrideHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return override_events_;
}

void PilotOverrideManager::setOverrideStateCallback(
    std::function<void(const OverrideState&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_change_callback_ = callback;
}

// Private method implementations

bool PilotOverrideManager::detectForceOverride(const ControlCommands& pilot_input, 
                                              FlightPhase flight_phase) {
    // Get adaptive thresholds for current flight phase
    double elevator_threshold = getAdaptiveThreshold(0.2, flight_phase, 
                                                   detection_config_.elevator_force_thresholds);
    double aileron_threshold = getAdaptiveThreshold(0.2, flight_phase,
                                                  detection_config_.aileron_force_thresholds);
    double rudder_threshold = getAdaptiveThreshold(0.3, flight_phase,
                                                 detection_config_.rudder_force_thresholds);

    
    // Check if any control input exceeds threshold
    return (std::abs(pilot_input.elevator) > elevator_threshold ||
            std::abs(pilot_input.aileron) > aileron_threshold ||
            std::abs(pilot_input.rudder) > rudder_threshold);
}

bool PilotOverrideManager::detectRateOverride(const ControlCommands& pilot_input) {
    if (input_history_.size() < 2) {
        return false;  // Not enough history for rate calculation
    }

    if (std::abs(pilot_input.elevator) <= 0.1 &&
        std::abs(pilot_input.aileron) <= 0.1 &&
        std::abs(pilot_input.rudder) <= 0.1) {
        return false;
    }
    
    // Calculate rates from input history
    ControlCommands rates = calculateInputRates();
    
    // Check if rate of change exceeds thresholds
    return (std::abs(rates.elevator) > detection_config_.elevator_rate_threshold ||
            std::abs(rates.aileron) > detection_config_.aileron_rate_threshold ||
            std::abs(rates.rudder) > detection_config_.rudder_rate_threshold);
}

bool PilotOverrideManager::detectMultipleInputOverride(const ControlCommands& pilot_input) {
    if (!detection_config_.require_multiple_axes) {
        return false;
    }
    
    // Count number of axes with significant input
    int active_axes = 0;
    
    if (std::abs(pilot_input.elevator) > kNeutralLimit) active_axes++;
    if (std::abs(pilot_input.aileron) > kNeutralLimit) active_axes++;
    if (std::abs(pilot_input.rudder) > kNeutralLimit) active_axes++;
    
    // Require input on multiple axes simultaneously
    return active_axes >= 2;
}

bool PilotOverrideManager::detectPredictiveOverride(const ControlCommands& pilot_input,
                                                   const AircraftState& state) {
    // Advanced predictive detection using input patterns and aircraft response
    // This is a simplified implementation - real systems would use more sophisticated algorithms
    
    if (input_history_.size() < 3) {
        return false;
    }
    
    // Analyze input trends
    bool increasing_trend = true;
    for (size_t i = 1; i < input_history_.size(); ++i) {
        const auto& current = input_history_[i];
        const auto& previous = input_history_[i-1];
        double total_current = 0.0;
        double total_previous = 0.0;
        for (std::size_t axis = 0; axis < PilotInputSample::THROTTLE; ++axis) {
            if (!PilotInputSample::fresh(previous.received_at[axis], current.received_at[axis])) {
                continue;
            }
            const auto field = PilotInputSample::axes[axis];
            total_current += std::abs(current.commands.*field);
            total_previous += std::abs(previous.commands.*field);
        }

        if (total_current <= total_previous) {
            increasing_trend = false;
            break;
        }
    }
    
    // If we see consistent increasing input magnitude, predict override
    return increasing_trend && 
           (std::abs(pilot_input.elevator) > 0.1 ||
            std::abs(pilot_input.aileron) > 0.1 ||
            std::abs(pilot_input.rudder) > 0.1);
}

bool PilotOverrideManager::validateDetectionTiming(
    const std::chrono::steady_clock::time_point& detection_start_time) const {
    
    auto processing_time = std::chrono::steady_clock::now() - detection_start_time;
    return processing_time <= detection_config_.detection_timeout;
}

StatusCode PilotOverrideManager::startGracefulTransition(
    OverrideDetectionMethod detection_method, AutopilotMode active_mode) {
    current_state_.is_active = true;
    current_state_.detection_method = detection_method;
    current_state_.start_time = std::chrono::steady_clock::now();
    override_active_.store(true);

    if (active_mode == AutopilotMode::NONE) {
        current_state_.transition_progress = 1.0;
    }
    beginTransition(current_state_.start_time);
    return StatusCode::OK;
}

void PilotOverrideManager::beginTransition(TimePoint now) {
    const double target = current_state_.is_active ? 1.0 : 0.0;
    const auto duration = current_state_.is_active
        ? transition_config_.fade_out_duration : transition_config_.ramp_down_duration;
    transition_start_progress_ = current_state_.transition_progress;
    transition_duration_ms_ = duration.count() * std::abs(target - transition_start_progress_);
    current_state_.transition_start = now;
    current_state_.transition_time_ms = 0.0;
    current_state_.transition_in_progress = transition_config_.enable_command_blending &&
        transition_duration_ms_ > 0.0;
    if (!current_state_.transition_in_progress) {
        current_state_.transition_progress = target;
        current_state_.is_confirmed = current_state_.is_active;
    }
}

ControlCommands PilotOverrideManager::updateTransitionProgress(
    const ControlCommands& autopilot_commands,
    const ControlCommands& pilot_commands) {
    synchronizeTransitionStateUnlocked(std::chrono::steady_clock::now());
    if (!current_state_.transition_in_progress) {
        return current_state_.is_active ? pilot_commands : autopilot_commands;
    }
    
    // Blend commands based on transition progress
    ControlCommands blended_commands = current_state_.is_active ? ControlCommands{} : autopilot_commands;
    const double pilot_weight = current_state_.transition_progress;
    const double ap_weight = 1.0 - pilot_weight;
    
    blended_commands.elevator = ap_weight * autopilot_commands.elevator + 
                               pilot_weight * pilot_commands.elevator;
    blended_commands.aileron = ap_weight * autopilot_commands.aileron + 
                              pilot_weight * pilot_commands.aileron;
    blended_commands.rudder = ap_weight * autopilot_commands.rudder + 
                             pilot_weight * pilot_commands.rudder;
    blended_commands.throttle = ap_weight * autopilot_commands.throttle + 
                               pilot_weight * pilot_commands.throttle;

    if (!current_state_.is_active) return blended_commands;

    auto limit_to_pilot_magnitude = [](double blended, double pilot) {
        double pilot_magnitude = std::abs(pilot);
        if (pilot_magnitude == 0.0 || std::abs(blended) < pilot_magnitude) {
            return blended;
        }
        return std::copysign(std::nextafter(pilot_magnitude, 0.0), blended);
    };

    blended_commands.elevator = limit_to_pilot_magnitude(
        blended_commands.elevator, pilot_commands.elevator);
    blended_commands.aileron = limit_to_pilot_magnitude(
        blended_commands.aileron, pilot_commands.aileron);
    blended_commands.rudder = limit_to_pilot_magnitude(
        blended_commands.rudder, pilot_commands.rudder);
    blended_commands.throttle = limit_to_pilot_magnitude(
        blended_commands.throttle, pilot_commands.throttle);
    
    return blended_commands;
}

void PilotOverrideManager::updateInputHistory(const PilotInputSample& pilot_input) {
    if (input_history_.size() == INPUT_HISTORY_SIZE) {
        input_history_.erase(input_history_.begin());
    }
    input_history_.push_back(pilot_input);
}

ControlCommands PilotOverrideManager::calculateInputRates() const {
    if (input_history_.size() < 2) {
        return ControlCommands{};  // Return zero rates
    }
    
    // Calculate rates using most recent two samples
    const auto& latest = input_history_.back();
    const auto& previous = input_history_[input_history_.size() - 2];
    
    ControlCommands rates;
    for (std::size_t i = 0; i < PilotInputSample::axes.size(); ++i) {
        const auto now = latest.received_at[i];
        const auto then = previous.received_at[i];
        // A held value, loss of an axis or first sample after a gap is not motion.
        if (now <= then || !PilotInputSample::fresh(then, now)) continue;
        const auto field = PilotInputSample::axes[i];
        const double dt = std::chrono::duration<double>(now - then).count();
        rates.*field = (latest.commands.*field - previous.commands.*field) / dt;
    }

    return rates;
}

void PilotOverrideManager::recordOverrideEvent(OverrideDetectionMethod method,
                                              const AircraftState& state,
                                              const ControlCommands& inputs) {
    OverrideEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.method = method;
    event.aircraft_state_at_detection = state;
    event.pilot_inputs_at_detection = inputs;
    event.detection_time_ms = current_state_.detection_time_ms;
    event.transition_time_ms = 0.0;  // Will be updated when transition completes
    
    // Store method description
    switch (method) {
        case OverrideDetectionMethod::CONTROL_FORCE:
            event.reason = "Force threshold exceeded";
            break;
        case OverrideDetectionMethod::CONTROL_RATE:
            event.reason = "Rate threshold exceeded";
            break;
        case OverrideDetectionMethod::MULTIPLE_INPUTS:
            event.reason = "Multiple simultaneous inputs";
            break;
        case OverrideDetectionMethod::FLIGHT_PHASE_ADAPTIVE:
            event.reason = "Predictive detection";
            break;
        case OverrideDetectionMethod::DISCONNECT_SWITCH:
            event.reason = "Disconnect switch activated";
            break;
        default:
            event.reason = "Unknown method";
            break;
    }
    
    override_events_.push_back(event);
    
    // Maintain event history size limit
    if (override_events_.size() > MAX_EVENT_HISTORY) {
        override_events_.erase(override_events_.begin());
    }
}

void PilotOverrideManager::updatePerformanceMetrics() {
    // Update basic counters
    performance_metrics_["override_count"]++;
    
    if (current_state_.detection_time_ms > 0.0) {
        // Update detection time metrics
        double total_detection_time = performance_metrics_["override_count"] * 
                                     performance_metrics_["avg_detection_time_ms"];
        total_detection_time += current_state_.detection_time_ms;
        performance_metrics_["avg_detection_time_ms"] = 
            total_detection_time / performance_metrics_["override_count"];
        
        performance_metrics_["detection_time_ms"] = current_state_.detection_time_ms;
    }
    
    if (current_state_.transition_time_ms > 0.0) {
        // Update transition time metrics
        double total_transition_time = (performance_metrics_["override_count"] - 1) * 
                                      performance_metrics_["avg_transition_time_ms"];
        total_transition_time += current_state_.transition_time_ms;
        performance_metrics_["avg_transition_time_ms"] = 
            total_transition_time / performance_metrics_["override_count"];
        
        performance_metrics_["transition_time_ms"] = current_state_.transition_time_ms;
    }
    
    // Track timing violations
    if (!current_state_.timing_requirements_met) {
        performance_metrics_["timing_violations"]++;
    }
}

double PilotOverrideManager::getAdaptiveThreshold(
    double base_threshold,
    FlightPhase flight_phase,
    const std::map<FlightPhase, double>& threshold_map) const {
    
    auto it = threshold_map.find(flight_phase);
    if (it != threshold_map.end()) {
        return it->second;
    }
    
    return base_threshold;  // Return base threshold if phase not found
}

} // namespace ap
