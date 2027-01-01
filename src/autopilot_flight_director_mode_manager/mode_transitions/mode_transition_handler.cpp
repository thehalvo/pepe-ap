#include "mode_transition_handler.h"
#include "smooth_control_law_handover_validator.h"
#include "go_around_guidance.h"
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace ap {

ModeTransitionHandler::ModeTransitionHandler() {
    // Initialize default limits
    default_limits_.max_pitch_change_deg = 5.0;
    default_limits_.max_bank_change_deg = 5.0;
    default_limits_.max_pitch_rate_deg_per_sec = 3.0;
    default_limits_.max_bank_rate_deg_per_sec = 5.0;
    default_limits_.transition_time_sec = 2.0;
    default_limits_.smooth_transition_required = true;
    
    // Initialize metrics
    transition_metrics_["total_transitions"] = 0.0;
    transition_metrics_["successful_transitions"] = 0.0;
    transition_metrics_["aborted_transitions"] = 0.0;
    transition_metrics_["limit_violations"] = 0.0;
    transition_metrics_["average_transition_time_ms"] = 0.0;
    transition_metrics_["max_pitch_deviation_deg"] = 0.0;
    transition_metrics_["max_bank_deviation_deg"] = 0.0;
    transition_metrics_["min_smoothness_score"] = 1.0;
}

StatusCode ModeTransitionHandler::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize default transition limits for all mode pairs
    initializeDefaultLimits();
    
    // Reset transition state
    resetUnlocked();
    
    return StatusCode::OK;
}

StatusCode ModeTransitionHandler::startTransition(
    AutopilotMode from_mode, AutopilotMode to_mode, const Attitude& current_attitude,
    std::chrono::milliseconds blend_budget) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if a transition is already in progress
    if (transition_state_.in_transition) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    if (blend_budget.count() <= 0 || !std::isfinite(current_attitude.pitch) ||
        !std::isfinite(current_attitude.roll) || !std::isfinite(current_attitude.yaw)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    blend_duration_sec_ = std::min(getTransitionLimitsUnlocked(from_mode, to_mode).transition_time_sec,
                                   std::chrono::duration<double>(blend_budget).count());
    transition_state_.in_transition = true;
    transition_state_.from_mode = from_mode;
    transition_state_.to_mode = to_mode;
    transition_state_.start_time = std::chrono::steady_clock::now();
    transition_state_.initial_attitude = current_attitude;
    transition_state_.target_attitude = calculateTargetAttitude(from_mode, to_mode, current_attitude);
    transition_state_.progress = 0.0;
    transition_state_.limits_exceeded = false;
    transition_state_.max_pitch_deviation_observed = 0.0;
    transition_state_.max_bank_deviation_observed = 0.0;
    transition_state_.max_pitch_rate_observed = 0.0;
    transition_state_.max_bank_rate_observed = 0.0;
    
    // Initialize blending state
    blending_state_.blend_factor = 0.0;
    blending_state_.blending_active = true;
    
    // Store initial attitude for rate calculation
    previous_attitude_ = current_attitude;
    previous_update_time_ = std::chrono::steady_clock::now();
    
    // Update metrics
    transition_metrics_["total_transitions"] += 1.0;
    
    return StatusCode::OK;
}

StatusCode ModeTransitionHandler::updateTransition(const Attitude& current_attitude, double dt) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!transition_state_.in_transition) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (transition_state_.limits_exceeded) {
        blending_state_.blending_active = false;
        return StatusCode::VALIDATION_FAILED;
    }
    
    auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double>(now - transition_state_.start_time).count();
    const double sample_dt = std::isfinite(dt) && dt > 0.0
        ? dt
        : std::chrono::duration<double>(now - previous_update_time_).count();
    
    const auto validation = checkTransitionLimitsUnlocked(current_attitude, sample_dt);
    
    // Update maximum observed deviations
    transition_state_.max_pitch_deviation_observed = std::max(
        transition_state_.max_pitch_deviation_observed, validation.pitch_deviation);
    transition_state_.max_bank_deviation_observed = std::max(
        transition_state_.max_bank_deviation_observed, validation.bank_deviation);
    transition_state_.max_pitch_rate_observed = std::max(
        transition_state_.max_pitch_rate_observed, validation.pitch_rate);
    transition_state_.max_bank_rate_observed = std::max(
        transition_state_.max_bank_rate_observed, validation.bank_rate);

    if (!validation.valid) {
        transition_state_.limits_exceeded = true;
        transition_metrics_["limit_violations"] += 1.0;
        blending_state_.blending_active = false;
        return StatusCode::VALIDATION_FAILED;
    }

    previous_attitude_ = current_attitude;
    previous_update_time_ = now;
    transition_state_.progress = calculateTransitionProfile(elapsed, blend_duration_sec_);
    blending_state_.blend_factor = transition_state_.progress;
    
    // Complete transition if progress reaches 1.0
    if (transition_state_.progress >= 1.0) {
        return completeTransitionUnlocked();
    }
    
    return StatusCode::OK;
}

StatusCode ModeTransitionHandler::completeTransition() {
    std::lock_guard<std::mutex> lock(mutex_);

    return completeTransitionUnlocked();
}

StatusCode ModeTransitionHandler::completeTransitionUnlocked() {
    
    if (!transition_state_.in_transition) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (transition_state_.limits_exceeded) {
        blending_state_.blending_active = false;
        return StatusCode::VALIDATION_FAILED;
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration<double, std::milli>(
        end_time - transition_state_.start_time).count();
    
    // Update metrics
    transition_metrics_["successful_transitions"] += 1.0;
    
    // Update average transition time
    double total = transition_metrics_["total_transitions"];
    double current_avg = transition_metrics_["average_transition_time_ms"];
    transition_metrics_["average_transition_time_ms"] = 
        ((current_avg * (total - 1)) + duration) / total;
    
    // Update maximum deviations
    transition_metrics_["max_pitch_deviation_deg"] = std::max(
        transition_metrics_["max_pitch_deviation_deg"],
        transition_state_.max_pitch_deviation_observed);
    transition_metrics_["max_bank_deviation_deg"] = std::max(
        transition_metrics_["max_bank_deviation_deg"],
        transition_state_.max_bank_deviation_observed);
    
    // Reset transition state
    transition_state_.in_transition = false;
    transition_state_.progress = 1.0;
    blending_state_.blending_active = false;
    blending_state_.blend_factor = 1.0;
    
    return StatusCode::OK;
}

StatusCode ModeTransitionHandler::abortTransition(const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!transition_state_.in_transition) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    // Update metrics
    transition_metrics_["aborted_transitions"] += 1.0;
    
    // Reset transition state
    transition_state_.in_transition = false;
    transition_state_.progress = 0.0;
    blending_state_.blending_active = false;
    blending_state_.blend_factor = 0.0;
    
    return StatusCode::OK;
}

bool ModeTransitionHandler::isTransitionActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return transition_state_.in_transition;
}

ModeTransitionState ModeTransitionHandler::getTransitionState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return transition_state_;
}

TransitionValidationResult ModeTransitionHandler::validateTransition(
    const Attitude& current_attitude, double dt) const {
    std::lock_guard<std::mutex> lock(mutex_);

    const double interval = std::isfinite(dt) && dt > 0.0
        ? dt
        : std::chrono::duration<double>(std::chrono::steady_clock::now() - previous_update_time_).count();
    auto result = checkTransitionLimitsUnlocked(current_attitude, interval);
    if (!transition_state_.in_transition) {
        result.validation_message = "No transition in progress";
        return result;
    }

    auto limits = getTransitionLimitsUnlocked(
        transition_state_.from_mode, transition_state_.to_mode);

    // Keep the public smoothness score based on the validated sample rates.
    result.smoothness_score = 1.0;
    if (limits.max_pitch_rate_deg_per_sec > 0.0) {
        result.smoothness_score *= (1.0 - result.pitch_rate / limits.max_pitch_rate_deg_per_sec);
    }
    if (limits.max_bank_rate_deg_per_sec > 0.0) {
        result.smoothness_score *= (1.0 - result.bank_rate / limits.max_bank_rate_deg_per_sec);
    }
    result.smoothness_score = std::max(0.0, result.smoothness_score);
    result.smoothness_ok = result.smoothness_score >= 0.5;
    result.limits_exceeded = transition_state_.limits_exceeded;
    result.valid = result.valid && result.smoothness_ok && !result.limits_exceeded;

    if (!result.valid) {
        std::ostringstream msg;
        msg << std::fixed << std::setprecision(2);
        msg << "Transition validation failed: ";
        if (!result.pitch_limit_ok) {
            msg << "Pitch deviation " << result.pitch_deviation << "° exceeds limit; ";
        }
        if (!result.bank_limit_ok) {
            msg << "Bank deviation " << result.bank_deviation << "° exceeds limit; ";
        }
        if (!result.pitch_rate_ok) {
            msg << "Pitch rate " << result.pitch_rate << "°/s exceeds limit; ";
        }
        if (!result.bank_rate_ok) {
            msg << "Bank rate " << result.bank_rate << "°/s exceeds limit; ";
        }
        if (!result.smoothness_ok) {
            msg << "Smoothness score " << result.smoothness_score << " below threshold; ";
        }
        if (result.limits_exceeded) {
            msg << "A previous sample exceeded transition limits; ";
        }
        result.validation_message = msg.str();
    } else {
        result.validation_message = "Transition validation passed";
    }
    return result;
}

TransitionValidationResult ModeTransitionHandler::checkTransitionLimitsUnlocked(
    const Attitude& current_attitude,
    double dt) const {
    TransitionValidationResult result;

    if (!transition_state_.in_transition) {
        return result;
    }

    // Get limits for current transition
    auto limits = getTransitionLimitsUnlocked(
        transition_state_.from_mode, transition_state_.to_mode);

    // Calculate deviations
    result.pitch_deviation = std::abs(current_attitude.pitch - transition_state_.initial_attitude.pitch);
    result.bank_deviation = std::abs(current_attitude.roll - transition_state_.initial_attitude.roll);

    // Validate against limits
    result.pitch_limit_ok = result.pitch_deviation <= limits.max_pitch_change_deg;
    result.bank_limit_ok = result.bank_deviation <= limits.max_bank_change_deg;

    // Calculate rates if we have previous data
    if (dt > 0.0) {
        auto rates = calculateAttitudeRates(current_attitude, previous_attitude_, dt);
        result.pitch_rate = std::abs(rates.pitch);
        result.bank_rate = std::abs(rates.roll);

        result.pitch_rate_ok = result.pitch_rate <= limits.max_pitch_rate_deg_per_sec;
        result.bank_rate_ok = result.bank_rate <= limits.max_bank_rate_deg_per_sec;
    } else {
        result.pitch_rate_ok = true;
        result.bank_rate_ok = true;
    }
    result.valid = result.pitch_limit_ok && result.bank_limit_ok &&
        result.pitch_rate_ok && result.bank_rate_ok;
    return result;
}

ControlCommands ModeTransitionHandler::blendControlCommands(
    const ControlCommands& from_commands,
    const ControlCommands& to_commands,
    double blend_factor) const {
    
    // Ensure blend factor is in valid range
    blend_factor = std::max(0.0, std::min(1.0, blend_factor));
    
    ControlCommands blended;
    
    // The transition progress already uses a smooth profile. Preserve the
    // supplied factor here so the command blend remains mathematically exact.
    double smooth_factor = blend_factor;
    
    // Blend control surface commands
    blended.elevator = from_commands.elevator * (1.0 - smooth_factor) + 
                      to_commands.elevator * smooth_factor;
    blended.aileron = from_commands.aileron * (1.0 - smooth_factor) + 
                     to_commands.aileron * smooth_factor;
    blended.rudder = from_commands.rudder * (1.0 - smooth_factor) + 
                    to_commands.rudder * smooth_factor;
    blended.throttle = from_commands.throttle * (1.0 - smooth_factor) + 
                      to_commands.throttle * smooth_factor;
    blended.pitch = from_commands.pitch * (1.0 - smooth_factor) +
                    to_commands.pitch * smooth_factor;
    blended.roll = from_commands.roll * (1.0 - smooth_factor) +
                   to_commands.roll * smooth_factor;
    blended.yaw = from_commands.yaw * (1.0 - smooth_factor) +
                  to_commands.yaw * smooth_factor;
    
    // Blend trim settings
    blended.elevator_trim = from_commands.elevator_trim * (1.0 - smooth_factor) + 
                           to_commands.elevator_trim * smooth_factor;
    blended.aileron_trim = from_commands.aileron_trim * (1.0 - smooth_factor) + 
                          to_commands.aileron_trim * smooth_factor;
    blended.rudder_trim = from_commands.rudder_trim * (1.0 - smooth_factor) + 
                         to_commands.rudder_trim * smooth_factor;
    blended.pitch_trim = from_commands.pitch_trim * (1.0 - smooth_factor) +
                         to_commands.pitch_trim * smooth_factor;
    blended.yaw_trim = from_commands.yaw_trim * (1.0 - smooth_factor) +
                       to_commands.yaw_trim * smooth_factor;

    blended.pitch_rate_command = from_commands.pitch_rate_command * (1.0 - smooth_factor) +
                                 to_commands.pitch_rate_command * smooth_factor;
    blended.roll_rate_command = from_commands.roll_rate_command * (1.0 - smooth_factor) +
                                to_commands.roll_rate_command * smooth_factor;
    blended.yaw_rate_command = from_commands.yaw_rate_command * (1.0 - smooth_factor) +
                               to_commands.yaw_rate_command * smooth_factor;
    blended.speed_change_command = from_commands.speed_change_command * (1.0 - smooth_factor) +
                                   to_commands.speed_change_command * smooth_factor;
    blended.pitch_angle_command = from_commands.pitch_angle_command * (1.0 - smooth_factor) +
                                  to_commands.pitch_angle_command * smooth_factor;
    blended.bank_angle_command = from_commands.bank_angle_command * (1.0 - smooth_factor) +
                                 to_commands.bank_angle_command * smooth_factor;
    blended.valid = from_commands.valid && to_commands.valid;
    
    // Handle discrete settings (take from target mode when blend > 0.5)
    if (blend_factor > 0.5) {
        blended.flaps = to_commands.flaps;
        blended.gear = to_commands.gear;
        blended.speedbrake = to_commands.speedbrake;
        blended.spoilers = to_commands.spoilers;
    } else {
        blended.flaps = from_commands.flaps;
        blended.gear = from_commands.gear;
        blended.speedbrake = from_commands.speedbrake;
        blended.spoilers = from_commands.spoilers;
    }
    
    return blended;
}

ControlLawBlendingState ModeTransitionHandler::getBlendingState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return blending_state_;
}

StatusCode ModeTransitionHandler::updateBlending(const ControlCommands& from_commands,
                                                const ControlCommands& to_commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!blending_state_.blending_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    blending_state_.from_mode_commands = from_commands;
    blending_state_.to_mode_commands = to_commands;
    blending_state_.blended_commands = blendControlCommands(
        from_commands, to_commands, blending_state_.blend_factor);
    
    return StatusCode::OK;
}

StatusCode ModeTransitionHandler::configureTransitionLimits(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const ModeTransitionLimits& limits) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!std::isfinite(limits.max_pitch_change_deg) || limits.max_pitch_change_deg < 0.0 ||
        !std::isfinite(limits.max_bank_change_deg) || limits.max_bank_change_deg < 0.0 ||
        !std::isfinite(limits.max_pitch_rate_deg_per_sec) || limits.max_pitch_rate_deg_per_sec < 0.0 ||
        !std::isfinite(limits.max_bank_rate_deg_per_sec) || limits.max_bank_rate_deg_per_sec < 0.0 ||
        !std::isfinite(limits.transition_time_sec) || limits.transition_time_sec < 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    constexpr auto maximum = HandoverValidationConfig::MAX_ATTITUDE_DEVIATION_DEG;
    auto bounded = limits;
    bounded.max_pitch_change_deg = std::min(limits.max_pitch_change_deg, maximum);
    bounded.max_bank_change_deg = std::min(limits.max_bank_change_deg, maximum);
    transition_limits_[generateTransitionKey(from_mode, to_mode)] = bounded;
    
    return StatusCode::OK;
}

ModeTransitionLimits ModeTransitionHandler::getTransitionLimits(
    AutopilotMode from_mode,
    AutopilotMode to_mode) const {
    
    std::lock_guard<std::mutex> lock(mutex_);

    return getTransitionLimitsUnlocked(from_mode, to_mode);
}

ModeTransitionLimits ModeTransitionHandler::getTransitionLimitsUnlocked(
    AutopilotMode from_mode,
    AutopilotMode to_mode) const {
    
    std::string key = generateTransitionKey(from_mode, to_mode);
    auto it = transition_limits_.find(key);
    
    if (it != transition_limits_.end()) {
        return it->second;
    }
    
    return default_limits_;
}

Attitude ModeTransitionHandler::calculateTargetAttitude(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const Attitude& current_attitude) const {
    
    // For now, maintain current attitude as target
    // In a full implementation, this would consider the specific
    // requirements of the target mode
    Attitude target = current_attitude;
    
    // Apply mode-specific adjustments
    switch (to_mode) {
        case AutopilotMode::GO_AROUND:
            target.pitch = GO_AROUND_INITIAL_PITCH_DEG;
            target.roll = 0.0; // Wings level
            break;
            
        case AutopilotMode::APPROACH:
            // Approach typically requires slight nose-down
            target.pitch = std::max(current_attitude.pitch - 2.0, -3.0);
            break;
            
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::HEADING_HOLD:
            // Level flight modes
            target.pitch = 0.0;
            if (std::abs(current_attitude.roll) > 5.0) {
                // Reduce bank angle gradually
                target.roll = current_attitude.roll * 0.5;
            }
            break;
            
        default:
            // Maintain current attitude
            break;
    }
    
    return target;
}

double ModeTransitionHandler::getTransitionProgress() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return transition_state_.progress;
}

std::map<std::string, double> ModeTransitionHandler::getTransitionMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto metrics = transition_metrics_;
    
    // Add current transition metrics if active
    if (transition_state_.in_transition) {
        metrics["current_progress"] = transition_state_.progress;
        metrics["current_max_pitch_deviation"] = transition_state_.max_pitch_deviation_observed;
        metrics["current_max_bank_deviation"] = transition_state_.max_bank_deviation_observed;
        metrics["current_max_pitch_rate"] = transition_state_.max_pitch_rate_observed;
        metrics["current_max_bank_rate"] = transition_state_.max_bank_rate_observed;
    }
    
    // Calculate success rate
    if (metrics["total_transitions"] > 0) {
        metrics["success_rate"] = metrics["successful_transitions"] / metrics["total_transitions"];
        metrics["abort_rate"] = metrics["aborted_transitions"] / metrics["total_transitions"];
        metrics["violation_rate"] = metrics["limit_violations"] / metrics["total_transitions"];
    }
    
    return metrics;
}

void ModeTransitionHandler::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    resetUnlocked();
}

void ModeTransitionHandler::resetUnlocked() {
    transition_state_ = ModeTransitionState();
    blending_state_ = ControlLawBlendingState();
    previous_attitude_ = Attitude();
    previous_update_time_ = std::chrono::steady_clock::time_point();
}

bool ModeTransitionHandler::requiresSmoothTransition(
    AutopilotMode from_mode, 
    AutopilotMode to_mode) const {
    
    // Emergency modes don't require smooth transitions
    if (to_mode == AutopilotMode::GO_AROUND) {
        return false;
    }
    
    // All other mode transitions require smooth handover
    return true;
}

double ModeTransitionHandler::calculateSmoothnessScore(
    const ControlCommands& from_commands,
    const ControlCommands& to_commands,
    double dt) const {
    
    if (dt <= 0.0) {
        return 1.0; // Perfect smoothness if no time has passed
    }
    
    // Calculate command differences
    double elevator_diff = std::abs(to_commands.elevator - from_commands.elevator);
    double aileron_diff = std::abs(to_commands.aileron - from_commands.aileron);
    double rudder_diff = std::abs(to_commands.rudder - from_commands.rudder);
    double throttle_diff = std::abs(to_commands.throttle - from_commands.throttle);
    
    // Define maximum acceptable command changes for a handover sample.
    const double max_surface_change = 0.5;
    const double max_throttle_change = 0.2;
    
    // Calculate individual smoothness scores
    double elevator_smoothness = 1.0 - std::min(1.0, elevator_diff / max_surface_change);
    double aileron_smoothness = 1.0 - std::min(1.0, aileron_diff / max_surface_change);
    double rudder_smoothness = 1.0 - std::min(1.0, rudder_diff / max_surface_change);
    double throttle_smoothness = 1.0 - std::min(1.0, throttle_diff / max_throttle_change);
    
    // Combine scores (weighted average)
    double smoothness = (elevator_smoothness * 0.4 +
                        aileron_smoothness * 0.4 +
                        rudder_smoothness * 0.1 +
                        throttle_smoothness * 0.1);
    
    // Update minimum smoothness metric
    transition_metrics_["min_smoothness_score"] = std::min(
        transition_metrics_["min_smoothness_score"], smoothness);
    
    return smoothness;
}

void ModeTransitionHandler::initializeDefaultLimits() {
    // Note: No lock here as this is called from initialize() which already holds the lock
    
    // Standard transitions between similar modes
    ModeTransitionLimits standard_limits;
    standard_limits.max_pitch_change_deg = 5.0;
    standard_limits.max_bank_change_deg = 5.0;
    standard_limits.max_pitch_rate_deg_per_sec = 3.0;
    standard_limits.max_bank_rate_deg_per_sec = 5.0;
    standard_limits.transition_time_sec = 2.0;
    standard_limits.smooth_transition_required = true;
    
    // Approach mode transitions (tighter limits)
    ModeTransitionLimits approach_limits;
    approach_limits.max_pitch_change_deg = 3.0;
    approach_limits.max_bank_change_deg = 3.0;
    approach_limits.max_pitch_rate_deg_per_sec = 2.0;
    approach_limits.max_bank_rate_deg_per_sec = 3.0;
    // Reserve time to emit the final guidance and validate its next attitude sample.
    constexpr auto approach_blend_time = TimingConstraints::HANDOVER_TIMEOUT -
        TimingConstraints::FLIGHT_DIRECTOR_PERIOD - TimingConstraints::PILOT_INPUT_PERIOD;
    static_assert(approach_blend_time.count() > 0);
    approach_limits.transition_time_sec = std::chrono::duration<double>(approach_blend_time).count();
    approach_limits.smooth_transition_required = true;
    
    // Go around changes the rate limits while retaining the attitude bound.
    ModeTransitionLimits go_around_limits;
    go_around_limits.max_pitch_rate_deg_per_sec = 5.0;
    go_around_limits.max_bank_rate_deg_per_sec = 10.0;
    go_around_limits.transition_time_sec = 1.0;
    go_around_limits.smooth_transition_required = false;
    
    // Configure specific transitions
    // Approach to go-around
    transition_limits_[generateTransitionKey(
        AutopilotMode::APPROACH, AutopilotMode::GO_AROUND)] = go_around_limits;
    
    // Any mode to approach
    for (int i = 0; i < static_cast<int>(AutopilotMode::NUM_MODES); ++i) {
        AutopilotMode mode = static_cast<AutopilotMode>(i);
        if (mode != AutopilotMode::APPROACH && mode != AutopilotMode::NONE) {
            transition_limits_[generateTransitionKey(
                mode, AutopilotMode::APPROACH)] = approach_limits;
        }
    }
    
    // Between altitude/heading hold modes
    transition_limits_[generateTransitionKey(
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD)] = standard_limits;
    transition_limits_[generateTransitionKey(
        AutopilotMode::HEADING_HOLD, AutopilotMode::ALTITUDE_HOLD)] = standard_limits;
}

double ModeTransitionHandler::calculateTransitionProfile(double elapsed_time, double total_time) const {
    if (total_time <= 0.0) {
        return 1.0;
    }
    
    double t = elapsed_time / total_time;
    t = std::max(0.0, std::min(1.0, t));
    
    // S-curve (smoothstep) profile for smooth acceleration/deceleration
    return t * t * (3.0 - 2.0 * t);
}

Attitude ModeTransitionHandler::calculateAttitudeRates(const Attitude& current,
                                                      const Attitude& previous,
                                                      double dt) const {
    Attitude rates;
    
    if (dt > 0.0) {
        rates.pitch = (current.pitch - previous.pitch) / dt;
        rates.roll = (current.roll - previous.roll) / dt;
        rates.yaw = (current.yaw - previous.yaw) / dt;
        
        // Handle yaw wrap-around
        if (rates.yaw > 180.0 / dt) {
            rates.yaw -= 360.0 / dt;
        } else if (rates.yaw < -180.0 / dt) {
            rates.yaw += 360.0 / dt;
        }
    }
    
    return rates;
}

Attitude ModeTransitionHandler::applyRateLimiting(const Attitude& desired_attitude,
                                                 const Attitude& current_attitude,
                                                 const Attitude& max_rates,
                                                 double dt) const {
    Attitude limited = desired_attitude;
    
    if (dt > 0.0) {
        // Calculate desired rates
        double pitch_rate = (desired_attitude.pitch - current_attitude.pitch) / dt;
        double roll_rate = (desired_attitude.roll - current_attitude.roll) / dt;
        double yaw_rate = (desired_attitude.yaw - current_attitude.yaw) / dt;
        
        // Apply rate limits
        pitch_rate = std::max(-max_rates.pitch, std::min(max_rates.pitch, pitch_rate));
        roll_rate = std::max(-max_rates.roll, std::min(max_rates.roll, roll_rate));
        yaw_rate = std::max(-max_rates.yaw, std::min(max_rates.yaw, yaw_rate));
        
        // Calculate limited attitude
        limited.pitch = current_attitude.pitch + pitch_rate * dt;
        limited.roll = current_attitude.roll + roll_rate * dt;
        limited.yaw = current_attitude.yaw + yaw_rate * dt;
        
        // Normalize yaw to [0, 360)
        while (limited.yaw < 0.0) limited.yaw += 360.0;
        while (limited.yaw >= 360.0) limited.yaw -= 360.0;
    }
    
    return limited;
}

std::string ModeTransitionHandler::generateTransitionKey(AutopilotMode from_mode,
                                                        AutopilotMode to_mode) const {
    std::ostringstream key;
    key << static_cast<int>(from_mode) << "_to_" << static_cast<int>(to_mode);
    return key.str();
}

} // namespace ap
