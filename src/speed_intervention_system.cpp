#include "speed_intervention_system.h"
#include "flight_envelope_protection.h"
#include "fms_interface.h"
#include "logger.h"
#include <algorithm>
#include <cmath>

namespace ap {

StandardSpeedInterventionSystem::StandardSpeedInterventionSystem(
    const AircraftConfiguration& config,
    FlightEnvelopeProtection* fep,
    FMSInterface* fms)
    : aircraft_config_(config),
      fep_(fep),
      fms_(fms),
      enabled_(false),
      current_mode_(SpeedInterventionMode::INACTIVE),
      target_source_(SpeedTargetSource::PILOT_SELECTED),
      target_speed_(0.0),
      fms_speed_(0.0),
      current_speed_(0.0),
      capture_hold_speed_(true),
      throttle_integrator_(0.0),
      pitch_integrator_(0.0),
      last_speed_error_(0.0),
      last_update_time_(std::chrono::steady_clock::now()),
      total_updates_(0),
      mode_transitions_(0),
      protection_activations_(0) {
    
    // Initialize control commands
    current_commands_ = ControlCommands{};
}

StatusCode StandardSpeedInterventionSystem::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset state
    current_mode_ = SpeedInterventionMode::INACTIVE;
    target_source_ = SpeedTargetSource::PILOT_SELECTED;
    target_speed_ = 0.0;
    fms_speed_ = 0.0;
    current_speed_ = 0.0;
    capture_hold_speed_ = true;
    current_commands_ = ControlCommands{};
    resetIntegrators();
    
    // Reset performance metrics
    total_updates_ = 0;
    mode_transitions_ = 0;
    protection_activations_ = 0;
    
    last_update_time_ = std::chrono::steady_clock::now();
    
    Logger::info("Speed Intervention System initialized - DAL A");
    
    return StatusCode::OK;
}

StatusCode StandardSpeedInterventionSystem::update(const AircraftState& state, double dt) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!std::isfinite(dt) || dt <= 0.0 ||
        !std::isfinite(state.airspeed) || !std::isfinite(state.altitude)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    if (!enabled_) {
        return StatusCode::OK;
    }
    
    total_updates_++;
    current_speed_ = state.airspeed;
    
    // Check for protection override conditions
    if (checkProtectionOverride(state)) {
        if (current_mode_ != SpeedInterventionMode::SPEED_PROTECTION) {
            Knots protection_target = state.airspeed;
            if (state.vmo > 0.0 && state.airspeed > state.vmo) {
                protection_target = std::max(0.0, state.vmo - 5.0);
            } else if (state.vstall_current > 0.0 && state.airspeed < state.vstall_current) {
                protection_target = state.vstall_current + 10.0;
            }

            SpeedModeTransitionRequest request{
                current_mode_,
                SpeedInterventionMode::SPEED_PROTECTION,
                SpeedTargetSource::PROTECTION_LIMIT,
                protection_target,
                std::chrono::steady_clock::now(),
                false,
                "Envelope protection override"
            };
            executeModeTransition(request);
            protection_activations_++;
        }
    }
    
    ControlCommands previous_commands = current_commands_;

    // Update based on current mode
    switch (current_mode_) {
        case SpeedInterventionMode::SPEED_SELECT:
            updateSpeedSelectMode(state, dt);
            break;
            
        case SpeedInterventionMode::SPEED_HOLD:
            updateSpeedHoldMode(state, dt);
            break;
            
        case SpeedInterventionMode::MANAGED_SPEED:
            updateManagedSpeedMode(state, dt);
            break;
            
        case SpeedInterventionMode::SPEED_PROTECTION:
            updateSpeedProtectionMode(state, dt);
            break;
            
        case SpeedInterventionMode::INACTIVE:
        default:
            current_commands_ = ControlCommands{};
            break;
    }
    
    ControlCommands requested_commands = current_commands_;
    current_commands_ = previous_commands;
    if (current_mode_ == SpeedInterventionMode::SPEED_PROTECTION) {
        current_commands_ = requested_commands;
    } else {
        current_commands_ = applyRateLimiting(requested_commands, dt);
    }
    
    // Coordinate with envelope protection
    current_commands_ = coordinateWithEnvelopeProtection(current_commands_, state);
    
    // Update performance metrics
    updatePerformanceMetrics(state);
    
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

StatusCode StandardSpeedInterventionSystem::setMode(SpeedInterventionMode mode, Knots target_speed) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!enabled_ && mode != SpeedInterventionMode::INACTIVE) {
        Logger::warning("Cannot set speed mode when system is disabled");
        return StatusCode::ERROR_GENERAL;
    }
    
    // Validate mode transition
    AircraftState dummy_state{};
    if (!validateModeTransition(current_mode_, mode, dummy_state)) {
        Logger::warning("Invalid speed mode transition from " +
                   std::to_string(static_cast<int>(current_mode_)) + " to " +
                   std::to_string(static_cast<int>(mode)));
        return StatusCode::ERROR_GENERAL;
    }
    
    // Determine target source based on mode
    SpeedTargetSource source = SpeedTargetSource::PILOT_SELECTED;
    if (mode == SpeedInterventionMode::SPEED_HOLD) {
        source = SpeedTargetSource::CURRENT_SPEED;
    } else if (mode == SpeedInterventionMode::MANAGED_SPEED) {
        source = SpeedTargetSource::FMS_COMPUTED;
    }
    
    // Create transition request
    SpeedModeTransitionRequest request{
        current_mode_,
        mode,
        source,
        target_speed,
        std::chrono::steady_clock::now(),
        true,
        "Pilot requested"
    };
    
    return executeModeTransition(request);
}

SpeedInterventionMode StandardSpeedInterventionSystem::getMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_mode_;
}

SpeedInterventionStatus StandardSpeedInterventionSystem::getStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    SpeedInterventionStatus status;
    status.active_mode = current_mode_;
    status.target_source = target_source_;
    status.target_speed = target_speed_;
    status.current_speed = current_speed_;
    status.speed_error = last_speed_error_;
    status.throttle_command = current_commands_.throttle;
    status.pitch_command = current_commands_.pitch;
    status.protection_active = (current_mode_ == SpeedInterventionMode::SPEED_PROTECTION);
    status.fms_override = false;
    status.last_update = last_update_time_;
    
    return status;
}

ControlCommands StandardSpeedInterventionSystem::getControlCommands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_commands_;
}

StatusCode StandardSpeedInterventionSystem::setFMSSpeed(Knots fms_speed) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    fms_speed_ = fms_speed;
    
    // Update target if in managed mode
    if (current_mode_ == SpeedInterventionMode::MANAGED_SPEED) {
        target_speed_ = fms_speed;
    }
    
    return StatusCode::OK;
}

void StandardSpeedInterventionSystem::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!enabled && enabled_) {
        // Disabling - go to inactive mode
        current_mode_ = SpeedInterventionMode::INACTIVE;
        current_commands_ = ControlCommands{};
        resetIntegrators();
    }
    
    enabled_ = enabled;
}

bool StandardSpeedInterventionSystem::isEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

StatusCode StandardSpeedInterventionSystem::setControlParameters(const SpeedControlParameters& params) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!std::isfinite(params.kp_throttle) || params.kp_throttle < 0.0 ||
        !std::isfinite(params.ki_throttle) || params.ki_throttle < 0.0 ||
        !std::isfinite(params.kd_throttle) || params.kd_throttle < 0.0 ||
        !std::isfinite(params.kp_pitch) || params.kp_pitch < 0.0 ||
        !std::isfinite(params.ki_pitch) || params.ki_pitch < 0.0 ||
        !std::isfinite(params.kd_pitch) || params.kd_pitch < 0.0 ||
        !std::isfinite(params.max_throttle_rate) || params.max_throttle_rate <= 0.0 ||
        !std::isfinite(params.max_pitch_rate) || params.max_pitch_rate <= 0.0 ||
        !std::isfinite(params.speed_tolerance) || params.speed_tolerance < 0.0 ||
        !std::isfinite(params.energy_share_factor) || params.energy_share_factor < 0.0 ||
        params.energy_share_factor > 1.0 ||
        !std::isfinite(params.altitude_priority) || params.altitude_priority < 0.0 ||
        params.altitude_priority > 1.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    control_params_ = params;
    return StatusCode::OK;
}

StatusCode StandardSpeedInterventionSystem::registerModeChangeCallback(
    std::function<void(const SpeedModeTransitionRequest&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    mode_callbacks_.push_back(callback);
    return StatusCode::OK;
}

bool StandardSpeedInterventionSystem::validateModeTransition(
    SpeedInterventionMode from_mode, 
    SpeedInterventionMode to_mode,
    const AircraftState& state) const {
    
    // Always allow transition to INACTIVE
    if (to_mode == SpeedInterventionMode::INACTIVE) {
        return true;
    }
    
    // Always allow transition to SPEED_PROTECTION (safety override)
    if (to_mode == SpeedInterventionMode::SPEED_PROTECTION) {
        return true;
    }
    
    // Don't allow transitions from SPEED_PROTECTION except to INACTIVE
    if (from_mode == SpeedInterventionMode::SPEED_PROTECTION && 
        to_mode != SpeedInterventionMode::INACTIVE) {
        return false;
    }
    
    // Validate specific transitions
    switch (from_mode) {
        case SpeedInterventionMode::INACTIVE:
            // Can transition to any mode from INACTIVE
            return true;
            
        case SpeedInterventionMode::SPEED_SELECT:
        case SpeedInterventionMode::SPEED_HOLD:
        case SpeedInterventionMode::MANAGED_SPEED:
            // Can transition between these modes freely
            return (to_mode == SpeedInterventionMode::SPEED_SELECT ||
                   to_mode == SpeedInterventionMode::SPEED_HOLD ||
                   to_mode == SpeedInterventionMode::MANAGED_SPEED);
            
        default:
            return false;
    }
}

StatusCode StandardSpeedInterventionSystem::executeModeTransition(const SpeedModeTransitionRequest& request) {
    const bool mode_changed = current_mode_ != request.to_mode;

    if (mode_changed) {
        resetIntegrators();
        last_speed_error_ = 0.0;
    }

    if (current_mode_ == SpeedInterventionMode::INACTIVE &&
        request.to_mode != SpeedInterventionMode::INACTIVE) {
        current_commands_ = ControlCommands{};
        current_commands_.throttle = 0.5;
        current_commands_.valid = true;
    }

    // Update mode
    current_mode_ = request.to_mode;
    target_source_ = request.target_source;
    
    // Update target speed based on mode
    switch (request.to_mode) {
        case SpeedInterventionMode::SPEED_SELECT:
            target_speed_ = request.target_speed;
            break;
            
        case SpeedInterventionMode::SPEED_HOLD:
            capture_hold_speed_ = true;
            break;
            
        case SpeedInterventionMode::MANAGED_SPEED:
            target_speed_ = fms_speed_;
            break;
            
        case SpeedInterventionMode::SPEED_PROTECTION:
            if (request.target_speed > 0.0 && std::isfinite(request.target_speed)) {
                target_speed_ = request.target_speed;
            }
            break;
            
        case SpeedInterventionMode::INACTIVE:
            target_speed_ = 0.0;
            resetIntegrators();
            break;
    }
    
    // Notify callbacks
    for (const auto& callback : mode_callbacks_) {
        callback(request);
    }
    
    mode_transitions_++;
    
    Logger::info("Speed intervention mode transition: " +
             std::to_string(static_cast<int>(request.from_mode)) + " -> " +
             std::to_string(static_cast<int>(request.to_mode)));
    
    return StatusCode::OK;
}

void StandardSpeedInterventionSystem::updateSpeedSelectMode(const AircraftState& state, double dt) {
    // Compute speed error
    Knots speed_error = target_speed_ - state.airspeed;
    // Compute control commands
    current_commands_ = computeSpeedControl(speed_error, state, dt);
    last_speed_error_ = speed_error;
}

void StandardSpeedInterventionSystem::updateSpeedHoldMode(const AircraftState& state, double dt) {
    // On first entry, capture current speed
    if (capture_hold_speed_) {
        target_speed_ = state.airspeed;
        capture_hold_speed_ = false;
    }
    
    // Compute speed error
    Knots speed_error = target_speed_ - state.airspeed;
    // Compute control commands
    current_commands_ = computeSpeedControl(speed_error, state, dt);
    last_speed_error_ = speed_error;
}

void StandardSpeedInterventionSystem::updateManagedSpeedMode(const AircraftState& state, double dt) {
    // Update target from FMS
    target_speed_ = fms_speed_;
    
    // Compute speed error
    Knots speed_error = target_speed_ - state.airspeed;
    // Compute control commands
    current_commands_ = computeSpeedControl(speed_error, state, dt);
    last_speed_error_ = speed_error;
}

void StandardSpeedInterventionSystem::updateSpeedProtectionMode(const AircraftState& state, double dt) {
    // Get envelope limits from FEP
    if (fep_) {
        auto limits = fep_->getLimits();
        
        // Find speed limits
        for (const auto& limit : limits) {
            if (limit.type == LimitType::MAX_SPEED && limit.exceeding) {
                // Overspeed protection
                target_speed_ = limit.soft_limit - 5.0; // 5 knot margin
                break;
            } else if (limit.type == LimitType::MIN_SPEED && limit.exceeding) {
                // Underspeed protection
                target_speed_ = limit.soft_limit + 5.0; // 5 knot margin
                break;
            }
        }
    }
    
    // Compute speed error with higher gains for protection
    Knots speed_error = target_speed_ - state.airspeed;
    // Use more aggressive control for protection
    auto saved_params = control_params_;
    control_params_.kp_throttle *= 2.0;
    control_params_.ki_throttle *= 2.0;
    control_params_.kd_throttle *= 2.0;
    control_params_.kp_pitch *= 2.0;
    control_params_.ki_pitch *= 2.0;
    control_params_.kd_pitch *= 2.0;
    
    current_commands_ = computeSpeedControl(speed_error, state, dt);
    last_speed_error_ = speed_error;
    
    // Restore normal parameters
    control_params_ = saved_params;
}

ControlCommands StandardSpeedInterventionSystem::computeSpeedControl(
    Knots speed_error, 
    const AircraftState& state, 
    double dt) {
    
    ControlCommands commands{};
    
    // Proportional term
    double p_throttle = control_params_.kp_throttle * speed_error;
    double p_pitch = control_params_.kp_pitch * speed_error;
    
    // Integral term with anti-windup
    if (std::abs(speed_error) > control_params_.speed_tolerance) {
        throttle_integrator_ += control_params_.ki_throttle * speed_error * dt;
        pitch_integrator_ += control_params_.ki_pitch * speed_error * dt;
        
        // Anti-windup
        throttle_integrator_ = std::clamp(throttle_integrator_, -0.2, 0.2);
        pitch_integrator_ = std::clamp(pitch_integrator_, -5.0, 5.0);
    }
    
    // Derivative term
    double speed_error_rate = (speed_error - last_speed_error_) / dt;
    double d_throttle = control_params_.kd_throttle * speed_error_rate;
    double d_pitch = control_params_.kd_pitch * speed_error_rate;
    
    // Energy management - distribute between throttle and pitch
    // Compute raw commands
    double raw_throttle = 0.5 + p_throttle + throttle_integrator_ + d_throttle;
    double raw_pitch = p_pitch + pitch_integrator_ + d_pitch;
    
    // Consider altitude priority
    if (std::abs(state.altitude - state.altitude) > 100.0) { // If altitude error exists
        // Reduce pitch authority for speed control
        raw_pitch *= (1.0 - control_params_.altitude_priority);
    }
    
    // Apply limits
    commands.throttle = std::clamp(raw_throttle, 0.0, 1.0);
    commands.pitch = std::clamp(raw_pitch, -15.0, 15.0); // ±15° pitch limit
    
    // Convert pitch angle to elevator command (simplified)
    commands.elevator = commands.pitch / 30.0; // Normalize to -1 to 1
    
    return commands;
}

ControlCommands StandardSpeedInterventionSystem::applyRateLimiting(const ControlCommands& commands, double dt) {
    ControlCommands limited = commands;
    
    // Throttle rate limiting
    double throttle_delta = commands.throttle - current_commands_.throttle;
    double max_throttle_delta = control_params_.max_throttle_rate * dt;
    if (std::abs(throttle_delta) > max_throttle_delta) {
        limited.throttle = current_commands_.throttle + 
                          max_throttle_delta * (throttle_delta > 0 ? 1.0 : -1.0);
    }
    
    // Pitch rate limiting
    double pitch_delta = commands.pitch - current_commands_.pitch;
    double max_pitch_delta = control_params_.max_pitch_rate * dt;
    if (std::abs(pitch_delta) > max_pitch_delta) {
        limited.pitch = current_commands_.pitch + 
                       max_pitch_delta * (pitch_delta > 0 ? 1.0 : -1.0);
        limited.elevator = limited.pitch / 30.0; // Update elevator accordingly
    }
    
    return limited;
}

ControlCommands StandardSpeedInterventionSystem::coordinateWithEnvelopeProtection(
    const ControlCommands& commands,
    const AircraftState& state) {
    
    if (!fep_) {
        return commands;
    }
    
    // Let FEP protect the commands
    return fep_->protectCommands(commands);
}

bool StandardSpeedInterventionSystem::checkProtectionOverride(const AircraftState& state) const {
    if (state.vmo > 0.0 && state.airspeed > state.vmo) {
        return true;
    }

    if (state.vstall_current > 0.0 && state.airspeed < state.vstall_current) {
        return true;
    }

    if (!fep_) {
        return false;
    }
    
    // Check if any speed limits are being exceeded
    auto limits = fep_->getLimits();
    for (const auto& limit : limits) {
        if ((limit.type == LimitType::MAX_SPEED || limit.type == LimitType::MIN_SPEED) &&
            limit.exceeding) {
            return true;
        }
    }
    
    return false;
}

void StandardSpeedInterventionSystem::resetIntegrators() {
    throttle_integrator_ = 0.0;
    pitch_integrator_ = 0.0;
}

void StandardSpeedInterventionSystem::updatePerformanceMetrics(const AircraftState& state) {
    // Track performance metrics for certification
    if (total_updates_.load() % 100 == 0) {
        Logger::debug("Speed Intervention Performance: Updates=" +
                 std::to_string(total_updates_.load()) +
                 ", Mode transitions=" + std::to_string(mode_transitions_.load()) +
                 ", Protection activations=" + std::to_string(protection_activations_.load()));
    }
}

// Factory function
std::unique_ptr<SpeedInterventionSystem> createSpeedInterventionSystem(
    const AircraftConfiguration& config,
    FlightEnvelopeProtection* fep,
    FMSInterface* fms) {
    
    return std::make_unique<StandardSpeedInterventionSystem>(config, fep, fms);
}

} // namespace ap
