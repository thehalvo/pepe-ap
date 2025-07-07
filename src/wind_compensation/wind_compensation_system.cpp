#include "wind_compensation.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>

namespace ap {

WindCompensationSystem::WindCompensationSystem(const WindCompensationConfig& config)
    : config_(config),
      initialized_(false),
      compensation_enabled_(true),
      lateral_filter_state_(0.0),
      vertical_filter_state_(0.0),
      yaw_filter_state_(0.0),
      last_update_time_(std::chrono::steady_clock::now()),
      compensation_effectiveness_(0.0) {
    
    // Initialize phase gains with default values
    config_.phase_gains[getPhaseIndex(FlightPhase::TAXI)] = {
        .lateral_gain = 0.5, .vertical_gain = 0.2, .yaw_gain = 0.8,
        .feed_forward_gain = 0.6, .feedback_gain = 0.4, .turbulence_attenuation = 0.3
    };
    
    config_.phase_gains[getPhaseIndex(FlightPhase::TAKEOFF_ROLL)] = {
        .lateral_gain = 0.8, .vertical_gain = 0.3, .yaw_gain = 1.2,
        .feed_forward_gain = 0.8, .feedback_gain = 0.2, .turbulence_attenuation = 0.4
    };
    
    config_.phase_gains[getPhaseIndex(FlightPhase::INITIAL_CLIMB)] = {
        .lateral_gain = 1.0, .vertical_gain = 0.8, .yaw_gain = 1.0,
        .feed_forward_gain = 0.7, .feedback_gain = 0.3, .turbulence_attenuation = 0.5
    };
    
    config_.phase_gains[getPhaseIndex(FlightPhase::CLIMB)] = {
        .lateral_gain = 1.0, .vertical_gain = 1.0, .yaw_gain = 0.8,
        .feed_forward_gain = 0.8, .feedback_gain = 0.2, .turbulence_attenuation = 0.6
    };
    
    config_.phase_gains[getPhaseIndex(FlightPhase::CRUISE)] = {
        .lateral_gain = 1.0, .vertical_gain = 1.0, .yaw_gain = 0.6,
        .feed_forward_gain = 0.9, .feedback_gain = 0.1, .turbulence_attenuation = 0.7
    };
    
    config_.phase_gains[getPhaseIndex(FlightPhase::DESCENT)] = {
        .lateral_gain = 1.0, .vertical_gain = 1.0, .yaw_gain = 0.8,
        .feed_forward_gain = 0.8, .feedback_gain = 0.2, .turbulence_attenuation = 0.6
    };
    
    config_.phase_gains[getPhaseIndex(FlightPhase::APPROACH)] = {
        .lateral_gain = 1.2, .vertical_gain = 1.0, .yaw_gain = 1.0,
        .feed_forward_gain = 0.7, .feedback_gain = 0.3, .turbulence_attenuation = 0.4
    };
    
    config_.phase_gains[getPhaseIndex(FlightPhase::LANDING)] = {
        .lateral_gain = 1.5, .vertical_gain = 0.8, .yaw_gain = 1.2,
        .feed_forward_gain = 0.6, .feedback_gain = 0.4, .turbulence_attenuation = 0.3
    };
    
    // Initialize current compensation
    current_compensation_.lateral_compensation = 0.0;
    current_compensation_.vertical_compensation = 0.0;
    current_compensation_.yaw_compensation = 0.0;
    current_compensation_.pitch_compensation = 0.0;
    current_compensation_.roll_compensation = 0.0;
    current_compensation_.compensation_active = false;
    current_compensation_.compensation_magnitude = 0.0;
    
    // Reserve space for effectiveness history
    effectiveness_history_.reserve(1000);
}

WindCompensationSystem::~WindCompensationSystem() {
    // Cleanup resources
}

StatusCode WindCompensationSystem::initialize(std::shared_ptr<WindEstimationSystem> wind_estimation) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::SUCCESS;
    }
    
    if (!wind_estimation) {
        AP_LOG_ERROR(Subsystem::WIND_COMPENSATION, "Wind estimation system is null");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    try {
        wind_estimation_ = wind_estimation;
        
        // Reset all state variables
        lateral_filter_state_ = 0.0;
        vertical_filter_state_ = 0.0;
        yaw_filter_state_ = 0.0;
        
        compensation_effectiveness_ = 0.0;
        effectiveness_history_.clear();
        
        last_update_time_ = std::chrono::steady_clock::now();
        
        initialized_ = true;
        
        AP_LOG_INFO(Subsystem::WIND_COMPENSATION, "Wind compensation system initialized");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::WIND_COMPENSATION, 
                    "Failed to initialize wind compensation system: " + std::string(e.what()));
        return StatusCode::FAILURE;
    }
}

WindCompensationOutput WindCompensationSystem::calculateCompensation(
    const AircraftState& aircraft_state,
    const AircraftState& target_state,
    AutopilotMode current_mode,
    FlightPhase current_phase,
    double dt) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    WindCompensationOutput total_compensation;
    
    if (!initialized_ || !compensation_enabled_ || !wind_estimation_) {
        return total_compensation;
    }
    
    try {
        // Validate time step
        if (dt <= 0.0 || dt > 0.1) {
            dt = 1.0 / config_.update_rate_hz;
        }
        
        // Get current wind vector
        WindVector current_wind = wind_estimation_->getCurrentWindVector();
        
        // Skip compensation if wind is too weak
        if (current_wind.magnitude < config_.min_wind_speed) {
            current_compensation_ = total_compensation;
            return total_compensation;
        }
        
        // Get atmospheric conditions
        AtmosphericConditions atmospheric_conditions = wind_estimation_->getAtmosphericConditions();
        
        // Calculate feed-forward compensation
        WindCompensationOutput feed_forward_comp;
        if (config_.enable_feed_forward) {
            feed_forward_comp = calculateFeedForwardCompensation(
                current_wind, aircraft_state, current_phase);
        }
        
        // Calculate feedback compensation
        WindCompensationOutput feedback_comp;
        if (config_.enable_feedback) {
            feedback_comp = calculateFeedbackCompensation(
                aircraft_state, target_state, current_phase, dt);
        }
        
        // Calculate turbulence compensation
        WindCompensationOutput turbulence_comp;
        if (config_.enable_turbulence_attenuation) {
            turbulence_comp = calculateTurbulenceCompensation(
                aircraft_state, atmospheric_conditions);
        }
        
        // Combine compensations
        total_compensation = combineCompensations(
            feed_forward_comp, feedback_comp, turbulence_comp);
        
        // Apply turbulence attenuation
        applyTurbulenceAttenuation(total_compensation, atmospheric_conditions);
        
        // Apply limits
        applyCompensationLimits(total_compensation);
        
        // Apply low-pass filtering to reduce noise
        total_compensation.lateral_compensation = calculateLowPassFilter(
            total_compensation.lateral_compensation, lateral_filter_state_, 10.0, dt);
        total_compensation.vertical_compensation = calculateLowPassFilter(
            total_compensation.vertical_compensation, vertical_filter_state_, 10.0, dt);
        total_compensation.yaw_compensation = calculateLowPassFilter(
            total_compensation.yaw_compensation, yaw_filter_state_, 15.0, dt);
        
        // Calculate total compensation magnitude
        total_compensation.compensation_magnitude = std::sqrt(
            total_compensation.lateral_compensation * total_compensation.lateral_compensation +
            total_compensation.vertical_compensation * total_compensation.vertical_compensation +
            total_compensation.yaw_compensation * total_compensation.yaw_compensation);
        
        // Set compensation active flag
        total_compensation.compensation_active = 
            total_compensation.compensation_magnitude > 0.01;
        
        total_compensation.timestamp = std::chrono::steady_clock::now();
        
        // Update effectiveness metrics
        updateEffectivenessMetrics(aircraft_state, target_state);
        
        // Store current compensation
        current_compensation_ = total_compensation;
        
        // Update previous states
        previous_aircraft_state_ = aircraft_state;
        previous_wind_vector_ = current_wind;
        last_update_time_ = std::chrono::steady_clock::now();
        
        return total_compensation;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::WIND_COMPENSATION, 
                    "Wind compensation calculation failed: " + std::string(e.what()));
        return total_compensation;
    }
}

WindCompensationOutput WindCompensationSystem::calculateFeedForwardCompensation(
    const WindVector& wind_vector,
    const AircraftState& aircraft_state,
    FlightPhase current_phase) {
    
    WindCompensationOutput compensation;
    
    // Get wind vector in body frame
    WindVector body_wind = wind_estimation_->getWindVectorBodyFrame(aircraft_state.attitude);
    
    // Get phase-specific gains
    WindCompensationGains gains = getInterpolatedGains(current_phase);
    
    // Calculate lateral compensation (crosswind)
    // Positive crosswind (right wind) requires left aileron input
    compensation.lateral_compensation = -body_wind.east_component * gains.lateral_gain * 0.1;
    compensation.roll_compensation = -body_wind.east_component * gains.lateral_gain * 0.05;
    
    // Calculate vertical compensation (up/downdraft)
    // Positive updraft requires less elevator input
    compensation.vertical_compensation = -body_wind.vertical_component * gains.vertical_gain * 0.08;
    compensation.pitch_compensation = -body_wind.vertical_component * gains.vertical_gain * 0.04;
    
    // Calculate yaw compensation (headwind/tailwind and crosswind)
    // Crosswind requires coordinated yaw input
    compensation.yaw_compensation = body_wind.east_component * gains.yaw_gain * 0.06;
    
    // Apply feed-forward gain
    compensation.lateral_compensation *= gains.feed_forward_gain;
    compensation.vertical_compensation *= gains.feed_forward_gain;
    compensation.yaw_compensation *= gains.feed_forward_gain;
    compensation.pitch_compensation *= gains.feed_forward_gain;
    compensation.roll_compensation *= gains.feed_forward_gain;
    
    return compensation;
}

WindCompensationOutput WindCompensationSystem::calculateFeedbackCompensation(
    const AircraftState& aircraft_state,
    const AircraftState& target_state,
    FlightPhase current_phase,
    double dt) {
    
    WindCompensationOutput compensation;
    
    // Get phase-specific gains
    WindCompensationGains gains = getInterpolatedGains(current_phase);
    
    // Calculate tracking errors
    double lateral_error = target_state.attitude.roll - aircraft_state.attitude.roll;
    double vertical_error = target_state.altitude - aircraft_state.altitude;
    double yaw_error = target_state.attitude.yaw - aircraft_state.attitude.yaw;
    
    // Normalize yaw error to [-180, 180]
    while (yaw_error > 180.0) yaw_error -= 360.0;
    while (yaw_error < -180.0) yaw_error += 360.0;
    
    // Calculate derivative of errors
    double lateral_error_rate = 0.0;
    double vertical_error_rate = 0.0;
    double yaw_error_rate = 0.0;
    
    if (dt > 0.0) {
        lateral_error_rate = (lateral_error - 
            (previous_aircraft_state_.attitude.roll - target_state.attitude.roll)) / dt;
        vertical_error_rate = (vertical_error - 
            (previous_aircraft_state_.altitude - target_state.altitude)) / dt;
        yaw_error_rate = (yaw_error - 
            (previous_aircraft_state_.attitude.yaw - target_state.attitude.yaw)) / dt;
    }
    
    // Calculate proportional-derivative compensation
    compensation.lateral_compensation = (lateral_error * 0.1 + lateral_error_rate * 0.05) * gains.lateral_gain;
    compensation.vertical_compensation = (vertical_error * 0.001 + vertical_error_rate * 0.01) * gains.vertical_gain;
    compensation.yaw_compensation = (yaw_error * 0.05 + yaw_error_rate * 0.02) * gains.yaw_gain;
    
    // Apply feedback gain
    compensation.lateral_compensation *= gains.feedback_gain;
    compensation.vertical_compensation *= gains.feedback_gain;
    compensation.yaw_compensation *= gains.feedback_gain;
    
    return compensation;
}

WindCompensationOutput WindCompensationSystem::calculateTurbulenceCompensation(
    const AircraftState& aircraft_state,
    const AtmosphericConditions& atmospheric_conditions) {
    
    WindCompensationOutput compensation;
    
    // Calculate turbulence intensity based on atmospheric conditions
    double turbulence_intensity = 0.0;
    
    switch (atmospheric_conditions.turbulence) {
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            turbulence_intensity = 0.2;
            break;
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            turbulence_intensity = 0.5;
            break;
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            turbulence_intensity = 1.0;
            break;
        default:
            turbulence_intensity = 0.0;
            break;
    }
    
    if (turbulence_intensity > config_.turbulence_threshold) {
        // Calculate turbulence compensation based on aircraft accelerations
        double lateral_accel_comp = -aircraft_state.ny * turbulence_intensity * 0.1;
        double vertical_accel_comp = -(aircraft_state.nz - 1.0) * turbulence_intensity * 0.08;
        double yaw_accel_comp = -aircraft_state.yaw_rate * turbulence_intensity * 0.05;
        
        compensation.lateral_compensation = lateral_accel_comp;
        compensation.vertical_compensation = vertical_accel_comp;
        compensation.yaw_compensation = yaw_accel_comp;
    }
    
    return compensation;
}

WindCompensationOutput WindCompensationSystem::combineCompensations(
    const WindCompensationOutput& feed_forward,
    const WindCompensationOutput& feedback,
    const WindCompensationOutput& turbulence_comp) {
    
    WindCompensationOutput combined;
    
    // Combine compensations with weighted sum
    combined.lateral_compensation = feed_forward.lateral_compensation + 
                                   feedback.lateral_compensation + 
                                   turbulence_comp.lateral_compensation;
    
    combined.vertical_compensation = feed_forward.vertical_compensation + 
                                    feedback.vertical_compensation + 
                                    turbulence_comp.vertical_compensation;
    
    combined.yaw_compensation = feed_forward.yaw_compensation + 
                               feedback.yaw_compensation + 
                               turbulence_comp.yaw_compensation;
    
    combined.pitch_compensation = feed_forward.pitch_compensation + 
                                 feedback.pitch_compensation + 
                                 turbulence_comp.pitch_compensation;
    
    combined.roll_compensation = feed_forward.roll_compensation + 
                                feedback.roll_compensation + 
                                turbulence_comp.roll_compensation;
    
    return combined;
}

void WindCompensationSystem::applyTurbulenceAttenuation(
    WindCompensationOutput& compensation,
    const AtmosphericConditions& conditions) {
    
    // Reduce compensation in turbulent conditions to prevent over-control
    double attenuation_factor = 1.0;
    
    switch (conditions.turbulence) {
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            attenuation_factor = 0.9;
            break;
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            attenuation_factor = 0.7;
            break;
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            attenuation_factor = 0.5;
            break;
        default:
            attenuation_factor = 1.0;
            break;
    }
    
    compensation.lateral_compensation *= attenuation_factor;
    compensation.vertical_compensation *= attenuation_factor;
    compensation.yaw_compensation *= attenuation_factor;
    compensation.pitch_compensation *= attenuation_factor;
    compensation.roll_compensation *= attenuation_factor;
}

void WindCompensationSystem::applyCompensationLimits(WindCompensationOutput& compensation) {
    // Apply maximum compensation limits
    double max_compensation = config_.max_compensation_angle * M_PI / 180.0; // Convert to radians
    
    compensation.lateral_compensation = std::max(-max_compensation, 
                                               std::min(max_compensation, compensation.lateral_compensation));
    compensation.vertical_compensation = std::max(-max_compensation, 
                                                std::min(max_compensation, compensation.vertical_compensation));
    compensation.yaw_compensation = std::max(-max_compensation, 
                                           std::min(max_compensation, compensation.yaw_compensation));
    compensation.pitch_compensation = std::max(-max_compensation, 
                                             std::min(max_compensation, compensation.pitch_compensation));
    compensation.roll_compensation = std::max(-max_compensation, 
                                            std::min(max_compensation, compensation.roll_compensation));
}

double WindCompensationSystem::calculateLowPassFilter(double input, double& state, 
                                                     double cutoff_freq, double dt) {
    // First-order low-pass filter
    double alpha = dt / (dt + 1.0 / (2.0 * M_PI * cutoff_freq));
    state = alpha * input + (1.0 - alpha) * state;
    return state;
}

void WindCompensationSystem::updateEffectivenessMetrics(
    const AircraftState& aircraft_state,
    const AircraftState& target_state) {
    
    // Calculate tracking errors
    double lateral_error = std::abs(target_state.attitude.roll - aircraft_state.attitude.roll);
    double vertical_error = std::abs(target_state.altitude - aircraft_state.altitude);
    double yaw_error = std::abs(target_state.attitude.yaw - aircraft_state.attitude.yaw);
    
    // Calculate effectiveness based on error reduction
    double total_error = lateral_error + vertical_error * 0.01 + yaw_error;
    double effectiveness = 1.0 / (1.0 + total_error);
    
    effectiveness_history_.push_back(effectiveness);
    
    // Keep only recent history
    if (effectiveness_history_.size() > 100) {
        effectiveness_history_.erase(effectiveness_history_.begin());
    }
    
    // Calculate average effectiveness
    if (!effectiveness_history_.empty()) {
        compensation_effectiveness_ = std::accumulate(effectiveness_history_.begin(),
                                                     effectiveness_history_.end(), 0.0) / 
                                     effectiveness_history_.size();
    }
}

WindCompensationGains WindCompensationSystem::getInterpolatedGains(FlightPhase phase) const {
    // For now, return exact gains for the phase
    // In a more sophisticated implementation, we could interpolate between phases
    return config_.phase_gains[getPhaseIndex(phase)];
}

size_t WindCompensationSystem::getPhaseIndex(FlightPhase phase) const {
    switch (phase) {
        case FlightPhase::TAXI: return 0;
        case FlightPhase::TAKEOFF_ROLL: return 1;
        case FlightPhase::INITIAL_CLIMB: return 2;
        case FlightPhase::CLIMB: return 3;
        case FlightPhase::CRUISE: return 4;
        case FlightPhase::DESCENT: return 5;
        case FlightPhase::APPROACH: return 6;
        case FlightPhase::LANDING: return 7;
        default: return 4; // Default to cruise
    }
}

ControlCommands WindCompensationSystem::applyCompensation(
    const ControlCommands& base_commands,
    const WindCompensationOutput& compensation) {
    
    ControlCommands compensated_commands = base_commands;
    
    if (compensation.compensation_active) {
        // Apply compensation to control commands
        compensated_commands.aileron += compensation.lateral_compensation + compensation.roll_compensation;
        compensated_commands.elevator += compensation.vertical_compensation + compensation.pitch_compensation;
        compensated_commands.rudder += compensation.yaw_compensation;
        
        // Apply limits to prevent saturation
        compensated_commands.aileron = std::max(-1.0, std::min(1.0, compensated_commands.aileron));
        compensated_commands.elevator = std::max(-1.0, std::min(1.0, compensated_commands.elevator));
        compensated_commands.rudder = std::max(-1.0, std::min(1.0, compensated_commands.rudder));
    }
    
    return compensated_commands;
}

WindCompensationOutput WindCompensationSystem::calculateCrosswindCompensation(
    const AircraftState& aircraft_state,
    Degrees runway_heading,
    FlightPhase current_phase) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    WindCompensationOutput compensation;
    
    if (!initialized_ || !wind_estimation_) {
        return compensation;
    }
    
    // Get runway wind components
    auto wind_components = wind_estimation_->getRunwayWindComponents(runway_heading);
    double crosswind = wind_components.first;
    double headwind = wind_components.second;
    
    // Get phase-specific gains
    WindCompensationGains gains = getInterpolatedGains(current_phase);
    
    // Calculate crosswind compensation
    // Positive crosswind (right wind) requires left aileron and right rudder
    compensation.lateral_compensation = -crosswind * gains.lateral_gain * 0.1;
    compensation.roll_compensation = -crosswind * gains.lateral_gain * 0.05;
    compensation.yaw_compensation = crosswind * gains.yaw_gain * 0.08;
    
    // Calculate headwind/tailwind compensation
    compensation.vertical_compensation = -headwind * gains.vertical_gain * 0.02;
    compensation.pitch_compensation = -headwind * gains.vertical_gain * 0.01;
    
    // Apply limits
    applyCompensationLimits(compensation);
    
    compensation.compensation_active = std::abs(crosswind) > config_.min_wind_speed;
    compensation.compensation_magnitude = std::sqrt(crosswind * crosswind + headwind * headwind);
    compensation.timestamp = std::chrono::steady_clock::now();
    
    return compensation;
}

// Public interface methods

void WindCompensationSystem::setCompensationEnabled(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    compensation_enabled_ = enable;
}

bool WindCompensationSystem::isCompensationEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return compensation_enabled_;
}

void WindCompensationSystem::setPhaseGains(FlightPhase phase, const WindCompensationGains& gains) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_.phase_gains[getPhaseIndex(phase)] = gains;
}

WindCompensationGains WindCompensationSystem::getPhaseGains(FlightPhase phase) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_.phase_gains[getPhaseIndex(phase)];
}

WindCompensationOutput WindCompensationSystem::getCurrentCompensation() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_compensation_;
}

void WindCompensationSystem::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    lateral_filter_state_ = 0.0;
    vertical_filter_state_ = 0.0;
    yaw_filter_state_ = 0.0;
    
    current_compensation_.lateral_compensation = 0.0;
    current_compensation_.vertical_compensation = 0.0;
    current_compensation_.yaw_compensation = 0.0;
    current_compensation_.pitch_compensation = 0.0;
    current_compensation_.roll_compensation = 0.0;
    current_compensation_.compensation_active = false;
    current_compensation_.compensation_magnitude = 0.0;
    
    compensation_effectiveness_ = 0.0;
    effectiveness_history_.clear();
}

void WindCompensationSystem::updateConfiguration(const WindCompensationConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
}

double WindCompensationSystem::getCompensationEffectiveness() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return compensation_effectiveness_;
}

} // namespace ap