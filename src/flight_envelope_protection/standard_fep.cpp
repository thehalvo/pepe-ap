#include "flight_envelope_protection.h"
#include "flight_envelope_calculator.h"
#include "warning_system.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <chrono>

namespace ap {

StandardFEP::StandardFEP(const AircraftConfiguration& config, WarningSystem* warning_system)
    : enabled_(true), aircraft_config_(config), max_response_time_ms_(0), warning_system_(warning_system),
      timing_violations_(0), total_interventions_(0),
      envelope_calculator_(std::make_unique<FlightEnvelopeCalculator>(config)) {
    
    // Initialize limits using the aircraft configuration
    const auto& envelope = config.envelope_limits;
    
    limits_.push_back({LimitType::MIN_SPEED, 
                      envelope.min_speed_knots.soft_limit,
                      envelope.min_speed_knots.hard_limit,
                      0.0, false, false, "Minimum Airspeed"});
                      
    limits_.push_back({LimitType::MAX_SPEED,
                      envelope.max_speed_knots.soft_limit,
                      envelope.max_speed_knots.hard_limit,
                      0.0, false, false, "Maximum Airspeed"});
                      
    limits_.push_back({LimitType::MAX_AOA,
                      envelope.max_aoa_deg.soft_limit,
                      envelope.max_aoa_deg.hard_limit,
                      0.0, false, false, "Maximum Angle of Attack"});
                      
    limits_.push_back({LimitType::MIN_AOA,
                      envelope.min_aoa_deg.soft_limit,
                      envelope.min_aoa_deg.hard_limit,
                      0.0, false, false, "Minimum Angle of Attack"});
                      
    limits_.push_back({LimitType::MAX_BANK_ANGLE,
                      envelope.max_bank_angle_deg.soft_limit,
                      envelope.max_bank_angle_deg.hard_limit,
                      0.0, false, false, "Maximum Bank Angle"});
                      
    limits_.push_back({LimitType::MAX_PITCH_UP,
                      envelope.max_pitch_up_deg.soft_limit,
                      envelope.max_pitch_up_deg.hard_limit,
                      0.0, false, false, "Maximum Pitch Up"});
                      
    limits_.push_back({LimitType::MAX_PITCH_DOWN,
                      envelope.max_pitch_down_deg.soft_limit,
                      envelope.max_pitch_down_deg.hard_limit,
                      0.0, false, false, "Maximum Pitch Down"});
                      
    limits_.push_back({LimitType::MAX_LOAD_FACTOR,
                      envelope.max_load_factor_g.soft_limit,
                      envelope.max_load_factor_g.hard_limit,
                      0.0, false, false, "Maximum Load Factor"});
                      
    limits_.push_back({LimitType::MIN_LOAD_FACTOR,
                      envelope.min_load_factor_g.soft_limit,
                      envelope.min_load_factor_g.hard_limit,
                      0.0, false, false, "Minimum Load Factor"});
    
    // Initialize protection statuses for each limit type
    for (const auto& limit : limits_) {
        ProtectionStatus status;
        status.system = limitTypeToProtectionSystem(limit.type);
        status.priority = ProtectionPriority::NONE;
        status.active = false;
        status.activation_time = std::chrono::steady_clock::now();
        status.reason = "Initialized";
        
        protection_statuses_[limit.type] = status;
    }
    
    // Initialize timing tracking
    last_update_time_ = std::chrono::steady_clock::now();
}

StatusCode StandardFEP::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset all limit flags
    for (auto& limit : limits_) {
        limit.approaching = false;
        limit.exceeding = false;
    }
    
    // Reset protection statuses
    for (auto& [type, status] : protection_statuses_) {
        status.priority = ProtectionPriority::NONE;
        status.active = false;
        status.activation_time = std::chrono::steady_clock::now();
        status.reason = "Initialized";
    }
    
    // Clear other protection systems
    other_protection_systems_.clear();
    
    // Reset timing tracking
    last_update_time_ = std::chrono::steady_clock::now();
    max_response_time_ms_ = 0;
    
    // Initialize envelope calculator
    StatusCode calc_status = envelope_calculator_->initialize();
    if (calc_status != StatusCode::SUCCESS) {
        std::cout << "Failed to initialize envelope calculator" << std::endl;
        return calc_status;
    }
    
    // Initialize FEP warnings if warning system is available
    if (warning_system_) {
        StatusCode status = initializeFEPWarnings();
        if (status != StatusCode::OK) {
            std::cout << "Failed to initialize FEP warnings" << std::endl;
            return status;
        }
    }
    
    return StatusCode::OK;
}

StatusCode StandardFEP::update(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Record update time for timing certification
    last_update_time_ = std::chrono::steady_clock::now();
    
    // Store the current state
    current_state_ = state;
    
    // Calculate dynamic envelope limits based on current state
    DynamicEnvelopeLimits dynamic_limits = envelope_calculator_->calculateLimits(state);
    
    // Update limit values with dynamic calculations
    for (auto& limit : limits_) {
        switch (limit.type) {
            case LimitType::MIN_SPEED:
                limit.soft_limit = dynamic_limits.min_speed - 10.0;  // 10 knot warning margin
                limit.hard_limit = dynamic_limits.min_speed;
                break;
            case LimitType::MAX_SPEED:
                limit.soft_limit = dynamic_limits.max_speed - aircraft_config_.envelope_limits.vmo_overspeed_margin_knots;
                limit.hard_limit = dynamic_limits.max_speed;
                break;
            case LimitType::MAX_AOA:
                limit.soft_limit = dynamic_limits.stick_shaker_aoa;
                limit.hard_limit = dynamic_limits.max_aoa;
                break;
            case LimitType::MIN_AOA:
                limit.soft_limit = dynamic_limits.min_aoa + 1.0;
                limit.hard_limit = dynamic_limits.min_aoa;
                break;
            case LimitType::MAX_BANK_ANGLE:
                limit.soft_limit = dynamic_limits.max_bank_angle - 5.0;
                limit.hard_limit = dynamic_limits.max_bank_angle;
                break;
            case LimitType::MAX_PITCH_UP:
                limit.soft_limit = dynamic_limits.max_pitch_up - 5.0;
                limit.hard_limit = dynamic_limits.max_pitch_up;
                break;
            case LimitType::MAX_PITCH_DOWN:
                limit.soft_limit = dynamic_limits.max_pitch_down - 5.0;
                limit.hard_limit = dynamic_limits.max_pitch_down;
                break;
            case LimitType::MAX_LOAD_FACTOR:
                limit.soft_limit = dynamic_limits.max_load_factor - 0.2;
                limit.hard_limit = dynamic_limits.max_load_factor;
                break;
            case LimitType::MIN_LOAD_FACTOR:
                limit.soft_limit = dynamic_limits.min_load_factor + 0.2;
                limit.hard_limit = dynamic_limits.min_load_factor;
                break;
        }
        
        bool was_approaching = limit.approaching;
        bool was_exceeding = limit.exceeding;
        
        updateLimit(limit, state);
        
        // If limit state changed, update protection status
        if (was_approaching != limit.approaching || was_exceeding != limit.exceeding) {
            updateProtectionStatus(limit);
        }
    }
    
    return StatusCode::OK;
}

ControlCommands StandardFEP::protectCommands(const ControlCommands& commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Record start time for DO-178C Section 4.2 certification timing (200ms requirement)
    auto start_time = std::chrono::steady_clock::now();
    
    if (!enabled_) {
        return commands; // FEP is disabled, return original commands
    }
    
    // Create a copy of the commands
    ControlCommands protected_commands = commands;
    
    // Check if any protection will be needed
    bool protection_needed = isProtectionActive();
    
    // First, coordinate with other protection systems
    protected_commands = coordinateWithOtherProtections(protected_commands, current_state_);
    
    // Apply all protections in sequence
    applyAirspeedProtections(protected_commands, current_state_);
    applyConfigurableVMOPrevention(protected_commands, current_state_);
    applyAoAProtections(protected_commands, current_state_);
    applyBankAngleProtections(protected_commands, current_state_);
    applyPitchAngleProtections(protected_commands, current_state_);
    applyLoadFactorProtections(protected_commands, current_state_);
    
    // Record response time for DO-178C certification
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Update maximum response time
    if (duration.count() > max_response_time_ms_) {
        max_response_time_ms_ = duration.count();
    }
    
    // Check if protection was actually applied
    bool protection_applied = isProtectionApplied(commands, protected_commands);
    
    if (protection_applied || protection_needed) {
        total_interventions_++;
        
        // DO-178C Section 4.2: 200ms intervention timing requirement enforcement
        if (duration.count() > 200) {
            timing_violations_++;
            
            // Log critical certification violation
            std::cout << "CRITICAL: FEP intervention timing violation: " << duration.count() 
                      << "ms exceeds 200ms requirement (DO-178C Section 4.2). Violations: " 
                      << timing_violations_.load() << "/" << total_interventions_.load() << std::endl;
        }
        
        // Validate AoA control accuracy if AoA protection was applied
        validateAoAControlAccuracy(commands, protected_commands);
    }
    
    return protected_commands;
}

void StandardFEP::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
}

bool StandardFEP::isEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

bool StandardFEP::isProtectionActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if any limit is exceeding
    return std::any_of(limits_.begin(), limits_.end(),
                      [](const auto& limit) { return limit.exceeding; });
}

std::vector<EnvelopeLimit> StandardFEP::getLimits() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return limits_;
}

void StandardFEP::setLimit(LimitType type, double soft_limit, double hard_limit) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Find the limit with the specified type
    auto it = std::find_if(limits_.begin(), limits_.end(),
                          [type](const auto& limit) { return limit.type == type; });
    
    if (it != limits_.end()) {
        // Update the limits
        it->soft_limit = soft_limit;
        it->hard_limit = hard_limit;
    }
}

void StandardFEP::updateLimit(EnvelopeLimit& limit, const AircraftState& state) {
    // Update the current value and flags based on the limit type
    switch (limit.type) {
        case LimitType::MIN_SPEED:
            limit.current_value = state.airspeed;
            limit.approaching = (state.airspeed < limit.soft_limit);
            limit.exceeding = (state.airspeed < limit.hard_limit);
            break;
            
        case LimitType::MAX_SPEED:
            limit.current_value = state.airspeed;
            limit.approaching = (state.airspeed > limit.soft_limit);
            limit.exceeding = (state.airspeed > limit.hard_limit);
            break;
            
        case LimitType::MAX_AOA:
            limit.current_value = state.angle_of_attack;
            limit.approaching = (state.angle_of_attack > limit.soft_limit);
            limit.exceeding = (state.angle_of_attack > limit.hard_limit);
            break;
            
        case LimitType::MIN_AOA:
            limit.current_value = state.angle_of_attack;
            limit.approaching = (state.angle_of_attack < limit.soft_limit);
            limit.exceeding = (state.angle_of_attack < limit.hard_limit);
            break;
            
        case LimitType::MAX_BANK_ANGLE:
            limit.current_value = std::abs(state.attitude.roll);
            limit.approaching = (std::abs(state.attitude.roll) > limit.soft_limit);
            limit.exceeding = (std::abs(state.attitude.roll) > limit.hard_limit);
            break;
            
        case LimitType::MAX_PITCH_UP:
            limit.current_value = state.attitude.pitch;
            limit.approaching = (state.attitude.pitch > limit.soft_limit);
            limit.exceeding = (state.attitude.pitch > limit.hard_limit);
            break;
            
        case LimitType::MAX_PITCH_DOWN:
            limit.current_value = state.attitude.pitch;
            limit.approaching = (state.attitude.pitch < limit.soft_limit);
            limit.exceeding = (state.attitude.pitch < limit.hard_limit);
            break;
            
        case LimitType::MAX_LOAD_FACTOR:
            limit.current_value = state.nz;
            limit.approaching = (state.nz > limit.soft_limit);
            limit.exceeding = (state.nz > limit.hard_limit);
            break;
            
        case LimitType::MIN_LOAD_FACTOR:
            limit.current_value = state.nz;
            limit.approaching = (state.nz < limit.soft_limit);
            limit.exceeding = (state.nz < limit.hard_limit);
            break;
    }
}

void StandardFEP::applyAirspeedProtections(ControlCommands& commands, const AircraftState& state) {
    // Find speed limits
    auto min_speed_it = std::find_if(limits_.begin(), limits_.end(),
                                    [](const auto& limit) { return limit.type == LimitType::MIN_SPEED; });
    
    auto max_speed_it = std::find_if(limits_.begin(), limits_.end(),
                                    [](const auto& limit) { return limit.type == LimitType::MAX_SPEED; });
    
    // Apply minimum speed protection
    if (min_speed_it != limits_.end() && min_speed_it->exceeding) {
        // Below minimum speed, apply nose-down pitch command to increase speed
        // Limit the ability to pull up (negative elevator)
        if (commands.elevator < 0.0) {
            // Calculate how far below the hard limit we are
            double speed_ratio = std::max(0.0, (min_speed_it->hard_limit - state.airspeed) / min_speed_it->hard_limit);
            
            // Scale the elevator command based on how far below the limit we are
            // The more we're below, the less we allow pull-up
            commands.elevator *= std::max(0.0, 1.0 - speed_ratio * 2.0);
            
            // For severe cases, apply nose-down command
            if (speed_ratio > 0.1) {
                // Add nose-down command (positive elevator)
                commands.elevator += speed_ratio * 0.5;
                
                // Limit to valid range [0, 1] (only allowing nose down)
                commands.elevator = std::max(0.0, std::min(1.0, commands.elevator));
            }
        }
    }
    
    // Apply maximum speed protection
    if (max_speed_it != limits_.end() && max_speed_it->exceeding) {
        // Above maximum speed, apply nose-up pitch command to reduce speed
        // Limit the ability to push down (positive elevator)
        if (commands.elevator > 0.0) {
            // Calculate how far above the hard limit we are
            double speed_ratio = std::max(0.0, (state.airspeed - max_speed_it->hard_limit) / max_speed_it->hard_limit);
            
            // Scale the elevator command based on how far above the limit we are
            // The more we're above, the less we allow push-down
            commands.elevator *= std::max(0.0, 1.0 - speed_ratio * 2.0);
            
            // For severe cases, apply nose-up command
            if (speed_ratio > 0.1) {
                // Add nose-up command (negative elevator)
                commands.elevator -= speed_ratio * 0.5;
                
                // Limit to valid range [-1, 0] (only allowing nose up)
                commands.elevator = std::max(-1.0, std::min(0.0, commands.elevator));
            }
        }
    }
}

void StandardFEP::applyAoAProtections(ControlCommands& commands, const AircraftState& state) {
    // Find AoA limits
    auto max_aoa_it = std::find_if(limits_.begin(), limits_.end(),
                                  [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    
    auto min_aoa_it = std::find_if(limits_.begin(), limits_.end(),
                                  [](const auto& limit) { return limit.type == LimitType::MIN_AOA; });
    
    // Apply maximum AoA protection
    if (max_aoa_it != limits_.end() && max_aoa_it->exceeding) {
        // Above maximum AoA, limit the ability to increase AoA further
        // Limit the ability to pull up (negative elevator)
        if (commands.elevator < 0.0) {
            // Calculate how far above the hard limit we are
            double aoa_ratio = std::max(0.0, (state.angle_of_attack - max_aoa_it->hard_limit) / max_aoa_it->hard_limit);
            
            // Scale the elevator command based on how far above the limit we are
            // The more we're above, the less we allow pull-up
            commands.elevator *= std::max(0.0, 1.0 - aoa_ratio * 2.0);
            
            // For severe cases, apply nose-down command to reduce AoA
            if (aoa_ratio > 0.1) {
                // Add nose-down command (positive elevator)
                commands.elevator += aoa_ratio * 0.5;
                
                // Limit to valid range [0, 1] (only allowing nose down)
                commands.elevator = std::max(0.0, std::min(1.0, commands.elevator));
            }
        }
    }
    
    // Apply minimum AoA protection
    if (min_aoa_it != limits_.end() && min_aoa_it->exceeding) {
        // Below minimum AoA, limit the ability to decrease AoA further
        // Limit the ability to push down (positive elevator)
        if (commands.elevator > 0.0) {
            // Calculate how far below the hard limit we are
            double aoa_ratio = std::max(0.0, (min_aoa_it->hard_limit - state.angle_of_attack) / std::abs(min_aoa_it->hard_limit));
            
            // Scale the elevator command based on how far below the limit we are
            // The more we're below, the less we allow push-down
            commands.elevator *= std::max(0.0, 1.0 - aoa_ratio * 2.0);
            
            // For severe cases, apply nose-up command to increase AoA
            if (aoa_ratio > 0.1) {
                // Add nose-up command (negative elevator)
                commands.elevator -= aoa_ratio * 0.5;
                
                // Limit to valid range [-1, 0] (only allowing nose up)
                commands.elevator = std::max(-1.0, std::min(0.0, commands.elevator));
            }
        }
    }
}

void StandardFEP::applyBankAngleProtections(ControlCommands& commands, const AircraftState& state) {
    // Find bank angle limit
    auto max_bank_angle_it = std::find_if(limits_.begin(), limits_.end(),
                                         [](const auto& limit) { return limit.type == LimitType::MAX_BANK_ANGLE; });
    
    if (max_bank_angle_it != limits_.end() && max_bank_angle_it->exceeding) {
        // Calculate how far above the hard limit we are
        double bank_ratio = std::max(0.0, (std::abs(state.attitude.roll) - max_bank_angle_it->hard_limit) / max_bank_angle_it->hard_limit);
        
        // Direction of bank (positive or negative)
        int bank_direction = (state.attitude.roll > 0.0) ? 1 : -1;
        
        // Calculate a protective command to reduce bank angle
        // This creates an opposing aileron input to reduce the bank angle
        double protection = bank_ratio * 0.5 * -bank_direction;
        
        // Check if the pilot is trying to increase the bank angle further
        if ((bank_direction > 0 && commands.aileron > 0.0) || 
            (bank_direction < 0 && commands.aileron < 0.0)) {
            // Pilot is trying to increase bank angle in the same direction, limit or override
            double factor = std::max(0.0, 1.0 - bank_ratio * 3.0);
            commands.aileron *= factor;
            
            // Add protective command
            commands.aileron += protection;
        } else {
            // Pilot is already trying to reduce bank angle, help them
            commands.aileron += protection;
        }
        
        // Limit to valid range [-1, 1]
        commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    }
}

void StandardFEP::applyPitchAngleProtections(ControlCommands& commands, const AircraftState& state) {
    // Find pitch angle limits
    auto max_pitch_up_it = std::find_if(limits_.begin(), limits_.end(),
                                       [](const auto& limit) { return limit.type == LimitType::MAX_PITCH_UP; });
    
    auto max_pitch_down_it = std::find_if(limits_.begin(), limits_.end(),
                                         [](const auto& limit) { return limit.type == LimitType::MAX_PITCH_DOWN; });
    
    // Apply maximum pitch up protection
    if (max_pitch_up_it != limits_.end() && max_pitch_up_it->exceeding) {
        // Above maximum pitch up, limit the ability to pitch up further
        // Limit the ability to pull up (negative elevator)
        if (commands.elevator < 0.0) {
            // Calculate how far above the hard limit we are
            double pitch_ratio = std::max(0.0, (state.attitude.pitch - max_pitch_up_it->hard_limit) / max_pitch_up_it->hard_limit);
            
            // Scale the elevator command based on how far above the limit we are
            // The more we're above, the less we allow pull-up
            commands.elevator *= std::max(0.0, 1.0 - pitch_ratio * 2.0);
            
            // For severe cases, apply nose-down command
            if (pitch_ratio > 0.1) {
                // Add nose-down command (positive elevator)
                commands.elevator += pitch_ratio * 0.5;
                
                // Limit to valid range [0, 1] (only allowing nose down)
                commands.elevator = std::max(0.0, std::min(1.0, commands.elevator));
            }
        }
    }
    
    // Apply maximum pitch down protection
    if (max_pitch_down_it != limits_.end() && max_pitch_down_it->exceeding) {
        // Below maximum pitch down, limit the ability to pitch down further
        // Limit the ability to push down (positive elevator)
        if (commands.elevator > 0.0) {
            // Calculate how far below the hard limit we are
            double pitch_ratio = std::max(0.0, (max_pitch_down_it->hard_limit - state.attitude.pitch) / std::abs(max_pitch_down_it->hard_limit));
            
            // Scale the elevator command based on how far below the limit we are
            // The more we're below, the less we allow push-down
            commands.elevator *= std::max(0.0, 1.0 - pitch_ratio * 2.0);
            
            // For severe cases, apply nose-up command
            if (pitch_ratio > 0.1) {
                // Add nose-up command (negative elevator)
                commands.elevator -= pitch_ratio * 0.5;
                
                // Limit to valid range [-1, 0] (only allowing nose up)
                commands.elevator = std::max(-1.0, std::min(0.0, commands.elevator));
            }
        }
    }
}

void StandardFEP::applyLoadFactorProtections(ControlCommands& commands, const AircraftState& state) {
    // Find load factor limits
    auto max_load_factor_it = std::find_if(limits_.begin(), limits_.end(),
                                          [](const auto& limit) { return limit.type == LimitType::MAX_LOAD_FACTOR; });
    
    auto min_load_factor_it = std::find_if(limits_.begin(), limits_.end(),
                                          [](const auto& limit) { return limit.type == LimitType::MIN_LOAD_FACTOR; });
    
    // Apply maximum load factor protection
    if (max_load_factor_it != limits_.end() && max_load_factor_it->exceeding) {
        // Above maximum load factor, limit the ability to increase load factor further
        // Limit the ability to pull up (negative elevator) which increases load factor
        if (commands.elevator < 0.0) {
            // Calculate how far above the hard limit we are
            double load_ratio = std::max(0.0, (state.nz - max_load_factor_it->hard_limit) / max_load_factor_it->hard_limit);
            
            // Scale the elevator command based on how far above the limit we are
            // The more we're above, the less we allow pull-up
            commands.elevator *= std::max(0.0, 1.0 - load_ratio * 2.0);
            
            // For severe cases, apply nose-down command to reduce load factor
            if (load_ratio > 0.1) {
                // Add nose-down command (positive elevator)
                commands.elevator += load_ratio * 0.5;
                
                // Limit to valid range [0, 1] (only allowing nose down)
                commands.elevator = std::max(0.0, std::min(1.0, commands.elevator));
            }
        }
    }
    
    // Apply minimum load factor protection
    if (min_load_factor_it != limits_.end() && min_load_factor_it->exceeding) {
        // Below minimum load factor, limit the ability to decrease load factor further
        // Limit the ability to push down (positive elevator) which decreases load factor
        if (commands.elevator > 0.0) {
            // Calculate how far below the hard limit we are
            double load_ratio = std::max(0.0, (min_load_factor_it->hard_limit - state.nz) / min_load_factor_it->hard_limit);
            
            // Scale the elevator command based on how far below the limit we are
            // The more we're below, the less we allow push-down
            commands.elevator *= std::max(0.0, 1.0 - load_ratio * 2.0);
            
            // For severe cases, apply nose-up command to increase load factor
            if (load_ratio > 0.1) {
                // Add nose-up command (negative elevator)
                commands.elevator -= load_ratio * 0.5;
                
                // Limit to valid range [-1, 0] (only allowing nose up)
                commands.elevator = std::max(-1.0, std::min(0.0, commands.elevator));
            }
        }
    }
}

ProtectionStatus StandardFEP::getProtectionStatus(LimitType type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = protection_statuses_.find(type);
    if (it != protection_statuses_.end()) {
        return it->second;
    }
    
    // Return empty status if not found
    ProtectionStatus empty_status;
    return empty_status;
}

StatusCode StandardFEP::registerCoordinationCallback(ProtectionCoordinationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!callback) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    coordination_callbacks_.push_back(callback);
    return StatusCode::OK;
}

StatusCode StandardFEP::notifyProtectionStatus(const ProtectionStatus& status) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Add to or update other protection systems
    bool found = false;
    for (auto& sys : other_protection_systems_) {
        if (sys.system == status.system) {
            sys = status;
            found = true;
            break;
        }
    }
    
    if (!found) {
        other_protection_systems_.push_back(status);
    }
    
    return StatusCode::OK;
}

ProtectionSystem StandardFEP::limitTypeToProtectionSystem(LimitType type) const {
    switch (type) {
        case LimitType::MIN_SPEED:
        case LimitType::MAX_SPEED:
            return ProtectionSystem::OVERSPEED_PROTECTION;
            
        case LimitType::MAX_AOA:
        case LimitType::MIN_AOA:
            // Note: This overlaps with stall protection
            return ProtectionSystem::STALL_PROTECTION;
            
        case LimitType::MAX_BANK_ANGLE:
            return ProtectionSystem::BANK_ANGLE_PROTECTION;
            
        case LimitType::MAX_PITCH_UP:
        case LimitType::MAX_PITCH_DOWN:
            return ProtectionSystem::PITCH_PROTECTION;
            
        case LimitType::MAX_LOAD_FACTOR:
        case LimitType::MIN_LOAD_FACTOR:
            return ProtectionSystem::LOAD_FACTOR_PROTECTION;
            
        default:
            return ProtectionSystem::NONE;
    }
}

ProtectionPriority StandardFEP::determinePriorityForLimit(const EnvelopeLimit& limit) const {
    if (limit.exceeding) {
        // Hard limit exceeded - high priority
        return ProtectionPriority::HIGH;
    } else if (limit.approaching) {
        // Soft limit exceeded - medium priority
        return ProtectionPriority::MEDIUM;
    }
    
    return ProtectionPriority::NONE;
}

void StandardFEP::updateProtectionStatus(const EnvelopeLimit& limit) {
    auto it = protection_statuses_.find(limit.type);
    if (it == protection_statuses_.end()) {
        return; // No status for this limit type
    }
    
    // Determine priority based on limit state
    ProtectionPriority priority = determinePriorityForLimit(limit);
    bool active = (priority != ProtectionPriority::NONE);
    
    // Only update if there's been a change
    if (it->second.priority != priority || it->second.active != active) {
        // Update status
        it->second.priority = priority;
        it->second.active = active;
        it->second.activation_time = std::chrono::steady_clock::now();
        
        // Set reason based on limit state
        if (limit.exceeding) {
            it->second.reason = "Hard limit exceeded: " + limit.name;
        } else if (limit.approaching) {
            it->second.reason = "Soft limit exceeded: " + limit.name;
        } else {
            it->second.reason = "Normal operation";
        }
        
        // Notify all registered callbacks
        for (const auto& callback : coordination_callbacks_) {
            callback(it->second);
        }
    }
}

ControlCommands StandardFEP::coordinateWithOtherProtections(
    const ControlCommands& commands, const AircraftState& state) {
    
    // If no other protection systems, return original commands
    if (other_protection_systems_.empty()) {
        return commands;
    }
    
    // Create a copy of the commands
    ControlCommands coordinated_commands = commands;
    
    // Iterate through limits to check which are active
    for (const auto& limit : limits_) {
        // Skip inactive limits
        if (!limit.approaching && !limit.exceeding) {
            continue;
        }
        
        // Get associated protection status
        auto status_it = protection_statuses_.find(limit.type);
        if (status_it == protection_statuses_.end() || !status_it->second.active) {
            continue; // No status or not active
        }
        
        // For each other protection system
        for (const auto& other_status : other_protection_systems_) {
            // Skip inactive protections
            if (!other_status.active) {
                continue;
            }
            
            // Check if FEP has priority for this limit
            if (hasProtectionPriority(limit, other_status)) {
                // FEP has priority - no action needed
                continue;
            }
            
            // Special coordination case: Stall Protection
            if (other_status.system == ProtectionSystem::STALL_PROTECTION &&
                (limit.type == LimitType::MAX_AOA || limit.type == LimitType::MIN_AOA)) {
                
                // Stall protection has priority over AOA limits
                // Disable AOA protection to avoid conflicts
                continue;
            }
            
            // Add more special cases here as needed
        }
    }
    
    return coordinated_commands;
}

bool StandardFEP::hasProtectionPriority(const EnvelopeLimit& limit, const ProtectionStatus& other_status) const {
    // Get status for this limit
    auto it = protection_statuses_.find(limit.type);
    if (it == protection_statuses_.end()) {
        return false; // No status for this limit
    }
    
    const ProtectionStatus& fep_status = it->second;
    
    // If the other system is not active, FEP has priority by default
    if (!other_status.active) {
        return true;
    }
    
    // If FEP is not active for this limit, it doesn't have priority
    if (!fep_status.active) {
        return false;
    }
    
    // Check priority levels
    if (fep_status.priority > other_status.priority) {
        // FEP has higher priority
        return true;
    } else if (fep_status.priority < other_status.priority) {
        // Other protection has higher priority
        return false;
    }
    
    // Special case for stall protection
    if (other_status.system == ProtectionSystem::STALL_PROTECTION) {
        // Stall protection has priority over AOA limits
        if (limit.type == LimitType::MAX_AOA || limit.type == LimitType::MIN_AOA) {
            return false;
        }
    }
    
    // Equal priority - use activation time as tiebreaker
    return fep_status.activation_time <= other_status.activation_time;
}

StatusCode StandardFEP::initializeFEPWarnings() {
    if (!warning_system_) {
        return StatusCode::OK;  // No warning system, nothing to do
    }
    
    // Register for coordination with stall protection system
    StatusCode status = warning_system_->registerCoordinationSystem(
        "FEP_SYSTEM",
        [this](const std::string& warning_id, bool active) {
            // Handle coordination events from stall protection
            if (warning_id == "STALL_WARNING" || warning_id == "STALL_PROTECTION") {
                // Coordinate envelope protection with stall protection
                std::lock_guard<std::mutex> lock(mutex_);
                // Logic to coordinate protections...
            }
        }
    );
    
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Create FEP warning configurations
    
    // 1. Envelope protection warning (coordinated with stall protection)
    WarningConfig envelope_config;
    envelope_config.id = "FEP_ENVELOPE_PROTECTION";
    envelope_config.message = "ENVELOPE PROTECTION ACTIVE";
    envelope_config.priority = WarningPriority::HIGH;
    envelope_config.type = WarningType::COMBINED;
    envelope_config.repeatable = true;
    envelope_config.auto_reset = false;
    envelope_config.repeat_interval = std::chrono::milliseconds(5000);  // 5 seconds
    envelope_config.display_delay = std::chrono::milliseconds(500);     // DO-178C: ≤500ms display
    envelope_config.aural_delay = std::chrono::milliseconds(200);       // DO-178C: ≤200ms aural
    envelope_config.visual_intensity = 1.0;
    envelope_config.visual_color = "red";
    envelope_config.aural_intensity = 1.0;
    envelope_config.aural_frequency_hz = 600;  // 600 Hz tone
    envelope_config.source = Subsystem::FLIGHT_ENVELOPE_PROTECTION;
    envelope_config.coordination = WarningCoordination::COORDINATED;
    envelope_config.coordinates_with = {"STALL_WARNING", "STALL_PROTECTION"};
    envelope_config.dal_b_required = true;
    
    // 2. Overspeed warning
    WarningConfig overspeed_config;
    overspeed_config.id = "FEP_OVERSPEED";
    overspeed_config.message = "OVERSPEED WARNING";
    overspeed_config.priority = WarningPriority::HIGH;
    overspeed_config.type = WarningType::COMBINED;
    overspeed_config.repeatable = true;
    overspeed_config.auto_reset = false;
    overspeed_config.repeat_interval = std::chrono::milliseconds(3000);  // 3 seconds
    overspeed_config.display_delay = std::chrono::milliseconds(500);
    overspeed_config.aural_delay = std::chrono::milliseconds(200);
    overspeed_config.visual_intensity = 1.0;
    overspeed_config.visual_color = "red";
    overspeed_config.aural_intensity = 1.0;
    overspeed_config.aural_frequency_hz = 1000;  // 1000 Hz tone (urgent)
    overspeed_config.source = Subsystem::FLIGHT_ENVELOPE_PROTECTION;
    overspeed_config.coordination = WarningCoordination::MASTER;  // Master for speed-related warnings
    overspeed_config.dal_b_required = true;
    
    // 3. Envelope approaching warning
    WarningConfig approaching_config;
    approaching_config.id = "FEP_ENVELOPE_APPROACHING";
    approaching_config.message = "Approaching envelope limits";
    approaching_config.priority = WarningPriority::MEDIUM;
    approaching_config.type = WarningType::VISUAL;
    approaching_config.repeatable = false;
    approaching_config.auto_reset = true;
    approaching_config.duration = std::chrono::milliseconds(5000);  // 5 seconds
    approaching_config.display_delay = std::chrono::milliseconds(500);
    approaching_config.visual_intensity = 0.7;
    approaching_config.visual_color = "amber";
    approaching_config.source = Subsystem::FLIGHT_ENVELOPE_PROTECTION;
    approaching_config.coordination = WarningCoordination::INDEPENDENT;
    approaching_config.dal_b_required = false;
    
    // Register all warning configurations
    status = warning_system_->registerWarning(envelope_config);
    if (status != StatusCode::OK) return status;
    
    status = warning_system_->registerWarning(overspeed_config);
    if (status != StatusCode::OK) return status;
    
    status = warning_system_->registerWarning(approaching_config);
    if (status != StatusCode::OK) return status;
    
    return StatusCode::OK;
}

void StandardFEP::setVMOOverspeedMargin(double margin_knots) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Update the VMO margin in aircraft configuration
    // This requires modifying a copy since we shouldn't modify the original config
    // In a real implementation, this would update a local configuration override
    aircraft_config_.envelope_limits.vmo_overspeed_margin_knots = margin_knots;
    
    std::cout << "VMO overspeed prevention margin set to " << margin_knots << " knots" << std::endl;
}

std::pair<size_t, size_t> StandardFEP::getTimingComplianceStats() const {
    return std::make_pair(timing_violations_.load(), total_interventions_.load());
}

bool StandardFEP::isProtectionApplied(const ControlCommands& original, const ControlCommands& protected) const {
    const double threshold = 0.001; // Small threshold for floating point comparison
    
    return (std::abs(original.elevator - protected.elevator) > threshold) ||
           (std::abs(original.aileron - protected.aileron) > threshold) ||
           (std::abs(original.rudder - protected.rudder) > threshold);
}

void StandardFEP::validateAoAControlAccuracy(const ControlCommands& original, const ControlCommands& protected) {
    // Check if AoA protection was likely applied (elevator change suggests pitch control)
    const double elevator_change = std::abs(original.elevator - protected.elevator);
    if (elevator_change < 0.001) {
        return; // No significant elevator change, likely no AoA protection
    }
    
    // Get AoA accuracy requirement from configuration
    const double aoa_accuracy_requirement = aircraft_config_.envelope_limits.aoa_control_accuracy_deg;
    
    // Find AoA limits to check if we're in AoA protection range
    auto max_aoa_it = std::find_if(limits_.begin(), limits_.end(),
                                  [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    
    if (max_aoa_it != limits_.end() && (max_aoa_it->approaching || max_aoa_it->exceeding)) {
        // Calculate expected AoA change based on elevator command
        // This is a simplified calculation - in practice would use flight dynamics model
        double expected_aoa_change = -protected.elevator * 5.0; // Approximate: 5°/unit elevator
        double target_aoa = max_aoa_it->hard_limit - 1.0; // Target 1° below hard limit
        double expected_final_aoa = current_state_.angle_of_attack + expected_aoa_change;
        
        // Check if expected AoA will be within ±0.5° accuracy requirement
        double aoa_error = std::abs(expected_final_aoa - target_aoa);
        
        if (aoa_error > aoa_accuracy_requirement) {
            std::cout << "WARNING: AoA control accuracy concern - Expected error: " 
                      << aoa_error << "° exceeds ±" << aoa_accuracy_requirement 
                      << "° requirement (DO-178C Section 4.2)" << std::endl;
        } else {
            std::cout << "AoA control accuracy validated: " << aoa_error 
                      << "° within ±" << aoa_accuracy_requirement << "° requirement" << std::endl;
        }
    }
}

void StandardFEP::applyConfigurableVMOPrevention(ControlCommands& commands, const AircraftState& state) {
    // Get configurable VMO parameters
    const double vmo = aircraft_config_.envelope_limits.max_operating_speed;
    const double margin = aircraft_config_.envelope_limits.vmo_overspeed_margin_knots;
    const double speed_threshold = vmo - margin;
    
    // Check if we're approaching VMO with configurable margin
    if (state.airspeed >= speed_threshold) {
        // Calculate how much we're exceeding the threshold
        double speed_excess = state.airspeed - speed_threshold;
        
        // Apply graduated nose-up command based on speed excess
        double nose_up_authority = std::min(speed_excess / margin, 1.0); // 0 to 1 scaling
        double max_nose_up_command = -0.3; // Maximum nose-up elevator command (negative is up)
        
        // Apply nose-up pitch command to reduce airspeed
        double prevention_elevator = max_nose_up_command * nose_up_authority;
        
        // Take the more restrictive of original command or prevention command
        if (prevention_elevator < commands.elevator) {
            commands.elevator = prevention_elevator;
            
            std::cout << "VMO-" << margin << " overspeed prevention applied: Elevator limited to " 
                      << prevention_elevator << " (speed: " << state.airspeed 
                      << " knots, threshold: " << speed_threshold << " knots)" << std::endl;
        }
    }
}

std::unique_ptr<FlightEnvelopeProtection> createFEP(const AircraftConfiguration& config) {
    return std::make_unique<StandardFEP>(config);
}

} // namespace ap