#include "flight_envelope_protection.h"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace ap {

StandardFEP::StandardFEP(const AircraftConfiguration& config)
    : enabled_(true), aircraft_config_(config) {
    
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
}

StatusCode StandardFEP::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset all limit flags
    for (auto& limit : limits_) {
        limit.approaching = false;
        limit.exceeding = false;
    }
    
    return StatusCode::OK;
}

StatusCode StandardFEP::update(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Store the current state
    current_state_ = state;
    
    // Update all limits
    for (auto& limit : limits_) {
        updateLimit(limit, state);
    }
    
    return StatusCode::OK;
}

ControlCommands StandardFEP::protectCommands(const ControlCommands& commands) {
    if (!enabled_) {
        return commands; // FEP is disabled, return original commands
    }
    
    // Create a copy of the commands
    ControlCommands protected_commands = commands;
    
    // Apply all protections in sequence
    applyAirspeedProtections(protected_commands, current_state_);
    applyAoAProtections(protected_commands, current_state_);
    applyBankAngleProtections(protected_commands, current_state_);
    applyPitchAngleProtections(protected_commands, current_state_);
    applyLoadFactorProtections(protected_commands, current_state_);
    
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

std::unique_ptr<FlightEnvelopeProtection> createFEP(const AircraftConfiguration& config) {
    return std::make_unique<StandardFEP>(config);
}

} // namespace ap