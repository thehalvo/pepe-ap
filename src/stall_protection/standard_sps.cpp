#include "stall_protection.h"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace ap {

StandardSPS::StandardSPS(const AircraftConfiguration& config, WarningSystem* warning_system)
    : enabled_(true),
      state_(StallProtectionState::NORMAL),
      base_stall_aoa_(config.stall_params.base_stall_aoa_deg),
      warning_margin_(config.stall_params.warning_margin_deg),
      protection_margin_(config.stall_params.protection_margin_deg),
      aoa_margin_(0.0),           // Current AoA margin (will be calculated)
      filtered_aoa_margin_(0.0),
      aircraft_config_(config),
      warning_system_(warning_system),
      warnings_initialized_(false) {
    
    // Initialize stick shaker
    stick_shaker_.active = false;
    stick_shaker_.intensity = 0.0;
    stick_shaker_.start_time = std::chrono::steady_clock::now();
    
    // Initialize stick pusher
    stick_pusher_.active = false;
    stick_pusher_.force = 0.0;
    stick_pusher_.start_time = std::chrono::steady_clock::now();
}

StatusCode StandardSPS::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset to initial state
    state_ = StallProtectionState::NORMAL;
    aoa_margin_ = 0.0;
    filtered_aoa_margin_ = 0.0;
    
    // Reset stick shaker
    stick_shaker_.active = false;
    stick_shaker_.intensity = 0.0;
    stick_shaker_.start_time = std::chrono::steady_clock::now();
    
    // Reset stick pusher
    stick_pusher_.active = false;
    stick_pusher_.force = 0.0;
    stick_pusher_.start_time = std::chrono::steady_clock::now();
    
    // Initialize warnings if warning system is available
    if (warning_system_) {
        StatusCode status = initializeWarnings();
        if (status != StatusCode::OK) {
            std::cout << "Failed to initialize stall protection warnings" << std::endl;
            return status;
        }
    }
    
    return StatusCode::OK;
}

StatusCode StandardSPS::update(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!enabled_) {
        state_ = StallProtectionState::NORMAL;
        stick_shaker_.active = false;
        stick_pusher_.active = false;
        return StatusCode::OK;
    }
    
    // Store the current state
    current_state_ = state;
    
    // Calculate AoA margin to stall
    aoa_margin_ = calculateAoAMargin(state);
    
    // Apply low-pass filter to AoA margin to prevent flapping
    constexpr double alpha = 0.8; // Filter coefficient (higher = more filtering)
    filtered_aoa_margin_ = alpha * filtered_aoa_margin_ + (1.0 - alpha) * aoa_margin_;
    
    // Update stall protection state based on AoA margin
    StallProtectionState previous_state = state_;
    
    if (filtered_aoa_margin_ < 0.0) {
        // AoA exceeds stall AoA
        state_ = StallProtectionState::STALLED;
    } else if (filtered_aoa_margin_ < protection_margin_) {
        // AoA exceeds protection threshold
        state_ = StallProtectionState::STALL_PROTECTION;
    } else if (filtered_aoa_margin_ < warning_margin_) {
        // AoA exceeds warning threshold
        state_ = StallProtectionState::STALL_WARNING;
    } else if (filtered_aoa_margin_ < warning_margin_ * 1.5) {
        // Approaching warning threshold
        state_ = StallProtectionState::APPROACHING_STALL;
    } else {
        // Normal operation
        state_ = StallProtectionState::NORMAL;
    }
    
    // Log state transitions
    if (state_ != previous_state) {
        switch (state_) {
            case StallProtectionState::NORMAL:
                std::cout << "Stall Protection: Normal operation" << std::endl;
                break;
                
            case StallProtectionState::APPROACHING_STALL:
                std::cout << "Stall Protection: Approaching stall conditions" << std::endl;
                break;
                
            case StallProtectionState::STALL_WARNING:
                std::cout << "Stall Protection: STALL WARNING" << std::endl;
                break;
                
            case StallProtectionState::STALL_PROTECTION:
                std::cout << "Stall Protection: STALL PROTECTION ACTIVE" << std::endl;
                break;
                
            case StallProtectionState::STALLED:
                std::cout << "Stall Protection: AIRCRAFT STALLED" << std::endl;
                break;
        }
        
        // Update warnings based on state change
        if (warning_system_ && warnings_initialized_) {
            updateWarnings(previous_state);
        }
    }
    
    // Update stick shaker and pusher
    updateStickShaker(state);
    updateStickPusher(state);
    
    return StatusCode::OK;
}

ControlCommands StandardSPS::protectCommands(const ControlCommands& commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!enabled_ || state_ == StallProtectionState::NORMAL) {
        return commands; // No protection needed
    }
    
    // Create a copy of the commands
    ControlCommands protected_commands = commands;
    
    // Apply protections based on the current state
    switch (state_) {
        case StallProtectionState::APPROACHING_STALL:
            // No control modifications yet, just monitoring
            break;
            
        case StallProtectionState::STALL_WARNING:
            // Start limiting the ability to increase AoA further
            if (commands.elevator < 0.0) {
                // Pilot is pulling up (increasing AoA)
                // Scale back the pull-up command based on proximity to protection threshold
                double scale_factor = filtered_aoa_margin_ / warning_margin_;
                protected_commands.elevator *= std::max(0.2, scale_factor);
            }
            break;
            
        case StallProtectionState::STALL_PROTECTION:
        case StallProtectionState::STALLED:
            // Active stall protection or recovery
            
            // If stick pusher is active, override elevator command
            if (stick_pusher_.active) {
                // Add a nose-down command proportional to the pusher force
                protected_commands.elevator = std::max(0.0, stick_pusher_.force);
            } else {
                // Severely limit pull-up commands
                if (commands.elevator < 0.0) {
                    // Scale back the pull-up command
                    double scale_factor = std::max(0.0, filtered_aoa_margin_ / protection_margin_);
                    protected_commands.elevator *= scale_factor;
                }
                
                // Encourage nose-down input
                if (commands.elevator >= 0.0) {
                    // Enhance nose-down commands
                    double enhance_factor = 1.0 + (1.0 - std::min(1.0, filtered_aoa_margin_ / protection_margin_));
                    protected_commands.elevator *= enhance_factor;
                    protected_commands.elevator = std::min(1.0, protected_commands.elevator);
                }
            }
            
            // Limit bank angle to help recovery
            // Reduce aileron authority to prevent excessive roll
            protected_commands.aileron *= 0.5;
            
            break;
            
        case StallProtectionState::NORMAL:
            // No protection needed
            break;
    }
    
    return protected_commands;
}

void StandardSPS::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
    
    if (!enabled_) {
        // Reset stick shaker and pusher when disabled
        stick_shaker_.active = false;
        stick_pusher_.active = false;
        state_ = StallProtectionState::NORMAL;
    }
}

bool StandardSPS::isEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

StallProtectionState StandardSPS::getState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
}

StickShakerStatus StandardSPS::getStickShakerStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stick_shaker_;
}

StickPusherStatus StandardSPS::getStickPusherStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stick_pusher_;
}

double StandardSPS::getAoAMargin() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return filtered_aoa_margin_;
}

void StandardSPS::setStallAoA(double aoa) {
    std::lock_guard<std::mutex> lock(mutex_);
    base_stall_aoa_ = aoa;
}

void StandardSPS::setWarningMargin(double margin) {
    std::lock_guard<std::mutex> lock(mutex_);
    warning_margin_ = margin;
}

void StandardSPS::setProtectionMargin(double margin) {
    std::lock_guard<std::mutex> lock(mutex_);
    protection_margin_ = margin;
}

double StandardSPS::calculateStallAoA(const AircraftState& state) const {
    // In a real implementation, the stall AoA would vary based on
    // configuration (flaps, slats), Mach number, etc.
    
    // For this example, use a simple model based on airspeed
    double stall_aoa = base_stall_aoa_;
    
    // Reduce stall AoA at higher speeds (simplified model)
    if (state.airspeed > 200.0) {
        stall_aoa -= (state.airspeed - 200.0) * 0.01;
    }
    
    // Ensure stall AoA is within reasonable bounds
    stall_aoa = std::max(10.0, std::min(20.0, stall_aoa));
    
    return stall_aoa;
}

double StandardSPS::calculateAoAMargin(const AircraftState& state) const {
    double stall_aoa = calculateStallAoA(state);
    return stall_aoa - state.angle_of_attack;
}

void StandardSPS::updateStickShaker(const AircraftState& state) {
    // Access the stick shaker hardware interface
    static std::unique_ptr<StickShaker> stick_shaker = createStickShaker();
    static bool initialized = false;
    
    // Initialize on first use
    if (!initialized) {
        // Run self-test during initialization
        StatusCode status = stick_shaker->runSelfTest();
        if (status != StatusCode::OK) {
            std::cout << "WARNING: Stick shaker self-test failed during initialization" << std::endl;
        }
        initialized = true;
    }
    
    // Stick shaker activates when AoA margin is less than warning margin
    if (filtered_aoa_margin_ < warning_margin_) {
        // Calculate intensity based on proximity to protection threshold
        double normalized_margin = std::max(0.0, filtered_aoa_margin_ / warning_margin_);
        double intensity = 1.0 - normalized_margin;
        
        // Calculate stall speed from airspeed and AoA margin
        double estimated_stall_speed = 0.0;
        if (state.airspeed > 0.0) {
            // Simple estimation: current speed would be stall speed at critical AoA
            double critical_aoa = calculateStallAoA(state);
            double current_aoa = state.angle_of_attack;
            double margin_fraction = (critical_aoa - current_aoa) / critical_aoa;
            
            // Estimate stall speed (very simplified model)
            estimated_stall_speed = state.airspeed * std::sqrt(1.0 - margin_fraction);
        }
        
        // Activate stick shaker with calculated intensity and airspeed information
        // This also records certification-required margin data
        StatusCode status = stick_shaker->activate(intensity, state.airspeed, estimated_stall_speed);
        
        if (status != StatusCode::OK) {
            std::cout << "WARNING: Failed to activate stick shaker: " 
                      << static_cast<int>(status) << std::endl;
        }
        
        // Update internal status structure for API compatibility
        stick_shaker_.active = stick_shaker->isActive();
        stick_shaker_.intensity = stick_shaker->getIntensity();
        if (!stick_shaker_.active && stick_shaker->isActive()) {
            // Just activated
            stick_shaker_.start_time = std::chrono::steady_clock::now();
        }
    } else {
        // Deactivate stick shaker
        stick_shaker->deactivate();
        
        // Update internal status structure
        stick_shaker_.active = false;
        stick_shaker_.intensity = 0.0;
    }
    
    // Update the stick shaker (generates vibration)
    stick_shaker->update();
    
    // Check health status and log if degraded
    if (stick_shaker->getHealthStatus() != StickShaker::HealthStatus::HEALTHY) {
        std::cout << "WARNING: Stick shaker health degraded: " 
                  << static_cast<int>(stick_shaker->getHealthStatus()) << std::endl;
    }
}

void StandardSPS::updateStickPusher(const AircraftState& state) {
    // Update stick pusher status based on AoA margin
    
    // Stick pusher activates when AoA margin is less than protection margin
    if (filtered_aoa_margin_ < protection_margin_) {
        // Activate stick pusher if not already active
        if (!stick_pusher_.active) {
            stick_pusher_.active = true;
            stick_pusher_.start_time = std::chrono::steady_clock::now();
        }
        
        // Calculate force based on proximity to stall AoA
        double normalized_margin = std::max(0.0, filtered_aoa_margin_ / protection_margin_);
        stick_pusher_.force = 0.5 + 0.5 * (1.0 - normalized_margin);
    } else {
        // Deactivate stick pusher
        stick_pusher_.active = false;
        stick_pusher_.force = 0.0;
    }
}

StatusCode StandardSPS::initializeWarnings() {
    if (!warning_system_) {
        return StatusCode::OK;  // No warning system, nothing to do
    }
    
    if (warnings_initialized_) {
        return StatusCode::OK;  // Already initialized
    }
    
    // Create warning configurations for each stall protection state
    
    // 1. Approaching stall warning (visual only, low priority)
    WarningConfig approaching_config;
    approaching_config.id = "STALL_APPROACHING";
    approaching_config.message = "Approaching stall conditions";
    approaching_config.priority = WarningPriority::LOW;
    approaching_config.type = WarningType::VISUAL;
    approaching_config.repeatable = false;
    approaching_config.auto_reset = true;
    approaching_config.duration = std::chrono::milliseconds(5000);  // 5 seconds
    approaching_config.visual_intensity = 0.5;
    approaching_config.visual_color = "amber";
    approaching_config.source = Subsystem::STALL_PROTECTION;
    
    // 2. Stall warning (visual + aural, medium priority)
    WarningConfig warning_config;
    warning_config.id = "STALL_WARNING";
    warning_config.message = "STALL WARNING";
    warning_config.priority = WarningPriority::MEDIUM;
    warning_config.type = WarningType::COMBINED;
    warning_config.repeatable = true;
    warning_config.auto_reset = false;
    warning_config.repeat_interval = std::chrono::milliseconds(10000);  // 10 seconds
    warning_config.visual_intensity = 0.8;
    warning_config.visual_color = "amber";
    warning_config.aural_intensity = 0.8;
    warning_config.aural_frequency_hz = 500;  // 500 Hz tone
    warning_config.source = Subsystem::STALL_PROTECTION;
    
    // 3. Stall protection (visual + aural, high priority)
    WarningConfig protection_config;
    protection_config.id = "STALL_PROTECTION";
    protection_config.message = "STALL PROTECTION ACTIVE";
    protection_config.priority = WarningPriority::HIGH;
    protection_config.type = WarningType::COMBINED;
    protection_config.repeatable = true;
    protection_config.auto_reset = false;
    protection_config.repeat_interval = std::chrono::milliseconds(5000);  // 5 seconds
    protection_config.visual_intensity = 1.0;
    protection_config.visual_color = "red";
    protection_config.aural_intensity = 1.0;
    protection_config.aural_frequency_hz = 800;  // 800 Hz tone
    protection_config.source = Subsystem::STALL_PROTECTION;
    
    // 4. Stalled (visual + aural, emergency priority)
    WarningConfig stalled_config;
    stalled_config.id = "AIRCRAFT_STALLED";
    stalled_config.message = "AIRCRAFT STALLED";
    stalled_config.priority = WarningPriority::EMERGENCY;
    stalled_config.type = WarningType::COMBINED;
    stalled_config.repeatable = true;
    stalled_config.auto_reset = false;
    stalled_config.repeat_interval = std::chrono::milliseconds(3000);  // 3 seconds
    stalled_config.visual_intensity = 1.0;
    stalled_config.visual_color = "red";
    stalled_config.aural_intensity = 1.0;
    stalled_config.aural_frequency_hz = 1200;  // 1200 Hz tone (urgent)
    stalled_config.source = Subsystem::STALL_PROTECTION;
    
    // Register the warnings with the warning system
    StatusCode status;
    
    status = warning_system_->registerWarning(approaching_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    status = warning_system_->registerWarning(warning_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    status = warning_system_->registerWarning(protection_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    status = warning_system_->registerWarning(stalled_config);
    if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
        return status;
    }
    
    warnings_initialized_ = true;
    return StatusCode::OK;
}

void StandardSPS::updateWarnings(StallProtectionState previous_state) {
    if (!warning_system_ || !warnings_initialized_) {
        return;  // No warning system or not initialized
    }
    
    // Deactivate the previous state's warning
    switch (previous_state) {
        case StallProtectionState::APPROACHING_STALL:
            warning_system_->deactivateWarning("STALL_APPROACHING");
            break;
            
        case StallProtectionState::STALL_WARNING:
            warning_system_->deactivateWarning("STALL_WARNING");
            break;
            
        case StallProtectionState::STALL_PROTECTION:
            warning_system_->deactivateWarning("STALL_PROTECTION");
            break;
            
        case StallProtectionState::STALLED:
            warning_system_->deactivateWarning("AIRCRAFT_STALLED");
            break;
            
        case StallProtectionState::NORMAL:
        default:
            break;
    }
    
    // Create context for the warning with relevant state data
    std::unordered_map<std::string, std::string> context;
    context["aoa_margin"] = std::to_string(aoa_margin_);
    context["airspeed"] = std::to_string(current_state_.airspeed);
    context["angle_of_attack"] = std::to_string(current_state_.angle_of_attack);
    
    // Activate the current state's warning
    switch (state_) {
        case StallProtectionState::APPROACHING_STALL:
            warning_system_->activateWarning("STALL_APPROACHING", context);
            break;
            
        case StallProtectionState::STALL_WARNING:
            warning_system_->activateWarning("STALL_WARNING", context);
            break;
            
        case StallProtectionState::STALL_PROTECTION:
            warning_system_->activateWarning("STALL_PROTECTION", context);
            break;
            
        case StallProtectionState::STALLED:
            warning_system_->activateWarning("AIRCRAFT_STALLED", context);
            break;
            
        case StallProtectionState::NORMAL:
        default:
            // No warnings in normal state
            break;
    }
}

std::unique_ptr<StallProtectionSystem> createSPS(const AircraftConfiguration& config,
                                               WarningSystem* warning_system) {
    return std::make_unique<StandardSPS>(config, warning_system);
}

} // namespace ap