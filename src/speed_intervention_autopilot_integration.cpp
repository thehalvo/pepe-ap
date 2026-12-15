#include "speed_intervention_autopilot_integration.h"
#include "afdm_fcc_command_interface.h"
#include "logger.h"
#include <algorithm>
#include <cmath>

namespace ap {

SpeedInterventionAutopilotIntegration::SpeedInterventionAutopilotIntegration(
    std::shared_ptr<SpeedInterventionSystem> speed_system,
    AutopilotFlightDirector* flight_director,
    FlightControlComputer* fcc)
    : speed_system_(speed_system),
      flight_director_(flight_director),
      fcc_(fcc),
      active_(false),
      current_speed_mode_(SpeedAutopilotMode::SPEED_SELECT),
      base_autopilot_mode_(AutopilotMode::NONE),
      current_blend_factor_(0.0),
      mode_changes_(0),
      protection_overrides_(0),
      last_update_time_(std::chrono::steady_clock::now()) {
    
    blended_commands_ = ControlCommands{};
}

StatusCode SpeedInterventionAutopilotIntegration::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize speed system
    if (speed_system_) {
        auto status = speed_system_->initialize();
        if (status != StatusCode::OK) {
            Logger::error("Failed to initialize speed intervention system");
            return status;
        }
    }
    
    // Register mode change callback with speed system
    if (speed_system_) {
        speed_system_->registerModeChangeCallback(
            [this](const SpeedModeTransitionRequest& request) {
                Logger::info("Speed mode transition: " +
                        std::to_string(static_cast<int>(request.from_mode)) + " -> " +
                        std::to_string(static_cast<int>(request.to_mode)));
                mode_changes_++;
            });
    }
    
    active_ = false;
    current_blend_factor_ = 0.0;
    mode_changes_ = 0;
    protection_overrides_ = 0;
    
    Logger::info("Speed Intervention Autopilot Integration initialized - DAL B");
    
    return StatusCode::OK;
}

StatusCode SpeedInterventionAutopilotIntegration::update(const AircraftState& state, double dt) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!active_ || !speed_system_) {
        current_blend_factor_ = 0.0;
        return StatusCode::OK;
    }
    
    // Update speed intervention system
    auto status = speed_system_->update(state, dt);
    if (status != StatusCode::OK) {
        Logger::warning("Speed intervention update failed");
        return status;
    }
    
    // Check for protection override
    status = handleProtectionOverride(state);
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Get commands from both systems
    ControlCommands speed_commands = speed_system_->getControlCommands();
    ControlCommands ap_commands = ControlCommands{};
    
    // Calculate blend factor
    current_blend_factor_ = calculateBlendFactor(state);
    
    // Blend commands
    blended_commands_ = blendCommands(speed_commands, ap_commands, current_blend_factor_);
    
    // The director publishes the selected speed with the other mode targets.
    if (fcc_) {
        if (!flight_director_) {
            return StatusCode::NOT_CONFIGURED;
        }
        const auto interface = fcc_->getAFDMCommandInterface();
        if (interface && !AFDMFCCCommandInterface::endpointsMatch(flight_director_->getFCCCommandInterface(), interface)) {
            return StatusCode::ERROR_ACCESS_DENIED;
        }
        status = flight_director_->setModeTarget(
            AutopilotMode::SPEED, speed_system_->getStatus().target_speed,
            ModeTargetSource::SYSTEM, std::chrono::steady_clock::now());
        if (status != StatusCode::OK) {
            return status;
        }
    }
    
    // Update metrics
    updateMetrics();
    
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

StatusCode SpeedInterventionAutopilotIntegration::enableSpeedMode(
    SpeedAutopilotMode mode, Knots target_speed) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!speed_system_) {
        Logger::error("No speed intervention system available");
        return StatusCode::ERROR_GENERAL;
    }
    
    // Get current autopilot mode
    if (flight_director_) {
        base_autopilot_mode_ = flight_director_->getActiveMode();
    }
    
    // Validate compatibility
    if (!validateModeCompatibility(mode, base_autopilot_mode_)) {
        Logger::warning("Speed mode " + std::to_string(static_cast<int>(mode)) +
                   " incompatible with autopilot mode " +
                   std::to_string(static_cast<int>(base_autopilot_mode_)));
        return StatusCode::ERROR_GENERAL;
    }
    
    // Map to speed intervention mode
    SpeedInterventionMode si_mode = SpeedInterventionMode::INACTIVE;
    switch (mode) {
        case SpeedAutopilotMode::SPEED_SELECT:
            si_mode = SpeedInterventionMode::SPEED_SELECT;
            break;
        case SpeedAutopilotMode::SPEED_HOLD:
            si_mode = SpeedInterventionMode::SPEED_HOLD;
            break;
        case SpeedAutopilotMode::MANAGED_SPEED:
            si_mode = SpeedInterventionMode::MANAGED_SPEED;
            break;
        case SpeedAutopilotMode::SPEED_PROTECTION:
            si_mode = SpeedInterventionMode::SPEED_PROTECTION;
            break;
    }
    
    // Enable speed system
    speed_system_->setEnabled(true);
    
    // Set mode
    auto status = speed_system_->setMode(si_mode, target_speed);
    if (status != StatusCode::OK) {
        Logger::error("Failed to set speed intervention mode");
        return status;
    }
    
    current_speed_mode_ = mode;
    active_ = true;
    mode_changes_++;
    
    Logger::info("Speed mode enabled: " + std::to_string(static_cast<int>(mode)) +
             " with target speed: " + std::to_string(target_speed));
    
    return StatusCode::OK;
}

StatusCode SpeedInterventionAutopilotIntegration::disableSpeedMode() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!speed_system_) {
        return StatusCode::ERROR_GENERAL;
    }
    
    // Disable speed system
    speed_system_->setEnabled(false);
    speed_system_->setMode(SpeedInterventionMode::INACTIVE);
    
    active_ = false;
    current_blend_factor_ = 0.0;
    blended_commands_ = ControlCommands{};
    
    Logger::info("Speed mode disabled");
    
    return StatusCode::OK;
}

bool SpeedInterventionAutopilotIntegration::isSpeedModeActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_;
}

SpeedAutopilotMode SpeedInterventionAutopilotIntegration::getCurrentSpeedMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_speed_mode_;
}

StatusCode SpeedInterventionAutopilotIntegration::handleAutopilotModeChange(AutopilotMode new_mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!active_) {
        return StatusCode::OK;
    }
    
    // Check if new mode is compatible with current speed mode
    if (!validateModeCompatibility(current_speed_mode_, new_mode)) {
        // Disable speed mode if incompatible
        Logger::warning("Disabling speed mode due to incompatible autopilot mode change");
        return disableSpeedMode();
    }
    
    base_autopilot_mode_ = new_mode;
    
    return StatusCode::OK;
}

ControlCommands SpeedInterventionAutopilotIntegration::getBlendedCommands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return blended_commands_;
}

StatusCode SpeedInterventionAutopilotIntegration::setFMSSpeed(Knots speed) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!speed_system_) {
        return StatusCode::ERROR_GENERAL;
    }
    
    return speed_system_->setFMSSpeed(speed);
}

SpeedInterventionAutopilotIntegration::IntegrationStatusData 
SpeedInterventionAutopilotIntegration::getStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    IntegrationStatusData status;
    status.active = active_;
    status.speed_mode = current_speed_mode_;
    status.base_mode = base_autopilot_mode_;
    status.blend_factor = current_blend_factor_;
    status.protection_override = false;
    status.last_update = last_update_time_;
    
    if (speed_system_) {
        auto si_status = speed_system_->getStatus();
        status.target_speed = si_status.target_speed;
        status.current_speed = si_status.current_speed;
        status.protection_override = si_status.protection_active;
    } else {
        status.target_speed = 0.0;
        status.current_speed = 0.0;
    }
    
    return status;
}

bool SpeedInterventionAutopilotIntegration::validateModeCompatibility(
    SpeedAutopilotMode speed_mode, AutopilotMode ap_mode) const {
    
    // Speed protection is always compatible
    if (speed_mode == SpeedAutopilotMode::SPEED_PROTECTION) {
        return true;
    }
    
    // Check specific compatibility rules
    switch (ap_mode) {
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::HEADING_HOLD:
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
        case AutopilotMode::LNAV:
        case AutopilotMode::VNAV:
        case AutopilotMode::LNAV_VNAV:
            // Compatible with all speed modes
            return true;
            
        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
        case AutopilotMode::AUTOLAND:
        case AutopilotMode::LANDING:
        case AutopilotMode::ROLLOUT:
            // Only managed speed allowed during approach/landing
            return (speed_mode == SpeedAutopilotMode::MANAGED_SPEED);
            
        case AutopilotMode::GO_AROUND:
        case AutopilotMode::EMERGENCY_DESCENT:
        case AutopilotMode::WINDSHEAR_ESCAPE:
            // No speed intervention during emergency modes
            return false;
            
        case AutopilotMode::NONE:
        default:
            // Speed modes allowed when autopilot is off
            return true;
    }
}

ControlCommands SpeedInterventionAutopilotIntegration::blendCommands(
    const ControlCommands& speed_cmds,
    const ControlCommands& ap_cmds,
    double blend_factor) const {
    
    ControlCommands blended;
    
    // Blend throttle commands
    blended.throttle = (1.0 - blend_factor) * ap_cmds.throttle + 
                       blend_factor * speed_cmds.throttle;
    
    // Blend pitch commands
    blended.pitch = (1.0 - blend_factor) * ap_cmds.pitch + 
                    blend_factor * speed_cmds.pitch;
    blended.elevator = (1.0 - blend_factor) * ap_cmds.elevator + 
                       blend_factor * speed_cmds.elevator;
    
    // Lateral commands come from autopilot only
    blended.roll = ap_cmds.roll;
    blended.aileron = ap_cmds.aileron;
    blended.rudder = ap_cmds.rudder;
    blended.yaw = ap_cmds.yaw;
    
    // Rate commands
    blended.pitch_rate_command = (1.0 - blend_factor) * ap_cmds.pitch_rate_command + 
                                 blend_factor * speed_cmds.pitch_rate_command;
    blended.roll_rate_command = ap_cmds.roll_rate_command;
    blended.yaw_rate_command = ap_cmds.yaw_rate_command;
    blended.speed_change_command = speed_cmds.speed_change_command;
    
    return blended;
}

double SpeedInterventionAutopilotIntegration::calculateBlendFactor(const AircraftState& state) const {
    if (!active_ || !speed_system_) {
        return 0.0;
    }
    
    auto si_status = speed_system_->getStatus();
    
    // Full authority for protection mode
    if (si_status.protection_active) {
        return 1.0;
    }
    
    // Variable blend based on mode and conditions
    switch (current_speed_mode_) {
        case SpeedAutopilotMode::SPEED_SELECT:
        case SpeedAutopilotMode::SPEED_HOLD:
            // Higher blend factor when speed error is large
            if (std::abs(si_status.speed_error) > 10.0) {
                return 0.8;
            } else if (std::abs(si_status.speed_error) > 5.0) {
                return 0.6;
            } else {
                return 0.4;
            }
            
        case SpeedAutopilotMode::MANAGED_SPEED:
            // Managed mode has higher authority
            return 0.7;
            
        case SpeedAutopilotMode::SPEED_PROTECTION:
            return 1.0;
            
        default:
            return 0.0;
    }
}

StatusCode SpeedInterventionAutopilotIntegration::handleProtectionOverride(const AircraftState& state) {
    if (!speed_system_) {
        return StatusCode::OK;
    }
    
    auto si_status = speed_system_->getStatus();
    
    // Check if protection has activated
    if (si_status.protection_active && 
        current_speed_mode_ != SpeedAutopilotMode::SPEED_PROTECTION) {
        
        // Override to protection mode
        current_speed_mode_ = SpeedAutopilotMode::SPEED_PROTECTION;
        protection_overrides_++;
        
        Logger::warning("Speed protection override activated");
    }
    
    return StatusCode::OK;
}

void SpeedInterventionAutopilotIntegration::updateMetrics() {
    static size_t update_count = 0;
    update_count++;
    
    if (update_count % 100 == 0) {
        Logger::debug("Speed Integration Metrics: Mode changes=" +
                 std::to_string(mode_changes_.load()) +
                 ", Protection overrides=" + std::to_string(protection_overrides_.load()));
    }
}

} // namespace ap
