#include "coupled_go_around_autopilot_integration.h"
#include "afdm_fcc_command_interface.h"
#include "logger.h"
#include <algorithm>
#include <cmath>

namespace ap {

CoupledGoAroundAutopilotIntegration::CoupledGoAroundAutopilotIntegration()
    : state_(GoAroundIntegrationState::STANDBY)
    , previous_state_(GoAroundIntegrationState::STANDBY)
    , target_post_go_around_mode_(AutopilotMode::ALTITUDE_HOLD) {
    
    current_blended_commands_ = {};
    last_go_around_commands_ = {};
    last_autopilot_commands_ = {};
}

StatusCode CoupledGoAroundAutopilotIntegration::initialize(
    std::shared_ptr<CoupledGoAroundSystem> go_around_system,
    std::shared_ptr<AutopilotFlightDirector> autopilot,
    std::shared_ptr<FlightControlComputer> fcc,
    std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager) {
    
    if (!go_around_system || !autopilot || !fcc || !fadec_manager) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    go_around_system_ = go_around_system;
    autopilot_ = autopilot;
    fcc_ = fcc;
    fadec_manager_ = fadec_manager;
    
    // Link systems
    go_around_system_->setAutopilotInterface(autopilot_);
    go_around_system_->setFADECInterface(fadec_manager_);
    
    initialized_ = true;
    transitionState(GoAroundIntegrationState::STANDBY);
    
    return StatusCode::SUCCESS;
}

StatusCode CoupledGoAroundAutopilotIntegration::update(
    const AircraftState& state, 
    const SensorData& sensor_data) {
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    time_in_state_ = std::chrono::steady_clock::now() - state_start_time_;
    
    if (go_around_system_->isActive() || state_ == GoAroundIntegrationState::STANDBY) {
        // Integrated operation publishes once after validation and blending.
        const bool direct = state_ == GoAroundIntegrationState::STANDBY ||
                            state_ == GoAroundIntegrationState::DISENGAGED;
        const auto status = go_around_system_->updateGuidance(state, sensor_data, direct);
        if (status != StatusCode::SUCCESS) {
            if (status != StatusCode::ERROR_TOO_FREQUENT) {
                current_blended_commands_ = {};
                if (!go_around_system_->isActive()) {
                    transitionState(GoAroundIntegrationState::DISENGAGED);
                }
            }
            return status;
        }
    }
    if (state_ != GoAroundIntegrationState::STANDBY && state_ != GoAroundIntegrationState::DISENGAGED &&
        !go_around_system_->isActive()) {
        transitionState(autopilot_->getCurrentMode() == target_post_go_around_mode_
            ? GoAroundIntegrationState::STANDBY : GoAroundIntegrationState::DISENGAGED);
        return StatusCode::OK;
    }
    
    // State-specific updates
    switch (state_) {
        case GoAroundIntegrationState::ARMING:
            updateArmingState();
            break;
        case GoAroundIntegrationState::ACTIVE:
            updateActiveState();
            break;
        case GoAroundIntegrationState::MONITORING:
            updateMonitoringState();
            break;
        case GoAroundIntegrationState::TRANSITIONING: {
            const auto result = updateTransitioningState();
            if (result != StatusCode::OK) {
                return result;
            }
            break;
        }
        default:
            break;
    }
    
    if (state_ != GoAroundIntegrationState::STANDBY &&
        state_ != GoAroundIntegrationState::DISENGAGED) {
        last_go_around_commands_ = go_around_system_->getControlCommands();
        last_autopilot_commands_ = autopilot_->generateControlCommands(state, {});
        if (!last_go_around_commands_.valid || !last_autopilot_commands_.valid ||
            autopilot_->getCurrentMode() != AutopilotMode::GO_AROUND || detectConflictingCommands()) {
            current_blended_commands_ = {};
            return StatusCode::ERROR_INVALID_STATE;
        }
        current_blended_commands_ = blendCommands(
            last_go_around_commands_,
            last_autopilot_commands_,
            current_blend_factor_
        );
        
        if (state_ == GoAroundIntegrationState::ACTIVE &&
            !fadec_manager_->enableThrustAsymmetryProtection(true)) {
            handleSystemFailure();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }
    
    // Monitor system health
    if (!monitorSystemHealth()) {
        handleSystemFailure();
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    
    return current_blended_commands_.valid ? publishGuidance() : StatusCode::SUCCESS;
}

StatusCode CoupledGoAroundAutopilotIntegration::activateCoupledGoAround(bool pilot_commanded) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    // Check if ready
    if (!readyForGoAroundUnlocked()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Transition to arming
    transitionState(GoAroundIntegrationState::ARMING);
    activation_time_ = std::chrono::steady_clock::now();
    
    // Activate go-around system
    auto status = go_around_system_->activateGoAround(pilot_commanded);
    if (status != StatusCode::SUCCESS) {
        transitionState(GoAroundIntegrationState::STANDBY);
        return status;
    }
    
    if (autopilot_->getCurrentMode() != AutopilotMode::GO_AROUND) {
        go_around_system_->deactivateGoAround();
        transitionState(GoAroundIntegrationState::STANDBY);
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    current_blended_commands_ = go_around_system_->getControlCommands();
    return StatusCode::OK;
}

StatusCode CoupledGoAroundAutopilotIntegration::publishGuidance() const {
    const auto link = autopilot_->getFCCCommandInterface();
    if (!AFDMFCCCommandInterface::endpointsMatch(link, fcc_->getAFDMCommandInterface())) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (!link) {
        return StatusCode::SUCCESS;
    }
    const auto state = autopilot_->getCurrentState();
    if (!state.engaged || state.current_mode != AutopilotMode::GO_AROUND) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    return autopilot_->publishCommandToFCC(current_blended_commands_, state.current_mode, state);
}

ControlCommands CoupledGoAroundAutopilotIntegration::getBlendedControlCommands() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_blended_commands_;
}

GoAroundIntegrationState CoupledGoAroundAutopilotIntegration::getState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
}

bool CoupledGoAroundAutopilotIntegration::isReadyForGoAround() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return readyForGoAroundUnlocked();
}

bool CoupledGoAroundAutopilotIntegration::readyForGoAroundUnlocked() const {
    if (!initialized_ || !monitorSystemHealth()) {
        return false;
    }
    const auto link = autopilot_->getFCCCommandInterface();
    if (!AFDMFCCCommandInterface::endpointsMatch(link, fcc_->getAFDMCommandInterface()) || (link && !link->isActive())) {
        return false;
    }
    
    // Check autopilot is in valid mode
    if (!isCoupledApproachMode(autopilot_->getCurrentMode())) {
        return false;
    }
    
    // Check go-around system is ready
    if (go_around_system_->isActive()) {
        return false;
    }
    
    return true;
}

AutopilotMode CoupledGoAroundAutopilotIntegration::getPostGoAroundMode() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return target_post_go_around_mode_;
}

StatusCode CoupledGoAroundAutopilotIntegration::handlePilotOverride() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    pilot_override_active_ = true;
    
    // Deactivate go-around
    go_around_system_->deactivateGoAround();
    
    // Transition to disengaged
    transitionState(GoAroundIntegrationState::DISENGAGED);
    
    // Reset blend factor
    current_blend_factor_ = 0.0;
    
    return StatusCode::SUCCESS;
}

bool CoupledGoAroundAutopilotIntegration::validateIntegration() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!initialized_) {
        return false;
    }
    
    // Validate timing requirements
    if (!validateModeTransitionTiming()) {
        return false;
    }
    
    // Check for conflicting commands
    if (detectConflictingCommands()) {
        return false;
    }
    
    // Verify thrust response
    if (state_ == GoAroundIntegrationState::ACTIVE && !verifyThrustResponse()) {
        return false;
    }
    
    return true;
}

// Private member functions

void CoupledGoAroundAutopilotIntegration::transitionState(GoAroundIntegrationState new_state) {
    if (state_ == new_state) {
        return;
    }
    
    previous_state_ = state_;
    state_ = new_state;
    state_start_time_ = std::chrono::steady_clock::now();
    if (state_ == GoAroundIntegrationState::STANDBY || state_ == GoAroundIntegrationState::DISENGAGED) {
        current_blended_commands_ = {};
        last_go_around_commands_ = {};
        last_autopilot_commands_ = {};
    }
    
    // State entry actions
    switch (new_state) {
        case GoAroundIntegrationState::ARMING:
            current_blend_factor_ = 0.0;
            break;
            
        case GoAroundIntegrationState::ACTIVE:
            // Start blending toward go-around commands
            break;
            
        case GoAroundIntegrationState::MONITORING:
            // Full go-around control
            current_blend_factor_ = 1.0;
            break;
            
        case GoAroundIntegrationState::DISENGAGED:
            // Reset to autopilot control
            current_blend_factor_ = 0.0;
            pilot_override_active_ = false;
            break;
            
        default:
            break;
    }
}

void CoupledGoAroundAutopilotIntegration::updateArmingState() {
    // Quick transition to active
    if (getStateElapsedTime() > 100) { // 100ms arming time
        transitionState(GoAroundIntegrationState::ACTIVE);
    }
}

void CoupledGoAroundAutopilotIntegration::updateActiveState() {
    // Gradually increase blend factor
    double blend_rate = command_blend_rate_ * (time_in_state_.count());
    current_blend_factor_ = std::min(1.0, blend_rate);
    
    // Check if go-around is established
    auto go_around_status = go_around_system_->getStatus();
    if (go_around_status.current_phase >= CoupledGoAroundPhase::CLIMB_ESTABLISHED &&
        current_blend_factor_ >= 0.95) {
        transitionState(GoAroundIntegrationState::MONITORING);
    }
    
}

void CoupledGoAroundAutopilotIntegration::updateMonitoringState() {
    const auto captured = go_around_system_->capturedMode();
    if (captured != AutopilotMode::NONE) {
        target_post_go_around_mode_ = captured;
        transitionState(GoAroundIntegrationState::TRANSITIONING);
    }
    
    // Continue monitoring system health
    health_check_counter_++;
}

StatusCode CoupledGoAroundAutopilotIntegration::updateTransitioningState() {
    // Gradually decrease blend factor
    double blend_rate = command_blend_rate_ * (time_in_state_.count());
    current_blend_factor_ = std::max(0.0, 1.0 - blend_rate);
    
    // Complete transition when fully blended back
    if (current_blend_factor_ <= 0.05) {
        const auto result = go_around_system_->completeGoAround();
        if (result != StatusCode::OK) {
            transitionState(go_around_system_->isActive()
                ? GoAroundIntegrationState::MONITORING : GoAroundIntegrationState::DISENGAGED);
            return result;
        }
        transitionState(GoAroundIntegrationState::STANDBY);
    }
    return StatusCode::OK;
}

ControlCommands CoupledGoAroundAutopilotIntegration::blendCommands(
    const ControlCommands& go_around_commands,
    const ControlCommands& autopilot_commands,
    double blend_factor) {
    
    ControlCommands blended = {};
    blended.valid = true;
    
    // Both sources use the director attitude. The FCC limits the surface slew.
    blended.pitch = autopilot_commands.pitch;
    blended.pitch_angle_command = autopilot_commands.pitch_angle_command;
    blended.pitch_rate_command = autopilot_commands.pitch_rate_command;
    
    // Blend roll commands
    blended.roll = autopilot_commands.roll * (1.0 - blend_factor) + 
                  go_around_commands.roll * blend_factor;
    blended.bank_angle_command = autopilot_commands.bank_angle_command * (1.0 - blend_factor) + 
                                go_around_commands.bank_angle_command * blend_factor;
    blended.roll_rate_command = autopilot_commands.roll_rate_command * (1.0 - blend_factor) + 
                               go_around_commands.roll_rate_command * blend_factor;
    
    // Blend other commands
    blended.yaw = autopilot_commands.yaw * (1.0 - blend_factor) + 
                 go_around_commands.yaw * blend_factor;
    
    // Throttle is fully controlled by go-around during active phase
    if (blend_factor > 0.5) {
        blended.throttle = go_around_commands.throttle;
    } else {
        blended.throttle = autopilot_commands.throttle;
    }
    
    return blended;
}

bool CoupledGoAroundAutopilotIntegration::verifyThrustResponse() const {
    if (!fadec_manager_) {
        return false;
    }
    
    auto go_around_status = go_around_system_->getStatus();
    auto engine_params = fadec_manager_->getAllEngineParameters();
    
    // Calculate average thrust
    double avg_thrust_pct = 0.0;
    int engine_count = 0;
    
    for (const auto& [pos, params] : engine_params) {
        if (params.engine_running) {
            avg_thrust_pct += params.n1_percent;
            engine_count++;
        }
    }
    
    if (engine_count == 0) {
        return false;
    }
    
    avg_thrust_pct /= engine_count;
    
    // Verify thrust is approaching target
    double thrust_error = std::abs(avg_thrust_pct - go_around_status.target_thrust_pct);
    return thrust_error < 10.0; // Within 10% of target
}

bool CoupledGoAroundAutopilotIntegration::monitorSystemHealth() const {
    // Check go-around system
    if (go_around_system_ && go_around_system_->runBuiltInTest() != BITResult::PASS) {
        return false;
    }
    
    // Check autopilot
    if (autopilot_ && !autopilot_->isSystemHealthy()) {
        return false;
    }
    
    // Check FCC
    if (fcc_ && !fcc_->isHealthy()) {
        return false;
    }
    
    // Check FADEC
    if (fadec_manager_ && !fadec_manager_->isSystemHealthy()) {
        return false;
    }
    
    return true;
}

bool CoupledGoAroundAutopilotIntegration::detectConflictingCommands() const {
    if (state_ != GoAroundIntegrationState::ACTIVE) {
        return false;
    }
    
    // Check for large discrepancies between go-around and autopilot commands
    double pitch_diff = std::abs(last_go_around_commands_.pitch - last_autopilot_commands_.pitch);
    double roll_diff = std::abs(last_go_around_commands_.roll - last_autopilot_commands_.roll);
    
    // During initial blend, some difference is expected
    if (current_blend_factor_ < 0.5) {
        return pitch_diff > 0.5 || roll_diff > 0.5; // Large discrepancy
    } else {
        return pitch_diff > 0.2 || roll_diff > 0.2; // Tighter tolerance when mostly go-around
    }
}

void CoupledGoAroundAutopilotIntegration::handleSystemFailure() {
    system_failure_detected_ = true;
    
    // Attempt graceful degradation
    if (go_around_system_->isActive()) {
        go_around_system_->deactivateGoAround();
    }
    
    // Return control to autopilot
    current_blend_factor_ = 0.0;
    transitionState(GoAroundIntegrationState::DISENGAGED);
    
    Logger::warning("System health check failed");
}

bool CoupledGoAroundAutopilotIntegration::validateModeTransitionTiming() const {
    if (state_ == GoAroundIntegrationState::ARMING ||
        state_ == GoAroundIntegrationState::TRANSITIONING) {
        return getStateElapsedTime() <= max_transition_time_;
    }
    return true;
}

Milliseconds CoupledGoAroundAutopilotIntegration::getStateElapsedTime() const {
    auto now = std::chrono::steady_clock::now();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        now - state_start_time_).count();
}

} // namespace ap
