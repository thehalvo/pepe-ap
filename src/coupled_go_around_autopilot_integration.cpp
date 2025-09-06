#include "coupled_go_around_autopilot_integration.h"
#include <algorithm>
#include <cmath>

namespace ap {

CoupledGoAroundAutopilotIntegration::CoupledGoAroundAutopilotIntegration()
    : state_(GoAroundIntegrationState::STANDBY)
    , previous_state_(GoAroundIntegrationState::STANDBY)
    , initial_autopilot_mode_(AutopilotMode::NONE)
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
    
    // Create mode transition handler
    transition_handler_ = std::make_shared<ModeTransitionHandler>();
    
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
    
    current_state_ = state;
    time_in_state_ = std::chrono::steady_clock::now() - state_start_time_;
    
    // Update go-around system
    if (go_around_system_->isActive()) {
        auto status = go_around_system_->update(state, sensor_data);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }
    
    // State-specific updates
    switch (state_) {
        case GoAroundIntegrationState::ARMING:
            updateArmingState(state);
            break;
        case GoAroundIntegrationState::ACTIVE:
            updateActiveState(state);
            break;
        case GoAroundIntegrationState::MONITORING:
            updateMonitoringState(state);
            break;
        case GoAroundIntegrationState::TRANSITIONING:
            updateTransitioningState(state);
            break;
        default:
            break;
    }
    
    // Blend control commands if active
    if (state_ == GoAroundIntegrationState::ACTIVE) {
        last_go_around_commands_ = go_around_system_->getControlCommands();
        last_autopilot_commands_ = autopilot_->getControlCommands();
        current_blended_commands_ = blendCommands(
            last_go_around_commands_,
            last_autopilot_commands_,
            current_blend_factor_
        );
        
        // Send blended commands to FCC
        fcc_->setControlCommands(current_blended_commands_);
        
        // Coordinate FADEC commands
        coordinateFADECCommands();
    }
    
    // Monitor system health
    if (!monitorSystemHealth()) {
        handleSystemFailure();
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CoupledGoAroundAutopilotIntegration::activateCoupledGoAround(bool pilot_commanded) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    // Check if ready
    if (!isReadyForGoAround()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Store initial mode
    initial_autopilot_mode_ = autopilot_->getCurrentMode();
    
    // Transition to arming
    transitionState(GoAroundIntegrationState::ARMING);
    activation_time_ = std::chrono::steady_clock::now();
    
    // Activate go-around system
    auto status = go_around_system_->activateGoAround(pilot_commanded);
    if (status != StatusCode::SUCCESS) {
        transitionState(GoAroundIntegrationState::STANDBY);
        return status;
    }
    
    // Coordinate autopilot mode
    status = coordinateAutopilotMode();
    if (status != StatusCode::SUCCESS) {
        go_around_system_->deactivateGoAround();
        transitionState(GoAroundIntegrationState::STANDBY);
        return status;
    }
    
    return StatusCode::SUCCESS;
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
    if (!initialized_ || !monitorSystemHealth()) {
        return false;
    }
    
    // Check autopilot is in valid mode
    auto current_mode = autopilot_->getCurrentMode();
    if (current_mode != AutopilotMode::APPROACH &&
        current_mode != AutopilotMode::APPROACH_LNAV &&
        current_mode != AutopilotMode::APPROACH_VNAV &&
        current_mode != AutopilotMode::AUTOLAND &&
        current_mode != AutopilotMode::LANDING) {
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
            
        case GoAroundIntegrationState::TRANSITIONING:
            // Prepare for mode transition
            preparePostGoAroundTransition();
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

void CoupledGoAroundAutopilotIntegration::updateArmingState(const AircraftState& state) {
    // Quick transition to active
    if (getStateElapsedTime() > 100) { // 100ms arming time
        transitionState(GoAroundIntegrationState::ACTIVE);
    }
}

void CoupledGoAroundAutopilotIntegration::updateActiveState(const AircraftState& state) {
    // Gradually increase blend factor
    double blend_rate = command_blend_rate_ * (time_in_state_.count());
    current_blend_factor_ = std::min(1.0, blend_rate);
    
    // Check if go-around is established
    auto go_around_status = go_around_system_->getStatus();
    if (go_around_status.current_phase >= CoupledGoAroundPhase::CLIMB_ESTABLISHED &&
        current_blend_factor_ >= 0.95) {
        transitionState(GoAroundIntegrationState::MONITORING);
    }
    
    // Monitor for pilot override
    if (pilot_override_active_) {
        handlePilotOverride();
    }
}

void CoupledGoAroundAutopilotIntegration::updateMonitoringState(const AircraftState& state) {
    // Monitor for go-around completion
    if (isGoAroundComplete()) {
        transitionState(GoAroundIntegrationState::TRANSITIONING);
    }
    
    // Continue monitoring system health
    health_check_counter_++;
}

void CoupledGoAroundAutopilotIntegration::updateTransitioningState(const AircraftState& state) {
    // Gradually decrease blend factor
    double blend_rate = command_blend_rate_ * (time_in_state_.count());
    current_blend_factor_ = std::max(0.0, 1.0 - blend_rate);
    
    // Complete transition when fully blended back
    if (current_blend_factor_ <= 0.05) {
        // Deactivate go-around system
        go_around_system_->deactivateGoAround();
        
        // Set target autopilot mode
        autopilot_->setMode(target_post_go_around_mode_);
        
        transitionState(GoAroundIntegrationState::STANDBY);
    }
}

ControlCommands CoupledGoAroundAutopilotIntegration::blendCommands(
    const ControlCommands& go_around_commands,
    const ControlCommands& autopilot_commands,
    double blend_factor) {
    
    ControlCommands blended = {};
    blended.valid = true;
    
    // Blend pitch commands
    blended.pitch = autopilot_commands.pitch * (1.0 - blend_factor) + 
                   go_around_commands.pitch * blend_factor;
    blended.pitch_angle_command = autopilot_commands.pitch_angle_command * (1.0 - blend_factor) + 
                                 go_around_commands.pitch_angle_command * blend_factor;
    blended.pitch_rate_command = autopilot_commands.pitch_rate_command * (1.0 - blend_factor) + 
                                go_around_commands.pitch_rate_command * blend_factor;
    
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
    blended.rudder = autopilot_commands.rudder * (1.0 - blend_factor) + 
                    go_around_commands.rudder * blend_factor;
    
    // Throttle is fully controlled by go-around during active phase
    if (blend_factor > 0.5) {
        blended.throttle = go_around_commands.throttle;
    } else {
        blended.throttle = autopilot_commands.throttle;
    }
    
    return blended;
}

StatusCode CoupledGoAroundAutopilotIntegration::coordinateAutopilotMode() {
    // Request mode change to GO_AROUND
    auto status = autopilot_->requestModeChange(AutopilotMode::GO_AROUND);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Verify mode change occurred
    auto start_time = std::chrono::steady_clock::now();
    while (autopilot_->getCurrentMode() != AutopilotMode::GO_AROUND) {
        auto elapsed = std::chrono::steady_clock::now() - start_time;
        if (std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count() > max_transition_time_) {
            return StatusCode::ERROR_TIMEOUT;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CoupledGoAroundAutopilotIntegration::preparePostGoAroundTransition() {
    // Determine appropriate post go-around mode
    if (current_state_.altitude > 1000.0) {
        target_post_go_around_mode_ = AutopilotMode::ALTITUDE_HOLD;
    } else {
        target_post_go_around_mode_ = AutopilotMode::CLIMB;
    }
    
    // Notify autopilot of pending transition
    if (transition_handler_) {
        transition_handler_->prepareTransition(
            AutopilotMode::GO_AROUND,
            target_post_go_around_mode_,
            current_state_.attitude
        );
    }
    
    return StatusCode::SUCCESS;
}

bool CoupledGoAroundAutopilotIntegration::isGoAroundComplete() const {
    auto go_around_status = go_around_system_->getStatus();
    
    // Check if go-around phase is complete
    if (go_around_status.current_phase != CoupledGoAroundPhase::COMPLETION) {
        return false;
    }
    
    // Check altitude and stability
    if (current_state_.vertical_speed < 200.0 || // Low climb rate
        current_state_.altitude < (initial_autopilot_mode_ == AutopilotMode::AUTOLAND ? 1000.0 : 500.0)) {
        return false;
    }
    
    return true;
}

StatusCode CoupledGoAroundAutopilotIntegration::coordinateFADECCommands() {
    if (!fadec_manager_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Get FADEC command from go-around system
    auto fadec_command = go_around_system_->getFADECCommand();
    
    // Apply to all engines
    fadec_manager_->setAllEnginesMode(fadec_command.requested_mode);
    fadec_manager_->setSymmetricThrust(fadec_command.thrust_command_percent);
    
    // Enable thrust asymmetry protection
    fadec_manager_->enableThrustAsymmetryProtection(true);
    
    return StatusCode::SUCCESS;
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
    if (autopilot_ && !autopilot_->isHealthy()) {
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
    
    // Log failure
    if (auto cert_mgr = go_around_system_->getCertificationManager()) {
        cert_mgr->recordAnomaly("System health check failed", 
                               CertificationManager::AnomalyCategory::SYSTEM);
    }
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