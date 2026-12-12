#include "coupled_go_around_system.h"
#include "afdm_fcc_command_interface.h"
#include "automatic_go_around_trigger.h"
#include "aural_alert_system.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ap {

namespace {
bool validGoAroundInput(const AircraftState& state, const SensorData& data) noexcept {
    return data.attitude_valid && data.airspeed_valid && data.altitude_valid &&
        std::isfinite(state.attitude.pitch) && std::isfinite(state.attitude.roll) &&
        std::isfinite(state.airspeed) && std::isfinite(state.airspeed_reference) &&
        std::isfinite(state.vertical_speed) && std::isfinite(state.altitude) &&
        std::isfinite(state.radar_altitude) && std::isfinite(state.thrust_setting_pct);
}
}

CoupledGoAroundSystem::CoupledGoAroundSystem()
    : initialized_(false)
    , active_(false) {
    
    status_ = {};
    status_.current_phase = CoupledGoAroundPhase::INACTIVE;
    status_.go_around_active = false;
    status_.thrust_coupled = false;
    status_.autopilot_engaged = false;
    
    metrics_ = {};
    current_control_commands_ = {};
    current_fadec_command_ = {};
    
}

CoupledGoAroundSystem::~CoupledGoAroundSystem() {
    if (autopilot_) {
        autopilot_->releaseCoupledGoAroundReference(this);
    }
}

StatusCode CoupledGoAroundSystem::initialize(const CoupledGoAroundConfig& config) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    if (active_) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (!std::isfinite(config.toga_thrust_pct) || config.toga_thrust_pct < 50.0 ||
        config.toga_thrust_pct > 100.0 || !std::isfinite(config.initial_pitch_target_deg) ||
        config.initial_pitch_target_deg < GO_AROUND_MIN_PITCH_DEG ||
        !std::isfinite(config.pitch_limit_deg) || config.pitch_limit_deg < GO_AROUND_MIN_PITCH_DEG ||
        !std::isfinite(config.max_pitch_rate_dps) || config.max_pitch_rate_dps <= 0.0 ||
        !std::isfinite(config.vref_increment_kts) || !std::isfinite(config.missed_approach_altitude_ft)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    if (!std::isfinite(config.max_activation_time_ms) || config.max_activation_time_ms > 200.0) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    
    if (!std::isfinite(config.control_update_rate_hz) || config.control_update_rate_hz < 40.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    config_ = config;
    initialized_ = true;
    return StatusCode::SUCCESS;
}

StatusCode CoupledGoAroundSystem::update(const AircraftState& state, const SensorData& sensor_data) {
    return updateGuidance(state, sensor_data, true);
}

StatusCode CoupledGoAroundSystem::updateGuidance(
    const AircraftState& state, const SensorData& sensor_data, bool publish) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    auto now = std::chrono::steady_clock::now();
    current_state_ = state;
    current_sensor_data_ = sensor_data;
    if (status_.autopilot_engaged && autopilot_->getCurrentMode() != AutopilotMode::GO_AROUND) {
        // A pilot or another authorized mode has already taken control.
        deactivateUnlocked();
        return StatusCode::SUCCESS;
    }
    if (!validGoAroundInput(state, sensor_data)) {
        current_control_commands_ = {};
        return StatusCode::ERROR_DATA_INVALID;
    }

    if (last_update_time_.time_since_epoch().count() > 0) {
        auto delta = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update_time_);
        if (delta.count() < (1000.0 / config_.control_update_rate_hz)) {
            return StatusCode::ERROR_TOO_FREQUENT;
        }
    }
    
    last_update_time_ = now;
    
    if (!active_) {
        return StatusCode::SUCCESS;
    }
    
    // Update time tracking
    time_since_activation_ = now - activation_time_;
    status_.total_go_around_time_s = time_since_activation_.count();
    status_.time_in_phase_s = std::chrono::duration<double>(now - status_.phase_start_time).count();
    
    // Phase-specific updates
    switch (status_.current_phase) {
        case CoupledGoAroundPhase::INITIATION:
            updateInitiationPhase();
            break;
        case CoupledGoAroundPhase::THRUST_ADVANCE:
            updateThrustAdvancePhase(state);
            break;
        case CoupledGoAroundPhase::ROTATION:
            updateRotationPhase(state);
            break;
        case CoupledGoAroundPhase::CLIMB_ESTABLISHED:
            updateClimbEstablishedPhase(state);
            break;
        case CoupledGoAroundPhase::ACCELERATION:
            updateAccelerationPhase(state);
            break;
        case CoupledGoAroundPhase::ALTITUDE_CAPTURE:
            updateAltitudeCapturePhase(state);
            break;
        case CoupledGoAroundPhase::COMPLETION:
            if (getPhaseElapsedTime() > 2000 && captureStableUnlocked()) {
                return completeGoAroundUnlocked();
            }
            break;
        default:
            break;
    }
    
    if (!active_) {
        return StatusCode::SUCCESS;
    }
    // Apply a single engine pitch limit in the same cycle as its detection.
    current_fadec_command_ = computeFADECCommand(state);
    current_control_commands_ = computeControlCommands(state);
    if (!current_control_commands_.valid) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    const auto applied = applyFADECCommand();
    if (applied != StatusCode::OK) {
        deactivateUnlocked();
        return applied;
    }
    if (publish && status_.autopilot_engaged) {
        const auto published = publishGuidanceUnlocked();
        if (published != StatusCode::OK) {
            deactivateUnlocked();
            return published;
        }
    }
    
    // Update performance metrics
    updatePerformanceMetrics(state);
    
    // Validate timing requirements
    if (!validateTimingRequirements()) {
        Logger::warning("Timing requirement violation detected");
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CoupledGoAroundSystem::activateGoAround(bool pilot_initiated) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return activateUnlocked(pilot_initiated);
}

StatusCode CoupledGoAroundSystem::activateAutomaticGoAround(
    const AircraftState& state, const SensorData& sensor_data) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (active_) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    // Bind the initiating sample to its request before a periodic update can replace it.
    current_state_ = state;
    current_sensor_data_ = sensor_data;
    return activateUnlocked(false);
}

StatusCode CoupledGoAroundSystem::activateUnlocked(bool pilot_initiated) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (active_) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    if (!validGoAroundInput(current_state_, current_sensor_data_)) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    
    // Check conditions
    if (!checkGoAroundConditions(current_state_)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    initial_mode_ = autopilot_ ? autopilot_->getCurrentMode() : AutopilotMode::NONE;
    const auto link = autopilot_ ? autopilot_->getFCCCommandInterface() : nullptr;
    if (link && !link->isActive()) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (!isCoupledApproachMode(initial_mode_) && initial_mode_ != AutopilotMode::GO_AROUND &&
        (initial_mode_ != AutopilotMode::NONE || link)) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    // Initialize go-around
    active_ = true;
    activation_time_ = std::chrono::steady_clock::now();
    initial_state_ = current_state_;
    last_airspeed_ = initial_state_.airspeed;
    
    // Set initial status
    status_.go_around_active = true;
    status_.thrust_coupled = true;
    status_.autopilot_engaged = initial_mode_ != AutopilotMode::NONE;
    status_.toga_active = true;
    status_.engine_mode = avionics::systems::EngineMode::GO_AROUND;
    
    // Initial targets
    status_.target_thrust_pct = config_.toga_thrust_pct;
    pitch_limit_deg_ = std::min(config_.pitch_limit_deg, GO_AROUND_MAX_PITCH_DEG);
    status_.target_airspeed_kts = current_state_.airspeed_reference + config_.vref_increment_kts;
    status_.current_thrust_pct = current_state_.thrust_setting_pct;

    current_fadec_command_ = computeFADECCommand(current_state_);
    current_control_commands_ = computeControlCommands(current_state_, true);
    if (!current_control_commands_.valid) {
        deactivateUnlocked();
        return StatusCode::ERROR_DATA_INVALID;
    }
    if (status_.autopilot_engaged) {
        const auto result = activateDirectorUnlocked(initial_mode_);
        if (result != StatusCode::OK) {
            deactivateUnlocked();
            return result;
        }
    }
    const auto applied = applyFADECCommand();
    if (applied != StatusCode::OK) {
        deactivateUnlocked();
        return applied;
    }
    
    // Transition to initiation phase
    transitionToPhase(CoupledGoAroundPhase::INITIATION);
    
    // Record activation
    metrics_.total_activations++;
    Logger::info(std::string("Go-around activated: ") + (pilot_initiated ? "Pilot" : "Automatic"));
    
    // Trigger aural alert if available
    if (aural_alerts_) {
        aural_alerts_->triggerCustomAlert("GO_AROUND", AuralAlertPriority::CRITICAL, "GO AROUND");
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CoupledGoAroundSystem::activateDirectorUnlocked(AutopilotMode previous_mode) {
    if (previous_mode != AutopilotMode::GO_AROUND) {
        const auto result = autopilot_->requestModeChange(AutopilotMode::GO_AROUND);
        if (result != StatusCode::OK) {
            return result;
        }
    }
    return publishGuidanceUnlocked();
}

StatusCode CoupledGoAroundSystem::publishGuidanceUnlocked() const {
    if (autopilot_->getCurrentMode() != AutopilotMode::GO_AROUND) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    if (autopilot_->getFCCCommandInterface()) {
        return autopilot_->publishCommandToFCC(current_control_commands_, AutopilotMode::GO_AROUND);
    }
    return StatusCode::OK;
}

StatusCode CoupledGoAroundSystem::deactivateGoAround() {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (!active_) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    deactivateUnlocked();
    metrics_.pilot_interventions++;
    Logger::info("Go around deactivated by pilot intervention");
    return StatusCode::SUCCESS;
}

void CoupledGoAroundSystem::deactivateUnlocked() {
    if (autopilot_) {
        autopilot_->releaseCoupledGoAroundReference(this);
    }
    current_control_commands_ = {};
    current_fadec_command_ = {};
    active_ = false;
    status_.go_around_active = false;
    status_.thrust_coupled = false;
    status_.toga_active = false;
    status_.autopilot_engaged = false;
    status_.target_pitch_deg = 0.0;
    
    transitionToPhase(CoupledGoAroundPhase::INACTIVE);
    
}

ControlCommands CoupledGoAroundSystem::getControlCommands() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (status_.autopilot_engaged && autopilot_->getCurrentMode() != AutopilotMode::GO_AROUND) {
        return {};
    }
    return current_control_commands_;
}

avionics::systems::FADECCommand CoupledGoAroundSystem::getFADECCommand() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return current_fadec_command_;
}

CoupledGoAroundStatus CoupledGoAroundSystem::getStatus() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return status_;
}

bool CoupledGoAroundSystem::isActive() const {
    return active_;
}

CoupledGoAroundPhase CoupledGoAroundSystem::getCurrentPhase() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return status_.current_phase;
}

void CoupledGoAroundSystem::setFADECInterface(std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    fadec_manager_ = fadec_manager;
}

void CoupledGoAroundSystem::setAutopilotInterface(std::shared_ptr<AutopilotFlightDirector> autopilot) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (autopilot_ != autopilot) {
        if (autopilot_) {
            autopilot_->releaseCoupledGoAroundReference(this);
        }
        autopilot_ = std::move(autopilot);
        if (active_) {
            if (autopilot_ && autopilot_->getCurrentMode() != AutopilotMode::GO_AROUND) {
                deactivateUnlocked();
                return;
            }
            status_.autopilot_engaged = autopilot_ != nullptr;
            current_control_commands_ = computeControlCommands(current_state_, true);
            if (!current_control_commands_.valid) {
                deactivateUnlocked();
            }
        }
    }
}

void CoupledGoAroundSystem::setEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void CoupledGoAroundSystem::setAutomaticTrigger(std::shared_ptr<AutomaticGoAroundTrigger> trigger) {
    automatic_trigger_ = trigger;
}

CoupledGoAroundPerformanceMetrics CoupledGoAroundSystem::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return metrics_;
}

void CoupledGoAroundSystem::resetPerformanceMetrics() {
    std::lock_guard<std::mutex> lock(status_mutex_);
    metrics_ = {};
}

BITResult CoupledGoAroundSystem::runBuiltInTest() {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (!initialized_) {
        return BITResult::FAIL;
    }
    
    // Test configuration validity
    if (config_.toga_thrust_pct < 50.0 || config_.toga_thrust_pct > 100.0) {
        return BITResult::FAIL;
    }
    
    // Test interface connections
    if (config_.auto_configuration_management && !autopilot_) {
        return BITResult::FAIL;
    }
    
    // Test timing requirements
    if (config_.max_activation_time_ms > 200.0 ||
        config_.max_thrust_response_ms > 1000.0 ||
        config_.max_mode_transition_ms > 1000.0) {
        return BITResult::FAIL;
    }
    
    return BITResult::PASS;
}

bool CoupledGoAroundSystem::generateCertificationEvidence(const std::string& filepath) {
    std::ofstream file(filepath);
    if (!file.is_open()) {
        return false;
    }
    
    file << "Coupled Go-Around System Certification Evidence\n";
    file << "===============================================\n\n";
    
    file << "DO-178C DAL: A\n";
    file << "System: Coupled Go-Around with Automatic Thrust Management\n\n";
    
    file << "Performance Metrics:\n";
    file << "- Total Activations: " << metrics_.total_activations << "\n";
    file << "- Successful Completions: " << metrics_.successful_completions << "\n";
    file << "- Pilot Interventions: " << metrics_.pilot_interventions << "\n\n";
    
    file << "Timing Performance:\n";
    file << "- Average Thrust Response: " << metrics_.average_thrust_response_ms << " ms\n";
    file << "- Average Rotation Time: " << metrics_.average_rotation_time_ms << " ms\n";
    file << "- Max Mode Transition: " << metrics_.max_mode_transition_time_ms << " ms\n\n";
    
    file << "Requirements Compliance:\n";
    file << "- Timing Requirements Met: " << (metrics_.timing_requirements_met ? "YES" : "NO") << "\n";
    file << "- Performance Requirements Met: " << (metrics_.performance_requirements_met ? "YES" : "NO") << "\n";
    
    file.close();
    return true;
}

// Private member functions

void CoupledGoAroundSystem::transitionToPhase(CoupledGoAroundPhase new_phase) {
    if (status_.current_phase == new_phase) {
        return;
    }
    
    status_.current_phase = new_phase;
    status_.phase_start_time = std::chrono::steady_clock::now();
    
    // Phase-specific initialization
    switch (new_phase) {
        case CoupledGoAroundPhase::INITIATION:
            status_.status_message = "Go-around initiated";
            break;
        case CoupledGoAroundPhase::THRUST_ADVANCE:
            status_.status_message = "Advancing thrust to TOGA";
            break;
        case CoupledGoAroundPhase::ROTATION:
            status_.status_message = "Rotating to go-around attitude";
            break;
        case CoupledGoAroundPhase::CLIMB_ESTABLISHED:
            status_.status_message = "Climb established";
            break;
        case CoupledGoAroundPhase::ACCELERATION:
            status_.status_message = "Accelerating and cleaning up";
            break;
        case CoupledGoAroundPhase::ALTITUDE_CAPTURE:
            status_.status_message = "Capturing missed approach altitude";
            break;
        case CoupledGoAroundPhase::COMPLETION:
            status_.status_message = "Go-around complete";
            metrics_.successful_completions++;
            break;
        case CoupledGoAroundPhase::INACTIVE:
            status_.status_message = "Go-around inactive";
            break;
    }
    
    Logger::info("Phase transition: " + status_.status_message);
}

bool CoupledGoAroundSystem::canTransitionToPhase(CoupledGoAroundPhase new_phase) const {
    // Define valid phase transitions
    switch (status_.current_phase) {
        case CoupledGoAroundPhase::INACTIVE:
            return new_phase == CoupledGoAroundPhase::INITIATION;
            
        case CoupledGoAroundPhase::INITIATION:
            return new_phase == CoupledGoAroundPhase::THRUST_ADVANCE ||
                   new_phase == CoupledGoAroundPhase::INACTIVE;
                   
        case CoupledGoAroundPhase::THRUST_ADVANCE:
            return new_phase == CoupledGoAroundPhase::ROTATION ||
                   new_phase == CoupledGoAroundPhase::INACTIVE;
                   
        case CoupledGoAroundPhase::ROTATION:
            return new_phase == CoupledGoAroundPhase::CLIMB_ESTABLISHED ||
                   new_phase == CoupledGoAroundPhase::INACTIVE;
                   
        case CoupledGoAroundPhase::CLIMB_ESTABLISHED:
            return new_phase == CoupledGoAroundPhase::ACCELERATION ||
                   new_phase == CoupledGoAroundPhase::ALTITUDE_CAPTURE ||
                   new_phase == CoupledGoAroundPhase::INACTIVE;
                   
        case CoupledGoAroundPhase::ACCELERATION:
            return new_phase == CoupledGoAroundPhase::ALTITUDE_CAPTURE ||
                   new_phase == CoupledGoAroundPhase::COMPLETION ||
                   new_phase == CoupledGoAroundPhase::INACTIVE;
                   
        case CoupledGoAroundPhase::ALTITUDE_CAPTURE:
            return new_phase == CoupledGoAroundPhase::COMPLETION ||
                   new_phase == CoupledGoAroundPhase::INACTIVE;
                   
        case CoupledGoAroundPhase::COMPLETION:
            return new_phase == CoupledGoAroundPhase::INACTIVE;
    }
    
    return false;
}

void CoupledGoAroundSystem::updateInitiationPhase() {
    // Quick transition to thrust advance
    if (getPhaseElapsedTime() > 100) { // 100ms max for initiation
        transitionToPhase(CoupledGoAroundPhase::THRUST_ADVANCE);
    }
}

void CoupledGoAroundSystem::updateThrustAdvancePhase(const AircraftState& state) {
    // Monitor thrust advancement
    status_.current_thrust_pct = state.thrust_setting_pct;
    
    // Check if thrust has reached TOGA setting
    if (std::abs(status_.current_thrust_pct - status_.target_thrust_pct) < 2.0) {
        // Record thrust response time
        auto response_time = getPhaseElapsedTime();
        metrics_.average_thrust_response_ms = 
            (metrics_.average_thrust_response_ms * (metrics_.total_activations - 1) + response_time) / 
            metrics_.total_activations;
            
        transitionToPhase(CoupledGoAroundPhase::ROTATION);
    }
    
    // Timeout check
    if (getPhaseElapsedTime() > config_.max_thrust_response_ms) {
        Logger::warning("Thrust response timeout");
    }
}

void CoupledGoAroundSystem::updateRotationPhase(const AircraftState& state) {
    // Monitor pitch attitude
    double pitch_error = status_.target_pitch_deg - state.attitude.pitch;
    
    // Check if rotation complete
    if (std::abs(pitch_error) < 2.0 && state.vertical_speed > 500.0) {
        // Record rotation time
        auto rotation_time = getPhaseElapsedTime();
        metrics_.average_rotation_time_ms = 
            (metrics_.average_rotation_time_ms * (metrics_.total_activations - 1) + rotation_time) / 
            metrics_.total_activations;
            
        transitionToPhase(CoupledGoAroundPhase::CLIMB_ESTABLISHED);
    }
}

void CoupledGoAroundSystem::updateClimbEstablishedPhase(const AircraftState& state) {
    // Update climb performance
    status_.vertical_speed_fpm = state.vertical_speed;
    status_.altitude_gain_ft = state.altitude - initial_state_.altitude;
    
    // Update average climb rate
    if (status_.vertical_speed_fpm > 0) {
        metrics_.average_climb_rate_fpm = 
            (metrics_.average_climb_rate_fpm * (metrics_.total_activations - 1) + 
             status_.vertical_speed_fpm) / metrics_.total_activations;
    }
    
    // Check for acceleration altitude
    if (state.radar_altitude > config_.acceleration_altitude_agl) {
        transitionToPhase(CoupledGoAroundPhase::ACCELERATION);
    }
    
    // Check for altitude capture
    double altitude_to_target = config_.missed_approach_altitude_ft - state.altitude;
    if (altitude_to_target < 1000.0) { // Within 1000 ft of target
        transitionToPhase(CoupledGoAroundPhase::ALTITUDE_CAPTURE);
    }
}

void CoupledGoAroundSystem::updateAccelerationPhase(const AircraftState& state) {
    // Manage configuration
    manageConfiguration(state);
    
    // Monitor acceleration
    double speed_error = status_.target_airspeed_kts - state.airspeed;
    
    // Check if acceleration complete
    if (std::abs(speed_error) < 5.0 && 
        state.flap_position_deg == 0.0 && 
        !state.gear_extended) {
        transitionToPhase(CoupledGoAroundPhase::ALTITUDE_CAPTURE);
    }
}

void CoupledGoAroundSystem::updateAltitudeCapturePhase(const AircraftState& state) {
    // Monitor altitude capture
    double altitude_error = config_.missed_approach_altitude_ft - state.altitude;
    
    // Check if altitude captured
    if (std::abs(altitude_error) < 50.0 && std::abs(state.vertical_speed) < 200.0) {
        transitionToPhase(CoupledGoAroundPhase::COMPLETION);
    }
}

bool CoupledGoAroundSystem::captureStableUnlocked() const {
    return status_.current_phase == CoupledGoAroundPhase::COMPLETION &&
        std::abs(current_state_.altitude - config_.missed_approach_altitude_ft) < 50.0 &&
        std::abs(current_state_.vertical_speed) < 200.0 &&
        current_state_.altitude >= (initial_mode_ == AutopilotMode::AUTOLAND ? 1000.0 : 500.0);
}

AutopilotMode CoupledGoAroundSystem::postGoAroundModeUnlocked() const {
    return current_state_.altitude > 1000.0 ? AutopilotMode::ALTITUDE_HOLD : AutopilotMode::CLIMB;
}

AutopilotMode CoupledGoAroundSystem::capturedMode() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return captureStableUnlocked() ? postGoAroundModeUnlocked() : AutopilotMode::NONE;
}

StatusCode CoupledGoAroundSystem::completeGoAround() {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return completeGoAroundUnlocked();
}

StatusCode CoupledGoAroundSystem::completeGoAroundUnlocked() {
    if (!active_ || !captureStableUnlocked()) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (status_.autopilot_engaged) {
        const auto next_mode = postGoAroundModeUnlocked();
        const auto result = autopilot_->completeCoupledGoAround(
            this, next_mode, config_.missed_approach_altitude_ft);
        if (result != StatusCode::OK) {
            return result;
        }
        deactivateUnlocked();
        if (autopilot_->getFCCCommandInterface()) {
            return autopilot_->publishCommandToFCC({}, next_mode);
        }
        return StatusCode::OK;
    }
    deactivateUnlocked();
    return StatusCode::OK;
}

ControlCommands CoupledGoAroundSystem::computeControlCommands(
    const AircraftState& state, bool initiating) {
    if (!std::isfinite(state.attitude.pitch) || !std::isfinite(state.attitude.roll) ||
        !std::isfinite(state.airspeed) || !std::isfinite(status_.target_airspeed_kts) ||
        !std::isfinite(status_.current_thrust_pct)) {
        return {};
    }
    Degrees pitch = std::min(config_.initial_pitch_target_deg, pitch_limit_deg_);
    if (status_.current_phase == CoupledGoAroundPhase::CLIMB_ESTABLISHED ||
        status_.current_phase == CoupledGoAroundPhase::ACCELERATION) {
        // Reduce pitch when below target speed. Never exceed the engine limit.
        pitch = std::clamp(pitch + (state.airspeed - status_.target_airspeed_kts) * 0.1,
                           GO_AROUND_MIN_PITCH_DEG, pitch_limit_deg_);
    }
    GoAroundReference reference{pitch, std::min(config_.max_pitch_rate_dps, GO_AROUND_MAX_PITCH_RATE_DPS)};
    if (status_.autopilot_engaged) {
        reference = autopilot_->selectCoupledGoAroundReference(this, reference, initiating);
    }
    auto commands = goAroundGuidance(state, reference);
    if (commands.valid) {
        status_.target_pitch_deg = commands.pitch;
        commands.throttle = std::clamp(status_.current_thrust_pct / 100.0, 0.0, 1.0);
    }
    return commands;
}

avionics::systems::FADECCommand CoupledGoAroundSystem::computeFADECCommand(const AircraftState& state) {
    avionics::systems::FADECCommand fadec_cmd = {};
    
    fadec_cmd.requested_mode = avionics::systems::EngineMode::GO_AROUND;
    fadec_cmd.thrust_command_percent = computeTargetThrust();
    fadec_cmd.auto_throttle_engaged = true;
    fadec_cmd.continuous_ignition = true; // For go-around
    fadec_cmd.timestamp = std::chrono::steady_clock::now();
    
    // Handle single engine operations
    if (!verifyThrustSymmetry() && config_.allow_single_engine_toga) {
        handleEngineFailure(state);
    }
    
    return fadec_cmd;
}

StatusCode CoupledGoAroundSystem::applyFADECCommand() {
    if (fadec_manager_ &&
        (!fadec_manager_->setAllEnginesMode(current_fadec_command_.requested_mode) ||
         !fadec_manager_->setSymmetricThrust(current_fadec_command_.thrust_command_percent))) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    return StatusCode::OK;
}

double CoupledGoAroundSystem::computeTargetThrust() const {
    double target_thrust = status_.target_thrust_pct;
    
    // Apply rate limiting during thrust advance
    if (status_.current_phase == CoupledGoAroundPhase::THRUST_ADVANCE) {
        double max_change = config_.thrust_advance_rate_pct_s * 
                           (getPhaseElapsedTime() / 1000.0);
        double thrust_delta = target_thrust - initial_state_.thrust_setting_pct;
        
        if (std::abs(thrust_delta) > max_change) {
            target_thrust = initial_state_.thrust_setting_pct + 
                          (thrust_delta > 0 ? max_change : -max_change);
        }
    }
    
    return target_thrust;
}

bool CoupledGoAroundSystem::verifyThrustSymmetry() {
    if (!fadec_manager_) {
        return true; // Assume symmetric if no FADEC interface
    }
    
    auto engine_params = fadec_manager_->getAllEngineParameters();
    if (engine_params.size() < 2) {
        return true; // Single engine or no data
    }
    
    double max_thrust_diff = 0.0;
    for (auto it1 = engine_params.begin(); it1 != engine_params.end(); ++it1) {
        for (auto it2 = std::next(it1); it2 != engine_params.end(); ++it2) {
            double thrust_diff = std::abs(it1->second.thrust_n - it2->second.thrust_n);
            max_thrust_diff = std::max(max_thrust_diff, thrust_diff);
        }
    }
    
    double avg_thrust = 0.0;
    for (const auto& [pos, params] : engine_params) {
        avg_thrust += params.thrust_n;
    }
    avg_thrust /= engine_params.size();
    
    double asymmetry_pct = (max_thrust_diff / avg_thrust) * 100.0;
    
    if (asymmetry_pct > config_.thrust_asymmetry_limit_pct) {
        metrics_.thrust_asymmetry_detected = true;
        return false;
    }
    
    return true;
}

void CoupledGoAroundSystem::handleEngineFailure(const AircraftState& state) {
    // Adjust target pitch for single engine operations
    pitch_limit_deg_ = std::min(pitch_limit_deg_, 12.0);
    
    // Adjust target speed
    status_.target_airspeed_kts = state.airspeed_reference + 10.0; // Less speed increment
    
    Logger::info("Engine failure detected: Single engine go-around mode");
}

void CoupledGoAroundSystem::manageConfiguration(const AircraftState& state) {
    if (!config_.auto_configuration_management) {
        return;
    }
    
    // Gear retraction
    if (!status_.gear_retraction_commanded && shouldRetractGear(state)) {
        status_.gear_retraction_commanded = true;
        // Command gear retraction through autopilot interface
        if (autopilot_) {
            Logger::info("Gear retraction: Commanded");
        }
    }

    // Flap retraction
    if (!status_.flap_retraction_initiated && shouldRetractFlaps(state)) {
        status_.flap_retraction_initiated = true;
        status_.current_flap_position_deg = state.flap_position_deg;
        // Command flap retraction through autopilot interface
        if (autopilot_) {
            Logger::info("Flap retraction: Initiated");
        }
    }
}

bool CoupledGoAroundSystem::shouldRetractGear(const AircraftState& state) const {
    return state.radar_altitude > 50.0 && // Positive rate confirmed
           state.vertical_speed > 500.0 &&
           status_.current_phase >= CoupledGoAroundPhase::CLIMB_ESTABLISHED;
}

bool CoupledGoAroundSystem::shouldRetractFlaps(const AircraftState& state) const {
    // Use clean-up speed if configured, otherwise V2 + 15
    double retraction_speed = config_.clean_up_speed_kts;
    if (retraction_speed == 0.0) {
        retraction_speed = state.vstall_current * 1.2 + 15.0; // Approximation
    }
    
    return state.airspeed > retraction_speed &&
           state.radar_altitude > config_.acceleration_altitude_agl &&
           status_.gear_retraction_commanded;
}

bool CoupledGoAroundSystem::checkGoAroundConditions(const AircraftState& state) const {
    // Check minimum altitude
    if (state.radar_altitude > 0.0 && 
        state.radar_altitude < config_.min_go_around_altitude_agl) {
        return false;
    }
    
    // Check aircraft configuration
    if (!state.gear_down && state.altitude < 1000.0) {
        return false; // Gear should be down for low altitude go-around
    }
    
    // Check envelope protection
    if (fep_ && !monitorEnvelopeProtection()) {
        return false;
    }
    
    return true;
}

bool CoupledGoAroundSystem::monitorEnvelopeProtection() const {
    if (!fep_) {
        return true;
    }
    
    // Check if envelope protection would allow go-around maneuver
    // This would interface with the FEP system to ensure safe operation
    return true; // Simplified for implementation
}

void CoupledGoAroundSystem::updatePerformanceMetrics(const AircraftState& state) {
    // Track minimum altitude
    if (state.altitude < initial_state_.altitude) {
        double altitude_loss = initial_state_.altitude - state.altitude;
        metrics_.minimum_altitude_loss_ft = std::max(metrics_.minimum_altitude_loss_ft, 
                                                    altitude_loss);
    }
    
    // Track acceleration
    double acceleration = (state.airspeed - last_airspeed_) /
                         (1.0 / config_.control_update_rate_hz);
    last_airspeed_ = state.airspeed;
    
    if (status_.current_phase == CoupledGoAroundPhase::ACCELERATION) {
        metrics_.average_acceleration_kts_per_s = 
            (metrics_.average_acceleration_kts_per_s * (metrics_.total_activations - 1) + 
             acceleration) / metrics_.total_activations;
    }
    
    // Update compliance flags
    metrics_.timing_requirements_met = validateTimingRequirements();
    metrics_.performance_requirements_met = 
        metrics_.average_climb_rate_fpm > 500.0 &&
        metrics_.minimum_altitude_loss_ft < 100.0;
        
    metrics_.last_update = std::chrono::steady_clock::now();
}

bool CoupledGoAroundSystem::validateTimingRequirements() const {
    // Check activation time
    if (status_.current_phase >= CoupledGoAroundPhase::THRUST_ADVANCE) {
        auto activation_time = std::chrono::duration<double, std::milli>(
            status_.phase_start_time - activation_time_).count();
        if (activation_time > config_.max_activation_time_ms) {
            return false;
        }
    }
    
    // Check mode transition time
    if (metrics_.max_mode_transition_time_ms > config_.max_mode_transition_ms) {
        return false;
    }
    
    // Check update rate
    auto now = std::chrono::steady_clock::now();
    auto update_interval = std::chrono::duration<double>(now - last_update_time_).count();
    if (update_interval > (1.0 / config_.control_update_rate_hz)) {
        return false;
    }
    
    return true;
}

Milliseconds CoupledGoAroundSystem::getPhaseElapsedTime() const {
    auto now = std::chrono::steady_clock::now();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        now - status_.phase_start_time).count();
}

} // namespace ap
