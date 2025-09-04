#include "vnav_autopilot_integration.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>

namespace ap {

// Constants for VNAV integration
constexpr double VNAV_ENGAGE_MIN_ALTITUDE_FT = 500.0;
constexpr double VNAV_MAX_VS_CMD_FPM = 4000.0;
constexpr double VNAV_MIN_VS_CMD_FPM = -6000.0;
constexpr double VNAV_VS_RATE_LIMIT_FPM_PER_SEC = 500.0;
constexpr double VNAV_TRACKING_ERROR_THRESHOLD_FT = 200.0;
constexpr double VNAV_COMMAND_BLEND_RATE = 0.1; // Blend factor change per update
constexpr double TOD_ALERT_DISTANCE_NM = 5.0;
constexpr double TOD_ALERT_TIME_SEC = 60.0;

VNAVAutopilotIntegration::VNAVAutopilotIntegration(
    std::shared_ptr<VNAVPathFollowing> vnav_system,
    std::shared_ptr<FlightControlComputer> fcc)
    : vnav_system_(vnav_system)
    , fcc_(fcc)
    , status_(VNAVIntegrationStatus::DISCONNECTED) {
    
    // Initialize metrics
    metrics_ = {};
    last_update_time_ = std::chrono::steady_clock::now();
}

VNAVAutopilotIntegration::~VNAVAutopilotIntegration() = default;

StatusCode VNAVAutopilotIntegration::initialize() {
    std::lock_guard<std::mutex> lock(integration_mutex_);
    
    // Initialize VNAV system
    auto status = vnav_system_->initialize();
    if (status != StatusCode::OK) {
        logIntegrationEvent("initialization_failed", "VNAV system initialization failed");
        return status;
    }
    
    // Reset state
    status_ = VNAVIntegrationStatus::READY;
    vnav_engaged_ = false;
    pilot_override_active_ = false;
    tod_alert_issued_ = false;
    command_blend_factor_ = 0.0;
    transition_in_progress_ = false;
    
    // Clear metrics
    metrics_ = {};
    vertical_tracking_errors_.clear();
    certification_log_.clear();
    
    logIntegrationEvent("initialized", "VNAV autopilot integration initialized");
    
    return StatusCode::OK;
}

StatusCode VNAVAutopilotIntegration::processIntegration(
    const AircraftState& state,
    AutopilotFlightDirector& autopilot) {
    
    std::lock_guard<std::mutex> lock(integration_mutex_);
    
    // Check system health
    if (!checkSystemHealth()) {
        if (vnav_engaged_) {
            disengageVNAV(autopilot, "System health check failed");
        }
        return StatusCode::ERROR_SYSTEM_FAILURE;
    }
    
    // Update timing
    auto now = std::chrono::steady_clock::now();
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_update_time_).count();
    last_update_time_ = now;
    
    // Check if VNAV mode is active in autopilot
    bool vnav_mode_active = autopilot.isModeActive(AutopilotMode::VNAV) ||
                           autopilot.isModeActive(AutopilotMode::LNAV_VNAV) ||
                           autopilot.isModeActive(AutopilotMode::APPROACH_VNAV);
    
    if (vnav_mode_active && !vnav_engaged_) {
        // VNAV mode selected but not engaged - attempt engagement
        auto engagement_status = engageVNAV(autopilot);
        if (engagement_status != StatusCode::OK) {
            return engagement_status;
        }
    } else if (!vnav_mode_active && vnav_engaged_) {
        // VNAV mode deselected - disengage
        return disengageVNAV(autopilot, "VNAV mode deselected");
    }
    
    if (!vnav_engaged_) {
        return StatusCode::OK;
    }
    
    // Process VNAV guidance
    auto vnav_guidance = vnav_system_->updatePathFollowing(state);
    
    if (!vnav_guidance.guidance_valid) {
        logIntegrationEvent("guidance_invalid", "VNAV guidance invalid");
        return disengageVNAV(autopilot, "Invalid VNAV guidance");
    }
    
    // Validate guidance
    if (!validateVNAVGuidance(vnav_guidance, state)) {
        return disengageVNAV(autopilot, "VNAV guidance validation failed");
    }
    
    // Generate control commands
    auto vnav_commands = generateVNAVCommands(state, vnav_guidance);
    
    // Apply command limits and envelope protection
    vnav_commands = applyCommandLimits(vnav_commands, state);
    
    // Handle smooth transitions
    if (transition_in_progress_) {
        command_blend_factor_ = std::min(1.0, command_blend_factor_ + VNAV_COMMAND_BLEND_RATE);
        if (command_blend_factor_ >= 1.0) {
            transition_in_progress_ = false;
        }
        
        // Blend with previous commands for smooth transition
        vnav_commands = generateTransitionCommands(last_vnav_commands_, vnav_commands, command_blend_factor_);
    }
    
    // Send commands to FCC
    auto fcc_status = fcc_->setControlCommands(vnav_commands);
    if (fcc_status != StatusCode::OK) {
        return disengageVNAV(autopilot, "FCC command rejection");
    }
    
    last_vnav_commands_ = vnav_commands;
    
    // Monitor performance
    auto vnav_performance = vnav_system_->getPerformanceData();
    monitorTrackingPerformance(state, vnav_performance);
    
    // Check for TOD alerts
    checkTODAlerts(state, autopilot);
    
    // Update autopilot targets for display
    if (autopilot.isModeActive(AutopilotMode::VNAV)) {
        autopilot.setModeTarget(AutopilotMode::VNAV, vnav_guidance.target_altitude);
    }
    
    return StatusCode::OK;
}

StatusCode VNAVAutopilotIntegration::engageVNAV(AutopilotFlightDirector& autopilot) {
    // Validate conditions for VNAV engagement
    auto current_state = fcc_->getMode();
    auto aircraft_state = autopilot.getFlightPhaseContext();
    
    // Check minimum altitude
    if (autopilot.getCurrentFlightPhase() == FlightPhase::TAXI ||
        autopilot.getCurrentFlightPhase() == FlightPhase::TAKEOFF_ROLL) {
        logIntegrationEvent("engagement_denied", "VNAV not available during ground operations");
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    // Check if flight plan is loaded
    if (!current_flight_plan_ || !current_flight_plan_->is_valid) {
        logIntegrationEvent("engagement_denied", "No valid flight plan for VNAV");
        return StatusCode::ERROR_PRECONDITION_FAILED;
    }
    
    // Compute initial path
    AircraftState state;
    state.altitude = fcc_->getAltitudeTrackingError(); // Get current altitude
    auto path_status = vnav_system_->computeVerticalPath(*current_flight_plan_, state);
    if (path_status != StatusCode::OK) {
        logIntegrationEvent("engagement_failed", "Failed to compute vertical path");
        return path_status;
    }
    
    // Start transition
    vnav_engaged_ = true;
    status_ = VNAVIntegrationStatus::ENGAGED;
    transition_in_progress_ = true;
    command_blend_factor_ = 0.0;
    
    // Update metrics
    updateMetrics("vnav_engaged");
    metrics_.last_engagement_time = std::chrono::steady_clock::now();
    
    logIntegrationEvent("vnav_engaged", "VNAV mode engaged successfully");
    
    return StatusCode::OK;
}

StatusCode VNAVAutopilotIntegration::disengageVNAV(
    AutopilotFlightDirector& autopilot,
    const std::string& reason) {
    
    if (!vnav_engaged_) {
        return StatusCode::OK;
    }
    
    vnav_engaged_ = false;
    status_ = VNAVIntegrationStatus::READY;
    transition_in_progress_ = false;
    command_blend_factor_ = 0.0;
    tod_alert_issued_ = false;
    
    // Reset VNAV mode to idle
    vnav_system_->setMode(VNAVPathMode::IDLE);
    
    // Update metrics
    updateMetrics("vnav_disengaged");
    
    logIntegrationEvent("vnav_disengaged", reason);
    
    // Revert to basic altitude hold if needed
    if (autopilot.isModeActive(AutopilotMode::VNAV)) {
        autopilot.engageMode(AutopilotMode::ALTITUDE_HOLD);
    }
    
    return StatusCode::OK;
}

VNAVModeTransitionValidation VNAVAutopilotIntegration::validateModeTransition(
    AutopilotMode from_mode,
    const AircraftState& current_state) {
    
    VNAVModeTransitionValidation validation;
    validation.transition_allowed = true;
    
    // Check flight phase compatibility
    auto flight_phase = fcc_->getFlightPhase();
    
    if (flight_phase == FlightPhase::TAXI || 
        flight_phase == FlightPhase::TAKEOFF_ROLL ||
        flight_phase == FlightPhase::LANDING ||
        flight_phase == FlightPhase::ROLLOUT) {
        
        validation.transition_allowed = false;
        validation.denial_reason = "VNAV not available in current flight phase";
        validation.required_phase = FlightPhase::CLIMB;
        return validation;
    }
    
    // Check altitude
    if (current_state.altitude < VNAV_ENGAGE_MIN_ALTITUDE_FT) {
        validation.transition_allowed = false;
        validation.denial_reason = "Below minimum VNAV altitude";
        validation.missing_conditions.push_back("Altitude > " + 
            std::to_string(VNAV_ENGAGE_MIN_ALTITUDE_FT) + " ft");
    }
    
    // Check flight plan
    if (!current_flight_plan_ || !current_flight_plan_->is_valid) {
        validation.transition_allowed = false;
        validation.denial_reason = "No valid flight plan loaded";
        validation.missing_conditions.push_back("Valid flight plan required");
    }
    
    // Check system health
    if (!checkSystemHealth()) {
        validation.transition_allowed = false;
        validation.denial_reason = "System health check failed";
        validation.missing_conditions.push_back("All systems must be operational");
    }
    
    // Check envelope protection
    if (fep_ && fep_->isProtectionActive()) {
        validation.envelope_protection_active = true;
        validation.transition_allowed = false;
        validation.denial_reason = "Envelope protection active";
    }
    
    return validation;
}

ControlCommands VNAVAutopilotIntegration::generateVNAVCommands(
    const AircraftState& state,
    const VerticalGuidanceCommand& vnav_guidance) {
    
    ControlCommands commands;
    
    // Convert vertical speed to elevator command (simplified)
    // Full implementation would use control laws
    double vs_error = vnav_guidance.target_vertical_speed - state.vertical_speed;
    double pitch_adjustment = vs_error * 0.001; // Simple gain
    
    // Limit pitch adjustments
    pitch_adjustment = std::clamp(pitch_adjustment, -5.0, 5.0);
    
    // Generate pitch command
    commands.pitch = state.attitude.pitch + pitch_adjustment;
    commands.pitch_angle_command = commands.pitch;
    
    // Convert to elevator deflection (simplified)
    commands.elevator = pitch_adjustment * 0.1;
    
    // Maintain wings level for VNAV
    commands.roll = 0.0;
    commands.aileron = -state.attitude.roll * 0.05; // Simple roll correction
    
    // No rudder input for basic VNAV
    commands.rudder = 0.0;
    
    // Manage throttle for energy state
    auto energy_state = vnav_system_->getEnergyState();
    if (energy_state.energy_excessive) {
        commands.throttle = 0.0; // Idle thrust
    } else if (energy_state.energy_insufficient) {
        commands.throttle = 0.8; // Increase thrust
    } else {
        // Maintain current thrust
        commands.throttle = state.thrust_setting_pct / 100.0;
    }
    
    // Set rate commands for monitoring
    commands.pitch_rate_command = pitch_adjustment * 2.0; // deg/s
    commands.speed_change_command = 0.0; // Speed managed separately
    
    commands.valid = true;
    
    return commands;
}

bool VNAVAutopilotIntegration::isVNAVAvailable() const {
    std::lock_guard<std::mutex> lock(integration_mutex_);
    
    return status_ == VNAVIntegrationStatus::READY && 
           current_flight_plan_ && 
           current_flight_plan_->is_valid &&
           checkSystemHealth();
}

VNAVIntegrationStatus VNAVAutopilotIntegration::getStatus() const {
    std::lock_guard<std::mutex> lock(integration_mutex_);
    return status_;
}

VNAVIntegrationMetrics VNAVAutopilotIntegration::getMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    // Calculate average tracking error
    if (!vertical_tracking_errors_.empty()) {
        metrics_.avg_vertical_tracking_error_ft = 
            std::accumulate(vertical_tracking_errors_.begin(), 
                          vertical_tracking_errors_.end(), 0.0) / 
            vertical_tracking_errors_.size();
    }
    
    return metrics_;
}

StatusCode VNAVAutopilotIntegration::handlePilotOverride(bool override_active) {
    std::lock_guard<std::mutex> lock(integration_mutex_);
    
    pilot_override_active_ = override_active;
    
    if (override_active && vnav_engaged_) {
        // Suspend VNAV during override
        status_ = VNAVIntegrationStatus::SUSPENDED;
        logIntegrationEvent("vnav_suspended", "Pilot override active");
    } else if (!override_active && status_ == VNAVIntegrationStatus::SUSPENDED) {
        // Resume VNAV
        status_ = VNAVIntegrationStatus::ENGAGED;
        transition_in_progress_ = true;
        command_blend_factor_ = 0.0;
        logIntegrationEvent("vnav_resumed", "Pilot override released");
    }
    
    return StatusCode::OK;
}

StatusCode VNAVAutopilotIntegration::coordinateWithEnvelopeProtection(
    std::shared_ptr<FlightEnvelopeProtection> fep,
    const AircraftState& current_state) {
    
    std::lock_guard<std::mutex> lock(integration_mutex_);
    
    fep_ = fep;
    
    if (!fep_ || !vnav_engaged_) {
        return StatusCode::OK;
    }
    
    // Check if envelope protection would limit VNAV commands
    auto vnav_performance = vnav_system_->getPerformanceData();
    
    // Check vertical speed limits
    if (vnav_performance.required_vs_now_fpm > 0) {
        // Climbing - check against max climb rate
        double max_climb_vs = fep_->getMaxAllowableClimbRate(current_state);
        if (vnav_performance.required_vs_now_fpm > max_climb_vs) {
            // Path not achievable with envelope limits
            vnav_system_->recalculatePath("Envelope protection climb limit");
            updateMetrics("envelope_intervention");
        }
    } else {
        // Descending - check against max descent rate
        double max_descent_vs = fep_->getMaxAllowableDescentRate(current_state);
        if (-vnav_performance.required_vs_now_fpm > max_descent_vs) {
            // Path not achievable with envelope limits
            vnav_system_->recalculatePath("Envelope protection descent limit");
            updateMetrics("envelope_intervention");
        }
    }
    
    return StatusCode::OK;
}

StatusCode VNAVAutopilotIntegration::updateFlightPlan(const FlightPlan& flight_plan) {
    std::lock_guard<std::mutex> lock(integration_mutex_);
    
    current_flight_plan_ = flight_plan;
    
    if (vnav_engaged_) {
        // Recompute path with new flight plan
        AircraftState current_state; // Get from FCC
        auto status = vnav_system_->computeVerticalPath(flight_plan, current_state);
        
        if (status != StatusCode::OK) {
            logIntegrationEvent("flight_plan_update_failed", 
                "Failed to compute path for new flight plan");
            return status;
        }
        
        updateMetrics("path_recalculation");
    }
    
    logIntegrationEvent("flight_plan_updated", 
        "Flight plan updated with " + std::to_string(flight_plan.waypoints.size()) + " waypoints");
    
    return StatusCode::OK;
}

StatusCode VNAVAutopilotIntegration::handleAltitudeConstraint(
    const VerticalPathConstraint& constraint) {
    
    std::lock_guard<std::mutex> lock(integration_mutex_);
    
    auto status = vnav_system_->addAltitudeConstraint(constraint);
    
    if (status == StatusCode::OK) {
        logIntegrationEvent("constraint_added", 
            "Altitude constraint added at " + constraint.waypoint_id);
            
        if (vnav_engaged_) {
            updateMetrics("constraint_update");
        }
    }
    
    return status;
}

StatusCode VNAVAutopilotIntegration::checkTODAlerts(
    const AircraftState& state,
    AutopilotFlightDirector& autopilot) {
    
    auto vnav_performance = vnav_system_->getPerformanceData();
    
    // Check if approaching TOD
    if (!tod_alert_issued_ && 
        vnav_performance.distance_to_tod_nm > 0 &&
        vnav_performance.distance_to_tod_nm <= TOD_ALERT_DISTANCE_NM) {
        
        // Issue TOD alert
        if (autopilot.aural_alert_system_) {
            autopilot.aural_alert_system_->triggerAlert(
                AuralAlertType::VNAV_TOP_OF_DESCENT,
                AuralAlertPriority::CAUTION
            );
        }
        
        tod_alert_issued_ = true;
        logIntegrationEvent("tod_alert", 
            "Top of descent in " + std::to_string(vnav_performance.distance_to_tod_nm) + " nm");
    }
    
    // Check if at TOD
    if (vnav_system_->isAtTopOfDescent() && 
        vnav_system_->getCurrentMode() != VNAVPathMode::DESCENT_EXECUTION) {
        
        // Transition to descent execution
        vnav_system_->setMode(VNAVPathMode::DESCENT_EXECUTION);
        logIntegrationEvent("tod_reached", "Starting descent execution");
    }
    
    return StatusCode::OK;
}

bool VNAVAutopilotIntegration::validateVNAVGuidance(
    const VerticalGuidanceCommand& guidance,
    const AircraftState& state) {
    
    // Check vertical speed limits
    if (guidance.target_vertical_speed > VNAV_MAX_VS_CMD_FPM ||
        guidance.target_vertical_speed < VNAV_MIN_VS_CMD_FPM) {
        logIntegrationEvent("guidance_validation_failed", 
            "Vertical speed outside limits: " + std::to_string(guidance.target_vertical_speed));
        return false;
    }
    
    // Check altitude deviation
    if (std::abs(guidance.vertical_deviation_ft) > VNAV_TRACKING_ERROR_THRESHOLD_FT) {
        logIntegrationEvent("guidance_validation_warning", 
            "Large vertical deviation: " + std::to_string(guidance.vertical_deviation_ft) + " ft");
    }
    
    // Check rate of change
    double vs_change = guidance.target_vertical_speed - state.vertical_speed;
    double max_vs_change = VNAV_VS_RATE_LIMIT_FPM_PER_SEC * 0.1; // Assuming 10Hz update
    
    if (std::abs(vs_change) > max_vs_change) {
        // Guidance requests too rapid a change
        logIntegrationEvent("guidance_validation_warning", 
            "Vertical speed change rate exceeded");
    }
    
    return true;
}

ControlCommands VNAVAutopilotIntegration::applyCommandLimits(
    const ControlCommands& commands,
    const AircraftState& state) {
    
    ControlCommands limited_commands = commands;
    
    // Limit pitch angle
    double max_pitch = 15.0; // degrees
    double min_pitch = -10.0; // degrees
    limited_commands.pitch = std::clamp(commands.pitch, min_pitch, max_pitch);
    limited_commands.pitch_angle_command = limited_commands.pitch;
    
    // Limit elevator deflection
    limited_commands.elevator = std::clamp(commands.elevator, -1.0, 1.0);
    
    // Limit control rates
    double max_pitch_rate = 5.0; // deg/s
    limited_commands.pitch_rate_command = std::clamp(
        commands.pitch_rate_command, -max_pitch_rate, max_pitch_rate);
    
    // Apply envelope protection limits if available
    if (fep_) {
        // Further limit based on envelope protection
        auto env_limits = fep_->getCommandLimits(state);
        limited_commands.pitch = std::clamp(limited_commands.pitch, 
            env_limits.min_pitch, env_limits.max_pitch);
    }
    
    return limited_commands;
}

void VNAVAutopilotIntegration::monitorTrackingPerformance(
    const AircraftState& state,
    const VNAVPerformanceData& vnav_performance) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    // Record vertical tracking error
    double tracking_error = std::abs(vnav_performance.vertical_deviation_ft);
    vertical_tracking_errors_.push_back(tracking_error);
    
    // Limit history size
    if (vertical_tracking_errors_.size() > 1000) {
        vertical_tracking_errors_.erase(vertical_tracking_errors_.begin());
    }
    
    // Update max tracking error
    metrics_.max_vertical_tracking_error_ft = std::max(
        metrics_.max_vertical_tracking_error_ft, tracking_error);
    
    // Check constraint compliance
    if (!vnav_performance.path_achievable) {
        updateMetrics("path_not_achievable");
    }
}

void VNAVAutopilotIntegration::updateMetrics(const std::string& event_type) {
    if (event_type == "vnav_engaged") {
        metrics_.mode_engagements++;
    } else if (event_type == "vnav_disengaged") {
        metrics_.mode_disengagements++;
    } else if (event_type == "path_recalculation") {
        metrics_.path_recalculations++;
    } else if (event_type == "constraint_violation") {
        metrics_.constraint_violations++;
    } else if (event_type == "envelope_intervention") {
        metrics_.envelope_interventions++;
    }
}

bool VNAVAutopilotIntegration::checkSystemHealth() const {
    // Check VNAV system
    if (!vnav_system_) {
        return false;
    }
    
    // Check FCC
    if (!fcc_ || !fcc_->isHealthy()) {
        return false;
    }
    
    // Check CPU utilization
    if (fcc_->getCpuUtilization() > 80.0) {
        return false;
    }
    
    return true;
}

StatusCode VNAVAutopilotIntegration::forceDisconnect() {
    std::lock_guard<std::mutex> lock(integration_mutex_);
    
    vnav_engaged_ = false;
    status_ = VNAVIntegrationStatus::FAILED;
    
    logIntegrationEvent("forced_disconnect", "VNAV forcibly disconnected");
    
    return StatusCode::OK;
}

ControlCommands VNAVAutopilotIntegration::generateTransitionCommands(
    const ControlCommands& current_cmd,
    const ControlCommands& target_cmd,
    double blend_factor) {
    
    ControlCommands blended;
    
    // Linear blending of commands
    blended.pitch = current_cmd.pitch + (target_cmd.pitch - current_cmd.pitch) * blend_factor;
    blended.elevator = current_cmd.elevator + (target_cmd.elevator - current_cmd.elevator) * blend_factor;
    blended.aileron = current_cmd.aileron + (target_cmd.aileron - current_cmd.aileron) * blend_factor;
    blended.rudder = current_cmd.rudder + (target_cmd.rudder - current_cmd.rudder) * blend_factor;
    blended.throttle = current_cmd.throttle + (target_cmd.throttle - current_cmd.throttle) * blend_factor;
    
    blended.pitch_angle_command = blended.pitch;
    blended.pitch_rate_command = target_cmd.pitch_rate_command * blend_factor;
    
    blended.valid = true;
    
    return blended;
}

std::map<std::string, std::string> VNAVAutopilotIntegration::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    std::map<std::string, std::string> evidence;
    
    // Integration metrics
    evidence["total_engagements"] = std::to_string(metrics_.mode_engagements);
    evidence["total_disengagements"] = std::to_string(metrics_.mode_disengagements);
    evidence["path_recalculations"] = std::to_string(metrics_.path_recalculations);
    evidence["constraint_violations"] = std::to_string(metrics_.constraint_violations);
    evidence["envelope_interventions"] = std::to_string(metrics_.envelope_interventions);
    
    // Performance metrics
    evidence["avg_vertical_tracking_error_ft"] = std::to_string(metrics_.avg_vertical_tracking_error_ft);
    evidence["max_vertical_tracking_error_ft"] = std::to_string(metrics_.max_vertical_tracking_error_ft);
    
    // Compliance rates
    if (metrics_.constraint_violations > 0 || metrics_.path_recalculations > 0) {
        double compliance_rate = 1.0 - (static_cast<double>(metrics_.constraint_violations) / 
            (metrics_.constraint_violations + metrics_.path_recalculations));
        evidence["constraint_compliance_rate"] = std::to_string(compliance_rate * 100.0) + "%";
    }
    
    // System availability
    auto vnav_cert = vnav_system_->generateCertificationEvidence();
    for (const auto& [key, value] : vnav_cert) {
        evidence["vnav_" + key] = value;
    }
    
    // Recent events log
    std::ostringstream events_log;
    events_log << "Recent integration events:\n";
    size_t start_idx = certification_log_.size() > 10 ? certification_log_.size() - 10 : 0;
    for (size_t i = start_idx; i < certification_log_.size(); ++i) {
        events_log << "  " << certification_log_[i] << "\n";
    }
    evidence["recent_events"] = events_log.str();
    
    return evidence;
}

void VNAVAutopilotIntegration::logIntegrationEvent(
    const std::string& event,
    const std::string& details) {
    
    auto now = std::chrono::steady_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    
    std::ostringstream log_entry;
    log_entry << "[" << timestamp << "] " << event << ": " << details;
    
    certification_log_.push_back(log_entry.str());
    
    // Limit log size
    if (certification_log_.size() > 1000) {
        certification_log_.erase(certification_log_.begin());
    }
}

} // namespace ap