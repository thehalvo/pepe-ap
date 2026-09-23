#include "fep_afd_coordination.h"
#include "logger.h"
#include "error_management.h"
#include <algorithm>
#include <iomanip>
#include <sstream>

namespace ap {

FEPAFDCoordinator::FEPAFDCoordinator(std::shared_ptr<FlightEnvelopeProtection> fep,
                                     std::shared_ptr<AutopilotFlightDirector> afd)
    : fep_(fep), afd_(afd), coordination_enabled_(true), intervention_active_(false),
      next_event_id_(1), last_update_time_(std::chrono::steady_clock::now()),
      transition_in_progress_(false) {
    
    // Initialize current intervention as inactive
    current_intervention_ = {};
    current_intervention_.event_id = 0;
    current_intervention_.is_active = false;
    
    // Initialize current transition as inactive
    current_transition_ = {};
    current_transition_.transition_complete = true;
    current_transition_.completion_percentage = 0.0;
    current_transition_.requires_enhanced_protection = false;
    
    // Initialize default mode configurations
    auto default_configs = createDefaultModeConfigurations();
    for (const auto& config : default_configs) {
        mode_configs_[config.mode] = config;
    }
    
    // Initialize coordination metrics
    coordination_metrics_["total_interventions"] = 0.0;
    coordination_metrics_["avg_intervention_time_ms"] = 0.0;
    coordination_metrics_["max_intervention_time_ms"] = 0.0;
    coordination_metrics_["timing_violations"] = 0.0;
    coordination_metrics_["mode_degradations"] = 0.0;
    coordination_metrics_["emergency_activations"] = 0.0;
    coordination_metrics_["coordination_success_rate"] = 100.0;
    coordination_metrics_["mode_transitions"] = 0.0;
    coordination_metrics_["avg_transition_time_ms"] = 0.0;
    coordination_metrics_["max_transition_time_ms"] = 0.0;
    coordination_metrics_["transition_interventions"] = 0.0;
}

StatusCode FEPAFDCoordinator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, "Initializing FEP-AFD Coordinator");
    
    // Verify that both FEP and AFD are properly initialized
    if (!fep_) {
        Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION, "FEP instance is null");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    if (!afd_) {
        Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION, "AFD instance is null");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Apply initial mode-specific limits based on current AFD mode
    AutopilotMode current_mode = afd_->getActiveMode();
    applyModeSpecificLimits(current_mode);
    
    Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, "FEP-AFD Coordinator initialized successfully");
    return StatusCode::OK;
}

StatusCode FEPAFDCoordinator::update(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);

    current_state_ = state;

    auto current_time = std::chrono::steady_clock::now();

    // Update FEP with current state
    StatusCode fep_status = fep_->update(state);
    if (fep_status != StatusCode::OK) {
        Logger::getInstance().log(LogLevel::WARNING, Subsystem::ENVELOPE_PROTECTION, "FEP update failed");
        return fep_status;
    }

    if (!coordination_enabled_) {
        last_update_time_ = current_time;
        return StatusCode::OK;
    }
    
    // Get current AFD mode and apply mode-specific limits
    AutopilotMode current_mode = afd_->getActiveMode();
    
    // Handle mode transitions if in progress
    if (transition_in_progress_) {
        handleModeTransition(state, current_transition_);
    } else {
        // Apply standard mode-specific limits if not in transition
        applyModeSpecificLimits(current_mode);
    }
    
    // Check if any active intervention needs to be ended
    if (intervention_active_) {
        // Check if aircraft has recovered from the condition
        bool intervention_resolved = true;
        
        // Get current limits from FEP
        auto limits = fep_->getLimits();
        for (const auto& limit : limits) {
            if (limit.exceeding || limit.approaching) {
                intervention_resolved = false;
                break;
            }
        }
        
        if (intervention_resolved) {
            // End the current intervention
            endIntervention(current_intervention_.event_id);
        } else {
            // Update intervention timing
            updateTimingMetrics(current_intervention_);
        }
    }
    
    last_update_time_ = current_time;
    return StatusCode::OK;
}

ControlCommands FEPAFDCoordinator::applyCoordinatedProtection(const ControlCommands& commands,
                                                            AutopilotMode current_mode,
                                                            const ControlCommands& pilot_input) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!coordination_enabled_) {
        return fep_->protectCommands(commands);
    }
    
    auto start_time = std::chrono::steady_clock::now();
    
    ControlCommands protected_commands;
    
    // Apply appropriate protection based on whether we're in a mode transition
    if (transition_in_progress_) {
        // Apply transition-specific protection during mode changes
        protected_commands = applyTransitionProtection(commands, current_state_, current_transition_);
    } else {
        // Apply standard FEP protection
        protected_commands = fep_->protectCommands(commands);
    }
    
    // Check if FEP intervention occurred
    bool fep_intervened = (std::abs(commands.elevator - protected_commands.elevator) > 0.001) ||
                          (std::abs(commands.aileron - protected_commands.aileron) > 0.001) ||
                          (std::abs(commands.rudder - protected_commands.rudder) > 0.001);
    
    if (fep_intervened && !intervention_active_) {
        // FEP just intervened - start coordination
        auto intervention = detectInterventionNeeded(current_state_, commands, current_mode);
        if (intervention) {
            intervention->original_commands = commands;
            intervention->protected_commands = protected_commands;
            startIntervention(*intervention);
            
            // If intervention occurred during mode transition, mark it
            if (transition_in_progress_) {
                coordination_metrics_["transition_interventions"]++;
                intervention->description += " (during mode transition)";
            }
            
            // Coordinate AFD response
            AFDCoordinationResponse response = coordinateAFDResponse(*intervention);
            
            // Execute coordination response
            switch (response) {
                case AFDCoordinationResponse::MAINTAIN_MODE:
                    // Continue with FEP-protected commands
                    break;
                    
                case AFDCoordinationResponse::DEGRADE_GRACEFULLY: {
                    // Create degradation plan
                    AFDModeDegradation degradation;
                    degradation.current_mode = current_mode;
                    degradation.response_type = response;
                    degradation.requires_pilot_confirmation = false;
                    degradation.max_transition_time = std::chrono::milliseconds(1000);
                    degradation.degradation_reason = "FEP intervention requires mode degradation";
                    
                    // Determine fallback mode based on current mode and intervention type
                    switch (current_mode) {
                        case AutopilotMode::APPROACH:
                            degradation.fallback_mode = AutopilotMode::GO_AROUND;
                            degradation.new_mode_target = 2000.0; // Target altitude for go-around
                            coordination_metrics_["emergency_activations"]++;
                            break;
                        case AutopilotMode::CLIMB:
                        case AutopilotMode::DESCENT:
                            degradation.fallback_mode = AutopilotMode::ALTITUDE_HOLD;
                            degradation.new_mode_target = AircraftState{}.altitude; // Current altitude
                            break;
                        default:
                            degradation.fallback_mode = AutopilotMode::NONE;
                            degradation.new_mode_target = 0.0;
                            break;
                    }
                    
                    executeModeDegradation(degradation);
                    break;
                }
                
                case AFDCoordinationResponse::DISENGAGE:
                    // Disengage autopilot
                    afd_->disengageAll();
                    break;
                    
                case AFDCoordinationResponse::EMERGENCY_MODE:
                    // Activate emergency mode (go-around)
                    afd_->engageMode(AutopilotMode::GO_AROUND);
                    coordination_metrics_["emergency_activations"]++;
                    break;
            }
        }
    }
    
    // Check timing compliance (200ms requirement for FEP)
    auto end_time = std::chrono::steady_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    if (duration_ms > 200) {
        coordination_metrics_["timing_violations"]++;
        Logger::getInstance().log(LogLevel::WARNING, Subsystem::ENVELOPE_PROTECTION,
            "FEP AFD coordination timing violation: " + std::to_string(duration_ms) + "ms (req: 200ms)");
    }
    
    return protected_commands;
}

StatusCode FEPAFDCoordinator::configureModeSpecificFEP(const std::vector<ModeSpecificFEPConfig>& configs) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (const auto& config : configs) {
        mode_configs_[config.mode] = config;
        Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION,
            "Configured mode specific FEP for mode " + std::to_string(static_cast<int>(config.mode)));
    }
    
    return StatusCode::OK;
}

void FEPAFDCoordinator::setFEPInterventionCallback(FEPInterventionCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    fep_intervention_callback_ = callback;
}

void FEPAFDCoordinator::setAFDCoordinationCallback(AFDCoordinationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    afd_coordination_callback_ = callback;
}

bool FEPAFDCoordinator::isFEPInterventionActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return intervention_active_;
}

FEPInterventionEvent FEPAFDCoordinator::getCurrentIntervention() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_intervention_;
}

std::vector<FEPInterventionEvent> FEPAFDCoordinator::getAllInterventions() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto interventions = intervention_history_;
    if (intervention_active_) {
        interventions.push_back(current_intervention_);
    }
    return interventions;
}

StatusCode FEPAFDCoordinator::executeModeDegradation(const AFDModeDegradation& degradation) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION,
        "Executing AFD mode degradation: " + std::to_string(static_cast<int>(degradation.current_mode)) +
        " to " + std::to_string(static_cast<int>(degradation.fallback_mode)));
    
    // Set new mode target if applicable
    if (degradation.fallback_mode != AutopilotMode::NONE) {
        afd_->setModeTarget(
            degradation.fallback_mode,
            degradation.new_mode_target,
            ModeTargetSource::SYSTEM,
            TimePoint{});
    }
    
    // Execute mode transition
    StatusCode result;
    if (degradation.fallback_mode == AutopilotMode::NONE) {
        result = afd_->disengageAll();
    } else {
        result = afd_->engageMode(degradation.fallback_mode);
    }
    
    if (result == StatusCode::OK) {
        coordination_metrics_["mode_degradations"]++;
        Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, "Mode degradation executed successfully");
    } else {
        Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION, "Mode degradation failed");
    }
    
    return result;
}

std::map<std::string, double> FEPAFDCoordinator::getCoordinationMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return getCoordinationMetricsUnlocked();
}

std::map<std::string, double> FEPAFDCoordinator::getCoordinationMetricsUnlocked() const {
    
    auto metrics = coordination_metrics_;
    
    // Add real-time metrics
    auto current_time = std::chrono::steady_clock::now();
    auto time_since_update = current_time - last_update_time_;
    metrics["time_since_last_update_ms"] = std::chrono::duration_cast<std::chrono::milliseconds>(time_since_update).count();
    
    // Calculate success rate
    double total_interventions = coordination_metrics_.at("total_interventions");
    double timing_violations = coordination_metrics_.at("timing_violations");
    if (total_interventions > 0) {
        metrics["coordination_success_rate"] = ((total_interventions - timing_violations) / total_interventions) * 100.0;
    }
    
    return metrics;
}

bool FEPAFDCoordinator::meetsTimingRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if timing violations are within acceptable limits (< 1% for certification)
    double total_interventions = coordination_metrics_.at("total_interventions");
    double timing_violations = coordination_metrics_.at("timing_violations");
    
    if (total_interventions == 0) {
        return true; // No interventions yet, so no violations
    }
    
    double violation_rate = (timing_violations / total_interventions) * 100.0;
    return violation_rate < 1.0; // Less than 1% violation rate
}

std::string FEPAFDCoordinator::generateCoordinationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::ostringstream report;
    
    report << "========== FEP-AFD COORDINATION REPORT ==========\n\n";
    
    report << "Coordination Status: " << (coordination_enabled_ ? "ENABLED" : "DISABLED") << "\n";
    report << "Current Intervention Active: " << (intervention_active_ ? "YES" : "NO") << "\n";
    report << "Mode Transition In Progress: " << (transition_in_progress_ ? "YES" : "NO") << "\n\n";
    
    // Timing certification compliance summary
    report << "DO-178C Certification Compliance:\n";
    bool fep_timing_compliant = true;
    bool afd_timing_compliant = true;
    
    // Check FEP intervention timing compliance
    double total_interventions = coordination_metrics_.at("total_interventions");
    double timing_violations = coordination_metrics_.at("timing_violations");
    double violation_rate = (total_interventions > 0) ? 
        (timing_violations / total_interventions) * 100.0 : 0.0;
    
    fep_timing_compliant = (violation_rate < 1.0); // Less than 1% violation rate
    
    report << "  FEP Response Timing (≤200ms): " << (fep_timing_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "    Violation Rate: " << std::fixed << std::setprecision(2) << violation_rate << "% (Requirement: <1%)\n";
    
    // Check AFD mode transition timing compliance
    double total_transitions = coordination_metrics_.at("mode_transitions");
    double avg_transition_time = coordination_metrics_.at("avg_transition_time_ms");
    double max_transition_time = coordination_metrics_.at("max_transition_time_ms");
    
    afd_timing_compliant = (avg_transition_time <= 1000.0 && max_transition_time <= 1500.0);
    
    report << "  AFD Mode Transition Timing (≤1000ms): " << (afd_timing_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "    Average Transition Time: " << std::fixed << std::setprecision(2) << avg_transition_time << "ms\n";
    report << "    Maximum Transition Time: " << std::fixed << std::setprecision(2) << max_transition_time << "ms\n";
    
    // Overall certification status
    bool certification_compliant = fep_timing_compliant && afd_timing_compliant;
    report << "  Overall DO-178C DAL A/B Compliance: " << (certification_compliant ? "MET" : "NOT MET") << "\n\n";
    
    // Current transition status if active
    if (transition_in_progress_) {
        report << "Current Mode Transition:\n";
        report << "  From Mode: " << static_cast<int>(current_transition_.from_mode) << "\n";
        report << "  To Mode: " << static_cast<int>(current_transition_.to_mode) << "\n";
        report << "  Completion: " << std::fixed << std::setprecision(1) << current_transition_.completion_percentage << "%\n";
        report << "  Reason: " << current_transition_.transition_reason << "\n";
        report << "  Enhanced Protection: " << (current_transition_.requires_enhanced_protection ? "YES" : "NO") << "\n\n";
    }
    
    // Metrics summary
    report << "Performance Metrics:\n";
    auto metrics = getCoordinationMetricsUnlocked();
    for (const auto& metric : metrics) {
        report << "  " << metric.first << ": " << std::fixed << std::setprecision(2) 
               << metric.second << "\n";
    }
    report << "\n";
    
    // Mode configurations
    report << "Mode-Specific Configurations:\n";
    for (const auto& config : mode_configs_) {
        report << "  Mode " << static_cast<int>(config.first) << ":\n";
        report << "    Max Bank Angle: " << config.second.max_bank_angle_degrees << "°\n";
        report << "    Max Pitch Up: " << config.second.max_pitch_up_degrees << "°\n";
        report << "    Max Pitch Down: " << config.second.max_pitch_down_degrees << "°\n";
        report << "    Min Airspeed: " << config.second.min_airspeed_knots << " kts\n";
        report << "    Max Airspeed: " << config.second.max_airspeed_knots << " kts\n";
        report << "    Max AoA: " << config.second.max_aoa_degrees << "°\n";
        report << "    Full Override Allowed: " << (config.second.allow_full_override ? "YES" : "NO") << "\n\n";
    }
    
    // Intervention history
    report << "Recent Intervention Events (" << intervention_history_.size() << " total):\n";
    size_t recent_count = std::min(intervention_history_.size(), size_t(10)); // Last 10 events
    for (size_t i = intervention_history_.size() - recent_count; i < intervention_history_.size(); ++i) {
        const auto& event = intervention_history_[i];
        report << "  Event " << event.event_id << ": ";
        report << "Type=" << static_cast<int>(event.intervention_type) << ", ";
        report << "Level=" << static_cast<int>(event.intervention_level) << ", ";
        report << "Mode=" << static_cast<int>(event.affected_mode) << ", ";
        
        auto duration = event.end_time - event.start_time;
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
        report << "Duration=" << duration_ms << "ms";
        
        // Mark timing violations for certification
        if (duration_ms > 200) {
            report << " (VIOLATION)";
        }
        report << "\n";
    }
    
    // Mode transition history
    report << "\nRecent Mode Transitions (" << transition_history_.size() << " total):\n";
    size_t trans_recent_count = std::min(transition_history_.size(), size_t(10)); // Last 10 transitions
    for (size_t i = transition_history_.size() - trans_recent_count; i < transition_history_.size(); ++i) {
        const auto& trans = transition_history_[i];
        report << "  Transition: " << static_cast<int>(trans.from_mode) << " -> "
               << static_cast<int>(trans.to_mode) << ", ";
        
        auto duration = trans.transition_end_time - trans.transition_start_time;
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
        report << "Duration=" << duration_ms << "ms";
        
        // Mark timing violations for certification
        if (duration_ms > 1000) {
            report << " (VIOLATION)";
        }
        
        report << ", Enhanced=" << (trans.requires_enhanced_protection ? "YES" : "NO") << "\n";
    }
    
    report << "\n========== END COORDINATION REPORT ==========\n";
    
    return report.str();
}

void FEPAFDCoordinator::setCoordinationEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    coordination_enabled_ = enabled;
    
    Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION,
        "FEP AFD coordination " + std::string(enabled ? "enabled" : "disabled"));
}

bool FEPAFDCoordinator::isCoordinationEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return coordination_enabled_;
}

StatusCode FEPAFDCoordinator::notifyModeTransition(AutopilotMode from_mode, AutopilotMode to_mode, const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (from_mode == to_mode) {
        return StatusCode::OK; // No transition needed for same mode
    }
    
    Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION,
                              "Mode transition: " + std::to_string(static_cast<int>(from_mode)) +
                              " to " + std::to_string(static_cast<int>(to_mode)) +
                              " (" + reason + ")");
    
    // Update transition state
    current_transition_.from_mode = from_mode;
    current_transition_.to_mode = to_mode;
    current_transition_.transition_start_time = std::chrono::steady_clock::now();
    current_transition_.transition_complete = false;
    current_transition_.completion_percentage = 0.0;
    current_transition_.transition_reason = reason;
    
    // Determine if this transition requires enhanced protection
    // Critical transitions that need special handling:
    // 1. Transitions to/from APPROACH mode (critical phase)
    // 2. Transitions to/from GO_AROUND mode (emergency)
    // 3. Transitions between significantly different modes (e.g., CLIMB to DESCENT)
    current_transition_.requires_enhanced_protection = 
        (from_mode == AutopilotMode::APPROACH || to_mode == AutopilotMode::APPROACH ||
         from_mode == AutopilotMode::GO_AROUND || to_mode == AutopilotMode::GO_AROUND ||
         (from_mode == AutopilotMode::CLIMB && to_mode == AutopilotMode::DESCENT) ||
         (from_mode == AutopilotMode::DESCENT && to_mode == AutopilotMode::CLIMB));
    
    transition_in_progress_ = true;
    coordination_metrics_["mode_transitions"]++;
    
    return StatusCode::OK;
}

bool FEPAFDCoordinator::isModeTransitionInProgress() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return transition_in_progress_;
}

ModeTransitionState FEPAFDCoordinator::getCurrentModeTransition() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_transition_;
}

StatusCode FEPAFDCoordinator::completeModeTransition() {
    std::lock_guard<std::mutex> lock(mutex_);

    return completeModeTransitionUnlocked();
}

StatusCode FEPAFDCoordinator::completeModeTransitionUnlocked() {
    
    if (!transition_in_progress_) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    // Mark transition as complete
    current_transition_.transition_complete = true;
    current_transition_.transition_end_time = std::chrono::steady_clock::now();
    current_transition_.completion_percentage = 100.0;
    
    // Calculate transition duration
    auto duration = current_transition_.transition_end_time - current_transition_.transition_start_time;
    double duration_ms = std::chrono::duration<double, std::milli>(duration).count();
    
    // Update metrics
    double current_max = coordination_metrics_["max_transition_time_ms"];
    if (duration_ms > current_max) {
        coordination_metrics_["max_transition_time_ms"] = duration_ms;
    }
    
    // Update average transition time
    double total_transitions = coordination_metrics_["mode_transitions"];
    double current_avg = coordination_metrics_["avg_transition_time_ms"];
    if (total_transitions > 0) {
        coordination_metrics_["avg_transition_time_ms"] = 
            ((current_avg * (total_transitions - 1)) + duration_ms) / total_transitions;
    }
    
    // Store in history
    transition_history_.push_back(current_transition_);
    
    // Reset transition state
    transition_in_progress_ = false;
    
    // Apply the final mode's limits
    applyModeSpecificLimits(current_transition_.to_mode);
    
    Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION,
        "Mode transition completed: " + std::to_string(static_cast<int>(current_transition_.from_mode)) +
        " to " + std::to_string(static_cast<int>(current_transition_.to_mode)) +
        " (duration: " + std::to_string(duration_ms) + "ms)");
    
    return StatusCode::OK;
}

// Private method implementations

ModeSpecificFEPConfig FEPAFDCoordinator::getModeSpecificConfig(AutopilotMode mode) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    auto it = mode_configs_.find(mode);
    if (it != mode_configs_.end()) {
        return it->second;
    }
    
    // Return default configuration if mode not found
    return createDefaultModeConfigurations()[0]; // Default to first configuration
}

void FEPAFDCoordinator::applyModeSpecificLimits(AutopilotMode mode) {
    // Note: No mutex lock here as this is called from methods that already have the lock

    applyModeSpecificFEPConfiguration(getModeSpecificConfig(mode));
}

void FEPAFDCoordinator::applyModeSpecificFEPConfiguration(const ModeSpecificFEPConfig& config) {
    // Apply mode-specific limits to FEP (if FEP supports dynamic limit setting)
    if (auto standard_fep = std::dynamic_pointer_cast<StandardFEP>(fep_)) {
        standard_fep->setLimit(LimitType::MAX_BANK_ANGLE, 
                              config.max_bank_angle_degrees * (1.0 - config.warning_margin_percent / 100.0),
                              config.max_bank_angle_degrees);
        
        standard_fep->setLimit(LimitType::MAX_PITCH_UP,
                              config.max_pitch_up_degrees * (1.0 - config.warning_margin_percent / 100.0),
                              config.max_pitch_up_degrees);
        
        standard_fep->setLimit(LimitType::MAX_PITCH_DOWN,
                              config.max_pitch_down_degrees * (1.0 + config.warning_margin_percent / 100.0),
                              config.max_pitch_down_degrees);
        
        standard_fep->setLimit(LimitType::MIN_SPEED,
                              config.min_airspeed_knots * (1.0 + config.warning_margin_percent / 100.0),
                              config.min_airspeed_knots);
        
        standard_fep->setLimit(LimitType::MAX_SPEED,
                              config.max_airspeed_knots * (1.0 - config.warning_margin_percent / 100.0),
                              config.max_airspeed_knots);
        
        standard_fep->setLimit(LimitType::MAX_AOA,
                              config.max_aoa_degrees * (1.0 - config.warning_margin_percent / 100.0),
                              config.max_aoa_degrees);
    }
}

std::unique_ptr<FEPInterventionEvent> FEPAFDCoordinator::detectInterventionNeeded(
    const AircraftState& state,
    const ControlCommands& commands,
    AutopilotMode mode) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    // Get current envelope limits from FEP
    auto limits = fep_->getLimits();
    
    for (const auto& limit : limits) {
        if (limit.exceeding || limit.approaching) {
            auto intervention = std::make_unique<FEPInterventionEvent>();
            
            intervention->event_id = generateEventId();
            intervention->affected_mode = mode;
            intervention->start_time = std::chrono::steady_clock::now();
            intervention->is_active = true;
            intervention->limit_value = limit.hard_limit;
            intervention->current_value = limit.current_value;
            
            // Determine intervention type and level
            switch (limit.type) {
                case LimitType::MIN_SPEED:
                    intervention->intervention_type = FEPInterventionType::AIRSPEED_LOW;
                    break;
                case LimitType::MAX_SPEED:
                    intervention->intervention_type = FEPInterventionType::AIRSPEED_HIGH;
                    break;
                case LimitType::MAX_AOA:
                    intervention->intervention_type = FEPInterventionType::AOA_HIGH;
                    break;
                case LimitType::MIN_AOA:
                    intervention->intervention_type = FEPInterventionType::AOA_LOW;
                    break;
                case LimitType::MAX_BANK_ANGLE:
                    intervention->intervention_type = FEPInterventionType::BANK_ANGLE_HIGH;
                    break;
                case LimitType::MAX_PITCH_UP:
                    intervention->intervention_type = FEPInterventionType::PITCH_UP_HIGH;
                    break;
                case LimitType::MAX_PITCH_DOWN:
                    intervention->intervention_type = FEPInterventionType::PITCH_DOWN_HIGH;
                    break;
                case LimitType::MAX_LOAD_FACTOR:
                    intervention->intervention_type = FEPInterventionType::LOAD_FACTOR_HIGH;
                    break;
                case LimitType::MIN_LOAD_FACTOR:
                    intervention->intervention_type = FEPInterventionType::LOAD_FACTOR_LOW;
                    break;
            }
            
            // Determine intervention level
            if (limit.exceeding) {
                intervention->intervention_level = FEPInterventionLevel::OVERRIDE;
                intervention->description = "Hard limit exceeded - full override active";
            } else if (limit.approaching) {
                double margin = std::abs((limit.current_value - limit.soft_limit) / (limit.hard_limit - limit.soft_limit));
                if (margin > 0.8) {
                    intervention->intervention_level = FEPInterventionLevel::LIMITING;
                    intervention->description = "Close to limit - control authority limited";
                } else if (margin > 0.5) {
                    intervention->intervention_level = FEPInterventionLevel::ADVISORY;
                    intervention->description = "Approaching limit - advisory intervention";
                } else {
                    intervention->intervention_level = FEPInterventionLevel::WARNING;
                    intervention->description = "Limit approach detected - warning issued";
                }
            }
            
            return intervention;
        }
    }
    
    return nullptr; // No intervention needed
}

StatusCode FEPAFDCoordinator::startIntervention(const FEPInterventionEvent& intervention) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    current_intervention_ = intervention;
    intervention_active_ = true;
    
    coordination_metrics_["total_interventions"]++;
    
    // Call callback if set
    if (fep_intervention_callback_) {
        fep_intervention_callback_(intervention);
    }
    
    Logger::getInstance().log(LogLevel::WARNING, Subsystem::ENVELOPE_PROTECTION,
        "FEP intervention started: " + intervention.description +
        " (Event ID: " + std::to_string(intervention.event_id) + ")");
    
    return StatusCode::OK;
}

StatusCode FEPAFDCoordinator::endIntervention(uint64_t intervention_id) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    if (!intervention_active_ || current_intervention_.event_id != intervention_id) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    current_intervention_.end_time = std::chrono::steady_clock::now();
    current_intervention_.is_active = false;
    
    // Calculate intervention duration and update metrics
    auto duration = current_intervention_.end_time - current_intervention_.start_time;
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    
    // Update timing metrics
    double current_max = coordination_metrics_["max_intervention_time_ms"];
    if (duration_ms > current_max) {
        coordination_metrics_["max_intervention_time_ms"] = duration_ms;
    }
    
    // Update average (simple running average)
    double current_avg = coordination_metrics_["avg_intervention_time_ms"];
    double total_interventions = coordination_metrics_["total_interventions"];
    coordination_metrics_["avg_intervention_time_ms"] = 
        ((current_avg * (total_interventions - 1)) + duration_ms) / total_interventions;
    
    // Add to history
    intervention_history_.push_back(current_intervention_);
    
    // Clear current intervention
    intervention_active_ = false;
    current_intervention_ = {};
    current_intervention_.event_id = 0;
    current_intervention_.is_active = false;
    
    Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION,
        "FEP intervention ended (ID: " + std::to_string(intervention_id) +
        ", Duration: " + std::to_string(duration_ms) + "ms)");
    
    return StatusCode::OK;
}

AFDCoordinationResponse FEPAFDCoordinator::coordinateAFDResponse(const FEPInterventionEvent& intervention) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    // Use callback if available
    if (afd_coordination_callback_) {
        return afd_coordination_callback_(intervention);
    }
    
    // Default coordination logic based on intervention type and mode
    switch (intervention.intervention_level) {
        case FEPInterventionLevel::WARNING:
        case FEPInterventionLevel::ADVISORY:
            return AFDCoordinationResponse::MAINTAIN_MODE;
            
        case FEPInterventionLevel::LIMITING:
            // For approach mode, any limiting intervention should trigger go-around
            if (intervention.affected_mode == AutopilotMode::APPROACH) {
                return AFDCoordinationResponse::EMERGENCY_MODE;
            }
            return AFDCoordinationResponse::DEGRADE_GRACEFULLY;
            
        case FEPInterventionLevel::OVERRIDE:
            // Full override requires immediate action
            if (intervention.affected_mode == AutopilotMode::APPROACH ||
                intervention.affected_mode == AutopilotMode::GO_AROUND) {
                return AFDCoordinationResponse::EMERGENCY_MODE;
            }
            return AFDCoordinationResponse::DEGRADE_GRACEFULLY;
            
        default:
            return AFDCoordinationResponse::MAINTAIN_MODE;
    }
}

ControlCommands FEPAFDCoordinator::calculateInterventionCommands(
    const ControlCommands& original_commands,
    const FEPInterventionEvent& intervention,
    const AircraftState& state) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    // This is handled by the base FEP protection - we just coordinate the response
    // The actual control calculation is done by FEP, we focus on coordination
    return fep_->protectCommands(original_commands);
}

void FEPAFDCoordinator::updateTimingMetrics(const FEPInterventionEvent& intervention) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    auto current_time = std::chrono::steady_clock::now();
    auto intervention_duration = current_time - intervention.start_time;
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(intervention_duration).count();
    
    // Check if intervention exceeds 200ms timing requirement
    if (duration_ms > 200) {
        coordination_metrics_["timing_violations"]++;
    }
}

bool FEPAFDCoordinator::validateInterventionTiming(const FEPInterventionEvent& intervention) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    auto duration = intervention.end_time - intervention.start_time;
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    
    // FEP intervention must complete within 200ms
    return duration_ms <= 200;
}

uint64_t FEPAFDCoordinator::generateEventId() {
    // Note: No mutex lock here as this is called from methods that already have the lock
    return next_event_id_++;
}

void FEPAFDCoordinator::handleModeTransition(const AircraftState& state, const ModeTransitionState& current_transition) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    // Update transition progress based on time elapsed
    double completion_percentage = updateTransitionProgress(current_transition_);
    
    // Get envelope configurations for source and target modes
    ModeSpecificFEPConfig from_config = getModeSpecificConfig(current_transition.from_mode);
    ModeSpecificFEPConfig to_config = getModeSpecificConfig(current_transition.to_mode);
    
    // Calculate interpolated envelope limits for current transition progress
    ModeSpecificFEPConfig transition_config = calculateTransitionEnvelopeLimits(
        from_config, to_config, completion_percentage);
    
    applyModeSpecificFEPConfiguration(transition_config);
    
    // If transition is taking too long (> 1 second), log a warning
    auto current_time = std::chrono::steady_clock::now();
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        current_time - current_transition.transition_start_time).count();
    
    if (elapsed_ms > 1000 && !current_transition.transition_complete) {
        Logger::getInstance().log(LogLevel::WARNING, Subsystem::ENVELOPE_PROTECTION,
            "Mode transition taking longer than expected: " + std::to_string(elapsed_ms) + "ms");
    }
    
    // If transition is complete based on time and no intervention is active, mark it as complete
    if (completion_percentage >= 100.0 && !intervention_active_) {
        completeModeTransitionUnlocked();
    }
}

ModeSpecificFEPConfig FEPAFDCoordinator::calculateTransitionEnvelopeLimits(
    const ModeSpecificFEPConfig& from_config,
    const ModeSpecificFEPConfig& to_config,
    double completion_percentage) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    // Create a new configuration for the interpolated limits
    ModeSpecificFEPConfig transition_config;
    
    // Use the more restrictive values during transition for safety
    // This implements a gradual adaptation that favors safety
    
    // If going from APPROACH to GO_AROUND or vice versa, we use the more conservative values
    bool is_critical_transition = 
        (from_config.mode == AutopilotMode::APPROACH && to_config.mode == AutopilotMode::GO_AROUND) ||
        (from_config.mode == AutopilotMode::GO_AROUND && to_config.mode == AutopilotMode::APPROACH);
        
    if (is_critical_transition) {
        // For critical transitions, use the most restrictive limits for all parameters
        transition_config.max_bank_angle_degrees = std::min(from_config.max_bank_angle_degrees, to_config.max_bank_angle_degrees);
        transition_config.max_pitch_up_degrees = std::min(from_config.max_pitch_up_degrees, to_config.max_pitch_up_degrees);
        transition_config.max_pitch_down_degrees = std::max(from_config.max_pitch_down_degrees, to_config.max_pitch_down_degrees);
        transition_config.min_airspeed_knots = std::max(from_config.min_airspeed_knots, to_config.min_airspeed_knots);
        transition_config.max_airspeed_knots = std::min(from_config.max_airspeed_knots, to_config.max_airspeed_knots);
        transition_config.max_aoa_degrees = std::min(from_config.max_aoa_degrees, to_config.max_aoa_degrees);
        
        // Use larger warning margins during critical transitions
        transition_config.warning_margin_percent = std::max(from_config.warning_margin_percent, to_config.warning_margin_percent);
        transition_config.limiting_margin_percent = std::max(from_config.limiting_margin_percent, to_config.limiting_margin_percent);
    } else {
        // For normal transitions, interpolate based on completion percentage
        double from_weight = 1.0 - (completion_percentage / 100.0);
        double to_weight = completion_percentage / 100.0;
        
        transition_config.max_bank_angle_degrees = 
            (from_weight * from_config.max_bank_angle_degrees) + 
            (to_weight * to_config.max_bank_angle_degrees);
            
        transition_config.max_pitch_up_degrees = 
            (from_weight * from_config.max_pitch_up_degrees) + 
            (to_weight * to_config.max_pitch_up_degrees);
            
        transition_config.max_pitch_down_degrees = 
            (from_weight * from_config.max_pitch_down_degrees) + 
            (to_weight * to_config.max_pitch_down_degrees);
            
        transition_config.min_airspeed_knots = 
            (from_weight * from_config.min_airspeed_knots) + 
            (to_weight * to_config.min_airspeed_knots);
            
        transition_config.max_airspeed_knots = 
            (from_weight * from_config.max_airspeed_knots) + 
            (to_weight * to_config.max_airspeed_knots);
            
        transition_config.max_aoa_degrees = 
            (from_weight * from_config.max_aoa_degrees) + 
            (to_weight * to_config.max_aoa_degrees);
            
        transition_config.warning_margin_percent = 
            (from_weight * from_config.warning_margin_percent) + 
            (to_weight * to_config.warning_margin_percent);
            
        transition_config.limiting_margin_percent = 
            (from_weight * from_config.limiting_margin_percent) + 
            (to_weight * to_config.limiting_margin_percent);
    }
    
    // Add a small safety margin during transitions for additional protection
    double transition_safety_margin = 0.9; // 10% more restrictive during transitions
    
    transition_config.max_bank_angle_degrees *= transition_safety_margin;
    transition_config.max_pitch_up_degrees *= transition_safety_margin;
    transition_config.max_pitch_down_degrees *= (2.0 - transition_safety_margin); // inverse for negative values
    transition_config.min_airspeed_knots *= (2.0 - transition_safety_margin); // higher minimum
    transition_config.max_airspeed_knots *= transition_safety_margin; // lower maximum
    transition_config.max_aoa_degrees *= transition_safety_margin;
    
    // Always allow full override during transitions
    transition_config.allow_full_override = true;
    transition_config.gradual_intervention = false; // Immediate intervention during transitions
    
    // Fast response during transitions
    transition_config.intervention_time_constant_ms = 200.0;
    
    return transition_config;
}

double FEPAFDCoordinator::updateTransitionProgress(ModeTransitionState& transition_state) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    if (transition_state.transition_complete) {
        return 100.0; // Already complete
    }
    
    // Calculate completion percentage based on time elapsed
    auto current_time = std::chrono::steady_clock::now();
    auto elapsed = current_time - transition_state.transition_start_time;
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();
    
    // Assume transition takes 1 second (1000ms) to complete
    // This aligns with the DO-178C timing requirement for mode transitions
    constexpr double target_transition_time_ms = 1000.0;
    
    double completion = (elapsed_ms / target_transition_time_ms) * 100.0;
    completion = std::min(completion, 100.0); // Cap at 100%
    
    // Update the transition state
    transition_state.completion_percentage = completion;
    
    return completion;
}

ControlCommands FEPAFDCoordinator::applyTransitionProtection(
    const ControlCommands& commands,
    const AircraftState& state,
    const ModeTransitionState& transition) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    ModeSpecificFEPConfig from_config = getModeSpecificConfig(transition.from_mode);
    ModeSpecificFEPConfig to_config = getModeSpecificConfig(transition.to_mode);
    double completion = transition.completion_percentage;
    ModeSpecificFEPConfig transition_config = calculateTransitionEnvelopeLimits(
        from_config, to_config, completion);

    applyModeSpecificFEPConfiguration(transition_config);

    StatusCode transition_update_status = fep_->update(state);
    if (transition_update_status != StatusCode::OK) {
        Logger::getInstance().log(LogLevel::WARNING, Subsystem::ENVELOPE_PROTECTION,
            "FEP transition update failed");
    }

    // Start with standard FEP protection
    ControlCommands protected_commands = fep_->protectCommands(commands);
    
    // For critical transitions, apply enhanced protection
    if (completion < 50.0) {
        bool is_approach_go_around_transition =
            (transition.from_mode == AutopilotMode::APPROACH && transition.to_mode == AutopilotMode::GO_AROUND) ||
            (transition.from_mode == AutopilotMode::GO_AROUND && transition.to_mode == AutopilotMode::APPROACH);
        bool is_climb_descent_transition =
            (transition.from_mode == AutopilotMode::CLIMB && transition.to_mode == AutopilotMode::DESCENT) ||
            (transition.from_mode == AutopilotMode::DESCENT && transition.to_mode == AutopilotMode::CLIMB);

        if (is_approach_go_around_transition) {
                    
                // Limit elevator range during critical transition phase
                double elevator_limit = 0.5; // 50% of normal range
                if (std::abs(protected_commands.elevator) > elevator_limit) {
                    protected_commands.elevator = (protected_commands.elevator > 0) ? 
                        elevator_limit : -elevator_limit;
                }
                
                // Limit aileron range to prevent excessive banking during critical transition
                double aileron_limit = 0.3; // 30% of normal range
                if (std::abs(protected_commands.aileron) > aileron_limit) {
                    protected_commands.aileron = (protected_commands.aileron > 0) ? 
                        aileron_limit : -aileron_limit;
                }
        } else if (is_climb_descent_transition) {
                    
                // Limit elevator rate during vertical mode transitions
                double elevator_limit = 0.4; // 40% of normal range
                if (std::abs(protected_commands.elevator) > elevator_limit) {
                    protected_commands.elevator = (protected_commands.elevator > 0) ? 
                        elevator_limit : -elevator_limit;
                }
        } else {
            constexpr double nominal_pitch_limit_degrees = 30.0;
            constexpr double nominal_bank_limit_degrees = 60.0;
            double elevator_limit = std::clamp(
                std::abs(transition_config.max_pitch_up_degrees) / nominal_pitch_limit_degrees,
                0.4,
                0.75);
            double aileron_limit = std::clamp(
                transition_config.max_bank_angle_degrees / nominal_bank_limit_degrees,
                0.3,
                0.7);

            if (std::abs(protected_commands.elevator) > elevator_limit) {
                protected_commands.elevator = protected_commands.elevator > 0.0 ?
                    elevator_limit : -elevator_limit;
            }

            if (std::abs(protected_commands.aileron) > aileron_limit) {
                protected_commands.aileron = protected_commands.aileron > 0.0 ?
                    aileron_limit : -aileron_limit;
            }
        }
    }
    
    return protected_commands;
}

// Factory functions

std::unique_ptr<FEPAFDCoordinator> createFEPAFDCoordinator(
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<AutopilotFlightDirector> afd) {
    return std::make_unique<FEPAFDCoordinator>(fep, afd);
}

std::vector<ModeSpecificFEPConfig> createDefaultModeConfigurations() {
    std::vector<ModeSpecificFEPConfig> configs;
    
    // NONE mode (no specific limits)
    ModeSpecificFEPConfig none_config;
    none_config.mode = AutopilotMode::NONE;
    none_config.max_bank_angle_degrees = 60.0;
    none_config.max_pitch_up_degrees = 30.0;
    none_config.max_pitch_down_degrees = -20.0;
    none_config.min_airspeed_knots = 60.0;
    none_config.max_airspeed_knots = 300.0;
    none_config.max_aoa_degrees = 18.0;
    none_config.allow_full_override = true;
    none_config.gradual_intervention = false;
    configs.push_back(none_config);
    
    // ALTITUDE_HOLD mode (conservative limits)
    ModeSpecificFEPConfig alt_hold_config;
    alt_hold_config.mode = AutopilotMode::ALTITUDE_HOLD;
    alt_hold_config.max_bank_angle_degrees = 30.0;
    alt_hold_config.max_pitch_up_degrees = 15.0;
    alt_hold_config.max_pitch_down_degrees = -10.0;
    alt_hold_config.min_airspeed_knots = 80.0;
    alt_hold_config.max_airspeed_knots = 250.0;
    alt_hold_config.max_aoa_degrees = 12.0;
    alt_hold_config.allow_full_override = true;
    alt_hold_config.gradual_intervention = true;
    configs.push_back(alt_hold_config);
    
    // HEADING_HOLD mode
    ModeSpecificFEPConfig hdg_hold_config;
    hdg_hold_config.mode = AutopilotMode::HEADING_HOLD;
    hdg_hold_config.max_bank_angle_degrees = 30.0;
    hdg_hold_config.max_pitch_up_degrees = 15.0;
    hdg_hold_config.max_pitch_down_degrees = -10.0;
    hdg_hold_config.min_airspeed_knots = 80.0;
    hdg_hold_config.max_airspeed_knots = 250.0;
    hdg_hold_config.max_aoa_degrees = 12.0;
    hdg_hold_config.allow_full_override = true;
    hdg_hold_config.gradual_intervention = true;
    configs.push_back(hdg_hold_config);
    
    // CLIMB mode (allow higher pitch)
    ModeSpecificFEPConfig climb_config;
    climb_config.mode = AutopilotMode::CLIMB;
    climb_config.max_bank_angle_degrees = 25.0;
    climb_config.max_pitch_up_degrees = 20.0;
    climb_config.max_pitch_down_degrees = -5.0;
    climb_config.min_airspeed_knots = 80.0;
    climb_config.max_airspeed_knots = 200.0;
    climb_config.max_aoa_degrees = 15.0;
    climb_config.allow_full_override = true;
    climb_config.gradual_intervention = true;
    configs.push_back(climb_config);
    
    // DESCENT mode (allow higher speed)
    ModeSpecificFEPConfig descent_config;
    descent_config.mode = AutopilotMode::DESCENT;
    descent_config.max_bank_angle_degrees = 25.0;
    descent_config.max_pitch_up_degrees = 10.0;
    descent_config.max_pitch_down_degrees = -15.0;
    descent_config.min_airspeed_knots = 90.0;
    descent_config.max_airspeed_knots = 280.0;
    descent_config.max_aoa_degrees = 10.0;
    descent_config.allow_full_override = true;
    descent_config.gradual_intervention = true;
    configs.push_back(descent_config);
    
    // APPROACH mode (tighter limits)
    configs.push_back(createApproachFEPConfiguration());
    
    // GO_AROUND mode (emergency limits)
    configs.push_back(createGoAroundFEPConfiguration());
    
    return configs;
}

ModeSpecificFEPConfig createApproachFEPConfiguration() {
    ModeSpecificFEPConfig approach_config;
    approach_config.mode = AutopilotMode::APPROACH;
    approach_config.max_bank_angle_degrees = 20.0;    // Tighter bank limit for approach
    approach_config.max_pitch_up_degrees = 10.0;      // Limited pitch up for approach
    approach_config.max_pitch_down_degrees = -8.0;    // Limited pitch down for approach
    approach_config.min_airspeed_knots = 65.0;        // Higher minimum speed for approach
    approach_config.max_airspeed_knots = 180.0;       // Lower maximum speed for approach
    approach_config.max_aoa_degrees = 8.0;            // Conservative AoA limit for approach
    approach_config.warning_margin_percent = 20.0;    // Larger warning margin
    approach_config.limiting_margin_percent = 10.0;   // Larger limiting margin
    approach_config.allow_full_override = true;       // Always allow override in approach
    approach_config.gradual_intervention = false;     // Immediate intervention for safety
    approach_config.intervention_time_constant_ms = 200.0; // Fast response
    return approach_config;
}

ModeSpecificFEPConfig createGoAroundFEPConfiguration() {
    ModeSpecificFEPConfig go_around_config;
    go_around_config.mode = AutopilotMode::GO_AROUND;
    go_around_config.max_bank_angle_degrees = 25.0;   // Allow moderate bank for go-around
    go_around_config.max_pitch_up_degrees = 25.0;     // Higher pitch up for go-around climb
    go_around_config.max_pitch_down_degrees = 0.0;    // No pitch down during go-around
    go_around_config.min_airspeed_knots = 70.0;       // Maintain safe speed during go-around
    go_around_config.max_airspeed_knots = 200.0;      // Control speed during emergency
    go_around_config.max_aoa_degrees = 18.0;          // Allow higher AoA for climb performance
    go_around_config.warning_margin_percent = 10.0;   // Smaller warning margin for emergency
    go_around_config.limiting_margin_percent = 5.0;   // Smaller limiting margin for emergency
    go_around_config.allow_full_override = true;      // Critical for emergency situations
    go_around_config.gradual_intervention = false;    // Immediate intervention for emergency
    go_around_config.intervention_time_constant_ms = 100.0; // Very fast response for emergency
    return go_around_config;
}

} // namespace ap
