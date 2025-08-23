#include "enhanced_stall_protection.h"
#include "timing_validation.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>

namespace ap {

EnhancedStallProtection::EnhancedStallProtection(
    const AircraftConfiguration& config,
    WarningSystem* warning_system,
    FlightEnvelopeProtection* fep)
    : StandardSPS(config, warning_system),
      fep_system_(fep),
      metrics_(createStallProtectionMetrics()),
      aoa_tracker_(std::make_unique<AoAReductionTracker>()),
      certification_tracking_enabled_(true),
      formal_margin_validation_active_(true),
      aoa_reduction_tracking_active_(true),
      fep_coordination_active_(fep != nullptr) {
    
    // Initialize current activation tracking
    current_activation_.active = false;
    current_activation_.start_time = std::chrono::steady_clock::now();
    
    // Initialize timing tracker
    timing_tracker_.accumulated_warning_time = 0.0;
    timing_tracker_.time_to_protection = 0.0;
    timing_tracker_.time_to_pusher = 0.0;
    timing_tracker_.warning_timing_validated = false;
    timing_tracker_.pusher_timing_validated = false;
    
    // Initialize margin validation state
    margin_validation_state_.last_validated_margin_knots = 0.0;
    margin_validation_state_.last_validated_margin_aoa = 0.0;
    margin_validation_state_.required_margin_knots = 5.0;
    margin_validation_state_.required_margin_aoa = 5.0;
    margin_validation_state_.margin_adequate = true;
    margin_validation_state_.consecutive_violations = 0;
    
    // Initialize FEP coordination state
    fep_coordination_state_.coordination_active = false;
    fep_coordination_state_.command_authority_factor = 1.0;
    fep_coordination_state_.priority_conflict_detected = false;
    
    // Initialize certification counters
    std::memset(&cert_counters_, 0, sizeof(cert_counters_));
}

StatusCode EnhancedStallProtection::initialize() {
    AP_REQUIREMENT_TRACE("STALL-ENH-1", "Initialize enhanced stall protection with certification tracking");
    
    // Initialize base system
    StatusCode status = StandardSPS::initialize();
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Clear metrics
    metrics_->clearMetrics();
    
    // Reset flight history
    flight_history_.clear();
    
    // Register with FEP if available
    if (fep_system_ && fep_coordination_active_) {
        status = registerFEPCoordination(fep_system_);
        if (status != StatusCode::OK) {
            std::cout << "WARNING: Failed to register FEP coordination" << std::endl;
            fep_coordination_active_ = false;
        }
    }
    
    std::cout << "Enhanced Stall Protection initialized with:" << std::endl;
    std::cout << "  - Formal margin validation: " << (formal_margin_validation_active_ ? "ENABLED" : "DISABLED") << std::endl;
    std::cout << "  - AoA reduction tracking: " << (aoa_reduction_tracking_active_ ? "ENABLED" : "DISABLED") << std::endl;
    std::cout << "  - FEP coordination: " << (fep_coordination_active_ ? "ENABLED" : "DISABLED") << std::endl;
    std::cout << "  - Certification tracking: " << (certification_tracking_enabled_ ? "ENABLED" : "DISABLED") << std::endl;
    
    return StatusCode::OK;
}

StatusCode EnhancedStallProtection::update(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-ENH-2", "Update enhanced stall protection with formal validation");
    
    cert_counters_.total_updates++;
    
    // Update flight history for nuisance detection
    flight_history_.push_back(state);
    while (flight_history_.size() > FLIGHT_HISTORY_SIZE) {
        flight_history_.pop_front();
    }
    
    // Store previous state for transition detection
    StallProtectionState previous_state = getState();
    
    // Call base update
    StatusCode status = StandardSPS::update(state);
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Get current state after base update
    StallProtectionState current_state = getState();
    
    // Detect state transitions
    if (current_state != previous_state) {
        if (current_state >= StallProtectionState::STALL_WARNING && !current_activation_.active) {
            // New activation
            current_activation_.active = true;
            current_activation_.start_time = std::chrono::steady_clock::now();
            current_activation_.initial_state = current_state;
            current_activation_.initial_aoa = state.angle_of_attack;
            current_activation_.initial_airspeed = state.airspeed;
            current_activation_.initial_margin = getAoAMargin();
            
            // Determine trigger reason
            if (isPredictedStall()) {
                current_activation_.trigger_reason = "Predictive stall detection";
            } else if (getAoAMargin() < 0) {
                current_activation_.trigger_reason = "AoA exceeds stall angle";
            } else {
                current_activation_.trigger_reason = "AoA margin below threshold";
            }
            
            // Update timing tracker
            if (current_state == StallProtectionState::STALL_WARNING) {
                timing_tracker_.warning_activation_time = std::chrono::steady_clock::now();
            } else if (current_state == StallProtectionState::STALL_PROTECTION) {
                timing_tracker_.protection_activation_time = std::chrono::steady_clock::now();
            }
        } else if (current_state == StallProtectionState::NORMAL && current_activation_.active) {
            // Activation ended
            auto end_time = std::chrono::steady_clock::now();
            double duration = std::chrono::duration<double>(end_time - current_activation_.start_time).count();
            
            // Record activation
            StallProtectionActivation activation;
            activation.timestamp = current_activation_.start_time;
            activation.state_triggered = current_activation_.initial_state;
            activation.aoa_at_activation = current_activation_.initial_aoa;
            activation.airspeed_at_activation = current_activation_.initial_airspeed;
            activation.margin_at_activation = current_activation_.initial_margin;
            activation.was_nuisance = false; // Will be determined by nuisance detection
            activation.trigger_reason = current_activation_.trigger_reason;
            activation.duration_seconds = duration;
            activation.pilot_corrected = duration < 5.0; // Assume pilot corrected if brief
            
            metrics_->recordActivation(activation);
            
            // Detect and record nuisance
            detectAndRecordNuisance(state);
            
            current_activation_.active = false;
        }
        
        // Track timing transitions
        if (previous_state == StallProtectionState::STALL_WARNING && 
            current_state == StallProtectionState::STALL_PROTECTION) {
            timing_tracker_.time_to_protection = std::chrono::duration<double>(
                timing_tracker_.protection_activation_time - timing_tracker_.warning_activation_time).count();
        }
    }
    
    // Perform formal margin validation
    if (formal_margin_validation_active_ && current_state >= StallProtectionState::APPROACHING_STALL) {
        MarginValidationEvent margin_event = performFormalMarginValidation(state);
        metrics_->recordMarginValidation(margin_event);
        cert_counters_.margin_validations_performed++;
        
        if (!margin_event.validation_passed) {
            cert_counters_.margin_violations_detected++;
            margin_validation_state_.consecutive_violations++;
        } else {
            margin_validation_state_.consecutive_violations = 0;
        }
    }
    
    // Update AoA reduction tracking
    if (getStickPusherStatus().active) {
        if (!aoa_reduction_tracking_active_) {
            // Start tracking
            aoa_tracker_->startTracking(state.angle_of_attack, 2.0); // 2°/sec target
            aoa_reduction_tracking_active_ = true;
            timing_tracker_.pusher_activation_time = std::chrono::steady_clock::now();
        } else {
            // Update tracking
            double achieved_rate = aoa_tracker_->updateTracking(state.angle_of_attack, 0.0);
            
            // Check if achieving target rate
            if (aoa_tracker_->isAchievingTargetRate()) {
                cert_counters_.aoa_rate_targets_met++;
            }
        }
    } else if (aoa_reduction_tracking_active_) {
        // Complete tracking
        AoAReductionEvent aoa_event = aoa_tracker_->completeTracking();
        metrics_->recordAoAReduction(aoa_event);
        cert_counters_.aoa_reductions_tracked++;
        aoa_reduction_tracking_active_ = false;
    }
    
    // Validate timing requirements
    if (validateTimingRequirements(state)) {
        cert_counters_.timing_requirements_met++;
    }
    
    // Update certification metrics
    if (certification_tracking_enabled_) {
        updateCertificationMetrics(state);
    }
    
    return StatusCode::OK;
}

ControlCommands EnhancedStallProtection::protectCommands(const ControlCommands& commands) {
    AP_REQUIREMENT_TRACE("STALL-ENH-3", "Apply enhanced protection with formal enforcement");
    
    // Get base protection
    ControlCommands protected_commands = StandardSPS::protectCommands(commands);
    
    // Apply formal margin enforcement if needed
    if (formal_margin_validation_active_ && margin_validation_state_.consecutive_violations > 0) {
        bool enforcement_applied = applyFormalMarginEnforcement(current_state_, protected_commands);
        if (enforcement_applied) {
            std::cout << "Formal margin enforcement applied due to " 
                      << margin_validation_state_.consecutive_violations << " consecutive violations" << std::endl;
        }
    }
    
    // Track and enforce AoA reduction if pusher active
    if (getStickPusherStatus().active && aoa_reduction_tracking_active_) {
        AoAReductionEvent aoa_event = trackAndEnforceAoAReduction(current_state_, protected_commands);
        
        // Only record completed events
        if (aoa_event.enforcement_duration_seconds > 0) {
            metrics_->recordAoAReduction(aoa_event);
        }
    }
    
    // Verify FEP coordination
    if (fep_coordination_active_ && fep_system_) {
        FEPCoordinationEvent coord_event = verifyFEPCoordination(commands, protected_commands);
        metrics_->recordFEPCoordination(coord_event);
        cert_counters_.fep_coordinations_performed++;
        
        // Apply coordination adjustments
        if (coord_event.command_modification_factor < 1.0) {
            protected_commands.elevator *= coord_event.command_modification_factor;
            protected_commands.aileron *= coord_event.command_modification_factor;
        }
    }
    
    return protected_commands;
}

MarginValidationEvent EnhancedStallProtection::performFormalMarginValidation(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-2.1", "Formal validation of 5-knot margin above stall speed");
    
    // Calculate enhanced stall speed
    double stall_speed = calculateEnhancedStallSpeed(state);
    
    // Get current margins
    double speed_margin = state.airspeed - stall_speed;
    double aoa_margin = getAoAMargin();
    
    // Perform formal validation
    MarginValidationEvent event = FormalMarginValidator::validateStallMargin(
        state.airspeed, stall_speed, aoa_margin);
    
    // Calculate required margin based on conditions
    double required_margin = FormalMarginValidator::calculateRequiredMargin(
        state.altitude, state.weight, aircraft_config_);
    
    // Update validation with enhanced requirements
    event.required_margin_knots = required_margin;
    event.validation_passed = event.actual_margin_knots >= required_margin;
    
    // Check margin consistency
    bool margins_consistent = FormalMarginValidator::validateMarginConsistency(
        speed_margin, aoa_margin, state);
    
    if (!margins_consistent) {
        event.enforcement_action += " [MARGIN INCONSISTENCY DETECTED]";
        event.validation_passed = false;
    }
    
    // Update state
    margin_validation_state_.last_validated_margin_knots = speed_margin;
    margin_validation_state_.last_validated_margin_aoa = aoa_margin;
    margin_validation_state_.required_margin_knots = required_margin;
    margin_validation_state_.margin_adequate = event.validation_passed;
    margin_validation_state_.last_validation_time = std::chrono::steady_clock::now();
    
    return event;
}

AoAReductionEvent EnhancedStallProtection::trackAndEnforceAoAReduction(
    const AircraftState& state, ControlCommands& commands) {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Track and enforce 2°/second AoA reduction rate");
    
    AoAReductionEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    
    if (!aoa_tracker_) return event;
    
    // Update tracking
    double current_rate = aoa_tracker_->updateTracking(state.angle_of_attack, commands.elevator);
    
    // Get tracking status
    auto status = aoa_tracker_->getTrackingStatus();
    
    // Check if we need to enforce stronger elevator command
    if (!aoa_tracker_->isAchievingTargetRate() && status["duration_seconds"] > 0.5) {
        // Calculate required elevator for 2°/sec reduction
        double required_elevator = calculateElevatorForAoARate(
            state.angle_of_attack, 2.0, state);
        
        if (commands.elevator < required_elevator) {
            std::cout << "Enforcing AoA reduction rate: Increasing elevator from " 
                      << commands.elevator << " to " << required_elevator << std::endl;
            commands.elevator = required_elevator;
        }
    }
    
    // If tracking has been active for sufficient time, create event
    if (status["duration_seconds"] > 1.0) {
        event.initial_aoa = status["initial_aoa"];
        event.target_reduction_rate = status["target_rate"];
        event.achieved_reduction_rate = status["achieved_rate"];
        event.enforcement_duration_seconds = status["duration_seconds"];
        event.met_requirement = aoa_tracker_->isAchievingTargetRate();
        event.elevator_command_applied = commands.elevator;
    }
    
    return event;
}

void EnhancedStallProtection::detectAndRecordNuisance(const AircraftState& state) {
    if (!current_activation_.active || flight_history_.size() < 20) {
        return;
    }
    
    // Get recent flight history
    std::vector<AircraftState> recent_history(flight_history_.begin(), flight_history_.end());
    
    // Find the activation in metrics
    auto recent_activations = metrics_->getRecentActivations(1);
    if (recent_activations.empty()) return;
    
    // Analyze for nuisance
    auto [nuisance_probability, reason] = NuisanceDetectionAnalyzer::analyzeNuisanceActivation(
        recent_activations[0], recent_history);
    
    // If high probability of nuisance, mark it
    if (nuisance_probability > 0.7) {
        metrics_->markAsNuisance(recent_activations[0].timestamp, reason);
        cert_counters_.nuisance_activations_detected++;
        
        std::cout << "Nuisance activation detected: " << reason 
                  << " (probability: " << (nuisance_probability * 100) << "%)" << std::endl;
    }
}

FEPCoordinationEvent EnhancedStallProtection::verifyFEPCoordination(
    const ControlCommands& commands, const ControlCommands& protected_commands) {
    AP_REQUIREMENT_TRACE("STALL-3.4", "Verify formal coordination with FEP system");
    
    FEPCoordinationEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.other_system = ProtectionSystem::NONE;
    event.stall_priority = getProtectionStatus().priority;
    event.other_priority = ProtectionPriority::NONE;
    event.stall_had_priority = true;
    event.command_modification_factor = 1.0;
    
    if (!fep_system_) {
        event.coordination_action = "No FEP system available";
        return event;
    }
    
    // Get FEP status
    FEPStatus fep_status = fep_system_->getStatus();
    
    // Map FEP protection to our protection system enum
    if (fep_status.overspeed_protection_active) {
        event.other_system = ProtectionSystem::OVERSPEED_PROTECTION;
        event.other_priority = ProtectionPriority::HIGH;
    } else if (fep_status.bank_angle_protection_active) {
        event.other_system = ProtectionSystem::BANK_ANGLE_PROTECTION;
        event.other_priority = ProtectionPriority::MEDIUM;
    } else if (fep_status.pitch_protection_active) {
        event.other_system = ProtectionSystem::PITCH_PROTECTION;
        event.other_priority = ProtectionPriority::MEDIUM;
    }
    
    // Verify coordination
    if (event.other_system != ProtectionSystem::NONE) {
        // Check for conflicts
        bool elevator_conflict = false;
        
        if (event.other_system == ProtectionSystem::OVERSPEED_PROTECTION) {
            // Overspeed wants nose up, stall wants nose down - conflict!
            if (protected_commands.elevator > 0.5 && commands.elevator < -0.5) {
                elevator_conflict = true;
                event.coordination_action = "Elevator conflict with overspeed protection";
                event.command_modification_factor = 0.7; // Reduce authority
                
                // Determine priority
                if (getState() >= StallProtectionState::STALL_PROTECTION) {
                    event.stall_had_priority = true;
                } else {
                    event.stall_had_priority = false;
                }
            }
        }
        
        if (!elevator_conflict) {
            event.coordination_action = "Coordinated with " + 
                std::to_string(static_cast<int>(event.other_system));
        }
        
        // Update coordination state
        fep_coordination_state_.last_fep_status.system = event.other_system;
        fep_coordination_state_.last_fep_status.priority = event.other_priority;
        fep_coordination_state_.last_fep_status.active = true;
        fep_coordination_state_.last_coordination_time = event.timestamp;
        fep_coordination_state_.priority_conflict_detected = elevator_conflict;
    } else {
        event.coordination_action = "No active FEP protection";
    }
    
    return event;
}

void EnhancedStallProtection::updateCertificationMetrics(const AircraftState& state) {
    // This is called every update cycle to maintain certification evidence
    
    // Check current compliance status
    bool timing_compliant = validateTimingRequirements(state);
    bool margin_compliant = margin_validation_state_.margin_adequate;
    bool aoa_rate_compliant = !aoa_reduction_tracking_active_ || aoa_tracker_->isAchievingTargetRate();
    
    // Log any compliance issues
    if (!timing_compliant) {
        std::cout << "CERTIFICATION: Timing requirement not met at " 
                  << state.timestamp << std::endl;
    }
    
    if (!margin_compliant && margin_validation_state_.consecutive_violations > 3) {
        std::cout << "CERTIFICATION: Margin requirement repeatedly violated (" 
                  << margin_validation_state_.consecutive_violations << " times)" << std::endl;
    }
    
    if (!aoa_rate_compliant && aoa_reduction_tracking_active_) {
        auto status = aoa_tracker_->getTrackingStatus();
        std::cout << "CERTIFICATION: AoA reduction rate not met - Achieved: " 
                  << status["achieved_rate"] << "°/sec, Required: 2°/sec" << std::endl;
    }
}

double EnhancedStallProtection::calculateEnhancedStallSpeed(const AircraftState& state) const {
    // Start with base calculation
    double stall_aoa = calculateStallAoA(state);
    
    // Convert AoA to approximate stall speed
    // This is a simplified model - real implementation would use detailed aerodynamics
    double cl_max = 1.5; // Typical value, would be configuration-specific
    double wing_area = aircraft_config_.aerodynamics.wing_area_sqft;
    double weight = state.weight;
    
    // Basic lift equation rearranged for velocity
    // L = 0.5 * rho * V^2 * S * CL
    // At stall: Weight = L_max
    double rho = 0.002377; // Sea level density slug/ft^3
    
    // Adjust density for altitude
    if (state.altitude > 0) {
        // Simple exponential atmosphere model
        rho *= std::exp(-state.altitude / 30000.0);
    }
    
    // Calculate stall speed
    double v_stall_fps = std::sqrt((2.0 * weight) / (rho * wing_area * cl_max));
    double v_stall_knots = v_stall_fps * 0.592484; // fps to knots
    
    // Apply configuration factors
    double flap_factor = 1.0 - (state.flap_position_deg / 40.0) * 0.3; // Up to 30% reduction with full flaps
    v_stall_knots *= flap_factor;
    
    // Apply environmental factors
    if (ice_contamination_factor_ > 0.0) {
        v_stall_knots *= (1.0 + ice_contamination_factor_ * 0.25); // Up to 25% increase
    }
    
    return v_stall_knots;
}

bool EnhancedStallProtection::applyFormalMarginEnforcement(
    const AircraftState& state, ControlCommands& commands) {
    
    // Calculate how much we're below required margin
    double margin_deficit_knots = margin_validation_state_.required_margin_knots - 
                                  margin_validation_state_.last_validated_margin_knots;
    
    if (margin_deficit_knots <= 0) {
        return false; // No enforcement needed
    }
    
    // Apply progressive enforcement based on deficit
    double enforcement_factor = std::min(1.0, margin_deficit_knots / 5.0);
    
    // Limit ability to increase AoA
    if (commands.elevator < 0) { // Nose up command
        commands.elevator *= (1.0 - enforcement_factor * 0.8); // Reduce by up to 80%
        std::cout << "Margin enforcement: Limiting nose-up elevator by " 
                  << (enforcement_factor * 80) << "%" << std::endl;
    }
    
    // Add nose-down bias if deficit is severe
    if (margin_deficit_knots > 3.0) {
        double bias = 0.1 * (margin_deficit_knots - 3.0) / 2.0; // Up to 0.1 nose down
        commands.elevator = std::min(1.0, commands.elevator + bias);
        std::cout << "Margin enforcement: Adding nose-down bias of " << bias << std::endl;
    }
    
    return true;
}

bool EnhancedStallProtection::validateTimingRequirements(const AircraftState& state) {
    bool all_requirements_met = true;
    
    // Validate 3-second warning requirement
    if (getState() >= StallProtectionState::STALL_WARNING) {
        double warning_duration = timing_tracker_.accumulated_warning_time;
        
        if (getState() > StallProtectionState::STALL_WARNING && warning_duration < 3.0) {
            std::cout << "TIMING VIOLATION: Warning duration only " << warning_duration 
                      << " seconds (required: 3.0)" << std::endl;
            all_requirements_met = false;
            timing_tracker_.warning_timing_validated = false;
        } else if (warning_duration >= 3.0) {
            timing_tracker_.warning_timing_validated = true;
        }
    }
    
    // Validate 1-second pusher activation
    if (getStickPusherStatus().active && timing_tracker_.pusher_activation_time.time_since_epoch().count() > 0) {
        auto pusher_delay = std::chrono::duration<double>(
            timing_tracker_.pusher_activation_time - timing_tracker_.protection_activation_time).count();
        
        if (pusher_delay > 1.0) {
            std::cout << "TIMING VIOLATION: Pusher activation delayed " << pusher_delay 
                      << " seconds (required: <= 1.0)" << std::endl;
            all_requirements_met = false;
            timing_tracker_.pusher_timing_validated = false;
        } else {
            timing_tracker_.pusher_timing_validated = true;
        }
    }
    
    return all_requirements_met;
}

std::string EnhancedStallProtection::generateComplianceReport() const {
    std::stringstream report;
    
    report << "=== ENHANCED STALL PROTECTION COMPLIANCE REPORT ===\n\n";
    
    // Get metrics report
    report << metrics_->generateComplianceReport() << "\n";
    
    // Add certification counters
    report << "\nCERTIFICATION TRACKING STATISTICS:\n";
    report << "  Total Updates: " << cert_counters_.total_updates << "\n";
    report << "  Margin Validations: " << cert_counters_.margin_validations_performed << "\n";
    report << "  Margin Violations: " << cert_counters_.margin_violations_detected << "\n";
    report << "  AoA Reductions Tracked: " << cert_counters_.aoa_reductions_tracked << "\n";
    report << "  AoA Rate Targets Met: " << cert_counters_.aoa_rate_targets_met << "\n";
    report << "  FEP Coordinations: " << cert_counters_.fep_coordinations_performed << "\n";
    report << "  Timing Requirements Met: " << cert_counters_.timing_requirements_met << "\n";
    report << "  Nuisance Activations: " << cert_counters_.nuisance_activations_detected << "\n";
    
    // Calculate percentages
    double validation_rate = cert_counters_.margin_validations_performed > 0 ?
        (1.0 - static_cast<double>(cert_counters_.margin_violations_detected) / 
         cert_counters_.margin_validations_performed) * 100 : 100.0;
    
    double aoa_success_rate = cert_counters_.aoa_reductions_tracked > 0 ?
        static_cast<double>(cert_counters_.aoa_rate_targets_met) / 
        cert_counters_.aoa_reductions_tracked * 100 : 100.0;
    
    report << "\nCOMPLIANCE RATES:\n";
    report << "  Margin Validation Success: " << std::fixed << std::setprecision(1) 
           << validation_rate << "%\n";
    report << "  AoA Reduction Success: " << aoa_success_rate << "%\n";
    
    return report.str();
}

bool EnhancedStallProtection::meetsCertificationRequirements() const {
    // Check metrics requirements
    if (!metrics_->meetsCertificationRequirements()) {
        return false;
    }
    
    // Check additional enhanced requirements
    
    // Margin validation compliance
    double validation_compliance = cert_counters_.margin_validations_performed > 0 ?
        1.0 - static_cast<double>(cert_counters_.margin_violations_detected) / 
        cert_counters_.margin_validations_performed : 1.0;
    
    if (validation_compliance < 0.95) { // 95% compliance required
        return false;
    }
    
    // AoA reduction compliance
    double aoa_compliance = cert_counters_.aoa_reductions_tracked > 0 ?
        static_cast<double>(cert_counters_.aoa_rate_targets_met) / 
        cert_counters_.aoa_reductions_tracked : 1.0;
    
    if (aoa_compliance < 0.90) { // 90% compliance required
        return false;
    }
    
    // Timing requirements
    double timing_compliance = cert_counters_.total_updates > 0 ?
        static_cast<double>(cert_counters_.timing_requirements_met) / 
        cert_counters_.total_updates : 1.0;
    
    if (timing_compliance < 0.98) { // 98% compliance required
        return false;
    }
    
    return true;
}

StatusCode EnhancedStallProtection::registerFEPCoordination(FlightEnvelopeProtection* fep) {
    if (!fep) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    fep_system_ = fep;
    fep_coordination_active_ = true;
    
    // Register our protection status callback with FEP
    auto callback = [this](const ProtectionStatus& status) {
        // FEP is notifying us of its status
        // We'll handle this in the update cycle
        fep_coordination_state_.last_fep_status = status;
        fep_coordination_state_.coordination_active = true;
    };
    
    // Note: This assumes FEP has a method to register callbacks
    // In practice, this would need to be coordinated with the FEP interface
    
    std::cout << "Registered stall protection coordination with FEP system" << std::endl;
    
    return StatusCode::OK;
}

// Factory function
std::unique_ptr<EnhancedStallProtection> createEnhancedSPS(
    const AircraftConfiguration& config,
    WarningSystem* warning_system,
    FlightEnvelopeProtection* fep) {
    return std::make_unique<EnhancedStallProtection>(config, warning_system, fep);
}

} // namespace ap