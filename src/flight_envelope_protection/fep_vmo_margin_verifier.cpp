#include "fep_vmo_margin_verifier.h"
#include "flight_envelope_protection.h"
#include "logger.h"
#include "certification.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <algorithm>

namespace ap {

FEPVMOMarginVerifier::FEPVMOMarginVerifier(const AircraftConfiguration& config)
    : aircraft_config_(config),
      vmo_speed_(config.envelope_limits.max_operating_speed),
      vmo_margin_requirement_(REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS),
      current_margin_setting_(config.envelope_limits.vmo_overspeed_margin_knots),
      verification_active_(false),
      dal_a_certified_(false),
      margin_configuration_valid_(false),
      protection_engagement_active_(false),
      protection_engagement_margin_verified_(false),
      total_verifications_(0),
      margin_violations_count_(0),
      false_positives_(0),
      false_negatives_(0),
      verification_window_size_(500) {}

StatusCode FEPVMOMarginVerifier::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    verification_active_ = false;
    dal_a_certified_ = false;
    protection_engagement_active_ = false;
    protection_engagement_margin_verified_ = false;
    margin_configuration_valid_ = isMarginConfigurationValid(
        vmo_speed_, current_margin_setting_);
    
    // Clear verification history
    verification_history_.clear();
    margin_violations_.clear();
    intervention_events_.clear();
    
    // Reset metrics
    total_verifications_ = 0;
    margin_violations_count_ = 0;
    false_positives_ = 0;
    false_negatives_ = 0;

    if (!margin_configuration_valid_) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Invalid VMO protection configuration. The configured margin must be at least " +
                     std::to_string(vmo_margin_requirement_) +
                     " knots and below the configured VMO.");
        return StatusCode::INVALID_CONFIGURATION;
    }
    
    // Initialize verification state
    verification_active_ = true;
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "FEP VMO Margin Verifier initialized with required margin " +
                std::to_string(vmo_margin_requirement_) + " knots and VMO " +
                std::to_string(vmo_speed_) + " knots");
    
    return StatusCode::OK;
}

VMOVerificationResult FEPVMOMarginVerifier::verifyVMOProtection(
    const AircraftState& state,
    const ControlCommands& original_commands,
    const ControlCommands& protected_commands) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    VMOVerificationResult result;
    result.timestamp = std::chrono::steady_clock::now();
    result.current_airspeed = state.airspeed;
    result.vmo = vmo_speed_;
    result.required_margin = std::max(vmo_margin_requirement_, current_margin_setting_);
    result.configured_margin = current_margin_setting_;
    result.protection_threshold = vmo_speed_ - current_margin_setting_;
    result.margin_configuration_valid = margin_configuration_valid_;
    
    if (!verification_active_) {
        result.is_valid = false;
        result.verification_errors.push_back("VMO verification not active");
        return result;
    }
    
    total_verifications_++;

    if (!margin_configuration_valid_) {
        result.is_valid = false;
        result.verification_errors.push_back("VMO margin configuration does not meet the required aircraft margin");
        result.meets_requirement = false;
        addToHistory(result);
        result.effectiveness = analyzeProtectionEffectiveness();
        dal_a_certified_ = false;
        return result;
    }

    if (!std::isfinite(state.airspeed) || state.airspeed < 0.0) {
        result.is_valid = false;
        result.verification_errors.push_back("Airspeed is invalid for VMO margin verification");
        result.meets_requirement = false;
        addToHistory(result);
        result.effectiveness = analyzeProtectionEffectiveness();
        dal_a_certified_ = false;
        protection_engagement_active_ = false;
        protection_engagement_margin_verified_ = false;
        return result;
    }

    result.actual_margin = vmo_speed_ - state.airspeed;
    
    // Check if we're in the protection zone
    bool in_protection_zone = (state.airspeed >= result.protection_threshold);
    result.protection_active = in_protection_zone;
    result.meets_requirement = true;
    result.protection_applied = isProtectionApplied(original_commands, protected_commands);
    
    // Verify margin implementation
    if (in_protection_zone) {
        // Verify nose up command was generated
        if (result.protection_applied) {
            result.nose_up_command_magnitude = calculateNoseUpCommand(
                original_commands, protected_commands);
        }

        const bool new_engagement = !protection_engagement_active_;
        const double margin_tolerance = 1e-6;
        if (new_engagement) {
            protection_engagement_margin_verified_ = result.protection_applied &&
                result.actual_margin + margin_tolerance >= current_margin_setting_;
        }
        result.trigger_margin_verified = result.protection_applied &&
            protection_engagement_margin_verified_;
        result.meets_requirement = result.protection_applied &&
            result.actual_margin >= 0.0 && result.trigger_margin_verified;

        if (!result.protection_applied) {
            result.is_valid = false;
            false_negatives_++;
            result.verification_errors.push_back(
                "Protection was not applied at the configured VMO threshold");
        } else if (!result.trigger_margin_verified) {
            result.is_valid = false;
            result.verification_errors.push_back(
                "Protection began after the configured VMO margin was lost");
            if (new_engagement) {
                false_negatives_++;
            }
        }

        if (result.actual_margin < 0.0) {
            margin_violations_count_++;
            
            MarginViolation violation;
            violation.timestamp = result.timestamp;
            violation.airspeed = state.airspeed;
            violation.vmo_exceedance = state.airspeed - vmo_speed_;
            violation.required_margin_shortfall = 0.0;
            violation.protection_active = result.protection_applied;
            violation.state = state;
            violation.commands = protected_commands;
            
            if (margin_violations_.size() >= verification_window_size_) {
                margin_violations_.erase(margin_violations_.begin());
            }
            margin_violations_.push_back(violation);
            
            result.is_valid = false;
            result.verification_errors.push_back("VMO exceeded despite protection");
            
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "VMO margin violation: Airspeed " + std::to_string(state.airspeed) +
                         " exceeds VMO " + std::to_string(vmo_speed_));
        } else if (!result.protection_applied ||
                   (new_engagement && !result.trigger_margin_verified)) {
            margin_violations_count_++;

            MarginViolation violation;
            violation.timestamp = result.timestamp;
            violation.airspeed = state.airspeed;
            violation.vmo_exceedance = 0.0;
            violation.required_margin_shortfall = std::max(
                0.0, current_margin_setting_ - result.actual_margin);
            violation.protection_active = result.protection_applied;
            violation.state = state;
            violation.commands = protected_commands;
            if (margin_violations_.size() >= verification_window_size_) {
                margin_violations_.erase(margin_violations_.begin());
            }
            margin_violations_.push_back(violation);
        }
        
        // Record intervention event
        if (result.protection_applied) {
            InterventionEvent event;
            event.timestamp = result.timestamp;
            event.trigger_airspeed = state.airspeed;
            event.margin_at_trigger = result.actual_margin;
            event.elevator_command = protected_commands.elevator;
            event.nose_up_magnitude = result.nose_up_command_magnitude;
            event.intervention_success = result.meets_requirement;
            
            if (intervention_events_.size() >= verification_window_size_) {
                intervention_events_.erase(intervention_events_.begin());
            }
            intervention_events_.push_back(event);
        }

        protection_engagement_active_ = result.protection_applied;
        if (!result.protection_applied) {
            protection_engagement_margin_verified_ = false;
        }
    }
    
    // Check for false positives (protection when not needed)
    if (!in_protection_zone && result.protection_applied) {
        false_positives_++;
        result.is_valid = false;
        result.verification_errors.push_back("False positive: Protection applied below threshold");
        result.meets_requirement = false;
        protection_engagement_active_ = false;
        protection_engagement_margin_verified_ = false;
        dal_a_certified_ = false;
    } else if (!in_protection_zone) {
        protection_engagement_active_ = false;
        protection_engagement_margin_verified_ = false;
    }

    if (!result.meets_requirement) {
        dal_a_certified_ = false;
    }
    
    // Add to verification history
    addToHistory(result);
    
    // Perform effectiveness analysis
    result.effectiveness = analyzeProtectionEffectiveness();
    
    return result;
}

bool FEPVMOMarginVerifier::verifyMarginConfiguration(double configured_margin) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    current_margin_setting_ = configured_margin;
    margin_configuration_valid_ = isMarginConfigurationValid(vmo_speed_, configured_margin);
    protection_engagement_active_ = false;
    protection_engagement_margin_verified_ = false;
    dal_a_certified_ = false;
    
    bool meets_requirement = margin_configuration_valid_;
    
    if (!meets_requirement) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "VMO margin configuration " + std::to_string(configured_margin) +
                     " knots does not meet " + std::to_string(vmo_margin_requirement_) +
                     " knot requirement");
    }
    
    return meets_requirement;
}

void FEPVMOMarginVerifier::setVMO(double vmo_knots) {
    std::lock_guard<std::mutex> lock(mutex_);
    vmo_speed_ = vmo_knots;
    aircraft_config_.envelope_limits.max_operating_speed = vmo_knots;
    margin_configuration_valid_ = isMarginConfigurationValid(vmo_speed_, current_margin_setting_);
    protection_engagement_active_ = false;
    protection_engagement_margin_verified_ = false;
    dal_a_certified_ = false;
}

void FEPVMOMarginVerifier::setMarginRequirement(double margin_knots) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!std::isfinite(margin_knots) ||
        margin_knots < REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "VMO margin requirement cannot be lower than " +
                     std::to_string(REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS) + " knots");
        return;
    }

    vmo_margin_requirement_ = margin_knots;
    margin_configuration_valid_ = isMarginConfigurationValid(vmo_speed_, current_margin_setting_);
    protection_engagement_active_ = false;
    protection_engagement_margin_verified_ = false;
    dal_a_certified_ = false;
}

bool FEPVMOMarginVerifier::isMarginConfigurationValid(
    double vmo_knots,
    double margin_knots) const {
    return std::isfinite(vmo_knots) && std::isfinite(margin_knots) &&
        std::isfinite(vmo_margin_requirement_) &&
        vmo_knots > 0.0 && margin_knots >= vmo_margin_requirement_ &&
        margin_knots < vmo_knots;
}

double FEPVMOMarginVerifier::calculateNoseUpCommand(
    const ControlCommands& original,
    const ControlCommands& protected_cmds) {

    // Calculate the nose up component of the protection
    double elevator_delta = protected_cmds.elevator - original.elevator;

    // Negative elevator delta indicates nose up command
    double nose_up_magnitude = 0.0;
    if (elevator_delta < 0.0) {
        nose_up_magnitude = -elevator_delta;
    }

    return nose_up_magnitude;
}

bool FEPVMOMarginVerifier::isProtectionApplied(
    const ControlCommands& original,
    const ControlCommands& protected_cmds) {

    const double threshold = 0.01;  // 1% command difference threshold

    // A lower elevator command is nose up in this control convention.
    if (protected_cmds.elevator < original.elevator - threshold) {
        return true;
    }

    // A lower throttle command is a valid supporting overspeed action.
    if (protected_cmds.throttle < original.throttle - threshold) {
        return true;
    }

    return false;
}

void FEPVMOMarginVerifier::addToHistory(const VMOVerificationResult& result) {
    verification_history_.push_back(result);
    
    // Maintain history size limit
    if (verification_history_.size() > verification_window_size_) {
        verification_history_.pop_front();
    }
}

ProtectionEffectiveness FEPVMOMarginVerifier::analyzeProtectionEffectiveness() const {
    ProtectionEffectiveness effectiveness;
    
    if (intervention_events_.empty()) {
        return effectiveness;
    }
    
    // Analyze intervention events
    size_t successful_interventions = 0;
    double total_response_time = 0.0;
    double total_deceleration = 0.0;
    
    for (const auto& event : intervention_events_) {
        if (event.intervention_success) {
            successful_interventions++;
        }
        
        // Calculate effectiveness metrics
        // (In practice, would track airspeed trend after intervention)
        total_response_time += 0.2;  // Placeholder - would measure actual response
        total_deceleration += event.nose_up_magnitude * 2.0;  // Simplified model
    }
    
    effectiveness.intervention_success_rate = 
        static_cast<double>(successful_interventions) / intervention_events_.size();
    
    effectiveness.average_response_time = total_response_time / intervention_events_.size();
    effectiveness.average_deceleration_rate = total_deceleration / intervention_events_.size();
    
    // Margin maintenance analysis
    size_t margin_maintained = 0;
    for (const auto& result : verification_history_) {
        if (result.protection_active && result.meets_requirement) {
            margin_maintained++;
        }
    }
    
    size_t protection_instances = std::count_if(
        verification_history_.begin(), verification_history_.end(),
        [](const auto& r) { return r.protection_active; });
    
    effectiveness.margin_maintenance_rate = protection_instances > 0 ?
        static_cast<double>(margin_maintained) / protection_instances : 1.0;
    
    return effectiveness;
}

bool FEPVMOMarginVerifier::generateCertificationReport(const std::string& filepath) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::ofstream report(filepath);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Failed to open VMO certification report file: " + filepath);
        return false;
    }
    
    report << "FEP VMO Margin Implementation Certification Report\n";
    report << "=================================================\n\n";
    report << "Generated: " << getCurrentTimestamp() << "\n\n";
    
    report << "DO-178C Section 4.2 VMO Protection Compliance\n";
    report << "--------------------------------------------\n";
    report << "VMO Speed: " << vmo_speed_ << " knots\n";
    report << "Required Margin: " << vmo_margin_requirement_ << " knots\n";
    report << "Configured Margin: " << current_margin_setting_ << " knots\n";
    report << "Protection Threshold: " << (vmo_speed_ - current_margin_setting_) << " knots\n";
    report << "DAL Level: A (Catastrophic)\n";
    report << "Certification Status: " << (dal_a_certified_ ? "CERTIFIED" : "NOT CERTIFIED") << "\n\n";
    
    report << "Verification Summary\n";
    report << "-------------------\n";
    report << "Total Verifications: " << total_verifications_ << "\n";
    report << "Margin Violations: " << margin_violations_count_ << "\n";
    report << "False Positives: " << false_positives_ << "\n";
    report << "False Negatives: " << false_negatives_ << "\n";
    double error_rate = total_verifications_ > 0 ? 
        100.0 * (margin_violations_count_ + false_positives_ + false_negatives_) / total_verifications_ : 0.0;
    report << "Total Error Rate: " << std::fixed << std::setprecision(2) << error_rate << "%\n\n";
    
    // Protection effectiveness
    ProtectionEffectiveness effectiveness = analyzeProtectionEffectiveness();
    report << "Protection Effectiveness Analysis\n";
    report << "--------------------------------\n";
    report << "Intervention Success Rate: " << (effectiveness.intervention_success_rate * 100.0) << "%\n";
    report << "Average Response Time: " << effectiveness.average_response_time << " seconds\n";
    report << "Average Deceleration Rate: " << effectiveness.average_deceleration_rate << " knots/second\n";
    report << "Margin Maintenance Rate: " << (effectiveness.margin_maintenance_rate * 100.0) << "%\n\n";
    
    // Intervention details
    if (!intervention_events_.empty()) {
        report << "Intervention Event Details (Last 10)\n";
        report << "-----------------------------------\n";
        size_t start = intervention_events_.size() > 10 ? intervention_events_.size() - 10 : 0;
        for (size_t i = start; i < intervention_events_.size(); ++i) {
            const auto& event = intervention_events_[i];
            report << "Event " << (i - start + 1) << ":\n";
            report << "  Trigger Airspeed: " << event.trigger_airspeed << " knots\n";
            report << "  Margin at Trigger: " << event.margin_at_trigger << " knots\n";
            report << "  Nose-up Command: " << event.nose_up_magnitude << "\n";
            report << "  Success: " << (event.intervention_success ? "Yes" : "No") << "\n\n";
        }
    }
    
    // Violation details
    if (!margin_violations_.empty()) {
        report << "Margin Violation Details\n";
        report << "-----------------------\n";
        for (const auto& violation : margin_violations_) {
            report << "Violation at " << formatTimestamp(violation.timestamp) << ":\n";
            report << "  Airspeed: " << violation.airspeed << " knots\n";
            report << "  VMO Exceedance: " << violation.vmo_exceedance << " knots\n";
            report << "  Required Margin Shortfall: " << violation.required_margin_shortfall << " knots\n";
            report << "  Protection Active: " << (violation.protection_active ? "Yes" : "No") << "\n\n";
        }
    }
    
    // Certification evidence
    report << "Certification Evidence\n";
    report << "---------------------\n";
    report << "1. VMO margin configuration verified: " 
           << (margin_configuration_valid_ ? "PASS" : "FAIL") << "\n";
    const bool trigger_margin_proven = std::any_of(
        intervention_events_.begin(), intervention_events_.end(),
        [this](const auto& event) {
            return event.intervention_success &&
                   event.margin_at_trigger >= current_margin_setting_;
        });
    report << "2. Required margin observed at a successful intervention: "
           << (trigger_margin_proven ? "PASS" : "FAIL") << "\n";
    report << "3. Protective command observed: "
           << (trigger_margin_proven ? "PASS" : "FAIL") << "\n";
    report << "4. Protection response met the configured threshold: "
           << (margin_violations_count_ == 0 && false_negatives_ == 0 && false_positives_ == 0 ? "PASS" : "FAIL") << "\n";
    report << "5. No VMO or configured margin violations recorded: "
           << (margin_violations_count_ == 0 ? "PASS" : "FAIL") << "\n\n";
    
    report << "Certification Conclusion\n";
    report << "-----------------------\n";
    bool margin_proven = margin_configuration_valid_ && trigger_margin_proven &&
                    (margin_violations_count_ == 0) &&
                    (effectiveness.intervention_success_rate >= 0.99) &&
                    (false_negatives_ == 0) &&
                    (false_positives_ == 0);
    
    if (margin_proven) {
        report << "PASS: Runtime evidence confirms the required VMO margin and protection response\n";
    } else {
        report << "FAIL: Runtime evidence does not prove the required VMO margin and protection response\n";
        report << "Issues identified:\n";
        if (!margin_configuration_valid_) {
            report << "  - Configured margin does not meet the aircraft requirement\n";
        }
        if (margin_violations_count_ > 0) {
            report << "  - Required margin was missed during protection\n";
        }
        if (effectiveness.intervention_success_rate < 0.99) {
            report << "  - Intervention success rate below 99 percent\n";
        }
        if (false_negatives_ > 0) {
            report << "  - Protection failed to activate when required\n";
        }
        if (!trigger_margin_proven) {
            report << "  - No successful intervention proved the required trigger margin\n";
        }
    }
    
    report.close();
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "VMO margin certification report generated: " + filepath);
    
    return true;
}

std::string FEPVMOMarginVerifier::getCurrentTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::string FEPVMOMarginVerifier::formatTimestamp(
    const std::chrono::steady_clock::time_point& tp) {
    auto now_steady = std::chrono::steady_clock::now();
    auto now_system = std::chrono::system_clock::now();
    auto duration = tp - now_steady;
    auto system_tp = now_system + std::chrono::duration_cast<std::chrono::microseconds>(duration);

    auto time_t = std::chrono::system_clock::to_time_t(system_tp);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%H:%M:%S");
    return ss.str();
}

} // namespace ap
