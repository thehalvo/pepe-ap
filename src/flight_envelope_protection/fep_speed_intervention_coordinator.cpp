#include "fep_speed_intervention_coordinator.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace ap {

FEPSpeedInterventionCoordinator::FEPSpeedInterventionCoordinator(
    FlightEnvelopeProtection* fep,
    std::shared_ptr<SpeedInterventionSystem> speed_system,
    std::shared_ptr<SpeedInterventionAutopilotIntegration> ap_integration)
    : fep_(fep),
      speed_system_(speed_system),
      ap_integration_(ap_integration),
      enabled_(false),
      protection_active_(false),
      time_in_protection_(0.0),
      overspeed_margin_(10.0),  // Default 10 knot margin
      underspeed_margin_(5.0),   // Default 5 knot margin
      total_activations_(0),
      overspeed_interventions_(0),
      underspeed_interventions_(0),
      timing_violations_(0),
      total_intervention_time_(0.0),
      max_intervention_time_(0.0) {
    
    protection_status_ = ProtectionStatusData{};
    last_trigger_ = SpeedInterventionTrigger{};
}

StatusCode FEPSpeedInterventionCoordinator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Register with FEP for protection coordination
    if (fep_) {
        fep_->registerCoordinationCallback(
            [this](const ProtectionStatus& status) {
                // Handle FEP protection status changes
                if (status.system == ProtectionSystem::OVERSPEED_PROTECTION ||
                    status.system == ProtectionSystem::UNDERSPEED_PROTECTION) {
                    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                                "FEP speed protection status: active=" +
                                std::string(status.active ? "true" : "false") +
                                ", priority=" + std::to_string(static_cast<int>(status.priority)));
                }
            });
    }
    
    // Reset state
    protection_active_ = false;
    time_in_protection_ = 0.0;
    protection_status_ = ProtectionStatusData{};
    last_trigger_ = SpeedInterventionTrigger{};
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "FEP Speed Intervention Coordinator initialized, DAL A");
    
    return StatusCode::OK;
}

StatusCode FEPSpeedInterventionCoordinator::update(const AircraftState& state, double dt) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!enabled_) {
        return StatusCode::OK;
    }
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Check intervention requirements
    SpeedInterventionTrigger trigger = checkInterventionRequired(state);
    last_trigger_ = trigger;
    
    // Handle protection state transitions
    if (!protection_active_ && (trigger.overspeed_exceeded || trigger.underspeed_exceeded)) {
        // Activate protection
        auto status = activateSpeedProtection(trigger);
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "Failed to activate speed protection");
            return status;
        }
    } else if (protection_active_ && checkRecoveryConditions(state)) {
        // Deactivate protection
        auto status = deactivateSpeedProtection();
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "Failed to deactivate speed protection");
            return status;
        }
    }
    
    // Update protection timer
    if (protection_active_) {
        updateProtectionTimer(dt);
    }
    
    // Validate timing requirements (200ms max)
    if (!validateTimingRequirements(start_time)) {
        timing_violations_++;
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                       "FEP speed intervention timing violation");
    }
    
    return StatusCode::OK;
}

SpeedInterventionTrigger FEPSpeedInterventionCoordinator::checkInterventionRequired(
    const AircraftState& state) const {
    
    SpeedInterventionTrigger trigger;
    
    // Calculate current speed limits
    SpeedLimitsData limits = calculateSpeedLimits(state);
    
    // Set trigger values
    trigger.current_speed = state.airspeed;
    trigger.vmo = limits.vmo;
    trigger.mmo_equivalent = limits.mmo_ias;
    trigger.vstall_warning = limits.vstall_warning;
    trigger.vmin_operating = limits.vmin_operating;
    
    // Check overspeed conditions
    Knots effective_vmo = std::min(limits.vmo, limits.mmo_ias);
    trigger.overspeed_approaching = (state.airspeed > effective_vmo - overspeed_margin_);
    trigger.overspeed_exceeded = (state.airspeed > effective_vmo);
    
    // Check underspeed conditions
    trigger.underspeed_approaching = (state.airspeed < limits.vstall_warning + underspeed_margin_);
    trigger.underspeed_exceeded = (state.airspeed < limits.vmin_operating);
    
    // Calculate margin to nearest limit
    double overspeed_margin = effective_vmo - state.airspeed;
    double underspeed_margin = state.airspeed - limits.vstall_warning;
    trigger.margin_to_limit = std::min(overspeed_margin, underspeed_margin);
    
    return trigger;
}

StatusCode FEPSpeedInterventionCoordinator::activateSpeedProtection(
    const SpeedInterventionTrigger& trigger) {
    
    if (protection_active_) {
        return StatusCode::OK; // Already active
    }
    
    // Determine protection type and target
    SpeedInterventionMode mode = SpeedInterventionMode::SPEED_PROTECTION;
    Knots target_speed = determineProtectionTargetSpeed(trigger);
    std::string reason;
    
    if (trigger.overspeed_exceeded) {
        reason = "Overspeed protection - VMO/MMO exceeded";
        overspeed_interventions_++;
    } else if (trigger.underspeed_exceeded) {
        reason = "Underspeed protection - Minimum speed exceeded";
        underspeed_interventions_++;
    }
    
    // Activate speed intervention
    if (speed_system_) {
        speed_system_->setEnabled(true);
        auto status = speed_system_->setMode(mode, target_speed);
        if (status != StatusCode::OK) {
            return status;
        }
    }
    
    // Activate autopilot integration
    if (ap_integration_) {
        ap_integration_->enableSpeedMode(SpeedAutopilotMode::SPEED_PROTECTION, target_speed);
    }
    
    // Update status
    protection_active_ = true;
    protection_start_time_ = std::chrono::steady_clock::now();
    time_in_protection_ = 0.0;
    
    protection_status_.active = true;
    protection_status_.intervention_mode = mode;
    protection_status_.target_speed = target_speed;
    protection_status_.current_speed = trigger.current_speed;
    protection_status_.protection_reason = reason;
    protection_status_.activation_time = protection_start_time_;
    
    total_activations_++;
    
    // Log event
    logProtectionEvent("ACTIVATION", reason);
    
    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                   "Speed protection activated: " + reason +
                   ", Target speed: " + std::to_string(target_speed));
    
    return StatusCode::OK;
}

StatusCode FEPSpeedInterventionCoordinator::deactivateSpeedProtection() {
    if (!protection_active_) {
        return StatusCode::OK; // Already inactive
    }
    
    // Deactivate speed intervention
    if (speed_system_) {
        speed_system_->setMode(SpeedInterventionMode::INACTIVE);
    }
    
    // Deactivate autopilot integration
    if (ap_integration_) {
        ap_integration_->disableSpeedMode();
    }
    
    // Update metrics
    total_intervention_time_ += time_in_protection_;
    max_intervention_time_ = std::max(max_intervention_time_, time_in_protection_);
    
    // Update status
    protection_active_ = false;
    protection_status_.active = false;
    protection_status_.protection_reason = "Protection deactivated - Recovery complete";
    
    // Log event
    logProtectionEvent("DEACTIVATION", 
        "Protection time: " + std::to_string(time_in_protection_) + " seconds");
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "Speed protection deactivated after " + std::to_string(time_in_protection_) + " seconds");
    
    return StatusCode::OK;
}

bool FEPSpeedInterventionCoordinator::isProtectionActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return protection_active_;
}

FEPSpeedInterventionCoordinator::ProtectionStatusData
FEPSpeedInterventionCoordinator::getProtectionStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto status = protection_status_;
    status.time_in_protection = time_in_protection_;
    
    // Update current speed if available
    if (speed_system_) {
        auto si_status = speed_system_->getStatus();
        status.current_speed = si_status.current_speed;
    }
    
    return status;
}

StatusCode FEPSpeedInterventionCoordinator::setProtectionMargins(
    Knots overspeed_margin, Knots underspeed_margin) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (overspeed_margin < 0 || underspeed_margin < 0) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid protection margins");
        return StatusCode::FAILURE;
    }

    overspeed_margin_ = overspeed_margin;
    underspeed_margin_ = underspeed_margin;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "Protection margins set, Overspeed: " + std::to_string(overspeed_margin_) +
                " knots, Underspeed: " + std::to_string(underspeed_margin_) + " knots");
    
    return StatusCode::OK;
}

void FEPSpeedInterventionCoordinator::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!enabled && protection_active_) {
        // Deactivate protection when disabling
        deactivateSpeedProtection();
    }
    
    enabled_ = enabled;
}

FEPSpeedInterventionCoordinator::PerformanceMetricsData
FEPSpeedInterventionCoordinator::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    PerformanceMetricsData metrics;
    metrics.total_activations = total_activations_;
    metrics.overspeed_interventions = overspeed_interventions_;
    metrics.underspeed_interventions = underspeed_interventions_;
    metrics.average_intervention_time = 
        (total_activations_ > 0) ? (total_intervention_time_ / total_activations_) : 0.0;
    metrics.max_intervention_time = max_intervention_time_;
    metrics.timing_violations = timing_violations_;
    
    return metrics;
}

FEPSpeedInterventionCoordinator::SpeedLimitsData 
FEPSpeedInterventionCoordinator::calculateSpeedLimits(const AircraftState& state) const {
    SpeedLimitsData limits;
    
    // Get base limits from configuration
    limits.vmo = state.vmo > 0.0 ? state.vmo : 340.0;
    limits.vne = 365.0; // Never exceed speed
    
    // Calculate MMO equivalent IAS
    // MMO = 0.82 typical, convert to IAS based on altitude
    const double bounded_altitude = std::clamp(state.altitude, -2000.0, 60000.0);
    const double pressure_base = 1.0 - bounded_altitude * 0.00000687535;
    const double pressure_ratio = std::pow(pressure_base, 5.25588);
    const double impact_pressure_ratio = pressure_ratio *
        (std::pow(1.0 + 0.2 * 0.82 * 0.82, 3.5) - 1.0);
    const double mach_0_82_ias = 661.47 * std::sqrt(
        5.0 * (std::pow(impact_pressure_ratio + 1.0, 2.0 / 7.0) - 1.0));
    limits.mmo_ias = mach_0_82_ias;
    
    // Calculate stall speeds based on configuration and weight
    double load_factor = state.nz;
    double base_vstall = state.vstall_current > 0 ? state.vstall_current : 120.0;
    limits.vstall_1g = base_vstall;
    limits.vstall_warning = base_vstall * std::sqrt(std::max(1.0, load_factor)) * 1.3; // 1.3*Vs
    limits.vmin_operating = limits.vstall_warning * 1.05; // 5% margin above warning
    
    // Adjust for configuration
    if (state.flaps_configured) {
        limits.vmo = std::min(limits.vmo, state.vfe_current);
    }
    if (state.gear_extended) {
        limits.vmo = std::min(limits.vmo, state.vle);
    }
    
    return limits;
}

Knots FEPSpeedInterventionCoordinator::determineProtectionTargetSpeed(
    const SpeedInterventionTrigger& trigger) const {
    
    if (trigger.overspeed_exceeded) {
        // Target VMO minus margin
        Knots effective_vmo = std::min(trigger.vmo, trigger.mmo_equivalent);
        return effective_vmo - 5.0; // 5 knot margin below limit
    } else if (trigger.underspeed_exceeded) {
        // Target above stall warning
        return trigger.vstall_warning + 10.0; // 10 knot margin above stall
    }
    
    // Default to current speed
    return trigger.current_speed;
}

bool FEPSpeedInterventionCoordinator::checkRecoveryConditions(const AircraftState& state) const {
    if (!protection_active_) {
        return false;
    }
    
    // Get current trigger conditions
    SpeedInterventionTrigger trigger = checkInterventionRequired(state);
    
    // Check if speed is back within safe margins
    bool overspeed_clear = !trigger.overspeed_exceeded && 
                          (state.airspeed < trigger.vmo - overspeed_margin_ / 2.0);
    bool underspeed_clear = !trigger.underspeed_exceeded && 
                           (state.airspeed > trigger.vstall_warning + underspeed_margin_ * 2.0);
    
    // Require minimum time in protection before allowing recovery
    bool min_time_met = time_in_protection_ > 2.0; // 2 seconds minimum
    
    return (overspeed_clear || underspeed_clear) && min_time_met;
}

void FEPSpeedInterventionCoordinator::updateProtectionTimer(double dt) {
    time_in_protection_ += dt;
    protection_status_.time_in_protection = time_in_protection_;
}

void FEPSpeedInterventionCoordinator::logProtectionEvent(
    const std::string& event_type, const std::string& details) {
    
    std::stringstream ss;
    ss << "FEP_SPEED_INTERVENTION," << event_type << ",";
    ss << std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count() << ",";
    ss << details;
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "CERTIFICATION_EVENT: " + ss.str());
}

bool FEPSpeedInterventionCoordinator::validateTimingRequirements(
    std::chrono::steady_clock::time_point start_time) const {
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start_time);
    
    // DO-178C requirement: 200ms max intervention time
    return duration.count() <= 200;
}

} // namespace ap
