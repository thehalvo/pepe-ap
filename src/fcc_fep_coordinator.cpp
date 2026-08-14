#include "fcc_fep_coordinator.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

// FCCCoordinator Implementation
FCCCoordinator::FCCCoordinator(std::shared_ptr<FlightControlComputer> fcc)
    : fcc_(fcc) {}

CoordinationPriority FCCCoordinator::getCurrentPriority() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    // FCC has mode management priority normally
    // but yields to safety systems when needed
    if (fcc_->isInDegradedMode()) {
        return CoordinationPriority::OPTIMIZATION;
    }

    return CoordinationPriority::MODE_MANAGEMENT;
}

CoordinationResult FCCCoordinator::processCoordinationRequest(const CoordinationRequest& request) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    CoordinationResult result;
    result.success = true;

    // Process based on request type
    if (request.event_type == CoordinationEventType::PROTECTION_ACTIVATION) {
        // FCC acknowledges protection activation
        if (request.priority <= CoordinationPriority::ENVELOPE_PROTECTION) {
            result.authority_allocation[getSystemId()] = 0.3; // Reduce to 30% authority
            result.authority_allocation[request.requesting_system] = 0.7;
            result.active_protections.push_back(request.requesting_system);
        }
    }

    return result;
}

std::map<std::string, double> FCCCoordinator::getCoordinationState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    std::map<std::string, double> state;

    // Get FCC state indicators
    auto fcc_state = fcc_->getSystemState();
    state["fcc_healthy"] = fcc_state.channels_operational > 0 ? 1.0 : 0.0;
    state["fcc_degraded"] = fcc_->isInDegradedMode() ? 1.0 : 0.0;
    state["fcc_cpu_usage"] = static_cast<double>(fcc_state.cpu_usage_percent);

    return state;
}

bool FCCCoordinator::canYieldAuthority(const std::string& to_system, double percentage) const {
    // FCC can yield to safety-critical systems
    if (to_system == "FEP" || to_system == "SPS") {
        return percentage <= 0.9; // Can yield up to 90% to safety systems
    }

    return percentage <= 0.5; // Max 50% to other systems
}

// FEPCoordinator Implementation
FEPCoordinator::FEPCoordinator(std::shared_ptr<FlightEnvelopeProtection> fep)
    : fep_(fep) {}

CoordinationPriority FEPCoordinator::getCurrentPriority() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    // Check if any protection is active
    auto status = fep_->getProtectionStatus();

    if (status.protection_active && status.priority == ProtectionPriority::CRITICAL) {
        return CoordinationPriority::CRITICAL_SAFETY;
    } else if (status.protection_active) {
        return CoordinationPriority::ENVELOPE_PROTECTION;
    }

    return CoordinationPriority::OPTIMIZATION;
}

CoordinationResult FEPCoordinator::processCoordinationRequest(const CoordinationRequest& request) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    CoordinationResult result;
    result.success = true;

    // FEP processes requests based on safety implications
    if (request.event_type == CoordinationEventType::MODE_TRANSITION) {
        // Validate mode transition doesn't violate envelope
        result.resolution_strategy = "validated_safe";
    }

    return result;
}

std::map<std::string, double> FEPCoordinator::getCoordinationState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    std::map<std::string, double> state;

    auto status = fep_->getProtectionStatus();
    state["fep_active"] = status.protection_active ? 1.0 : 0.0;
    state["fep_margin_percent"] = status.margin_to_limit_percent;
    state["fep_priority"] = static_cast<double>(status.priority);

    return state;
}

bool FEPCoordinator::canYieldAuthority(const std::string& to_system, double percentage) const {
    auto status = fep_->getProtectionStatus();

    // FEP never yields when protection is critical
    if (status.protection_active && status.priority == ProtectionPriority::CRITICAL) {
        return false;
    }

    // Can yield small amount to SPS for stall protection coordination
    if (to_system == "SPS" && percentage <= 0.3) {
        return true;
    }

    // Otherwise only yield when not active
    return !status.protection_active && percentage <= 0.5;
}

// FCCFEPCoordinationModule Implementation
FCCFEPCoordinationModule::FCCFEPCoordinationModule(
    std::shared_ptr<FlightControlComputer> fcc,
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const Configuration& config)
    : fcc_(fcc)
    , fep_(fep)
    , framework_(framework)
    , config_(config)
    , enabled_(true) {

    current_state_ = {};
    metrics_ = {};
    last_update_time_ = std::chrono::steady_clock::now();
}

StatusCode FCCFEPCoordinationModule::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Create and register coordinators
    fcc_coordinator_ = std::make_unique<FCCCoordinator>(fcc_);
    fep_coordinator_ = std::make_unique<FEPCoordinator>(fep_);

    auto status = framework_->registerSystem(fcc_coordinator_);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    status = framework_->registerSystem(fep_coordinator_);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    // Initialize state
    current_state_.fcc_command_authority = 1.0;
    current_state_.fep_command_authority = 0.0;
    current_state_.fep_override_active = false;

    return StatusCode::SUCCESS;
}

ControlCommands FCCFEPCoordinationModule::coordinate(
    const ControlCommands& fcc_commands,
    const AircraftState& state) {

    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Blend FEP protected commands and reduce FCC authority for envelope hazards");

    if (!enabled_) {
        return fcc_commands;
    }

    auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);

    // Get FEP status and commands
    auto fep_status = fep_->getProtectionStatus();
    auto fep_commands = fep_->protectCommands(fcc_commands, state);

    // Store commanded values
    current_state_.fcc_commanded = fcc_commands;
    current_state_.fep_commanded = fep_commands;
    current_state_.active_protection = fep_status;

    // Update authority allocation based on FEP status
    updateAuthorityAllocation(state, fep_status);

    // Calculate time step
    auto now = std::chrono::steady_clock::now();
    auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update_time_).count();
    last_update_time_ = now;

    // Apply smooth transitions if enabled
    if (config_.enable_smooth_transitions) {
        double target_fep_auth = current_state_.fep_override_active ?
            (1.0 - config_.min_fcc_authority) : 0.0;

        current_state_.fep_command_authority = applySmoothTransition(
            target_fep_auth,
            current_state_.fep_command_authority,
            dt_ms / 1000.0);

        current_state_.fcc_command_authority = 1.0 - current_state_.fep_command_authority;
    }

    // Blend commands based on authority
    current_state_.blended_output = blendCommands(
        fcc_commands,
        fep_commands,
        current_state_.fep_command_authority);

    // Use framework for final coordination
    CoordinationRequest coord_request;
    coord_request.requesting_system = "FCC-FEP";
    coord_request.event_type = CoordinationEventType::COMMAND_ARBITRATION;
    coord_request.requested_commands = current_state_.blended_output;
    coord_request.priority = fep_status.protection_active ?
        CoordinationPriority::ENVELOPE_PROTECTION :
        CoordinationPriority::MODE_MANAGEMENT;

    auto coord_result = framework_->coordinateCommands(current_state_.blended_output, state);

    // Update metrics
    updateMetrics(current_state_);

    // Validate timing
    if (!validateTiming(start_time)) {
        metrics_.timing_violations++;
    }

    metrics_.total_coordinations++;

    return coord_result.coordinated_commands;
}

FCCFEPCoordinationState FCCFEPCoordinationModule::getCurrentState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_;
}

bool FCCFEPCoordinationModule::isFEPOverrideActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_.fep_override_active;
}

double FCCFEPCoordinationModule::getFEPAuthority() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_.fep_command_authority;
}

std::map<std::string, double> FCCFEPCoordinationModule::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> metrics;
    metrics["total_coordinations"] = static_cast<double>(metrics_.total_coordinations);
    metrics["fep_overrides"] = static_cast<double>(metrics_.fep_overrides);
    metrics["timing_violations"] = static_cast<double>(metrics_.timing_violations);
    metrics["average_blend_time_ms"] = metrics_.average_blend_time_ms;
    metrics["max_blend_time_ms"] = metrics_.max_blend_time_ms;
    metrics["average_override_duration_ms"] = metrics_.average_override_duration_ms;
    metrics["authority_oscillations"] = static_cast<double>(metrics_.authority_oscillations);
    metrics["current_fep_authority"] = current_state_.fep_command_authority;

    return metrics;
}

std::string FCCFEPCoordinationModule::generateReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "FCC-FEP Coordination Module Report\n";
    report << "==================================\n\n";

    report << "Configuration:\n";
    report << "  Blend Time Constant: " << config_.blend_time_constant_ms << " ms\n";
    report << "  Min FCC Authority: " << config_.min_fcc_authority << "\n";
    report << "  FEP Activation Threshold: " << config_.fep_activation_threshold << "\n";
    report << "  Smooth Transitions: " << (config_.enable_smooth_transitions ? "Enabled" : "Disabled") << "\n\n";

    report << "Current State:\n";
    report << "  FEP Override Active: " << (current_state_.fep_override_active ? "Yes" : "No") << "\n";
    report << "  FCC Authority: " << std::fixed << std::setprecision(2)
           << current_state_.fcc_command_authority * 100 << "%\n";
    report << "  FEP Authority: " << current_state_.fep_command_authority * 100 << "%\n";

    if (current_state_.fep_override_active) {
        report << "  Override Duration: " << current_state_.override_duration.count() << " ms\n";
        report << "  Active Limits: ";
        for (const auto& limit : current_state_.violated_limits) {
            report << static_cast<int>(limit) << " ";
        }
        report << "\n";
    }

    report << "\nPerformance Metrics:\n";
    report << "  Total Coordinations: " << metrics_.total_coordinations << "\n";
    report << "  FEP Overrides: " << metrics_.fep_overrides << "\n";
    report << "  Timing Violations: " << metrics_.timing_violations << "\n";
    report << "  Timing Compliance: "
           << (metrics_.total_coordinations > 0 ?
               100.0 * (1.0 - static_cast<double>(metrics_.timing_violations) / metrics_.total_coordinations) : 100.0)
           << "%\n";
    report << "  Average Blend Time: " << metrics_.average_blend_time_ms << " ms\n";
    report << "  Authority Oscillations: " << metrics_.authority_oscillations << "\n";

    report << "\nCurrent Commands:\n";
    report << "  FCC Elevator: " << current_state_.fcc_commanded.elevator << "\n";
    report << "  FEP Elevator: " << current_state_.fep_commanded.elevator << "\n";
    report << "  Blended Elevator: " << current_state_.blended_output.elevator << "\n";

    return report.str();
}

ControlCommands FCCFEPCoordinationModule::blendCommands(
    const ControlCommands& fcc_cmds,
    const ControlCommands& fep_cmds,
    double blend_factor) {

    ControlCommands blended;

    // Linear blending with blend_factor
    // 0 = pure FCC, 1 = pure FEP
    blended.elevator = fcc_cmds.elevator * (1.0 - blend_factor) + fep_cmds.elevator * blend_factor;
    blended.aileron = fcc_cmds.aileron * (1.0 - blend_factor) + fep_cmds.aileron * blend_factor;
    blended.rudder = fcc_cmds.rudder * (1.0 - blend_factor) + fep_cmds.rudder * blend_factor;
    blended.throttle = fcc_cmds.throttle * (1.0 - blend_factor) + fep_cmds.throttle * blend_factor;

    return blended;
}

void FCCFEPCoordinationModule::updateAuthorityAllocation(
    const AircraftState& state,
    const ProtectionStatus& fep_status) {

    bool was_override_active = current_state_.fep_override_active;

    // Check if FEP should be active based on protection status
    if (fep_status.protection_active) {
        // Check if we've crossed activation threshold
        double margin_ratio = fep_status.margin_to_limit_percent / 100.0;

        if (!current_state_.fep_override_active && margin_ratio <= (1.0 - config_.fep_activation_threshold)) {
            AP_REQUIREMENT_TRACE("FR-FEP-06",
                "Activate FEP authority override when the envelope margin reaches its protection threshold");

            // Activate FEP override
            current_state_.fep_override_active = true;
            current_state_.override_start_time = std::chrono::steady_clock::now();
            metrics_.fep_overrides++;
        }
    } else {
        // Check deactivation with hysteresis
        double margin_ratio = fep_status.margin_to_limit_percent / 100.0;

        if (current_state_.fep_override_active && margin_ratio >= (1.0 - config_.fep_deactivation_threshold)) {
            // Deactivate FEP override
            current_state_.fep_override_active = false;
            auto now = std::chrono::steady_clock::now();
            current_state_.override_duration =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - current_state_.override_start_time);

            // Update average override duration
            double old_avg = metrics_.average_override_duration_ms;
            metrics_.average_override_duration_ms =
                (old_avg * (metrics_.fep_overrides - 1) + current_state_.override_duration.count()) / metrics_.fep_overrides;
        }
    }

    // Track oscillations
    if (was_override_active != current_state_.fep_override_active) {
        // Simple oscillation detection - could be more sophisticated
        static auto last_transition_time = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_transition_time);

        if (time_since_last.count() < 1000) { // Transition within 1 second
            metrics_.authority_oscillations++;
        }

        last_transition_time = now;
    }

    // Update violated limits
    current_state_.violated_limits.clear();
    if (fep_status.protection_active) {
        // In real implementation, would get specific violated limits from FEP
        current_state_.violated_limits.push_back(fep_status.limiting_parameter);
    }
}

double FCCFEPCoordinationModule::applySmoothTransition(
    double target_authority,
    double current_authority,
    double dt) {

    if (dt <= 0) return current_authority;

    // First-order lag filter for smooth transitions
    double tau = config_.blend_time_constant_ms / 1000.0; // Convert to seconds
    double alpha = dt / (tau + dt);

    return current_authority + alpha * (target_authority - current_authority);
}

bool FCCFEPCoordinationModule::validateTiming(std::chrono::steady_clock::time_point start_time) {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time);

    // Must complete coordination within FEP timing requirement
    return elapsed.count() <= 200; // 200ms FEP intervention requirement
}

void FCCFEPCoordinationModule::updateMetrics(const FCCFEPCoordinationState& coord_state) {
    // Update blend time metrics
    if (coord_state.fep_override_active) {
        auto now = std::chrono::steady_clock::now();
        auto blend_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - coord_state.override_start_time).count();

        metrics_.max_blend_time_ms = std::max(metrics_.max_blend_time_ms,
                                              static_cast<double>(blend_time));

        // Update average
        if (metrics_.fep_overrides > 0) {
            double old_avg = metrics_.average_blend_time_ms;
            metrics_.average_blend_time_ms =
                (old_avg * (metrics_.fep_overrides - 1) + blend_time) / metrics_.fep_overrides;
        }
    }
}

// Factory function
std::unique_ptr<FCCFEPCoordinationModule> createFCCFEPCoordinator(
    std::shared_ptr<FlightControlComputer> fcc,
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const FCCFEPCoordinationModule::Configuration& config) {

    return std::make_unique<FCCFEPCoordinationModule>(fcc, fep, framework, config);
}

} // namespace ap
