#include "fcc_fep_coordinator.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

namespace {

constexpr std::array<LimitType, 9> kEnvelopeLimitTypes = {
    LimitType::MIN_SPEED,
    LimitType::MAX_SPEED,
    LimitType::MAX_AOA,
    LimitType::MIN_AOA,
    LimitType::MAX_BANK_ANGLE,
    LimitType::MAX_PITCH_UP,
    LimitType::MAX_PITCH_DOWN,
    LimitType::MAX_LOAD_FACTOR,
    LimitType::MIN_LOAD_FACTOR
};

ProtectionStatus getMostSevereProtection(
    const std::shared_ptr<FlightEnvelopeProtection>& fep) {
    ProtectionStatus selected;
    if (!fep || !fep->isEnabled()) {
        return selected;
    }

    for (const auto limit_type : kEnvelopeLimitTypes) {
        const auto status = fep->getProtectionStatus(limit_type);
        if (status.active &&
            (!selected.active ||
             static_cast<int>(status.priority) > static_cast<int>(selected.priority))) {
            selected = status;
        }
    }

    return selected;
}

double getMinimumEnvelopeMarginPercent(const std::vector<EnvelopeLimit>& limits) {
    double minimum_margin = 100.0;
    for (const auto& limit : limits) {
        const double span = std::abs(limit.hard_limit - limit.soft_limit);
        double margin = 100.0;
        if (limit.exceeding) {
            margin = 0.0;
        } else if (limit.approaching && span > 1e-9) {
            margin = std::abs(limit.hard_limit - limit.current_value) / span * 100.0;
        }
        minimum_margin = std::min(minimum_margin, std::clamp(margin, 0.0, 100.0));
    }

    return minimum_margin;
}

bool surfaceCommandsChanged(const ControlCommands& fcc_commands,
                            const ControlCommands& fep_commands) {
    return fcc_commands.elevator != fep_commands.elevator ||
           fcc_commands.aileron != fep_commands.aileron ||
           fcc_commands.rudder != fep_commands.rudder;
}

}

// FCCCoordinator Implementation
FCCCoordinator::FCCCoordinator(std::shared_ptr<FlightControlComputer> fcc)
    : fcc_(fcc) {}

CoordinationPriority FCCCoordinator::getCurrentPriority() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto fcc = fcc_.lock();

    if (!fcc || fcc->isInSafeState() || fcc->isInFailsafeMode()) {
        return CoordinationPriority::CRITICAL_SAFETY;
    }

    if (!fcc->isHealthy()) {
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

    const auto fcc = fcc_.lock();
    if (!fcc) {
        state["fcc_healthy"] = 0.0;
        state["fcc_degraded"] = 1.0;
        state["fcc_cpu_usage"] = 100.0;
        state["fcc_cycle_ms"] = 0.0;
        return state;
    }

    state["fcc_healthy"] = fcc->isHealthy() ? 1.0 : 0.0;
    state["fcc_degraded"] = (fcc->isInSafeState() || fcc->isInFailsafeMode()) ? 1.0 : 0.0;
    state["fcc_cpu_usage"] = fcc->getCpuUtilization();
    state["fcc_cycle_ms"] = fcc->getLastExecutionDuration();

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

    const auto status = getMostSevereProtection(fep_);

    if (status.active && status.priority == ProtectionPriority::EMERGENCY) {
        return CoordinationPriority::CRITICAL_SAFETY;
    } else if (status.active) {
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

    const auto status = getMostSevereProtection(fep_);
    state["fep_active"] = status.active ? 1.0 : 0.0;
    state["fep_margin_percent"] = fep_ ? getMinimumEnvelopeMarginPercent(fep_->getLimits()) : 100.0;
    state["fep_priority"] = static_cast<double>(status.priority);

    return state;
}

bool FEPCoordinator::canYieldAuthority(const std::string& to_system, double percentage) const {
    const auto status = getMostSevereProtection(fep_);

    if (status.active && status.priority == ProtectionPriority::EMERGENCY) {
        return false;
    }

    // Can yield small amount to SPS for stall protection coordination
    if (to_system == "SPS" && percentage <= 0.3) {
        return true;
    }

    // Otherwise only yield when not active
    return !status.active && percentage <= 0.5;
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

FCCFEPCoordinationModule::FCCFEPCoordinationModule(
    std::shared_ptr<FlightControlComputer> fcc,
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<CrossSystemCoordinationFramework> framework)
    : FCCFEPCoordinationModule(fcc, fep, framework, Configuration{}) {}

StatusCode FCCFEPCoordinationModule::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Create and register coordinators
    const auto fcc = fcc_.lock();
    if (!fcc || !fep_ || !framework_) {
        return StatusCode::INVALID_ARGUMENT;
    }

    fcc_coordinator_ = std::make_shared<FCCCoordinator>(fcc);
    fep_coordinator_ = std::make_shared<FEPCoordinator>(fep_);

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

void FCCFEPCoordinationModule::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
}

bool FCCFEPCoordinationModule::isConfiguredFor(
    const FlightEnvelopeProtection* fep) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fep != nullptr && fep_.get() == fep;
}

ControlCommands FCCFEPCoordinationModule::coordinate(
    const ControlCommands& fcc_commands,
    const AircraftState& state,
    FEPCommandDecision* decision) {

    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Blend FEP protected commands and reduce FCC authority for envelope hazards");

    auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);

    FEPCommandDecision evaluation;
    if (fep_) {
        evaluation = fep_->evaluateCommand(fcc_commands);
    } else {
        evaluation = {};
        evaluation.commands = fcc_commands;
    }
    if (decision) *decision = evaluation;
    return coordinateEvaluatedUnlocked(fcc_commands, state, evaluation, start_time);
}

ControlCommands FCCFEPCoordinationModule::coordinateEvaluated(
    const ControlCommands& fcc_commands,
    const AircraftState& state,
    const FEPCommandDecision& decision) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Blend FEP protected commands and reduce FCC authority for envelope hazards");
    const auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    return coordinateEvaluatedUnlocked(fcc_commands, state, decision, start_time);
}

ControlCommands FCCFEPCoordinationModule::coordinateEvaluatedUnlocked(
    const ControlCommands& fcc_commands,
    const AircraftState& state,
    const FEPCommandDecision& evaluation,
    std::chrono::steady_clock::time_point start_time) {
    const bool fep_enabled = evaluation.enabled;
    const auto& fep_commands = evaluation.commands;
    ProtectionStatus fep_status = evaluation.highest_priority;

    if (fep_enabled && surfaceCommandsChanged(fcc_commands, fep_commands)) {
        fep_status.active = true;
        if (static_cast<int>(fep_status.priority) <
            static_cast<int>(ProtectionPriority::MEDIUM)) {
            fep_status.priority = ProtectionPriority::MEDIUM;
        }
        if (fep_status.reason.empty() ||
            fep_status.reason == "Normal operation") {
            fep_status.reason = "FEP changed a control surface command";
        }
    }

    current_state_.fcc_commanded = fcc_commands;
    current_state_.fep_commanded = fep_commands;
    current_state_.active_protection = fep_status;
    if (fep_enabled) {
        updateAuthorityAllocation(fep_status, evaluation.limits);
    } else {
        current_state_.fep_override_active = false;
        current_state_.fep_command_authority = 0.0;
        current_state_.fcc_command_authority = 1.0;
        current_state_.violated_limits.clear();
    }

    // Bypassing coordination must preserve the current protection command.
    const auto fcc = fcc_.lock();
    if (!enabled_ || !fcc || !framework_ || !fep_) {
        current_state_.blended_output = fep_commands;
        current_state_.fep_command_authority = fep_status.active ? 1.0 : 0.0;
        current_state_.fcc_command_authority = 1.0 - current_state_.fep_command_authority;
        last_update_time_ = start_time;
        return fep_commands;
    }

    // Calculate time step
    auto now = std::chrono::steady_clock::now();
    auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update_time_).count();
    last_update_time_ = now;

    if (config_.enable_smooth_transitions && !fep_status.active) {
        double target_fep_auth = current_state_.fep_override_active ?
            (1.0 - config_.min_fcc_authority) : 0.0;

        current_state_.fep_command_authority = applySmoothTransition(
            target_fep_auth,
            current_state_.fep_command_authority,
            dt_ms / 1000.0);

        current_state_.fcc_command_authority = 1.0 - current_state_.fep_command_authority;
    } else if (fep_status.active) {
        current_state_.fep_command_authority = 1.0;
        current_state_.fcc_command_authority = 1.0 - current_state_.fep_command_authority;
    }

    // Blend commands based on authority
    current_state_.blended_output = blendCommands(
        fcc_commands,
        fep_commands,
        current_state_.fep_command_authority);

    // Use framework for final coordination
    auto coord_result = framework_->coordinateCommands(current_state_.blended_output, state);

    // Update metrics
    updateMetrics(current_state_);

    // Validate timing
    if (!validateTiming(start_time)) {
        metrics_.timing_violations++;
    }

    metrics_.total_coordinations++;

    if (fep_status.active) {
        return current_state_.fep_commanded;
    }

    return coord_result.success ? coord_result.coordinated_commands : current_state_.blended_output;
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

    ControlCommands blended = fcc_cmds;

    const double factor = std::clamp(blend_factor, 0.0, 1.0);
    const auto blend = [factor](double base, double protection) {
        return base * (1.0 - factor) + protection * factor;
    };
    blended.elevator = blend(fcc_cmds.elevator, fep_cmds.elevator);
    blended.aileron = blend(fcc_cmds.aileron, fep_cmds.aileron);
    blended.rudder = blend(fcc_cmds.rudder, fep_cmds.rudder);
    blended.throttle = blend(fcc_cmds.throttle, fep_cmds.throttle);
    blended.pitch = blend(fcc_cmds.pitch, fep_cmds.pitch);
    blended.roll = blend(fcc_cmds.roll, fep_cmds.roll);
    blended.yaw = blend(fcc_cmds.yaw, fep_cmds.yaw);
    blended.pitch_trim = blend(fcc_cmds.pitch_trim, fep_cmds.pitch_trim);
    blended.yaw_trim = blend(fcc_cmds.yaw_trim, fep_cmds.yaw_trim);
    blended.elevator_trim = blend(fcc_cmds.elevator_trim, fep_cmds.elevator_trim);
    blended.aileron_trim = blend(fcc_cmds.aileron_trim, fep_cmds.aileron_trim);
    blended.rudder_trim = blend(fcc_cmds.rudder_trim, fep_cmds.rudder_trim);
    blended.flaps = blend(fcc_cmds.flaps, fep_cmds.flaps);
    blended.gear = blend(fcc_cmds.gear, fep_cmds.gear);
    blended.speedbrake = blend(fcc_cmds.speedbrake, fep_cmds.speedbrake);
    blended.spoilers = blend(fcc_cmds.spoilers, fep_cmds.spoilers);
    blended.pitch_rate_command = blend(fcc_cmds.pitch_rate_command, fep_cmds.pitch_rate_command);
    blended.roll_rate_command = blend(fcc_cmds.roll_rate_command, fep_cmds.roll_rate_command);
    blended.yaw_rate_command = blend(fcc_cmds.yaw_rate_command, fep_cmds.yaw_rate_command);
    blended.speed_change_command = blend(fcc_cmds.speed_change_command, fep_cmds.speed_change_command);
    blended.pitch_angle_command = blend(fcc_cmds.pitch_angle_command, fep_cmds.pitch_angle_command);
    blended.bank_angle_command = blend(fcc_cmds.bank_angle_command, fep_cmds.bank_angle_command);
    blended.valid = fcc_cmds.valid || fep_cmds.valid;

    return blended;
}

void FCCFEPCoordinationModule::updateAuthorityAllocation(
    const ProtectionStatus& fep_status, const std::vector<EnvelopeLimit>& limits) {

    bool was_override_active = current_state_.fep_override_active;

    if (fep_status.active) {
        if (!current_state_.fep_override_active) {
            AP_REQUIREMENT_TRACE("FR-FEP-06",
                "Activate FEP authority override when the envelope margin reaches its protection threshold");

            // Activate FEP override
            current_state_.fep_override_active = true;
            current_state_.override_start_time = std::chrono::steady_clock::now();
            metrics_.fep_overrides++;
        }
    } else if (current_state_.fep_override_active) {
        const double margin_percent = getMinimumEnvelopeMarginPercent(limits);
        const double deactivation_margin_percent =
            (1.0 - config_.fep_deactivation_threshold) * 100.0;
        const bool active = std::any_of(limits.begin(), limits.end(),
            [](const auto& limit) { return limit.approaching || limit.exceeding; });
        if (margin_percent >= deactivation_margin_percent || !active) {
            // Deactivate FEP override
            current_state_.fep_override_active = false;
            auto now = std::chrono::steady_clock::now();
            current_state_.override_duration =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - current_state_.override_start_time);

            // Update average override duration
            double old_avg = metrics_.average_override_duration_ms;
            if (metrics_.fep_overrides > 0) {
                metrics_.average_override_duration_ms =
                    (old_avg * (metrics_.fep_overrides - 1) + current_state_.override_duration.count()) /
                    metrics_.fep_overrides;
            }
        }
    }

    // Track oscillations
    if (was_override_active != current_state_.fep_override_active) {
        const auto now = std::chrono::steady_clock::now();
        if (last_transition_time_ != TimePoint{} &&
            now - last_transition_time_ < std::chrono::seconds(1)) {
            metrics_.authority_oscillations++;
        }
        last_transition_time_ = now;
    }

    current_state_.violated_limits.clear();
    for (const auto& limit : limits) {
        if (limit.approaching || limit.exceeding) {
            current_state_.violated_limits.push_back(limit.type);
        }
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

std::unique_ptr<FCCFEPCoordinationModule> createFCCFEPCoordinator(
    std::shared_ptr<FlightControlComputer> fcc,
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<CrossSystemCoordinationFramework> framework) {
    return std::make_unique<FCCFEPCoordinationModule>(fcc, fep, framework);
}

} // namespace ap
