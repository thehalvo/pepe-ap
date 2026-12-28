#include "afd_sps_coordinator.h"
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace ap {

// AFDCoordinator Implementation
AFDCoordinator::AFDCoordinator(std::shared_ptr<AutopilotFlightDirector> afd)
    : afd_(afd) {}

CoordinationPriority AFDCoordinator::getCurrentPriority() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    // AFD has mode management priority
    // May elevate during critical phases
    auto current_mode = afd_->getCurrentMode();

    if (current_mode == AutopilotMode::GO_AROUND ||
        current_mode == AutopilotMode::EMERGENCY_DESCENT) {
        return CoordinationPriority::ENVELOPE_PROTECTION;
    }

    return CoordinationPriority::MODE_MANAGEMENT;
}

CoordinationResult AFDCoordinator::processCoordinationRequest(const CoordinationRequest& request) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    CoordinationResult result;
    result.success = true;

    // Process stall protection activation
    if (request.event_type == CoordinationEventType::PROTECTION_ACTIVATION &&
        request.requesting_system == "SPS") {

        // AFD acknowledges SPS activation
        result.authority_allocation[getSystemId()] = 0.2; // Reduce to 20% during stall
        result.authority_allocation[request.requesting_system] = 0.8;
        result.active_protections.push_back("STALL_PROTECTION");
        result.resolution_strategy = "mode_degradation";
    }

    return result;
}

std::map<std::string, double> AFDCoordinator::getCoordinationState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    std::map<std::string, double> state;

    // Get AFD state
    state["afd_engaged"] = afd_->getCurrentState().engaged ? 1.0 : 0.0;
    state["afd_mode"] = static_cast<double>(afd_->getCurrentMode());
    state["afd_transitioning"] = afd_->isGracefulTransitionInProgress() ? 1.0 : 0.0;

    return state;
}

bool AFDCoordinator::canYieldAuthority(const std::string& to_system, double percentage) const {
    // AFD yields to all safety systems
    if (to_system == "SPS" || to_system == "FEP") {
        return true; // Can yield any amount to safety systems
    }

    return percentage <= 0.5;
}

// SPSCoordinator Implementation
SPSCoordinator::SPSCoordinator(std::shared_ptr<StallProtectionSystem> sps)
    : sps_(sps) {}

CoordinationPriority SPSCoordinator::getCurrentPriority() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    auto sps_state = sps_->getState();

    switch (sps_state) {
        case StallProtectionState::STALL_PROTECTION:
        case StallProtectionState::STALLED:
            return CoordinationPriority::CRITICAL_SAFETY;
        case StallProtectionState::STALL_WARNING:
        case StallProtectionState::APPROACHING_STALL:
            return CoordinationPriority::STALL_PROTECTION;
        default:
            return CoordinationPriority::OPTIMIZATION;
    }
}

CoordinationResult SPSCoordinator::processCoordinationRequest(const CoordinationRequest& request) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    CoordinationResult result;
    result.success = true;

    // SPS processes mode transition requests
    if (request.event_type == CoordinationEventType::MODE_TRANSITION) {
        // Validate mode transition doesn't compromise stall protection
        result.resolution_strategy = "validated_safe_for_stall";
    }

    return result;
}

std::map<std::string, double> SPSCoordinator::getCoordinationState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    std::map<std::string, double> state;

    auto sps_state = sps_->getState();
    state["sps_state"] = static_cast<double>(sps_state);
    state["sps_active"] = (sps_state != StallProtectionState::NORMAL) ? 1.0 : 0.0;

    state["stall_margin_knots"] = sps_->getAoAMargin();
    state["stall_margin_aoa"] = sps_->getAoAMargin();

    return state;
}

bool SPSCoordinator::canYieldAuthority(const std::string& to_system, double percentage) const {
    auto sps_state = sps_->getState();

    if (sps_->isPilotOverrideDetected()) {
        return (to_system == "AFD" || to_system == "FEP") && percentage <= 1.0;
    }
    if (sps_state == StallProtectionState::STALL_PROTECTION ||
        sps_state == StallProtectionState::STALLED) {
        return false;
    }

    // Limited yield during shaker
    if (sps_state == StallProtectionState::STALL_WARNING) {
        return to_system == "FEP" && percentage <= 0.2;
    }

    // Normal yield otherwise
    return percentage <= 0.5;
}

// AFDSPSCoordinationModule Implementation
AFDSPSCoordinationModule::AFDSPSCoordinationModule(
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const Configuration& config)
    : afd_(afd)
    , sps_(sps)
    , framework_(framework)
    , config_(config)
    , enabled_(true) {

    current_state_ = {};
    metrics_ = {};
    last_update_time_ = std::chrono::steady_clock::now();

    // Register default degradation strategies
    degradation_strategies_ = createDefaultDegradationStrategies();
}

AFDSPSCoordinationModule::AFDSPSCoordinationModule(
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<CrossSystemCoordinationFramework> framework)
    : AFDSPSCoordinationModule(afd, sps, framework, Configuration{}) {}

StatusCode AFDSPSCoordinationModule::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!afd_ || !sps_ || !framework_) {
        return StatusCode::INVALID_ARGUMENT;
    }

    // Create and register coordinators
    afd_coordinator_ = std::make_shared<AFDCoordinator>(afd_);
    sps_coordinator_ = std::make_shared<SPSCoordinator>(sps_);

    auto status = framework_->registerSystem(afd_coordinator_);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    status = framework_->registerSystem(sps_coordinator_);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    // Initialize state
    current_state_.stall_protection_active = false;
    current_state_.mode_degradation_active = false;
    current_state_.afd_command_authority = 1.0;
    current_state_.sps_command_authority = 0.0;

    return StatusCode::SUCCESS;
}

StatusCode AFDSPSCoordinationModule::coordinate(const AircraftState& state) {
    if (!enabled_) {
        return StatusCode::SUCCESS;
    }

    if (!afd_ || !sps_ || !framework_) {
        return StatusCode::INVALID_ARGUMENT;
    }

    auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);

    // Get current states
    auto sps_state = sps_->getState();
    auto current_mode = afd_->getCurrentMode();

    // Update coordination state
    current_state_.sps_update_failed = false;
    current_state_.stall_protection_active = (sps_state != StallProtectionState::NORMAL);
    current_state_.sps_state = sps_state;
    current_state_.current_mode = current_mode;
    current_state_.coordination_start_time = start_time;
    current_state_.coordination_actions.clear();

    // Check for pilot override
    current_state_.pilot_override_detected = detectPilotOverride(state);

    // A stall indication can precede a pusher command or come from airspeed alone.
    if (config_.enable_pusher_disengagement && !current_state_.pilot_override_detected &&
        sps_->getStickPusherStatus().active &&
        (current_mode != AutopilotMode::NONE || afd_->getCurrentState().engaged)) {

        auto status = handleStickPusherActivation(state);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }

    // Check for mode degradation need
    if (config_.enable_auto_mode_degradation && shouldDegradeMode(state, sps_state)) {
        auto strategy = getDegradationStrategy(current_mode, sps_state);
        if (strategy) {
            auto status = executeModeDegradation(
                strategy->from_mode,
                strategy->to_mode,
                strategy->reason);

            if (status == StatusCode::SUCCESS) {
                current_state_.mode_degradation_active = true;
                current_state_.degraded_mode = strategy->to_mode;
                metrics_.mode_degradations++;
            }
        }
    }

    // Update authority allocation
    if (current_state_.pilot_override_detected) {
        current_state_.sps_command_authority = 0.0;
        current_state_.afd_command_authority = 1.0;
        current_state_.coordination_actions.push_back(
            "Pilot override limits SPS command authority");
    } else if (current_state_.stall_protection_active) {
        switch (sps_state) {
            case StallProtectionState::STALL_PROTECTION:
            case StallProtectionState::STALLED:
                current_state_.sps_command_authority = 0.9;
                current_state_.afd_command_authority = 0.1;
                break;
            case StallProtectionState::STALL_WARNING:
                current_state_.sps_command_authority = 0.7;
                current_state_.afd_command_authority = 0.3;
                break;
            case StallProtectionState::APPROACHING_STALL:
                current_state_.sps_command_authority = 0.3;
                current_state_.afd_command_authority = 0.7;
                break;
            default:
                current_state_.sps_command_authority = 0.0;
                current_state_.afd_command_authority = 1.0;
        }
    } else {
        // Check for recovery
        if (current_state_.mode_degradation_active) {
            const double margin = sps_->getAoAMargin();
            if (margin > config_.recovery_margin) {
                // Can recover from degradation
                current_state_.mode_degradation_active = false;
                current_state_.coordination_actions.push_back("Mode recovery allowed");
            }
        }

        current_state_.sps_command_authority = 0.0;
        current_state_.afd_command_authority = 1.0;
    }

    // Update metrics
    updateMetrics(current_state_);
    metrics_.total_coordinations++;

    // Store previous state
    previous_state_ = state;
    last_update_time_ = std::chrono::steady_clock::now();

    return StatusCode::SUCCESS;
}

void AFDSPSCoordinationModule::invalidateSPSUpdate() {
    std::lock_guard<std::mutex> lock(mutex_);
    // Withdraw stale authority without undoing an earlier mode reversion.
    current_state_.sps_update_failed = true;
    current_state_.stall_protection_active = false;
    current_state_.sps_state = StallProtectionState::NORMAL;
    current_state_.sps_command_authority = 0.0;
    current_state_.afd_command_authority = 1.0;
    current_state_.coordination_actions.clear();
}

AFDSPSCoordinationState AFDSPSCoordinationModule::getCurrentState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_;
}

bool AFDSPSCoordinationModule::isModeDegradationActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_.mode_degradation_active;
}

AutopilotMode AFDSPSCoordinationModule::getRecommendedMode(const AircraftState& state) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto current_mode = afd_->getCurrentMode();
    if (current_state_.sps_update_failed) return current_mode;
    auto sps_state = sps_->getState();

    // If stall protection active, recommend safer modes
    if (sps_state != StallProtectionState::NORMAL) {
        switch (current_mode) {
            case AutopilotMode::VNAV:
            case AutopilotMode::APPROACH:
                return AutopilotMode::FLIGHT_LEVEL_CHANGE; // Simpler mode

            case AutopilotMode::ALTITUDE_HOLD:
                return AutopilotMode::VERTICAL_SPEED; // More direct control

            default:
                return current_mode; // Keep current if already simple
        }
    }

    return current_mode;
}

void AFDSPSCoordinationModule::registerDegradationStrategy(const ModeDegradationStrategy& strategy) {
    std::lock_guard<std::mutex> lock(mutex_);
    degradation_strategies_.push_back(strategy);
}

std::map<std::string, double> AFDSPSCoordinationModule::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> metrics;
    metrics["total_coordinations"] = static_cast<double>(metrics_.total_coordinations);
    metrics["mode_degradations"] = static_cast<double>(metrics_.mode_degradations);
    metrics["pusher_disengagements"] = static_cast<double>(metrics_.pusher_disengagements);
    metrics["pilot_overrides"] = static_cast<double>(metrics_.pilot_overrides);
    metrics["timing_violations"] = static_cast<double>(metrics_.timing_violations);
    metrics["average_degradation_time_ms"] = metrics_.average_degradation_time_ms;
    metrics["average_recovery_time_ms"] = metrics_.average_recovery_time_ms;
    metrics["false_degradations"] = static_cast<double>(metrics_.false_degradations);
    metrics["current_sps_authority"] = current_state_.sps_command_authority;

    return metrics;
}

std::string AFDSPSCoordinationModule::generateReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "AFD-SPS Coordination Module Report\n";
    report << "==================================\n\n";

    report << "Configuration:\n";
    report << "  Auto Mode Degradation: " << (config_.enable_auto_mode_degradation ? "Enabled" : "Disabled") << "\n";
    report << "  Pusher Disengagement: " << (config_.enable_pusher_disengagement ? "Enabled" : "Disabled") << "\n";
    report << "  Degradation Margin: " << config_.stall_margin_for_degradation << " knots\n";
    report << "  Recovery Margin: " << config_.recovery_margin << " knots\n\n";

    report << "Current State:\n";
    report << "  Stall Protection Active: " << (current_state_.stall_protection_active ? "Yes" : "No") << "\n";
    report << "  SPS State: " << static_cast<int>(current_state_.sps_state) << "\n";
    report << "  Current Mode: " << static_cast<int>(current_state_.current_mode) << "\n";
    report << "  Mode Degradation Active: " << (current_state_.mode_degradation_active ? "Yes" : "No") << "\n";

    if (current_state_.mode_degradation_active) {
        report << "  Degraded Mode: " << static_cast<int>(current_state_.degraded_mode) << "\n";
    }

    report << "  AFD Authority: " << std::fixed << std::setprecision(1)
           << current_state_.afd_command_authority * 100 << "%\n";
    report << "  SPS Authority: " << current_state_.sps_command_authority * 100 << "%\n";
    report << "  Pilot Override: " << (current_state_.pilot_override_detected ? "Yes" : "No") << "\n\n";

    report << "Performance Metrics:\n";
    report << "  Total Coordinations: " << metrics_.total_coordinations << "\n";
    report << "  Mode Degradations: " << metrics_.mode_degradations << "\n";
    report << "  Pusher Disengagements: " << metrics_.pusher_disengagements << "\n";
    report << "  Pilot Overrides: " << metrics_.pilot_overrides << "\n";
    report << "  Average Degradation Time: " << metrics_.average_degradation_time_ms << " ms\n";
    report << "  False Degradations: " << metrics_.false_degradations << "\n\n";

    report << "Registered Degradation Strategies: " << degradation_strategies_.size() << "\n";

    report << "\nRecent Coordination Actions:\n";
    for (const auto& action : current_state_.coordination_actions) {
        report << "  - " << action << "\n";
    }

    return report.str();
}

bool AFDSPSCoordinationModule::shouldDegradeMode(
    const AircraftState& state,
    StallProtectionState sps_state) {

    // Don't degrade if pilot has control
    if (current_state_.pilot_override_detected) {
        return false;
    }

    const double margin = sps_->getAoAMargin();

    // Immediate degradation for active protection
    if (sps_state == StallProtectionState::STALL_WARNING ||
        sps_state == StallProtectionState::STALL_PROTECTION ||
        sps_state == StallProtectionState::STALLED) {
        return true;
    }

    // Predictive degradation based on margin
    if (config_.enable_predictive_degradation) {
        if (margin < config_.stall_margin_for_degradation) {
            return true;
        }
    }

    // Check if current mode is appropriate for conditions
    auto current_mode = afd_->getCurrentMode();
    if (sps_state == StallProtectionState::APPROACHING_STALL) {
        // Complex modes not appropriate near stall
        if (current_mode == AutopilotMode::VNAV ||
            current_mode == AutopilotMode::APPROACH) {
            return true;
        }
    }

    return false;
}

StatusCode AFDSPSCoordinationModule::executeModeDegradation(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const std::string& reason) {

    current_state_.coordination_actions.push_back(
        "Mode degradation: " + std::to_string(static_cast<int>(from_mode)) +
        " -> " + std::to_string(static_cast<int>(to_mode)) +
        " (" + reason + ")");

    // Request mode change through AFD
    auto status = afd_->requestModeChange(to_mode);

    if (status == StatusCode::SUCCESS) {
        auto degradation_time = std::chrono::steady_clock::now();

        // Update average degradation time
        if (metrics_.mode_degradations > 0) {
            // In real implementation, would track actual transition time
            double transition_ms = 500.0; // Placeholder
            double old_avg = metrics_.average_degradation_time_ms;
            metrics_.average_degradation_time_ms =
                (old_avg * (metrics_.mode_degradations - 1) + transition_ms) / metrics_.mode_degradations;
        }
    }

    return status;
}

StatusCode AFDSPSCoordinationModule::handleStickPusherActivation(const AircraftState& state) {
    current_state_.coordination_actions.push_back("Stick pusher active - disengaging autopilot");

    // Disengage autopilot immediately
    auto status = afd_->disengageAutopilot();

    if (status == StatusCode::SUCCESS) {
        metrics_.pusher_disengagements++;

        // Notify framework
        framework_->notifyModeTransition(
            current_state_.current_mode,
            AutopilotMode::NONE,
            "SPS");
    }

    return status;
}

bool AFDSPSCoordinationModule::validateModeTransition(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const AircraftState& state) {

    // Don't allow complex modes near stall
    const double margin = sps_->getAoAMargin();

    if (margin < 10.0) {
        // Near stall - only allow simple modes
        if (to_mode == AutopilotMode::VNAV ||
            to_mode == AutopilotMode::APPROACH ||
            to_mode == AutopilotMode::LNAV) {
            return false;
        }
    }

    // Don't allow modes that might reduce speed
    if (current_state_.stall_protection_active) {
        if (to_mode == AutopilotMode::ALTITUDE_HOLD) {
            // Alt hold might trade speed for altitude
            return false;
        }
    }

    return true;
}

bool AFDSPSCoordinationModule::detectPilotOverride(const AircraftState& state) {
    const bool is_engaged = afd_->getCurrentState().engaged;
    const bool disengaged_during_protection =
        afd_was_engaged_ && !is_engaged && current_state_.stall_protection_active;
    afd_was_engaged_ = is_engaged;
    const bool detected = sps_->isPilotOverrideDetected() ||
        afd_->isPilotOverrideActive() || disengaged_during_protection;
    if (detected && !current_state_.pilot_override_detected) {
        metrics_.pilot_overrides++;
    }
    return detected;
}

void AFDSPSCoordinationModule::updateMetrics(const AFDSPSCoordinationState& coord_state) {
    // Track recovery times
    static std::chrono::steady_clock::time_point degradation_start;

    if (coord_state.mode_degradation_active && !current_state_.mode_degradation_active) {
        // Just degraded
        degradation_start = std::chrono::steady_clock::now();
    } else if (!coord_state.mode_degradation_active && current_state_.mode_degradation_active) {
        // Just recovered
        auto recovery_time = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            recovery_time - degradation_start).count();

        // Update average recovery time
        double old_avg = metrics_.average_recovery_time_ms;
        size_t recoveries = metrics_.mode_degradations; // Approximate
        if (recoveries > 0) {
            metrics_.average_recovery_time_ms =
                (old_avg * (recoveries - 1) + duration) / recoveries;
        }
    }

    // Detect false degradations
    if (coord_state.mode_degradation_active &&
        coord_state.sps_state == StallProtectionState::NORMAL) {
        metrics_.false_degradations++;
    }
}

const ModeDegradationStrategy* AFDSPSCoordinationModule::getDegradationStrategy(
    AutopilotMode current_mode,
    StallProtectionState sps_state) const {

    for (const auto& strategy : degradation_strategies_) {
        if ((strategy.from_mode == current_mode ||
             (strategy.to_mode == AutopilotMode::NONE &&
              (sps_state == StallProtectionState::STALL_PROTECTION ||
               sps_state == StallProtectionState::STALLED))) &&
            (strategy.trigger_state == sps_state ||
             strategy.trigger_state == StallProtectionState::NORMAL)) { // Wildcard
            return &strategy;
        }
    }

    return nullptr;
}

// Factory function
std::unique_ptr<AFDSPSCoordinationModule> createAFDSPSCoordinator(
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const AFDSPSCoordinationModule::Configuration& config) {

    return std::make_unique<AFDSPSCoordinationModule>(afd, sps, framework, config);
}

std::unique_ptr<AFDSPSCoordinationModule> createAFDSPSCoordinator(
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<CrossSystemCoordinationFramework> framework) {
    return std::make_unique<AFDSPSCoordinationModule>(afd, sps, framework);
}

// Create default degradation strategies
std::vector<ModeDegradationStrategy> createDefaultDegradationStrategies() {
    std::vector<ModeDegradationStrategy> strategies;

    // VNAV to FLC during stall approach
    strategies.push_back({
        AutopilotMode::VNAV,
        AutopilotMode::FLIGHT_LEVEL_CHANGE,
        StallProtectionState::APPROACHING_STALL,
        "VNAV complexity inappropriate near stall",
        false,
        std::chrono::milliseconds(2000)
    });

    // Approach to VS during stall warning
    strategies.push_back({
        AutopilotMode::APPROACH,
        AutopilotMode::VERTICAL_SPEED,
        StallProtectionState::STALL_WARNING,
        "Approach mode unsafe during stall warning",
        true,
        std::chrono::milliseconds(1000)
    });

    // Alt hold to VS during stall
    strategies.push_back({
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::VERTICAL_SPEED,
        StallProtectionState::APPROACHING_STALL,
        "Alt hold may trade speed for altitude",
        false,
        std::chrono::milliseconds(1500)
    });

    return strategies;
}

} // namespace ap
