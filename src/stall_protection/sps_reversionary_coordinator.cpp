#include "sps_reversionary_coordinator.h"
#include "logger.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace ap {

namespace {

bool permitsPusherOverride(const ControlCommands& pilot) {
    return pilot.valid && std::isfinite(pilot.elevator) &&
           pilot.elevator >= -1.0 && pilot.elevator <= 0.0;
}

bool hasValidPilotElevator(const ControlCommands& pilot) {
    return pilot.valid && std::isfinite(pilot.elevator) &&
           pilot.elevator >= -1.0 && pilot.elevator <= 1.0;
}

}

SPSReversionaryCoordinator::SPSReversionaryCoordinator(
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<FlightControlComputer> fcc,
    const Configuration& config)
    : sps_(sps)
    , afd_(afd)
    , fcc_(fcc)
    , config_(config)
    , enabled_(true)
    , previous_input_valid_(false) {

    // Initialize state
    current_state_ = {};
    current_state_.sps_blend_factor = 0.0;
    current_state_.timing_requirement_met = true;

    // Initialize metrics
    metrics_ = {};

    last_update_time_ = std::chrono::steady_clock::now();
}

StatusCode SPSReversionaryCoordinator::initialize() {
    AP_REQUIREMENT_TRACE("STALL-1.2", "Coordinate with autopilot or override pitch commands to reduce AoA");

    std::lock_guard<std::mutex> lock(mutex_);

    Logger::getInstance().log(LogLevel::INFO, Subsystem::STALL_PROTECTION,
        "Initializing SPS Reversionary Coordinator with 200ms timing requirement");

    // Register SPS coordination callback
    auto sps_callback = [this](const ProtectionStatus& status) {
        if (status.system == ProtectionSystem::STALL_PROTECTION && status.active) {
            // Process state change when SPS becomes active
            processSPSStateChange(
                static_cast<StallProtectionState>(static_cast<int>(status.priority)),
                current_state_.sps_state);
        }
        return StatusCode::OK;
    };

    StatusCode status = sps_->registerCoordinationCallback(sps_callback);
    if (status != StatusCode::OK) {
        Logger::getInstance().log(LogLevel::ERROR, Subsystem::STALL_PROTECTION,
            "Failed to register SPS coordination callback");
        return status;
    }

    // Initialize current states
    current_state_.sps_state = sps_->getState();
    current_state_.previous_sps_state = current_state_.sps_state;
    current_state_.current_autopilot_mode = afd_->getActiveMode();
    current_state_.original_autopilot_mode = current_state_.current_autopilot_mode;

    Logger::getInstance().log(LogLevel::INFO, Subsystem::STALL_PROTECTION,
        "SPS Reversionary Coordinator initialized successfully");

    return StatusCode::OK;
}

StatusCode SPSReversionaryCoordinator::coordinate(
    const AircraftState& state,
    const ControlCommands& pilot_input) {

    if (!enabled_) {
        return StatusCode::OK;
    }

    // Start timing measurement
    coordination_start_time_ = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(mutex_);

    // Get current SPS state
    StallProtectionState new_sps_state = sps_->getState();
    const bool physical_override = sps_->isPilotOverrideDetected();
    const bool pusher_active = new_sps_state >= StallProtectionState::STALL_PROTECTION &&
        !physical_override && permitsPusherOverride(pilot_input) &&
        sps_->getStickPusherStatus().active;
    const bool pusher_changed = pusher_active != current_state_.stick_pusher_override;
    if (pusher_changed && pusher_active) ++metrics_.autopilot_overrides;
    current_state_.stick_pusher_override = pusher_active;

    // Check for state transition
    if (new_sps_state != current_state_.sps_state) {
        processSPSStateChange(new_sps_state, current_state_.sps_state);
    }

    // Update autopilot mode tracking
    current_state_.current_autopilot_mode = afd_->getActiveMode();

    // Detect pilot intervention
    const bool pilot_input_changed = detectPilotIntervention(pilot_input);
    current_state_.pilot_intervention_detected = physical_override || pilot_input_changed;

    // Calculate blend factor for control commands
    double target_blend = calculateBlendFactor(new_sps_state, pilot_input);

    // Apply smooth transition if enabled
    if (config_.enable_smooth_transitions) {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();
        if (pusher_changed || (new_sps_state >= StallProtectionState::STALL_WARNING &&
                              new_sps_state != current_state_.sps_state)) {
            current_state_.sps_blend_factor = target_blend;
        } else {
            current_state_.sps_blend_factor = applySmoothTransition(
                target_blend, current_state_.sps_blend_factor, dt);
        }
        last_update_time_ = now;
    } else {
        current_state_.sps_blend_factor = target_blend;
    }

    // Update reversionary mode status
    current_state_.reversionary_mode_active = (current_state_.sps_blend_factor > 0.0);

    // Generate mode recommendation if enabled
    if (config_.enable_mode_recommendations && current_state_.reversionary_mode_active) {
        AutopilotMode recommended = recommendAutopilotMode(state, new_sps_state);
        if (recommended != current_state_.current_autopilot_mode) {
            SPSReversionaryEvent event;
            event.timestamp = std::chrono::steady_clock::now();
            event.new_state = new_sps_state;
            event.old_state = current_state_.sps_state;
            event.description = "Mode change recommended due to stall protection";
            event.requires_autopilot_action = true;
            event.recommended_mode = recommended;

            notifyAutopilot(event);
        }
    }

    // Measure coordination time
    auto end_time = std::chrono::steady_clock::now();
    current_state_.last_coordination_duration =
        std::chrono::duration_cast<std::chrono::microseconds>(end_time - coordination_start_time_);

    // Validate timing requirement
    current_state_.timing_requirement_met = validateTimingRequirement(current_state_.last_coordination_duration);

    // Update metrics
    updateMetrics();

    // Store current state for next cycle
    current_state_.sps_state = new_sps_state;
    previous_pilot_input_ = pilot_input;
    previous_input_valid_ = true;

    // Telemetry recording would go here

    return StatusCode::OK;
}

ControlCommands SPSReversionaryCoordinator::applyReversionaryBehavior(
    const ControlCommands& autopilot_commands,
    const ControlCommands& sps_commands,
    const ControlCommands& pilot_input) {

    AP_REQUIREMENT_TRACE("STALL-5.2", "If Stall Protection triggers while autopilot is active, coordinate or override");

    std::lock_guard<std::mutex> lock(mutex_);

    // Store command values for state tracking
    current_state_.autopilot_elevator_command = autopilot_commands.elevator;
    current_state_.sps_elevator_command = sps_commands.elevator;
    const bool physical_override = sps_->isPilotOverrideDetected();
    if (physical_override) {
        current_state_.stick_pusher_override = false;
        current_state_.pilot_intervention_detected = true;
        current_state_.sps_elevator_command = autopilot_commands.elevator;
    }

    // Start with autopilot commands
    ControlCommands blended_commands = autopilot_commands;

    // Apply blending based on current blend factor
    if (current_state_.sps_blend_factor > 0.0) {
        // Recheck the pilot and actuator in case either changed after coordination.
        const bool pusher_active = !physical_override &&
            current_state_.stick_pusher_override &&
            permitsPusherOverride(pilot_input) && sps_->getStickPusherStatus().active;
        if (pusher_active) {
            blended_commands.elevator = std::max(autopilot_commands.elevator, sps_commands.elevator);
            blended_commands.throttle = blendCommands(
                autopilot_commands.throttle,
                std::max(autopilot_commands.throttle, 0.8), // Ensure power
                current_state_.sps_blend_factor);
        } else if (!physical_override && autopilot_commands.elevator < 0.0) {
            // A warning can limit pitch up without introducing a pitch down command.
            const double limited = std::clamp(sps_commands.elevator, autopilot_commands.elevator, 0.0);
            blended_commands.elevator = blendCommands(
                autopilot_commands.elevator, limited, current_state_.sps_blend_factor);
        }

        // Limit bank angle during stall protection
        if (current_state_.sps_state >= StallProtectionState::STALL_WARNING) {
            double max_bank = 25.0; // degrees
            if (std::abs(blended_commands.aileron) > max_bank / 60.0) {
                blended_commands.aileron = std::copysign(max_bank / 60.0, blended_commands.aileron);
            }
        }
    }

    if (physical_override) {
        if (hasValidPilotElevator(pilot_input)) {
            blended_commands.elevator = pilot_input.elevator;
        }
    } else if (current_state_.pilot_intervention_detected && config_.allow_pilot_override) {
        // Pilot has control, reduce automation authority
        double pilot_authority = 0.8;
        blended_commands.elevator = blendCommands(
            blended_commands.elevator,
            pilot_input.elevator,
            pilot_authority);

        // Alert pilot of mixed control
        for (auto& callback : pilot_callbacks_) {
            callback("CAUTION: Mixed control authority - Stall protection active");
        }
    }

    // Store final blended command
    current_state_.blended_elevator_command = blended_commands.elevator;

    return blended_commands;
}

void SPSReversionaryCoordinator::registerAFDNotificationCallback(AFDNotificationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    afd_callbacks_.push_back(callback);
}

void SPSReversionaryCoordinator::registerPilotAlertCallback(PilotAlertCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    pilot_callbacks_.push_back(callback);
}

SPSReversionaryState SPSReversionaryCoordinator::getCurrentState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_;
}

bool SPSReversionaryCoordinator::isReversionaryModeActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_.reversionary_mode_active;
}

bool SPSReversionaryCoordinator::isTimingCompliant() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_.timing_requirement_met;
}

std::map<std::string, double> SPSReversionaryCoordinator::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> metrics;
    metrics["total_coordinations"] = static_cast<double>(metrics_.total_coordinations);
    metrics["timing_violations"] = static_cast<double>(metrics_.timing_violations);
    metrics["state_transitions"] = static_cast<double>(metrics_.state_transitions);
    metrics["pilot_interventions"] = static_cast<double>(metrics_.pilot_interventions);
    metrics["autopilot_overrides"] = static_cast<double>(metrics_.autopilot_overrides);
    metrics["average_coordination_time_us"] = metrics_.average_coordination_time_us;
    metrics["max_coordination_time_us"] = metrics_.max_coordination_time_us;
    metrics["average_blend_factor"] = metrics_.average_blend_factor;
    metrics["notification_failures"] = static_cast<double>(metrics_.notification_failures);
    metrics["timing_compliance_percentage"] = metrics_.timing_compliance_percentage;

    return metrics;
}

std::string SPSReversionaryCoordinator::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "SPS Reversionary Coordinator Certification Report\n";
    report << "===============================================\n\n";

    report << "DO-178C Compliance:\n";
    report << "  DAL Level: A (Catastrophic)\n";
    report << "  Timing Requirement: 200ms\n";
    report << "  Current Compliance: " << std::fixed << std::setprecision(1)
           << metrics_.timing_compliance_percentage << "%\n\n";

    report << "Current State:\n";
    report << "  SPS State: " << static_cast<int>(current_state_.sps_state) << "\n";
    report << "  Reversionary Active: " << (current_state_.reversionary_mode_active ? "YES" : "NO") << "\n";
    report << "  Stick Pusher Override: " << (current_state_.stick_pusher_override ? "YES" : "NO") << "\n";
    report << "  Blend Factor: " << std::setprecision(2) << current_state_.sps_blend_factor << "\n";
    report << "  Last Coordination Time: " << current_state_.last_coordination_duration.count() << " μs\n";
    report << "  Timing Met: " << (current_state_.timing_requirement_met ? "YES" : "NO") << "\n\n";

    report << "Performance Metrics:\n";
    report << "  Total Coordinations: " << metrics_.total_coordinations << "\n";
    report << "  Timing Violations: " << metrics_.timing_violations << "\n";
    report << "  Average Coordination Time: " << std::setprecision(1)
           << metrics_.average_coordination_time_us << " μs\n";
    report << "  Max Coordination Time: " << metrics_.max_coordination_time_us << " μs\n";
    report << "  State Transitions: " << metrics_.state_transitions << "\n";
    report << "  Autopilot Overrides: " << metrics_.autopilot_overrides << "\n";
    report << "  Pilot Interventions: " << metrics_.pilot_interventions << "\n\n";

    report << "Notification Status:\n";
    report << "  Notifications Sent: " << current_state_.notifications_sent << "\n";
    report << "  Notifications Acknowledged: " << current_state_.notifications_acknowledged << "\n";
    report << "  Notification Failures: " << metrics_.notification_failures << "\n\n";

    report << "Requirements Traceability:\n";
    report << "  STALL-1.2: Autopilot coordination implemented\n";
    report << "  STALL-5.2: Reversionary behavior active\n";
    report << "  Timing: 200ms requirement "
           << (metrics_.timing_compliance_percentage >= 99.9 ? "MET" : "NOT MET") << "\n";

    return report.str();
}

void SPSReversionaryCoordinator::processSPSStateChange(
    StallProtectionState new_state,
    StallProtectionState old_state) {

    Logger::getInstance().log(LogLevel::INFO, Subsystem::STALL_PROTECTION,
        "SPS state transition: " + std::to_string(static_cast<int>(old_state)) +
        " -> " + std::to_string(static_cast<int>(new_state)));

    metrics_.state_transitions++;

    // Create reversionary event
    SPSReversionaryEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.new_state = new_state;
    event.old_state = old_state;

    // Determine event description and requirements
    switch (new_state) {
        case StallProtectionState::APPROACHING_STALL:
            event.description = "Approaching stall - prepare for possible intervention";
            event.requires_autopilot_action = false;
            break;

        case StallProtectionState::STALL_WARNING:
            event.description = "Stall warning active - stick shaker engaged";
            event.requires_autopilot_action = true;
            event.recommended_mode = AutopilotMode::FLIGHT_LEVEL_CHANGE;
            break;

        case StallProtectionState::STALL_PROTECTION:
            event.description = "Stall protection active";
            event.requires_autopilot_action = true;
            event.recommended_mode = AutopilotMode::NONE; // Disengage
            break;

        case StallProtectionState::STALLED:
            event.description = "Aircraft stalled - recovery in progress";
            event.requires_autopilot_action = true;
            event.recommended_mode = AutopilotMode::NONE;
            break;

        default:
            event.description = "Stall protection normal";
            event.requires_autopilot_action = false;
            break;
    }

    // Notify autopilot
    notifyAutopilot(event);

    // Alert pilot if necessary
    if (new_state >= StallProtectionState::STALL_WARNING &&
        old_state < StallProtectionState::STALL_WARNING) {
        for (auto& callback : pilot_callbacks_) {
            callback("STALL WARNING - " + event.description);
        }
    }
}

StatusCode SPSReversionaryCoordinator::notifyAutopilot(const SPSReversionaryEvent& event) {
    auto start_time = std::chrono::steady_clock::now();

    current_state_.notifications_sent++;

    // Call all registered AFD callbacks
    bool any_failure = false;
    for (auto& callback : afd_callbacks_) {
        try {
            callback(event);
            current_state_.notifications_acknowledged++;
        } catch (...) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::STALL_PROTECTION,
                "AFD notification callback failed");
            metrics_.notification_failures++;
            any_failure = true;
        }
    }

    // Check notification timing
    auto duration = std::chrono::steady_clock::now() - start_time;
    if (duration > config_.notification_timeout) {
        Logger::getInstance().log(LogLevel::WARNING, Subsystem::STALL_PROTECTION,
            "AFD notification exceeded timeout: " +
            std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(duration).count()) + " μs");
    }

    return any_failure ? StatusCode::ERROR_GENERAL : StatusCode::OK;
}

double SPSReversionaryCoordinator::calculateBlendFactor(
    StallProtectionState sps_state,
    const ControlCommands& pilot_input) {

    double target_blend = 0.0;

    switch (sps_state) {
        case StallProtectionState::APPROACHING_STALL:
            target_blend = config_.approach_stall_blend;
            break;

        case StallProtectionState::STALL_WARNING:
            target_blend = config_.shaker_blend_factor;
            break;

        case StallProtectionState::STALL_PROTECTION:
            target_blend = current_state_.stick_pusher_override
                ? config_.pusher_blend_factor : config_.shaker_blend_factor;
            break;

        case StallProtectionState::STALLED:
            target_blend = current_state_.stick_pusher_override ? 1.0 : config_.shaker_blend_factor;
            break;

        default:
            target_blend = 0.0;
            break;
    }

    // Reduce blend factor if pilot intervention detected
    if (current_state_.pilot_intervention_detected && config_.allow_pilot_override) {
        target_blend *= 0.5; // Reduce to 50% when pilot intervenes
    }

    return std::clamp(target_blend, 0.0, 1.0);
}

double SPSReversionaryCoordinator::blendCommands(
    double autopilot_cmd,
    double sps_cmd,
    double blend_factor) {

    // Linear blending with safety bias toward SPS
    double blended = (1.0 - blend_factor) * autopilot_cmd + blend_factor * sps_cmd;

    // For critical conditions, ensure SPS command influence
    if (blend_factor > 0.8 && std::abs(sps_cmd) > std::abs(autopilot_cmd)) {
        // Ensure we're moving in the SPS-commanded direction
        if (std::signbit(blended) != std::signbit(sps_cmd)) {
            blended = sps_cmd * 0.5; // At least 50% of SPS command
        }
    }

    return std::clamp(blended, -1.0, 1.0);
}

bool SPSReversionaryCoordinator::detectPilotIntervention(const ControlCommands& pilot_input) {
    if (!previous_input_valid_) {
        return false;
    }

    // Check for significant control input changes
    double elevator_change = std::abs(pilot_input.elevator - previous_pilot_input_.elevator);
    double aileron_change = std::abs(pilot_input.aileron - previous_pilot_input_.aileron);

    // Pilot intervention detected if significant control movement
    bool intervention = (elevator_change > 0.1 || aileron_change > 0.1);

    if (intervention && !current_state_.pilot_intervention_detected) {
        metrics_.pilot_interventions++;
        Logger::getInstance().log(LogLevel::INFO, Subsystem::STALL_PROTECTION, "Pilot intervention detected");
    }

    return intervention;
}

AutopilotMode SPSReversionaryCoordinator::recommendAutopilotMode(
    const AircraftState& state,
    StallProtectionState sps_state) {

    // Get current speed margin
    double speed_margin = sps_->getAoAMargin() * 2.0; // Approximate conversion

    // Unsafe modes can require disengagement before the pusher engages.
    if (sps_state >= StallProtectionState::STALL_PROTECTION) {
        return AutopilotMode::NONE;
    }

    // For stick shaker, recommend simple modes only
    if (sps_state == StallProtectionState::STALL_WARNING) {
        switch (current_state_.current_autopilot_mode) {
            case AutopilotMode::APPROACH:
            case AutopilotMode::VNAV:
                return AutopilotMode::FLIGHT_LEVEL_CHANGE;

            case AutopilotMode::ALTITUDE_HOLD:
                return AutopilotMode::VERTICAL_SPEED;

            default:
                return current_state_.current_autopilot_mode;
        }
    }

    // For approaching stall, avoid complex modes
    if (sps_state == StallProtectionState::APPROACHING_STALL &&
        speed_margin < config_.min_speed_margin_for_complex_modes) {
        if (current_state_.current_autopilot_mode == AutopilotMode::APPROACH) {
            return AutopilotMode::GO_AROUND; // Initiate go-around
        }
    }

    return current_state_.current_autopilot_mode; // No change recommended
}

bool SPSReversionaryCoordinator::validateTimingRequirement(std::chrono::microseconds duration) {
    bool meets_requirement = duration <= config_.max_coordination_time;

    if (!meets_requirement) {
        metrics_.timing_violations++;
        Logger::getInstance().log(LogLevel::WARNING, Subsystem::STALL_PROTECTION,
            "Coordination timing violation: " + std::to_string(duration.count()) +
            " μs exceeds 200ms requirement");
    }

    return meets_requirement;
}

void SPSReversionaryCoordinator::updateMetrics() {
    metrics_.total_coordinations++;

    // Update timing metrics
    double duration_us = static_cast<double>(current_state_.last_coordination_duration.count());

    if (metrics_.total_coordinations == 1) {
        metrics_.average_coordination_time_us = duration_us;
        metrics_.max_coordination_time_us = duration_us;
    } else {
        // Running average
        metrics_.average_coordination_time_us =
            (metrics_.average_coordination_time_us * (metrics_.total_coordinations - 1) + duration_us) /
            metrics_.total_coordinations;

        // Track maximum
        metrics_.max_coordination_time_us = std::max(metrics_.max_coordination_time_us, duration_us);
    }

    // Update blend factor average
    if (current_state_.reversionary_mode_active) {
        static size_t active_count = 0;
        active_count++;
        metrics_.average_blend_factor =
            (metrics_.average_blend_factor * (active_count - 1) + current_state_.sps_blend_factor) /
            active_count;
    }

    // Calculate timing compliance percentage
    size_t compliant_coordinations = metrics_.total_coordinations - metrics_.timing_violations;
    metrics_.timing_compliance_percentage =
        (static_cast<double>(compliant_coordinations) / metrics_.total_coordinations) * 100.0;
}

double SPSReversionaryCoordinator::applySmoothTransition(
    double target_blend,
    double current_blend,
    double dt) {

    // Apply rate limiting to prevent abrupt changes
    double max_change = config_.blend_rate_limit * dt;
    double delta = target_blend - current_blend;

    if (std::abs(delta) > max_change) {
        delta = std::copysign(max_change, delta);
    }

    return std::clamp(current_blend + delta, 0.0, 1.0);
}

// Factory function
std::unique_ptr<SPSReversionaryCoordinator> createSPSReversionaryCoordinator(
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<FlightControlComputer> fcc,
    const SPSReversionaryCoordinator::Configuration& config) {

    return std::make_unique<SPSReversionaryCoordinator>(sps, afd, fcc, config);
}

} // namespace ap
