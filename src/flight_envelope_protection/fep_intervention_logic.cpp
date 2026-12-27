#include "fep_intervention_logic.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace ap {

namespace {

bool controlCommandsDiffer(const ControlCommands& lhs, const ControlCommands& rhs) {
    constexpr double epsilon = 1.0e-12;
    return std::abs(lhs.elevator - rhs.elevator) > epsilon ||
           std::abs(lhs.aileron - rhs.aileron) > epsilon ||
           std::abs(lhs.rudder - rhs.rudder) > epsilon ||
           std::abs(lhs.throttle - rhs.throttle) > epsilon;
}

void appendUniqueLimit(std::vector<LimitType>& limits, LimitType type) {
    if (std::find(limits.begin(), limits.end(), type) == limits.end()) {
        limits.push_back(type);
    }
}

} // namespace

FEPInterventionLogic::FEPInterventionLogic(const AircraftConfiguration& config)
    : config_(config), previous_time_(std::chrono::steady_clock::now()) {

    // Initialize strategies for each limit type
    for (const auto& limit_type : {LimitType::MIN_SPEED, LimitType::MAX_SPEED,
                                   LimitType::MAX_AOA, LimitType::MIN_AOA,
                                   LimitType::MAX_BANK_ANGLE, LimitType::MAX_PITCH_UP,
                                   LimitType::MAX_PITCH_DOWN, LimitType::MAX_LOAD_FACTOR,
                                   LimitType::MIN_LOAD_FACTOR}) {
        InterventionStrategy strategy;
        strategy.limit_type = limit_type;
        strategy.current_level = InterventionLevel::NONE;
        strategy.target_level = InterventionLevel::NONE;
        strategy.transition_progress = 0.0;
        strategy.transition_start = std::chrono::steady_clock::now();
        strategy.transition_duration = std::chrono::milliseconds(500); // Default 500ms transition
        strategy.intervention_authority = 0.0;
        strategy.predictive_enabled = true;
        strategy.prediction_horizon_sec = 3.0; // Default 3 second lookahead

        strategies_[limit_type] = strategy;
    }

    // Initialize control rate limits for smooth operation
    control_rate_limits_[LimitType::MIN_SPEED] = 0.2;      // 0.2/sec elevator rate
    control_rate_limits_[LimitType::MAX_SPEED] = 0.2;      // 0.2/sec elevator rate
    control_rate_limits_[LimitType::MAX_AOA] = 0.25;       // 0.25/sec elevator rate
    control_rate_limits_[LimitType::MIN_AOA] = 0.25;       // 0.25/sec elevator rate
    control_rate_limits_[LimitType::MAX_BANK_ANGLE] = 0.3; // 0.3/sec aileron rate
    control_rate_limits_[LimitType::MAX_PITCH_UP] = 0.2;   // 0.2/sec elevator rate
    control_rate_limits_[LimitType::MAX_PITCH_DOWN] = 0.2; // 0.2/sec elevator rate
    control_rate_limits_[LimitType::MAX_LOAD_FACTOR] = 0.15; // 0.15/sec elevator rate
    control_rate_limits_[LimitType::MIN_LOAD_FACTOR] = 0.15; // 0.15/sec elevator rate
}

StatusCode FEPInterventionLogic::initialize() {
    // Reset all strategies
    for (auto& [type, strategy] : strategies_) {
        strategy.current_level = InterventionLevel::NONE;
        strategy.target_level = InterventionLevel::NONE;
        strategy.transition_progress = 0.0;
        strategy.intervention_authority = 0.0;
    }

    // Clear coordination data
    coordination_.active_limits.clear();
    coordination_.limit_priorities.clear();
    coordination_.intervention_weights.clear();
    coordination_.conflict_detected = false;

    // Reset timing
    last_intervention_time_ = std::chrono::steady_clock::now();
    timing_violations_ = 0;
    total_interventions_ = 0;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "FEP Intervention Logic initialized");

    return StatusCode::OK;
}

StatusCode FEPInterventionLogic::updateStrategies(const AircraftState& state,
                                                 const std::vector<EnvelopeLimit>& limits) {
    // Update multi-axis coordination
    coordination_.active_limits.clear();
    coordination_.limit_priorities.clear();

    for (const auto& limit : limits) {
        auto it = strategies_.find(limit.type);
        if (it == strategies_.end()) {
            continue;
        }

        // Calculate appropriate intervention level
        InterventionLevel target_level = calculateInterventionLevel(limit, state);

        // Update strategy transition
        updateStrategyTransition(it->second, target_level);

        // Track active limits for coordination
        if (target_level != InterventionLevel::NONE) {
            coordination_.active_limits.push_back(limit.type);

            // Assign priority based on severity
            double priority = 0.0;
            if (limit.exceeding) {
                priority = 1.0; // Highest priority for exceeded limits
            } else if (limit.approaching) {
                // Scale priority based on how close to limit
                double margin = std::abs(limit.hard_limit - limit.current_value) /
                               std::abs(limit.hard_limit);
                priority = 1.0 - std::min(1.0, margin);
            }
            coordination_.limit_priorities[limit.type] = priority;
        }
    }

    // Check for conflicts between active protections
    coordination_.conflict_detected = false;
    if (coordination_.active_limits.size() > 1) {
        // Speed vs AoA conflict
        bool has_speed_limit =
            std::find(coordination_.active_limits.begin(), coordination_.active_limits.end(),
                     LimitType::MIN_SPEED) != coordination_.active_limits.end() ||
            std::find(coordination_.active_limits.begin(), coordination_.active_limits.end(),
                     LimitType::MAX_SPEED) != coordination_.active_limits.end();

        bool has_aoa_limit =
            std::find(coordination_.active_limits.begin(), coordination_.active_limits.end(),
                     LimitType::MAX_AOA) != coordination_.active_limits.end();

        if (has_speed_limit && has_aoa_limit) {
            coordination_.conflict_detected = true;
            coordination_.conflict_resolution_strategy = "Prioritize stall protection over speed";
        }
    }

    return StatusCode::OK;
}

InterventionCommand FEPInterventionLogic::applyIntervention(const ControlCommands& commands,
                                                          const AircraftState& state,
                                                          const std::vector<EnvelopeLimit>& limits) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Apply graduated and predictive limits to autopilot control commands for stall, overspeed, and overbank protection");

    auto start_time = std::chrono::steady_clock::now();

    InterventionCommand result;
    result.original = commands;
    result.modified = commands;
    result.max_intervention_level = InterventionLevel::NONE;
    result.total_intervention_authority = 0.0;

    for (const auto& limit : limits) {
        auto strategy_it = strategies_.find(limit.type);
        if (strategy_it == strategies_.end()) {
            continue;
        }

        const InterventionLevel target_level = calculateInterventionLevel(limit, state);
        updateStrategyTransition(strategy_it->second, target_level);
    }

    // Collect active strategies
    std::vector<InterventionStrategy> active_strategies;
    for (const auto& limit : limits) {
        auto it = strategies_.find(limit.type);
        if (std::isfinite(limit.current_value) && it != strategies_.end() &&
            (it->second.current_level != InterventionLevel::NONE ||
             it->second.target_level != InterventionLevel::NONE)) {
            active_strategies.push_back(it->second);

            // Track maximum intervention level
            const InterventionLevel effective_level =
                it->second.current_level != InterventionLevel::NONE
                    ? it->second.current_level
                    : it->second.target_level;
            if (effective_level > result.max_intervention_level) {
                result.max_intervention_level = effective_level;
            }

            // Track limits being enforced
            result.limits_enforced.push_back(limit.type);
        }
    }

    // Apply interventions
    if (!active_strategies.empty()) {
        total_interventions_++;

        // Apply individual limit interventions
        for (const auto& strategy : active_strategies) {
            // Find corresponding limit
            auto limit_it = std::find_if(limits.begin(), limits.end(),
                                       [&strategy](const auto& limit) {
                                           return limit.type == strategy.limit_type;
                                       });

            if (limit_it != limits.end()) {
                const ControlCommands commands_before_limit = result.modified;

                // Apply graduated limiting
                applyGraduatedLimiting(result.modified, strategy, *limit_it, state);

                // Apply predictive intervention if enabled
                if (strategy.predictive_enabled) {
                    applyPredictiveIntervention(result.modified, strategy, *limit_it, state);
                }

                if (controlCommandsDiffer(commands_before_limit, result.modified)) {
                    appendUniqueLimit(result.limits_applied, strategy.limit_type);
                }
            }
        }

        // Coordinate multi-axis interventions
        if (active_strategies.size() > 1) {
            coordinateMultiAxisIntervention(result.modified, active_strategies, state);
        }

        // Calculate total intervention authority
        double total_authority = 0.0;
        for (const auto& strategy : active_strategies) {
            total_authority = std::max(total_authority, strategy.intervention_authority);
        }
        result.total_intervention_authority = total_authority;
    }

    const bool control_modification_requested =
        std::abs(result.modified.elevator - commands.elevator) > 1.0e-12 ||
        std::abs(result.modified.aileron - commands.aileron) > 1.0e-12 ||
        std::abs(result.modified.rudder - commands.rudder) > 1.0e-12;

    auto now = std::chrono::steady_clock::now();
    auto dt = std::chrono::duration<double>(now - previous_time_).count();

    if (!active_strategies.empty() &&
        control_modification_requested &&
        dt > 0.0 && dt < 1.0 &&
        result.max_intervention_level != InterventionLevel::FULL_OVERRIDE) { // Reasonable time step
        // Smooth elevator
        double elevator_rate_limit = 0.2; // Default rate limit
        if (!result.limits_enforced.empty()) {
            auto& limit_type = result.limits_enforced[0];
            if (control_rate_limits_.find(limit_type) != control_rate_limits_.end()) {
                elevator_rate_limit = control_rate_limits_[limit_type];
            }
        }

        result.modified.elevator = applySmoothingFilter(
            previous_commands_.elevator,
            result.modified.elevator,
            elevator_rate_limit,
            dt
        );

        // Smooth aileron
        result.modified.aileron = applySmoothingFilter(
            previous_commands_.aileron,
            result.modified.aileron,
            0.3, // 0.3/sec rate limit
            dt
        );
    }

    // Update previous values
    previous_commands_ = result.modified;
    previous_time_ = now;

    // Calculate processing time
    auto end_time = std::chrono::steady_clock::now();
    result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    // Check DO-178C timing requirement
    if (result.processing_time.count() > 200000) { // 200ms in microseconds
        timing_violations_++;
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "FEP intervention timing violation: " +
                    std::to_string(result.processing_time.count()) +
                    " microseconds exceeds 200ms requirement");
    }

    last_intervention_time_ = end_time;

    return result;
}

InterventionLevel FEPInterventionLogic::calculateInterventionLevel(const EnvelopeLimit& limit,
                                                                 const AircraftState& state) {
    if (!std::isfinite(limit.current_value)) {
        return InterventionLevel::NONE;
    }
    if (!limit.approaching && !limit.exceeding) {
        const auto strategy_it = strategies_.find(limit.type);
        if (strategy_it != strategies_.end() &&
            strategy_it->second.predictive_enabled &&
            strategy_it->second.prediction_horizon_sec > 0.0) {
            const double predicted_value = predictFutureValue(
                state, strategy_it->second.prediction_horizon_sec, limit.type);
            const bool will_exceed =
                limit.type == LimitType::MIN_SPEED ||
                limit.type == LimitType::MIN_AOA ||
                limit.type == LimitType::MIN_LOAD_FACTOR ||
                limit.type == LimitType::MAX_PITCH_DOWN
                    ? predicted_value < limit.hard_limit
                    : predicted_value > limit.hard_limit;
            if (will_exceed) {
                return InterventionLevel::ADVISORY;
            }
        }
        return InterventionLevel::NONE;
    }

    // Calculate normalized distance to limit
    double limit_margin = 0.0;
    if (limit.hard_limit != limit.soft_limit) {
        limit_margin = (limit.current_value - limit.soft_limit) /
                      (limit.hard_limit - limit.soft_limit);
        limit_margin = std::max(0.0, std::min(1.0, std::abs(limit_margin)));
    }

    // Determine intervention level based on margin and limit state
    if (limit.exceeding) {
        // Hard limit exceeded - full override
        return InterventionLevel::FULL_OVERRIDE;
    } else if (limit_margin >= 0.8) {
        // Very close to hard limit
        return InterventionLevel::HARD_LIMIT;
    } else if (limit_margin >= 0.5) {
        // Approaching hard limit
        return InterventionLevel::SOFT_LIMIT;
    } else if (limit.approaching) {
        // Just past soft limit
        return InterventionLevel::ADVISORY;
    }

    return InterventionLevel::NONE;
}

void FEPInterventionLogic::applyGraduatedLimiting(ControlCommands& commands,
                                                 const InterventionStrategy& strategy,
                                                 const EnvelopeLimit& limit,
                                                 const AircraftState& state) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Limit autopilot commands with protection authority for an active envelope limit");

    // Calculate intervention authority based on level and transition
    double authority = strategy.intervention_authority;

    // Apply limit-specific intervention
    switch (limit.type) {
        case LimitType::MAX_SPEED:
        case LimitType::MIN_SPEED: {
            // Speed protection via pitch control
            const double speed_reference =
                limit.type == LimitType::MAX_SPEED && limit.current_value > limit.hard_limit
                    ? limit.hard_limit
                    : limit.soft_limit;
            double speed_error = limit.current_value - speed_reference;
            double pitch_correction = 0.0;

            if (limit.type == LimitType::MAX_SPEED && speed_error > 0) {
                // Overspeed - pitch up
                pitch_correction = -std::min(0.5, speed_error / 20.0); // Max 0.5 nose up
            } else if (limit.type == LimitType::MIN_SPEED && speed_error < 0) {
                // Underspeed - pitch down
                pitch_correction = std::min(0.3, -speed_error / 20.0); // Max 0.3 nose down
            }

            // Apply graduated authority
            double limited_elevator = commands.elevator;
            if (pitch_correction != 0.0) {
                // Blend between pilot command and FEP command based on authority
                limited_elevator = commands.elevator * (1.0 - authority) +
                                 pitch_correction * authority;
            }

            commands.elevator = std::max(-1.0, std::min(1.0, limited_elevator));
            break;
        }

        case LimitType::MAX_AOA:
        case LimitType::MIN_AOA: {
            // AoA protection via pitch control
            double aoa_error = limit.current_value - limit.soft_limit;
            double pitch_correction = 0.0;

            if (limit.type == LimitType::MAX_AOA && aoa_error > 0) {
                // High AoA - push nose down
                pitch_correction = std::min(0.7, aoa_error / 5.0); // Max 0.7 nose down
            } else if (limit.type == LimitType::MIN_AOA && aoa_error < 0) {
                // Low AoA - pull nose up
                pitch_correction = -std::min(0.5, -aoa_error / 5.0); // Max 0.5 nose up
            }

            // Apply with higher authority for AoA (safety critical)
            double safety_boost = 1.2;
            double boosted_authority = std::min(1.0, authority * safety_boost);

            if (pitch_correction != 0.0) {
                double limited_elevator = commands.elevator * (1.0 - boosted_authority) +
                                        pitch_correction * boosted_authority;

                if (limit.type == LimitType::MAX_AOA && commands.elevator >= 0.0) {
                    limited_elevator = commands.elevator;
                }

                commands.elevator = std::max(-1.0, std::min(1.0, limited_elevator));
            }
            break;
        }

        case LimitType::MAX_BANK_ANGLE: {
            // Bank angle protection
            const double bank_angle = std::abs(state.attitude.roll);
            const double transition_span = std::max(0.001, limit.hard_limit - limit.soft_limit);
            double bank_error = bank_angle - limit.soft_limit;
            if (bank_error > 0) {
                int bank_sign = (state.attitude.roll > 0) ? 1 : -1;
                const double bank_protection_factor =
                    std::clamp(bank_error / transition_span, 0.0, 1.0);
                double aileron_correction = 0.0;
                if (bank_angle > limit.hard_limit) {
                    aileron_correction = -bank_sign *
                        std::min(0.8, (bank_angle - limit.hard_limit) / 30.0);
                }

                // Apply graduated limiting
                double limited_aileron = commands.aileron;
                const bool pilot_increases_bank =
                    (bank_sign > 0 && commands.aileron > 0.0) ||
                    (bank_sign < 0 && commands.aileron < 0.0);
                if (pilot_increases_bank) {
                    limited_aileron *= 1.0 - bank_protection_factor * authority;
                }
                if (aileron_correction != 0.0) {
                    limited_aileron = limited_aileron * (1.0 - authority) +
                                      aileron_correction * authority;
                }

                if (std::abs(limited_aileron) >= std::abs(commands.aileron) &&
                    std::abs(commands.aileron) > 0.0) {
                    limited_aileron = commands.aileron * (1.0 - authority);
                }

                commands.aileron = std::max(-1.0, std::min(1.0, limited_aileron));
            }
            break;
        }

        case LimitType::MAX_PITCH_UP:
        case LimitType::MAX_PITCH_DOWN: {
            // Pitch angle protection
            double pitch_error = 0.0;
            double pitch_correction = 0.0;

            if (limit.type == LimitType::MAX_PITCH_UP) {
                pitch_error = state.attitude.pitch - limit.hard_limit;
                if (pitch_error > 0) {
                    pitch_correction = std::min(0.5, pitch_error / 10.0); // Nose down
                }
            } else {
                pitch_error = limit.hard_limit - state.attitude.pitch;
                if (pitch_error > 0) {
                    pitch_correction = -std::min(0.5, pitch_error / 10.0); // Nose up
                }
            }

            if (pitch_correction != 0.0) {
                double limited_elevator = commands.elevator * (1.0 - authority) +
                                        pitch_correction * authority;
                commands.elevator = std::max(-1.0, std::min(1.0, limited_elevator));
            }
            break;
        }

        case LimitType::MAX_LOAD_FACTOR:
        case LimitType::MIN_LOAD_FACTOR: {
            // Load factor protection
            double g_error = 0.0;
            double elevator_correction = 0.0;

            if (limit.type == LimitType::MAX_LOAD_FACTOR) {
                g_error = state.normalLoadFactorG() - limit.soft_limit;
                if (g_error > 0) {
                    elevator_correction = std::min(0.6, g_error / 2.0); // Reduce g
                }
            } else {
                g_error = limit.soft_limit - state.normalLoadFactorG();
                if (g_error > 0) {
                    elevator_correction = -std::min(0.6, g_error / 2.0); // Increase g
                }
            }

            const bool command_can_increase_positive_g =
                limit.type == LimitType::MAX_LOAD_FACTOR && commands.elevator < 0.0;
            const bool command_can_increase_negative_g =
                limit.type == LimitType::MIN_LOAD_FACTOR && commands.elevator > 0.0;

            if (elevator_correction != 0.0 &&
                (command_can_increase_positive_g || command_can_increase_negative_g)) {
                double limited_elevator = commands.elevator * (1.0 - authority) +
                                        elevator_correction * authority;
                commands.elevator = std::max(-1.0, std::min(1.0, limited_elevator));
            }
            break;
        }
    }
}

void FEPInterventionLogic::applyPredictiveIntervention(ControlCommands& commands,
                                                      const InterventionStrategy& strategy,
                                                      const EnvelopeLimit& limit,
                                                      const AircraftState& state) {
    // Predict future value
    double predicted_value = predictFutureValue(state, strategy.prediction_horizon_sec,
                                              limit.type);

    // Check if predicted value will exceed limit
    bool will_exceed = false;
    if (limit.type == LimitType::MIN_SPEED || limit.type == LimitType::MIN_AOA ||
        limit.type == LimitType::MIN_LOAD_FACTOR ||
        limit.type == LimitType::MAX_PITCH_DOWN) {
        will_exceed = predicted_value < limit.hard_limit;
    } else {
        will_exceed = predicted_value > limit.hard_limit;
    }

    if (will_exceed) {
        // Calculate predictive correction factor
        double prediction_factor = 0.3; // 30% intervention for predictive

        // Apply predictive adjustments (gentler than reactive)
        switch (limit.type) {
            case LimitType::MAX_SPEED:
            case LimitType::MIN_SPEED: {
                double speed_trend = (predicted_value - state.airspeed) /
                                   strategy.prediction_horizon_sec;
                double predictive_correction = -speed_trend * 0.02 * prediction_factor;

                commands.elevator = std::max(-1.0, std::min(1.0,
                    commands.elevator + predictive_correction));
                break;
            }

            case LimitType::MAX_AOA: {
                double aoa_trend = (predicted_value - state.angle_of_attack) /
                                 strategy.prediction_horizon_sec;
                if (aoa_trend > 0) { // Increasing AoA
                    double predictive_push = aoa_trend * 0.05 * prediction_factor;
                    commands.elevator = std::max(-1.0, std::min(1.0,
                        commands.elevator + predictive_push));
                }
                break;
            }

            // Add other predictive cases as needed
        }
    }
}

void FEPInterventionLogic::coordinateMultiAxisIntervention(ControlCommands& commands,
                                                          const std::vector<InterventionStrategy>& active_strategies,
                                                          const AircraftState& state) {
    // Calculate intervention weights based on priorities
    double total_priority = 0.0;
    for (const auto& strategy : active_strategies) {
        auto priority_it = coordination_.limit_priorities.find(strategy.limit_type);
        if (priority_it != coordination_.limit_priorities.end()) {
            total_priority += priority_it->second;
        }
    }

    // Normalize weights
    if (total_priority > 0.0) {
        for (const auto& strategy : active_strategies) {
            auto priority_it = coordination_.limit_priorities.find(strategy.limit_type);
            if (priority_it != coordination_.limit_priorities.end()) {
                coordination_.intervention_weights[strategy.limit_type] =
                    priority_it->second / total_priority;
            }
        }
    }

    // Handle specific conflicts
    if (coordination_.conflict_detected) {
        // Speed vs AoA conflict - prioritize stall protection
        auto has_stall = std::find_if(active_strategies.begin(), active_strategies.end(),
                                    [](const auto& s) { return s.limit_type == LimitType::MAX_AOA; });

        if (has_stall != active_strategies.end()) {
            // Reduce speed protection authority when stall protection is active
            for (auto& [type, weight] : coordination_.intervention_weights) {
                if (type == LimitType::MIN_SPEED || type == LimitType::MAX_SPEED) {
                    weight *= 0.5; // Reduce speed protection weight by 50%
                }
            }
        }
    }
}

void FEPInterventionLogic::updateStrategyTransition(InterventionStrategy& strategy,
                                                   InterventionLevel target_level) {
    if (strategy.target_level != target_level) {
        // Start new transition
        strategy.target_level = target_level;
        strategy.transition_start = std::chrono::steady_clock::now();
        strategy.transition_progress = 0.0;
    }

    if (target_level == InterventionLevel::FULL_OVERRIDE) {
        strategy.current_level = target_level;
        strategy.transition_progress = 1.0;
        strategy.intervention_authority = calculateControlAuthority(target_level, 1.0);
        return;
    }

    // Update transition progress
    if (strategy.current_level != strategy.target_level) {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - strategy.transition_start);

        double progress = static_cast<double>(elapsed.count()) /
                         static_cast<double>(strategy.transition_duration.count());

        strategy.transition_progress = std::min(1.0, progress);

        if (strategy.current_level == InterventionLevel::NONE &&
            strategy.target_level != InterventionLevel::NONE) {
            strategy.transition_progress = std::max(strategy.transition_progress, 0.1);
        }

        const double current_authority =
            calculateControlAuthority(strategy.current_level, 1.0);
        const double target_authority =
            calculateControlAuthority(strategy.target_level, 1.0);

        if (strategy.target_level == InterventionLevel::NONE) {
            strategy.intervention_authority =
                current_authority * (1.0 - strategy.transition_progress);
        } else if (strategy.current_level == InterventionLevel::NONE) {
            strategy.intervention_authority =
                target_authority * strategy.transition_progress;
        } else {
            strategy.intervention_authority = current_authority +
                (target_authority - current_authority) * strategy.transition_progress;
        }

        // Complete transition
        if (strategy.transition_progress >= 1.0) {
            strategy.current_level = strategy.target_level;
            strategy.transition_progress = 1.0;
            strategy.intervention_authority = target_authority;
        }
    }
}

double FEPInterventionLogic::calculateControlAuthority(InterventionLevel level,
                                                     double transition_progress) const {
    // Base authority for each level
    double base_authority = 0.0;
    switch (level) {
        case InterventionLevel::NONE:
            base_authority = 0.0;
            break;
        case InterventionLevel::ADVISORY:
            base_authority = 0.15;
            break;
        case InterventionLevel::SOFT_LIMIT:
            base_authority = 0.3; // 30% FEP authority
            break;
        case InterventionLevel::HARD_LIMIT:
            base_authority = 0.7; // 70% FEP authority
            break;
        case InterventionLevel::FULL_OVERRIDE:
            base_authority = 0.95; // 95% FEP authority (5% pilot retained)
            break;
    }

    // Apply smooth transition
    return base_authority * transition_progress;
}

double FEPInterventionLogic::predictFutureValue(const AircraftState& state,
                                               double horizon_sec,
                                               LimitType limit_type) const {
    // Simple linear prediction based on current rates
    // In a real system, this would use more sophisticated prediction models

    switch (limit_type) {
        case LimitType::MAX_SPEED:
        case LimitType::MIN_SPEED: {
            // Predict based on current acceleration (simplified)
            double accel_kts_per_sec = state.nx * 19.4384; // Convert g to kts/s
            return state.airspeed + (accel_kts_per_sec * horizon_sec);
        }

        case LimitType::MAX_AOA:
        case LimitType::MIN_AOA: {
            if (!state.sensor_status.any_aoa_valid || state.sensor_status.all_aoa_invalid ||
                !std::isfinite(state.angle_of_attack) ||
                !std::isfinite(state.aoa_rate_deg_per_sec)) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            return state.angle_of_attack + state.aoa_rate_deg_per_sec * horizon_sec;
        }

        case LimitType::MAX_BANK_ANGLE: {
            // Predict based on roll rate
            return std::abs(state.attitude.roll) +
                   std::abs(state.roll_rate * horizon_sec);
        }

        case LimitType::MAX_LOAD_FACTOR:
        case LimitType::MIN_LOAD_FACTOR: {
            // For now, assume load factor remains similar
            return state.normalLoadFactorG();
        }

        default:
            // Return current value if no prediction model
            return limit_type == LimitType::MAX_PITCH_UP ? state.attitude.pitch :
                   limit_type == LimitType::MAX_PITCH_DOWN ? state.attitude.pitch :
                   0.0;
    }
}

double FEPInterventionLogic::applySmoothingFilter(double original, double target,
                                                double rate_limit, double dt) const {
    // Calculate maximum allowed change
    double max_change = rate_limit * dt;

    // Calculate desired change
    double desired_change = target - original;

    // Limit the change
    double limited_change = std::max(-max_change, std::min(max_change, desired_change));

    // Return smoothed value
    return original + limited_change;
}

void FEPInterventionLogic::setInterventionParameters(LimitType type,
                                                   double soft_threshold,
                                                   double hard_threshold,
                                                   std::chrono::milliseconds transition_time_ms) {
    auto it = strategies_.find(type);
    if (it != strategies_.end()) {
        it->second.transition_duration = transition_time_ms;
        // Thresholds would be used to adjust limit calculations
    }
}

void FEPInterventionLogic::setPredictiveIntervention(LimitType type, bool enabled,
                                                    double horizon_sec) {
    auto it = strategies_.find(type);
    if (it != strategies_.end()) {
        it->second.predictive_enabled = enabled;
        it->second.prediction_horizon_sec = horizon_sec;
    }
}

InterventionStrategy FEPInterventionLogic::getStrategy(LimitType type) const {
    auto it = strategies_.find(type);
    if (it != strategies_.end()) {
        return it->second;
    }

    // Return empty strategy
    InterventionStrategy empty;
    empty.limit_type = type;
    return empty;
}

MultiAxisCoordination FEPInterventionLogic::getCoordinationStatus() const {
    return coordination_;
}

bool FEPInterventionLogic::meetsTimingRequirement() const {
    return timing_violations_ == 0;
}

std::pair<size_t, size_t> FEPInterventionLogic::getInterventionStats() const {
    return std::make_pair(timing_violations_.load(), total_interventions_.load());
}

} // namespace ap
