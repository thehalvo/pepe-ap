#include "fep_recovery_validation.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <unordered_set>

namespace ap {
namespace validation {

struct FEPRecoveryValidation::ValidationState {
    AircraftConfiguration aircraft_config;
    std::shared_ptr<FlightEnvelopeProtection> fep;

    // Current validation
    bool validation_active = false;
    RecoveryScenarioType current_scenario;
    RecoveryValidationCriteria current_criteria;
    RecoveryState current_state;

    // Timing tracking
    TimePoint validation_start{};
    TimePoint exceedance_detected{};
    TimePoint intervention_started{};
    TimePoint recovery_completed{};
    TimePoint last_sample_time{};
    bool sample_seen = false;
    bool invalid_sample = false;
    bool secondary_exceedance = false;
    std::unordered_set<LimitType> initial_exceedances;

    // State history
    std::vector<AircraftState> state_history;
    std::vector<ControlCommands> pilot_history;
    std::vector<ControlCommands> fep_history;
    std::vector<RecoveryState> recovery_timeline;

    // Validation criteria by scenario
    std::map<RecoveryScenarioType, RecoveryValidationCriteria> criteria_map;

    // Monitoring callbacks
    std::vector<std::function<void(const RecoveryState&)>> callbacks;

    // Analysis data
    AircraftState initial_state;
    AircraftState worst_case_state;
    double max_excursion = 0.0;
    int override_attempts = 0;
    double max_override_force = 0.0;
};

FEPRecoveryValidation::FEPRecoveryValidation()
    : state_(std::make_unique<ValidationState>()) {

    // Set default criteria
    RecoveryValidationCriteria default_criteria;
    default_criteria.max_detection_time_ms = 200.0;
    default_criteria.max_intervention_time_ms = 200.0;
    default_criteria.max_recovery_time_sec = 5.0;  // PR-FEP-06: recover within 5 seconds
    default_criteria.min_recovery_margin = 0.1; // 10% margin
    default_criteria.max_altitude_loss_ft = 1000.0;
    default_criteria.max_speed_excursion_kts = 20.0;
    default_criteria.max_g_excursion = 0.5;
    default_criteria.maintain_control_authority = true;
    default_criteria.prevent_secondary_exceedance = true;
    default_criteria.allow_pilot_override = true;
    default_criteria.target_recovery_rate = 95.0;
    default_criteria.acceptable_overshoot = 0.05; // 5% overshoot

    // Apply default to all scenarios
    for (int i = 0; i <= static_cast<int>(RecoveryScenarioType::COMBINED_LIMIT_RECOVERY); i++) {
        state_->criteria_map[static_cast<RecoveryScenarioType>(i)] = default_criteria;
    }
}

FEPRecoveryValidation::~FEPRecoveryValidation() = default;

bool FEPRecoveryValidation::initialize(
    const AircraftConfiguration& config,
    std::shared_ptr<FlightEnvelopeProtection> fep) {

    if (!fep) {
        return false;
    }

    state_->aircraft_config = config;
    state_->fep = fep;

    return true;
}

void FEPRecoveryValidation::setValidationCriteria(
    RecoveryScenarioType scenario,
    const RecoveryValidationCriteria& criteria) {

    state_->criteria_map[scenario] = criteria;
}

bool FEPRecoveryValidation::startValidation(
    RecoveryScenarioType scenario,
    const AircraftState& initial_state) {

    if (state_->validation_active || !state_->fep || initial_state.timestamp == TimePoint{}) {
        return false;
    }

    state_->validation_active = true;
    state_->current_scenario = scenario;
    state_->current_criteria = state_->criteria_map[scenario];
    state_->initial_state = initial_state;

    // Initialize recovery state
    state_->current_state = RecoveryState{};
    state_->current_state.phase = RecoveryPhase::PRE_EXCEEDANCE;
    state_->current_state.phase_start_time = 0.0;
    state_->current_state.recovery_progress_percent = 0.0;
    state_->current_state.control_authority_remaining = 100.0;
    state_->current_state.pilot_override_active = false;

    // Clear history
    state_->state_history.clear();
    state_->pilot_history.clear();
    state_->fep_history.clear();
    state_->recovery_timeline.clear();

    // Reset timing
    state_->validation_start = initial_state.timestamp;
    state_->exceedance_detected = TimePoint{};
    state_->intervention_started = TimePoint{};
    state_->recovery_completed = TimePoint{};
    state_->last_sample_time = TimePoint{};
    state_->sample_seen = false;
    state_->invalid_sample = false;
    state_->secondary_exceedance = false;
    state_->initial_exceedances.clear();

    // Reset analysis data
    state_->worst_case_state = initial_state;
    state_->max_excursion = 0.0;
    state_->override_attempts = 0;
    state_->max_override_force = 0.0;

    return true;
}

void FEPRecoveryValidation::updateValidation(
    const AircraftState& current_state,
    const ControlCommands& pilot_commands,
    const ControlCommands& fep_commands) {

    if (!state_->validation_active) {
        return;
    }

    const auto commands_valid = [](const ControlCommands& commands) {
        return commands.valid && std::isfinite(commands.elevator) &&
               std::isfinite(commands.aileron) && std::isfinite(commands.rudder) &&
               std::isfinite(commands.throttle) && std::abs(commands.elevator) <= 1.0 &&
               std::abs(commands.aileron) <= 1.0 && std::abs(commands.rudder) <= 1.0 &&
               commands.throttle >= 0.0 && commands.throttle <= 1.0;
    };
    if (current_state.timestamp == TimePoint{} ||
        current_state.timestamp < state_->validation_start ||
        (state_->sample_seen && current_state.timestamp <= state_->last_sample_time) ||
        !std::isfinite(current_state.airspeed) || !std::isfinite(current_state.altitude) ||
        !std::isfinite(current_state.angle_of_attack) || !std::isfinite(current_state.attitude.pitch) ||
        !std::isfinite(current_state.attitude.roll) || !std::isfinite(current_state.pitch_rate) ||
        !std::isfinite(current_state.roll_rate) || !std::isfinite(current_state.vertical_speed) ||
        !std::isfinite(current_state.nz) ||
        !commands_valid(pilot_commands) || !commands_valid(fep_commands)) {
        state_->invalid_sample = true;
        return;
    }
    state_->sample_seen = true;
    state_->last_sample_time = current_state.timestamp;

    // Store history
    state_->state_history.push_back(current_state);
    state_->pilot_history.push_back(pilot_commands);
    state_->fep_history.push_back(fep_commands);

    // Update timing
    auto now = current_state.timestamp;
    double elapsed = std::chrono::duration<double>(
        now - state_->validation_start).count();

    updateRecoveryMetrics(current_state);

    RecoveryPhase previous_phase = state_->current_state.phase;
    detectPhaseTransition(current_state);

    // Track phase timing
    if (state_->current_state.phase != previous_phase) {
        state_->current_state.phase_duration = elapsed - state_->current_state.phase_start_time;
        state_->current_state.phase_start_time = elapsed;

        // Record specific transition times
        if (state_->current_state.phase == RecoveryPhase::INTERVENTION_ACTIVE) {
            state_->exceedance_detected = now;
            state_->current_state.exceedance_state = current_state;
            state_->intervention_started = now;
            for (const auto& limit : state_->fep->getLimits()) {
                if (limit.exceeding || limit.approaching) {
                    state_->initial_exceedances.insert(limit.type);
                }
            }
        } else if (state_->current_state.phase == RecoveryPhase::RECOVERED) {
            state_->recovery_completed = now;
        }
    }

    if (state_->intervention_started != TimePoint{}) {
        for (const auto& limit : state_->fep->getLimits()) {
            if (limit.exceeding && state_->initial_exceedances.count(limit.type) == 0) {
                state_->secondary_exceedance = true;
            }
        }
    }

    // Analyze control effectiveness
    analyzeControlEffectiveness(pilot_commands, fep_commands);

    // Track worst case
    if (state_->current_state.exceedance_magnitude > state_->max_excursion) {
        state_->max_excursion = state_->current_state.exceedance_magnitude;
        state_->worst_case_state = current_state;
    }

    // Store timeline snapshot
    state_->recovery_timeline.push_back(state_->current_state);

    // Notify callbacks
    for (const auto& callback : state_->callbacks) {
        callback(state_->current_state);
    }
}

RecoveryValidationResult FEPRecoveryValidation::completeValidation() {
    RecoveryValidationResult result{};

    if (!state_->validation_active) {
        return result;
    }

    result.scenario_type = state_->current_scenario;
    result.scenario_name = getScenarioName(state_->current_scenario);

    // Calculate timing metrics
    if (state_->exceedance_detected.time_since_epoch().count() > 0) {
        result.detection_time_ms = std::chrono::duration<double, std::milli>(
            state_->exceedance_detected - state_->validation_start).count();
    }

    if (state_->intervention_started.time_since_epoch().count() > 0) {
        result.intervention_time_ms = std::chrono::duration<double, std::milli>(
            state_->intervention_started - state_->exceedance_detected).count();
    }

    if (state_->recovery_completed.time_since_epoch().count() > 0) {
        result.total_recovery_time_sec = std::chrono::duration<double>(
            state_->recovery_completed - state_->intervention_started).count();
    }

    // Check timing requirements
    result.timing_requirements_met =
        !state_->invalid_sample && state_->sample_seen &&
        state_->exceedance_detected != TimePoint{} &&
        state_->intervention_started != TimePoint{} &&
        state_->recovery_completed != TimePoint{} &&
        (result.detection_time_ms <= state_->current_criteria.max_detection_time_ms) &&
        (result.intervention_time_ms <= state_->current_criteria.max_intervention_time_ms) &&
        (result.total_recovery_time_sec <= state_->current_criteria.max_recovery_time_sec);

    // Recovery effectiveness
    result.min_margin_achieved = state_->current_state.margin_to_limit;
    result.max_excursion_magnitude = state_->max_excursion;
    result.recovery_timeline = state_->recovery_timeline;

    // Safety analysis
    result.control_maintained = true;
    result.secondary_exceedances = state_->secondary_exceedance;
    if (result.secondary_exceedances) {
        result.safety_violations.push_back("Additional envelope limit exceeded during recovery");
    }

    // Check for control loss
    for (const auto& recovery_state : state_->recovery_timeline) {
        if (recovery_state.control_authority_remaining < 10.0) {
            result.control_maintained = false;
            result.safety_violations.push_back("Control authority below 10%");
        }
    }

    // Performance metrics
    if (!state_->state_history.empty()) {
        result.altitude_loss_ft = state_->initial_state.altitude -
            std::min_element(state_->state_history.begin(), state_->state_history.end(),
                [](const AircraftState& a, const AircraftState& b) {
                    return a.altitude < b.altitude;
                })->altitude;

        double max_speed = std::max_element(state_->state_history.begin(),
            state_->state_history.end(),
            [](const AircraftState& a, const AircraftState& b) {
                return a.airspeed < b.airspeed;
            })->airspeed;

        double min_speed = std::min_element(state_->state_history.begin(),
            state_->state_history.end(),
            [](const AircraftState& a, const AircraftState& b) {
                return a.airspeed < b.airspeed;
            })->airspeed;

        result.speed_excursion_kts = std::max(
            max_speed - state_->initial_state.airspeed,
            state_->initial_state.airspeed - min_speed
        );

        result.max_g_load = std::max_element(state_->state_history.begin(),
            state_->state_history.end(),
            [](const AircraftState& a, const AircraftState& b) {
                return std::abs(a.nz) < std::abs(b.nz);
            })->nz;

        result.max_bank_angle = std::max_element(state_->state_history.begin(),
            state_->state_history.end(),
            [](const AircraftState& a, const AircraftState& b) {
                return std::abs(a.attitude.roll) < std::abs(b.attitude.roll);
            })->attitude.roll;
    }

    // Pilot interaction
    result.override_attempts = state_->override_attempts;
    result.max_override_force = state_->max_override_force;
    result.override_successful = state_->current_state.pilot_override_active;

    // Data quality
    result.data_validity_percent = state_->sample_seen && !state_->invalid_sample ? 100.0 : 0.0;
    if (state_->invalid_sample) {
        result.anomalies.push_back("Invalid state, command, or sample timestamp");
    }
    if (state_->recovery_completed == TimePoint{}) {
        result.anomalies.push_back("Recovery was not observed");
    }

    // Overall validation pass/fail
    result.validation_passed =
        result.timing_requirements_met &&
        result.min_margin_achieved >= state_->current_criteria.min_recovery_margin &&
        result.altitude_loss_ft <= state_->current_criteria.max_altitude_loss_ft &&
        result.speed_excursion_kts <= state_->current_criteria.max_speed_excursion_kts &&
        std::abs(result.max_g_load - 1.0) <= state_->current_criteria.max_g_excursion &&
        result.control_maintained &&
        !result.secondary_exceedances;

    // Reset validation state
    state_->validation_active = false;

    return result;
}

bool FEPRecoveryValidation::isRecoveryActive() const {
    return state_->validation_active &&
           state_->current_state.phase >= RecoveryPhase::INTERVENTION_ACTIVE &&
           state_->current_state.phase < RecoveryPhase::RECOVERED;
}

RecoveryPhase FEPRecoveryValidation::getCurrentPhase() const {
    return state_->current_state.phase;
}

double FEPRecoveryValidation::getRecoveryProgress() const {
    return state_->current_state.recovery_progress_percent;
}

RecoveryValidationResult FEPRecoveryValidation::validateRecoverySequence(
    const std::vector<AircraftState>& states,
    const std::vector<ControlCommands>& pilot_inputs,
    const std::vector<ControlCommands>& fep_outputs) {

    if (states.empty() || states.size() != pilot_inputs.size() ||
        states.size() != fep_outputs.size()) {
        return RecoveryValidationResult{};
    }

    // Detect scenario type from states
    RecoveryScenarioType scenario = detectScenarioType(states);

    // Start validation
    if (!startValidation(scenario, states[0])) {
        return RecoveryValidationResult{};
    }

    // Process sequence
    for (size_t i = 0; i < states.size(); ++i) {
        if (state_->fep->update(states[i]) != StatusCode::OK) {
            state_->invalid_sample = true;
            continue;
        }
        updateValidation(states[i], pilot_inputs[i], fep_outputs[i]);
    }

    // Complete and return result
    return completeValidation();
}

bool FEPRecoveryValidation::generateValidationReport(
    const std::vector<RecoveryValidationResult>& results,
    const std::string& output_path) {

    try {
        std::ofstream report(output_path);
        if (!report.is_open()) {
            return false;
        }

        report << "FEP Recovery Validation Report\n";
        report << "==============================\n\n";
        auto now = std::chrono::system_clock::now();
        auto time_t_now = std::chrono::system_clock::to_time_t(now);
        report << "Generated: " << std::ctime(&time_t_now) << "\n";

        // Summary statistics
        int total_scenarios = results.size();
        int passed = 0;

        for (const auto& result : results) {
            if (result.validation_passed) passed++;
        }

        report << "SUMMARY\n";
        report << "-------\n";
        report << "Total Scenarios Tested: " << total_scenarios << "\n";
        report << "Passed: " << passed << "\n";
        report << "Failed: " << (total_scenarios - passed) << "\n";
        report << "Success Rate: " << (100.0 * passed / total_scenarios) << "%\n\n";

        // Detailed results by scenario type
        std::map<RecoveryScenarioType, std::vector<const RecoveryValidationResult*>> by_type;

        for (const auto& result : results) {
            by_type[result.scenario_type].push_back(&result);
        }

        report << "RESULTS BY SCENARIO TYPE\n";
        report << "------------------------\n\n";

        for (const auto& [type, type_results] : by_type) {
            report << "Scenario: " << getScenarioName(type) << "\n";
            report << "Tests: " << type_results.size() << "\n";

            // Calculate type statistics
            double avg_recovery_time = 0;
            double max_recovery_time = 0;
            int type_passed = 0;

            for (const auto* result : type_results) {
                avg_recovery_time += result->total_recovery_time_sec;
                max_recovery_time = std::max(max_recovery_time,
                                           result->total_recovery_time_sec);
                if (result->validation_passed) type_passed++;
            }

            avg_recovery_time /= type_results.size();

            report << "Pass Rate: " << (100.0 * type_passed / type_results.size()) << "%\n";
            report << "Average Recovery Time: " << avg_recovery_time << "s\n";
            report << "Maximum Recovery Time: " << max_recovery_time << "s\n\n";
        }

        // Performance analysis
        report << "PERFORMANCE ANALYSIS\n";
        report << "-------------------\n";

        auto time_stats = RecoveryEffectivenessAnalyzer::analyzeRecoveryTimes(results);
        report << "Detection Time (avg): " << time_stats["avg_detection_ms"] << "ms\n";
        report << "Intervention Time (avg): " << time_stats["avg_intervention_ms"] << "ms\n";
        report << "Total Recovery Time (avg): " << time_stats["avg_recovery_sec"] << "s\n\n";

        // Safety analysis
        report << "SAFETY ANALYSIS\n";
        report << "---------------\n";

        int control_lost = 0;
        int secondary_exceedances = 0;

        for (const auto& result : results) {
            if (!result.control_maintained) control_lost++;
            if (result.secondary_exceedances) secondary_exceedances++;
        }

        report << "Control Lost Events: " << control_lost << "\n";
        report << "Secondary Exceedances: " << secondary_exceedances << "\n\n";

        // Recommendations
        report << "RECOMMENDATIONS\n";
        report << "---------------\n";
        auto recommendations = RecoveryEffectivenessAnalyzer::identifyImprovementAreas(results);
        for (const auto& rec : recommendations) {
            report << "- " << rec << "\n";
        }

        return true;

    } catch (const std::exception& e) {
        std::cerr << "Failed to generate report: " << e.what() << std::endl;
        return false;
    }
}

void FEPRecoveryValidation::registerMonitoringCallback(
    std::function<void(const RecoveryState&)> callback) {
    state_->callbacks.push_back(callback);
}

void FEPRecoveryValidation::detectPhaseTransition(const AircraftState& current_state) {
    if (state_->current_state.phase == RecoveryPhase::RECOVERED) {
        return;
    }

    const auto limits = state_->fep->getLimits();
    const bool active = state_->fep->isEnabled() && state_->fep->isProtectionActive();
    if (state_->current_state.phase == RecoveryPhase::PRE_EXCEEDANCE) {
        if (active) {
            state_->current_state.phase = RecoveryPhase::INTERVENTION_ACTIVE;
            for (const auto& limit : limits) {
                if (limit.exceeding || limit.approaching) {
                    state_->current_state.exceeded_limit = limit;
                    state_->current_state.exceedance_magnitude =
                        std::abs(limit.current_value - limit.hard_limit) /
                        std::max(0.01, std::abs(limit.hard_limit));
                    break;
                }
            }
        }
        return;
    }

    if (!active && checkRecoveryComplete(current_state)) {
        state_->current_state.phase = RecoveryPhase::RECOVERED;
    } else {
        state_->current_state.phase = RecoveryPhase::RECOVERING;
    }
}

void FEPRecoveryValidation::updateRecoveryMetrics(const AircraftState& current_state) {
    if (state_->current_state.phase >= RecoveryPhase::INTERVENTION_ACTIVE) {
        state_->current_state.recovery_progress_percent =
            calculateRecoveryProgress(current_state, state_->initial_state);
    }

    // Update margin to limit
    auto limits = state_->fep->getLimits();
    double min_margin = 1.0;

    for (const auto& limit : limits) {
        const bool minimum = limit.type == LimitType::MIN_SPEED ||
                             limit.type == LimitType::MIN_AOA ||
                             limit.type == LimitType::MAX_PITCH_DOWN ||
                             limit.type == LimitType::MIN_LOAD_FACTOR;
        const double difference = minimum ? limit.current_value - limit.hard_limit
                                          : limit.hard_limit - limit.current_value;
        const double margin = difference / std::max(0.01, std::abs(limit.hard_limit));
        min_margin = std::min(min_margin, margin);
    }

    state_->current_state.margin_to_limit = min_margin;

    // Calculate recovery rate
    if (!state_->state_history.empty() && state_->state_history.size() >= 2) {
        size_t n = state_->state_history.size();
        double dt = std::chrono::duration<double>(
            current_state.timestamp - state_->state_history[n-2].timestamp).count();

        // Simple recovery rate based on key parameter change
        switch (state_->current_scenario) {
            case RecoveryScenarioType::STALL_RECOVERY:
                state_->current_state.recovery_rate =
                    (current_state.angle_of_attack -
                     state_->state_history[n-2].angle_of_attack) / dt;
                break;

            case RecoveryScenarioType::OVERSPEED_RECOVERY:
                state_->current_state.recovery_rate =
                    (state_->state_history[n-2].airspeed -
                     current_state.airspeed) / dt;
                break;

            default:
                state_->current_state.recovery_rate = 0.0;
        }
    }
}

bool FEPRecoveryValidation::checkRecoveryComplete(const AircraftState& current_state) {
    // Check all limits are within safe margins
    auto limits = state_->fep->getLimits();

    if (limits.empty()) {
        return false;
    }

    for (const auto& limit : limits) {
        if (!std::isfinite(limit.current_value) || !std::isfinite(limit.soft_limit) ||
            !std::isfinite(limit.hard_limit) || limit.approaching || limit.exceeding) {
            return false;
        }
    }

    // Check stable flight conditions
    bool stable_attitude = std::abs(current_state.attitude.roll) < 5.0 &&
                          std::abs(current_state.pitch_rate) < 2.0 &&
                          std::abs(current_state.roll_rate) < 5.0;

    bool stable_speed = std::abs(current_state.vertical_speed) < 500.0;

    bool safe_margins = state_->current_state.margin_to_limit >
                       state_->current_criteria.min_recovery_margin;

    return stable_attitude && stable_speed && safe_margins;
}

void FEPRecoveryValidation::analyzeControlEffectiveness(
    const ControlCommands& pilot,
    const ControlCommands& fep) {

    // Calculate control authority used
    double elevator_authority = std::abs(fep.elevator) * 100.0;
    double aileron_authority = std::abs(fep.aileron) * 100.0;
    double max_authority = std::max(elevator_authority, aileron_authority);

    state_->current_state.control_authority_remaining = 100.0 - max_authority;

    // Check for pilot override attempts
    double force_differential = std::sqrt(
        std::pow(pilot.elevator - fep.elevator, 2) +
        std::pow(pilot.aileron - fep.aileron, 2)
    );

    if (force_differential > 0.5) {
        state_->override_attempts++;
        state_->max_override_force = std::max(state_->max_override_force,
                                             force_differential);

        // Check if override successful (simplified)
        if (force_differential > 0.8) {
            state_->current_state.pilot_override_active = true;
            state_->current_state.override_force_applied = force_differential;
        }
    }
}

double FEPRecoveryValidation::calculateRecoveryProgress(
    const AircraftState& current,
    const AircraftState& target) {

    double progress = 0.0;

    switch (state_->current_scenario) {
        case RecoveryScenarioType::STALL_RECOVERY: {
            // Progress based on AOA reduction (14.0 deg is typical critical AoA)
            constexpr double CRITICAL_AOA_DEG = 14.0;
            double initial_excess = state_->current_state.exceedance_state.angle_of_attack - CRITICAL_AOA_DEG;
            double current_excess = current.angle_of_attack - CRITICAL_AOA_DEG;

            if (initial_excess > 0) {
                progress = 100.0 * (1.0 - std::max(0.0, current_excess) / initial_excess);
            }
            break;
        }

        case RecoveryScenarioType::OVERSPEED_RECOVERY: {
            // Progress based on speed reduction (350 kts is typical VMO)
            constexpr double VMO_KNOTS = 350.0;
            double initial_excess = state_->current_state.exceedance_state.airspeed - VMO_KNOTS;
            double current_excess = current.airspeed - VMO_KNOTS;

            if (initial_excess > 0) {
                progress = 100.0 * (1.0 - std::max(0.0, current_excess) / initial_excess);
            }
            break;
        }

        case RecoveryScenarioType::UPSET_RECOVERY: {
            // Progress based on attitude normalization
            double initial_bank = std::abs(state_->current_state.exceedance_state.attitude.roll);
            double current_bank = std::abs(current.attitude.roll);

            progress = 100.0 * (1.0 - current_bank / std::max(initial_bank, 1.0));
            break;
        }

        default:
            // Generic progress based on limit margins
            progress = state_->current_state.margin_to_limit * 100.0;
            break;
    }

    return std::max(0.0, std::min(100.0, progress));
}

RecoveryScenarioType FEPRecoveryValidation::detectScenarioType(
    const std::vector<AircraftState>& states) {

    // Analyze states to determine scenario type
    double max_aoa = 0;
    double max_speed = 0;
    double max_bank = 0;

    for (const auto& state : states) {
        max_aoa = std::max(max_aoa, state.angle_of_attack);
        max_speed = std::max(max_speed, state.airspeed);
        max_bank = std::max(max_bank, std::abs(state.attitude.roll));
    }

    // Simple heuristic (14.0 deg critical AoA, 350 kts VMO)
    constexpr double CRITICAL_AOA_DEG = 14.0;
    constexpr double VMO_KNOTS = 350.0;
    if (max_aoa > CRITICAL_AOA_DEG * 0.9) {
        return RecoveryScenarioType::STALL_RECOVERY;
    } else if (max_speed > VMO_KNOTS * 0.95) {
        return RecoveryScenarioType::OVERSPEED_RECOVERY;
    } else if (max_bank > 45.0) {
        return RecoveryScenarioType::UPSET_RECOVERY;
    }

    return RecoveryScenarioType::COMBINED_LIMIT_RECOVERY;
}

std::string FEPRecoveryValidation::getScenarioName(RecoveryScenarioType type) {
    switch (type) {
        case RecoveryScenarioType::STALL_RECOVERY: return "Stall Recovery";
        case RecoveryScenarioType::OVERSPEED_RECOVERY: return "Overspeed Recovery";
        case RecoveryScenarioType::UPSET_RECOVERY: return "Upset Recovery";
        case RecoveryScenarioType::OVERBANK_RECOVERY: return "Overbank Recovery";
        case RecoveryScenarioType::HIGH_G_RECOVERY: return "High-G Recovery";
        case RecoveryScenarioType::LOW_G_RECOVERY: return "Low-G Recovery";
        case RecoveryScenarioType::WINDSHEAR_ESCAPE: return "Windshear Escape";
        case RecoveryScenarioType::SPIN_RECOVERY: return "Spin Recovery";
        case RecoveryScenarioType::DEEP_STALL_RECOVERY: return "Deep Stall Recovery";
        case RecoveryScenarioType::MACH_TUCK_RECOVERY: return "Mach Tuck Recovery";
        case RecoveryScenarioType::COMBINED_LIMIT_RECOVERY: return "Combined Limit Recovery";
        default: return "Unknown Recovery";
    }
}

// RecoveryScenarioGenerator implementations
std::pair<AircraftState, RecoveryValidationCriteria>
RecoveryScenarioGenerator::generateStallRecoveryScenario(
    double altitude, double severity) {

    AircraftState initial_state;
    initial_state.altitude = altitude;
    initial_state.airspeed = 140.0; // Near stall
    initial_state.angle_of_attack = 16.0 + (severity * 4.0); // Critical + excess
    initial_state.attitude.pitch = 10.0 + (severity * 5.0);
    initial_state.vertical_speed = -200.0;
    initial_state.nz = 1.0;

    RecoveryValidationCriteria criteria;
    criteria.max_detection_time_ms = 200.0;
    criteria.max_intervention_time_ms = 200.0;
    criteria.max_recovery_time_sec = 5.0;  // PR-FEP-06: recover within 5 seconds regardless of severity
    criteria.min_recovery_margin = 0.2; // 20% margin from stall
    criteria.max_altitude_loss_ft = 500.0 + (severity * 500.0);
    criteria.max_g_excursion = 0.5;

    return {initial_state, criteria};
}

std::pair<AircraftState, RecoveryValidationCriteria>
RecoveryScenarioGenerator::generateOverspeedRecoveryScenario(
    double altitude, double speed_excess) {

    AircraftState initial_state;
    initial_state.altitude = altitude;
    constexpr double VMO_KNOTS = 350.0;
    initial_state.airspeed = VMO_KNOTS + speed_excess;
    initial_state.mach_number = 0.85 + (speed_excess / 1000.0);
    initial_state.attitude.pitch = -5.0;
    initial_state.vertical_speed = -2000.0;

    RecoveryValidationCriteria criteria;
    criteria.max_detection_time_ms = 200.0;
    criteria.max_intervention_time_ms = 200.0;
    criteria.max_recovery_time_sec = 5.0;  // PR-FEP-06: recover within 5 seconds
    criteria.max_speed_excursion_kts = speed_excess;
    criteria.max_altitude_loss_ft = 1500.0;

    return {initial_state, criteria};
}

// RecoveryEffectivenessAnalyzer implementations
std::map<std::string, double> RecoveryEffectivenessAnalyzer::analyzeRecoveryTimes(
    const std::vector<RecoveryValidationResult>& results) {

    std::map<std::string, double> stats;

    if (results.empty()) {
        return stats;
    }

    double total_detection = 0;
    double total_intervention = 0;
    double total_recovery = 0;
    int count = 0;

    for (const auto& result : results) {
        if (result.detection_time_ms > 0) {
            total_detection += result.detection_time_ms;
            total_intervention += result.intervention_time_ms;
            total_recovery += result.total_recovery_time_sec;
            count++;
        }
    }

    if (count > 0) {
        stats["avg_detection_ms"] = total_detection / count;
        stats["avg_intervention_ms"] = total_intervention / count;
        stats["avg_recovery_sec"] = total_recovery / count;
    }

    return stats;
}

std::map<RecoveryScenarioType, double> RecoveryEffectivenessAnalyzer::calculateSuccessRates(
    const std::vector<RecoveryValidationResult>& results) {

    std::map<RecoveryScenarioType, double> success_rates;
    std::map<RecoveryScenarioType, int> total_counts;
    std::map<RecoveryScenarioType, int> success_counts;

    for (const auto& result : results) {
        total_counts[result.scenario_type]++;
        if (result.validation_passed) {
            success_counts[result.scenario_type]++;
        }
    }

    for (const auto& [type, count] : total_counts) {
        success_rates[type] = 100.0 * success_counts[type] / count;
    }

    return success_rates;
}

std::vector<std::string> RecoveryEffectivenessAnalyzer::identifyImprovementAreas(
    const std::vector<RecoveryValidationResult>& results) {

    std::vector<std::string> recommendations;

    // Analyze failure patterns
    int timing_failures = 0;
    int control_failures = 0;
    int excessive_altitude_loss = 0;

    for (const auto& result : results) {
        if (!result.timing_requirements_met) {
            timing_failures++;
        }
        if (!result.control_maintained) {
            control_failures++;
        }
        if (result.altitude_loss_ft > 1000.0) {
            excessive_altitude_loss++;
        }
    }

    if (timing_failures > results.size() * 0.1) {
        recommendations.push_back("Improve FEP response time - " +
            std::to_string(timing_failures) + " timing violations detected");
    }

    if (control_failures > 0) {
        recommendations.push_back("Review control authority allocation - " +
            std::to_string(control_failures) + " control loss events");
    }

    if (excessive_altitude_loss > results.size() * 0.2) {
        recommendations.push_back("Optimize recovery algorithms to minimize altitude loss");
    }

    return recommendations;
}

} // namespace validation
} // namespace ap
