#include "fep_recovery_trajectory_optimizer.h"
#include "flight_envelope_protection.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>

namespace ap {

namespace {
    constexpr double GRAVITY_MS2 = 9.80665;
    constexpr double FEET_TO_METERS = 0.3048;
    constexpr double KNOTS_TO_MS = 0.514444;
    constexpr double DEG_TO_RAD = M_PI / 180.0;
    constexpr double RAD_TO_DEG = 180.0 / M_PI;

    bool predictedRecoveryReached(const AircraftState& state, const RecoveryScenario& scenario) {
        if (!std::isfinite(state.airspeed) || !std::isfinite(state.angle_of_attack) ||
            !std::isfinite(state.attitude.pitch) || !std::isfinite(state.attitude.roll) ||
            !std::isfinite(state.pitch_rate) || !std::isfinite(state.roll_rate) ||
            !std::isfinite(scenario.target_state.airspeed) ||
            !std::isfinite(scenario.target_state.attitude.pitch) ||
            !std::isfinite(scenario.target_state.attitude.roll) ||
            std::abs(state.airspeed - scenario.target_state.airspeed) >= 5.0 ||
            std::abs(state.attitude.pitch - scenario.target_state.attitude.pitch) >= 2.0 ||
            std::abs(state.attitude.roll - scenario.target_state.attitude.roll) >= 2.0 ||
            std::abs(state.pitch_rate) >= 2.0 || std::abs(state.roll_rate) >= 5.0) {
            return false;
        }

        const auto outside_warning_region = [&state](const EnvelopeLimit& limit) {
            double value = 0.0;
            bool minimum = false;
            switch (limit.type) {
                case LimitType::MIN_SPEED: value = state.airspeed; minimum = true; break;
                case LimitType::MAX_SPEED: value = state.airspeed; break;
                case LimitType::MAX_AOA: value = state.angle_of_attack; break;
                case LimitType::MIN_AOA: value = state.angle_of_attack; minimum = true; break;
                case LimitType::MAX_BANK_ANGLE: value = std::abs(state.attitude.roll); break;
                case LimitType::MAX_PITCH_UP: value = state.attitude.pitch; break;
                case LimitType::MAX_PITCH_DOWN: value = state.attitude.pitch; minimum = true; break;
                case LimitType::MAX_LOAD_FACTOR: value = state.nz; break;
                case LimitType::MIN_LOAD_FACTOR: value = state.nz; minimum = true; break;
            }
            return std::isfinite(value) && std::isfinite(limit.soft_limit) &&
                std::isfinite(limit.hard_limit) &&
                (minimum ? value >= std::max(limit.soft_limit, limit.hard_limit)
                         : value <= std::min(limit.soft_limit, limit.hard_limit));
        };
        return std::all_of(scenario.violated_limits.begin(), scenario.violated_limits.end(),
                           outside_warning_region) &&
               std::all_of(scenario.approaching_limits.begin(), scenario.approaching_limits.end(),
                           outside_warning_region);
    }
}

FEPRecoveryTrajectoryOptimizer::FEPRecoveryTrajectoryOptimizer(
    const AircraftConfiguration& config)
    : config_(config),
      max_optimization_iterations_(100),
      convergence_threshold_(0.001),
      trajectory_resolution_sec_(0.1),
      max_computation_time_(std::chrono::microseconds(0)),
      last_computation_time_(std::chrono::steady_clock::now()),
      has_previous_trajectory_(false),
      has_last_computation_state_(false) {

    // Set default objectives (balanced)
    objectives_.minimize_altitude_loss = 0.25;
    objectives_.minimize_time = 0.20;
    objectives_.maximize_safety_margin = 0.30;
    objectives_.minimize_energy_loss = 0.10;
    objectives_.maximize_comfort = 0.10;
    objectives_.minimize_control_effort = 0.05;

    // Set default constraints per PR-FEP-06: recover within 5 seconds
    constraints_.max_recovery_time_sec = 5.0;
    constraints_.max_altitude_loss_ft = 1000.0;
    constraints_.max_g_load = 2.5;
    constraints_.max_bank_angle_deg = 45.0;
    constraints_.min_safety_margin = 0.1;  // 10% margin
    constraints_.max_pitch_rate_deg_sec = 10.0;
    constraints_.max_roll_rate_deg_sec = 15.0;
    constraints_.max_yaw_rate_deg_sec = 5.0;
    constraints_.allow_negative_g = false;
    constraints_.allow_speed_excursion = true;
}

StatusCode FEPRecoveryTrajectoryOptimizer::initialize() {
    // Reset statistics
    statistics_.clear();
    statistics_["total_optimizations"] = 0;
    statistics_["successful_optimizations"] = 0;
    statistics_["failed_optimizations"] = 0;
    statistics_["avg_computation_time_us"] = 0;
    statistics_["max_computation_time_us"] = 0;
    statistics_["timing_violations"] = 0;

    // Reset timing tracking
    timing_violations_ = 0;
    total_computations_ = 0;
    max_computation_time_ = std::chrono::microseconds(0);
    has_previous_trajectory_ = false;
    has_last_computation_state_ = false;
    last_computation_time_ = std::chrono::steady_clock::now();

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "FEP Recovery Trajectory Optimizer initialized");

    return StatusCode::OK;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::computeOptimalTrajectory(
    const RecoveryScenario& scenario) {

    auto start_time = std::chrono::steady_clock::now();
    last_computation_state_ = scenario.initial_state;
    has_last_computation_state_ = true;

    total_computations_++;

    // Generate multiple candidate trajectories with different strategies
    std::vector<TrajectoryCandidate> candidates;

    // Generate strategy-specific trajectories
    std::vector<std::string> strategies = {
        "aggressive", "conservative", "balanced",
        "energy_optimal", "min_altitude_loss"
    };

    for (const auto& strategy : strategies) {
        RecoveryTrajectory traj = generateTrajectoryForStrategy(scenario, strategy);

        if (traj.feasible) {
            TrajectoryCandidate candidate;
            candidate.trajectory = traj;
            candidate.objective_values = evaluateObjectives(traj, scenario);
            candidate.dominated = false;
            candidates.push_back(candidate);
        }
    }

    // Perform Pareto ranking to find best solutions
    auto ranked_candidates = performParetoRanking(candidates);

    // Select best trajectory based on weighted objectives
    RecoveryTrajectory optimal_trajectory;
    double best_weighted_cost = std::numeric_limits<double>::max();

    for (const auto& candidate : ranked_candidates) {
        if (candidate.dominated) {
            continue;
        }

        double weighted_cost = calculateTrajectoryCost(candidate.trajectory, scenario);

        if (weighted_cost < best_weighted_cost) {
            best_weighted_cost = weighted_cost;
            optimal_trajectory = candidate.trajectory;
        }
    }

    // If no feasible trajectory found, use conservative fallback
    if (!optimal_trajectory.feasible) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "No feasible recovery trajectory predicted");
        optimal_trajectory = generateConservativeRecovery(scenario);
    }

    // Calculate final cost
    optimal_trajectory.trajectory_cost = calculateTrajectoryCost(optimal_trajectory, scenario);

    // Store as previous trajectory for continuity
    previous_trajectory_ = optimal_trajectory;
    has_previous_trajectory_ = true;

    // Measure computation time
    auto end_time = std::chrono::steady_clock::now();
    auto computation_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    // Update statistics
    statistics_["total_optimizations"]++;
    if (optimal_trajectory.feasible) {
        statistics_["successful_optimizations"]++;
    } else {
        statistics_["failed_optimizations"]++;
    }

    double avg_time = statistics_["avg_computation_time_us"];
    double total = statistics_["total_optimizations"];
    statistics_["avg_computation_time_us"] =
        (avg_time * (total - 1) + computation_time.count()) / total;

    if (computation_time > max_computation_time_) {
        max_computation_time_ = computation_time;
        statistics_["max_computation_time_us"] = computation_time.count();
    }

    // Check DO-178C timing requirement (200ms)
    if (computation_time > std::chrono::milliseconds(200)) {
        timing_violations_++;
        statistics_["timing_violations"]++;
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "Recovery trajectory optimization exceeded 200ms: " +
                      std::to_string(computation_time.count()) + "us");
    }

    last_computation_time_ = start_time;

    // Notify callbacks
    for (const auto& callback : callbacks_) {
        callback(optimal_trajectory);
    }


    return optimal_trajectory;
}

std::vector<RecoveryTrajectory> FEPRecoveryTrajectoryOptimizer::computeParetoOptimalTrajectories(
    const RecoveryScenario& scenario,
    size_t num_candidates) {

    auto candidates = generateCandidates(scenario, num_candidates);
    auto ranked = performParetoRanking(candidates);

    std::vector<RecoveryTrajectory> pareto_optimal;
    for (const auto& candidate : ranked) {
        if (!candidate.dominated && candidate.trajectory.feasible) {
            pareto_optimal.push_back(candidate.trajectory);
        }
    }

    return pareto_optimal;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::getRecoveryTrajectory(
    const RecoveryScenario& scenario,
    const std::string& recovery_type) {

    return generateTrajectoryForStrategy(scenario, recovery_type);
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::updateTrajectory(
    const RecoveryTrajectory& current_trajectory,
    const AircraftState& current_state,
    double time_elapsed) {
    RecoveryTrajectory result = current_trajectory;
    updateTrajectoryInPlace(result, current_state, time_elapsed);
    return result;
}

void FEPRecoveryTrajectoryOptimizer::updateTrajectoryInPlace(
    RecoveryTrajectory& result,
    const AircraftState& current_state,
    double time_elapsed) noexcept {
    if (!result.feasible) {
        return;
    }
    if (result.waypoints.empty() || !std::isfinite(time_elapsed) ||
        time_elapsed < 0.0 || time_elapsed > result.total_time_sec) {
        result.feasible = false;
        result.recovery_predicted = false;
        return;
    }

    const auto waypoint = std::lower_bound(
        result.waypoints.begin(), result.waypoints.end(), time_elapsed,
        [](const RecoveryWaypoint& point, double elapsed) { return point.time_sec < elapsed; });
    const AircraftState& target = waypoint == result.waypoints.end()
        ? result.terminal_state : waypoint->target_state;
    if (!std::isfinite(current_state.altitude) || !std::isfinite(current_state.airspeed) ||
        !std::isfinite(current_state.attitude.pitch) || !std::isfinite(current_state.attitude.roll) ||
        !std::isfinite(current_state.angle_of_attack) ||
        std::abs(current_state.altitude - target.altitude) > 100.0 ||
        std::abs(current_state.airspeed - target.airspeed) > 10.0 ||
        std::abs(current_state.attitude.pitch - target.attitude.pitch) > 5.0 ||
        std::abs(current_state.attitude.roll - target.attitude.roll) > 5.0 ||
        std::abs(current_state.angle_of_attack - target.angle_of_attack) > 5.0) {
        result.feasible = false;
        result.recovery_predicted = false;
    }
}

bool FEPRecoveryTrajectoryOptimizer::evaluateFeasibility(
    const RecoveryTrajectory& trajectory,
    const RecoveryScenario& scenario) const {

    return trajectory.recovery_predicted &&
           predictedRecoveryReached(trajectory.terminal_state, scenario) &&
           validateConstraints(trajectory, scenario.constraints);
}

void FEPRecoveryTrajectoryOptimizer::setObjectives(const RecoveryObjectives& objectives) {
    objectives_ = objectives;

    // Normalize weights to sum to 1.0
    double sum = objectives_.minimize_altitude_loss +
                 objectives_.minimize_time +
                 objectives_.maximize_safety_margin +
                 objectives_.minimize_energy_loss +
                 objectives_.maximize_comfort +
                 objectives_.minimize_control_effort;

    if (sum > 0.0) {
        objectives_.minimize_altitude_loss /= sum;
        objectives_.minimize_time /= sum;
        objectives_.maximize_safety_margin /= sum;
        objectives_.minimize_energy_loss /= sum;
        objectives_.maximize_comfort /= sum;
        objectives_.minimize_control_effort /= sum;
    }
}

void FEPRecoveryTrajectoryOptimizer::setConstraints(const RecoveryConstraints& constraints) {
    constraints_ = constraints;
}

std::map<std::string, double> FEPRecoveryTrajectoryOptimizer::getOptimizationStatistics() const {
    return statistics_;
}

bool FEPRecoveryTrajectoryOptimizer::meetsTimingRequirement() const {
    return timing_violations_ == 0;
}

void FEPRecoveryTrajectoryOptimizer::registerTrajectoryCallback(
    std::function<void(const RecoveryTrajectory&)> callback) {
    callbacks_.push_back(callback);
}

std::vector<TrajectoryCandidate> FEPRecoveryTrajectoryOptimizer::generateCandidates(
    const RecoveryScenario& scenario,
    size_t num_candidates) {

    std::vector<TrajectoryCandidate> candidates;
    constraints_ = scenario.constraints;
    if (std::isfinite(constraints_.max_recovery_time_sec)) {
        constraints_.max_recovery_time_sec = std::min(constraints_.max_recovery_time_sec, 5.0);
    }

    // Generate diverse set of candidates with varying parameters
    for (size_t i = 0; i < num_candidates; ++i) {
        // Vary recovery aggressiveness
        double aggressiveness = static_cast<double>(i) / num_candidates;

        RecoveryObjectives varied_objectives = objectives_;
        varied_objectives.minimize_time = aggressiveness;
        varied_objectives.maximize_safety_margin = 1.0 - aggressiveness;

        // Temporarily set varied objectives
        RecoveryObjectives original = objectives_;
        objectives_ = varied_objectives;

        RecoveryTrajectory traj = generateBalancedRecovery(scenario);

        // Restore original objectives
        objectives_ = original;

        if (traj.feasible) {
            TrajectoryCandidate candidate;
            candidate.trajectory = traj;
            candidate.objective_values = evaluateObjectives(traj, scenario);
            candidate.dominated = false;
            candidates.push_back(candidate);
        }
    }

    return candidates;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::generateTrajectoryForStrategy(
    const RecoveryScenario& scenario,
    const std::string& strategy) {

    constraints_ = scenario.constraints;
    if (std::isfinite(constraints_.max_recovery_time_sec)) {
        constraints_.max_recovery_time_sec = std::min(constraints_.max_recovery_time_sec, 5.0);
    }
    if (strategy == "aggressive") {
        return generateAggressiveRecovery(scenario);
    } else if (strategy == "conservative") {
        return generateConservativeRecovery(scenario);
    } else if (strategy == "balanced") {
        return generateBalancedRecovery(scenario);
    } else if (strategy == "energy_optimal") {
        return generateEnergyOptimalRecovery(scenario);
    } else if (strategy == "min_altitude_loss") {
        return generateMinAltitudeLossRecovery(scenario);
    }

    // Default to balanced
    return generateBalancedRecovery(scenario);
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::generateAggressiveRecovery(
    const RecoveryScenario& scenario) {

    RecoveryTrajectory trajectory;
    trajectory.recovery_strategy = "Aggressive - Minimize time to recovery";

    AircraftState current = scenario.initial_state;
    AircraftState target = scenario.target_state;

    double time = 0.0;
    double dt = trajectory_resolution_sec_;

    // Aggressive recovery prioritizes fast intervention
    while (time < constraints_.max_recovery_time_sec &&
           std::isfinite(constraints_.max_recovery_time_sec)) {
        dt = std::min(trajectory_resolution_sec_, constraints_.max_recovery_time_sec - time);
        RecoveryWaypoint waypoint;
        waypoint.time_sec = time;
        waypoint.target_state = current;

        // Calculate aggressive control commands
        ControlCommands commands;

        // Pitch recovery with maximum rate
        double pitch_error = target.attitude.pitch - current.attitude.pitch;
        commands.elevator = std::clamp(-pitch_error * 0.3, -1.0, 1.0);

        // Roll recovery with maximum rate
        double roll_error = target.attitude.roll - current.attitude.roll;
        commands.aileron = std::clamp(roll_error * 0.3, -1.0, 1.0);

        // Throttle adjustment for energy management
        double speed_error = target.airspeed - current.airspeed;
        commands.throttle = std::clamp((current.thrust_setting_pct / 100.0) + speed_error * 0.02, 0.0, 1.0);

        waypoint.required_commands = commands;

        // Propagate dynamics
        current = propagateDynamics(current, commands, dt);

        // Calculate metrics
        waypoint.energy_state = calculateEnergyState(current);
        waypoint.safety_margin = calculateSafetyMargin(current, scenario.violated_limits);
        waypoint.control_authority_used = std::max({
            std::abs(commands.elevator),
            std::abs(commands.aileron),
            std::abs(commands.rudder)
        });

        trajectory.waypoints.push_back(waypoint);

        // Check if recovery complete
        bool pitch_recovered = std::abs(current.attitude.pitch - target.attitude.pitch) < 2.0;
        bool roll_recovered = std::abs(current.attitude.roll - target.attitude.roll) < 2.0;
        bool speed_recovered = std::abs(current.airspeed - target.airspeed) < 5.0;

        time += dt;

        if (pitch_recovered && roll_recovered && speed_recovered &&
            predictedRecoveryReached(current, scenario)) {
            break;
        }
    }

    // Calculate trajectory metrics
    trajectory.total_time_sec = time;
    trajectory.terminal_state = current;
    trajectory.recovery_predicted = !trajectory.waypoints.empty() &&
                                    predictedRecoveryReached(current, scenario);
    trajectory.final_safety_margin = std::min(
        calculateSafetyMargin(current, scenario.violated_limits),
        calculateSafetyMargin(current, scenario.approaching_limits));
    trajectory.altitude_loss_ft = scenario.initial_state.altitude - current.altitude;

    double max_g = 0;
    double max_bank = 0;
    double min_margin = 1.0;

    for (const auto& wp : trajectory.waypoints) {
        max_g = std::max(max_g, std::abs(wp.target_state.nz));
        max_bank = std::max(max_bank, std::abs(wp.target_state.attitude.roll));
        min_margin = std::min(min_margin, wp.safety_margin);
    }

    trajectory.max_g_load = max_g;
    trajectory.max_bank_angle = max_bank;
    trajectory.min_safety_margin = min_margin;
    trajectory.energy_efficiency = calculateEnergyState(current) /
                                   calculateEnergyState(scenario.initial_state);
    trajectory.passenger_comfort_metric = calculateComfortMetric(trajectory);
    trajectory.feasible = evaluateFeasibility(trajectory, scenario);

    return trajectory;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::generateConservativeRecovery(
    const RecoveryScenario& scenario) {

    RecoveryTrajectory trajectory;
    trajectory.recovery_strategy = "Conservative - Maximize safety margins";

    AircraftState current = scenario.initial_state;
    AircraftState target = scenario.target_state;

    double time = 0.0;
    double dt = trajectory_resolution_sec_;

    // Conservative recovery prioritizes safety margins
    while (time < constraints_.max_recovery_time_sec &&
           std::isfinite(constraints_.max_recovery_time_sec)) {
        dt = std::min(trajectory_resolution_sec_, constraints_.max_recovery_time_sec - time);
        RecoveryWaypoint waypoint;
        waypoint.time_sec = time;
        waypoint.target_state = current;

        // Calculate conservative control commands (reduced authority)
        ControlCommands commands;

        // Gentle pitch recovery
        double pitch_error = target.attitude.pitch - current.attitude.pitch;
        commands.elevator = std::clamp(-pitch_error * 0.1, -0.5, 0.5);

        // Gentle roll recovery
        double roll_error = target.attitude.roll - current.attitude.roll;
        commands.aileron = std::clamp(roll_error * 0.1, -0.5, 0.5);

        // Conservative throttle adjustment
        double speed_error = target.airspeed - current.airspeed;
        commands.throttle = std::clamp((current.thrust_setting_pct / 100.0) + speed_error * 0.01, 0.0, 1.0);

        waypoint.required_commands = commands;

        // Propagate dynamics
        current = propagateDynamics(current, commands, dt);

        // Calculate metrics
        waypoint.energy_state = calculateEnergyState(current);
        waypoint.safety_margin = calculateSafetyMargin(current, scenario.violated_limits);
        waypoint.control_authority_used = std::max({
            std::abs(commands.elevator),
            std::abs(commands.aileron),
            std::abs(commands.rudder)
        });

        trajectory.waypoints.push_back(waypoint);

        // Check if recovery complete with tighter tolerances
        bool pitch_recovered = std::abs(current.attitude.pitch - target.attitude.pitch) < 1.0;
        bool roll_recovered = std::abs(current.attitude.roll - target.attitude.roll) < 1.0;
        bool speed_recovered = std::abs(current.airspeed - target.airspeed) < 3.0;

        time += dt;

        if (pitch_recovered && roll_recovered && speed_recovered &&
            waypoint.safety_margin > constraints_.min_safety_margin * 1.5 &&
            predictedRecoveryReached(current, scenario)) {
            break;
        }
    }

    // Calculate trajectory metrics
    trajectory.total_time_sec = time;
    trajectory.terminal_state = current;
    trajectory.recovery_predicted = !trajectory.waypoints.empty() &&
                                    predictedRecoveryReached(current, scenario);
    trajectory.final_safety_margin = std::min(
        calculateSafetyMargin(current, scenario.violated_limits),
        calculateSafetyMargin(current, scenario.approaching_limits));
    trajectory.altitude_loss_ft = scenario.initial_state.altitude - current.altitude;

    double max_g = 0;
    double max_bank = 0;
    double min_margin = 1.0;

    for (const auto& wp : trajectory.waypoints) {
        max_g = std::max(max_g, std::abs(wp.target_state.nz));
        max_bank = std::max(max_bank, std::abs(wp.target_state.attitude.roll));
        min_margin = std::min(min_margin, wp.safety_margin);
    }

    trajectory.max_g_load = max_g;
    trajectory.max_bank_angle = max_bank;
    trajectory.min_safety_margin = min_margin;
    trajectory.energy_efficiency = calculateEnergyState(current) /
                                   calculateEnergyState(scenario.initial_state);
    trajectory.passenger_comfort_metric = calculateComfortMetric(trajectory);
    trajectory.feasible = evaluateFeasibility(trajectory, scenario);

    return trajectory;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::generateBalancedRecovery(
    const RecoveryScenario& scenario) {

    RecoveryTrajectory trajectory;
    trajectory.recovery_strategy = "Balanced - Optimal balance of time and safety";

    AircraftState current = scenario.initial_state;
    AircraftState target = scenario.target_state;

    double time = 0.0;
    double dt = trajectory_resolution_sec_;

    // Balanced recovery uses moderate control authority
    while (time < constraints_.max_recovery_time_sec &&
           std::isfinite(constraints_.max_recovery_time_sec)) {
        dt = std::min(trajectory_resolution_sec_, constraints_.max_recovery_time_sec - time);
        RecoveryWaypoint waypoint;
        waypoint.time_sec = time;
        waypoint.target_state = current;

        // Calculate balanced control commands
        ControlCommands commands;

        // Moderate pitch recovery
        double pitch_error = target.attitude.pitch - current.attitude.pitch;
        commands.elevator = std::clamp(-pitch_error * 0.2, -0.8, 0.8);

        // Moderate roll recovery
        double roll_error = target.attitude.roll - current.attitude.roll;
        commands.aileron = std::clamp(roll_error * 0.2, -0.8, 0.8);

        // Balanced throttle adjustment
        double speed_error = target.airspeed - current.airspeed;
        commands.throttle = std::clamp((current.thrust_setting_pct / 100.0) + speed_error * 0.015, 0.0, 1.0);

        waypoint.required_commands = commands;

        // Propagate dynamics
        current = propagateDynamics(current, commands, dt);

        // Calculate metrics
        waypoint.energy_state = calculateEnergyState(current);
        waypoint.safety_margin = calculateSafetyMargin(current, scenario.violated_limits);
        waypoint.control_authority_used = std::max({
            std::abs(commands.elevator),
            std::abs(commands.aileron),
            std::abs(commands.rudder)
        });

        trajectory.waypoints.push_back(waypoint);

        // Check if recovery complete
        bool pitch_recovered = std::abs(current.attitude.pitch - target.attitude.pitch) < 1.5;
        bool roll_recovered = std::abs(current.attitude.roll - target.attitude.roll) < 1.5;
        bool speed_recovered = std::abs(current.airspeed - target.airspeed) < 4.0;

        time += dt;

        if (pitch_recovered && roll_recovered && speed_recovered &&
            waypoint.safety_margin > constraints_.min_safety_margin &&
            predictedRecoveryReached(current, scenario)) {
            break;
        }
    }

    // Calculate trajectory metrics
    trajectory.total_time_sec = time;
    trajectory.terminal_state = current;
    trajectory.recovery_predicted = !trajectory.waypoints.empty() &&
                                    predictedRecoveryReached(current, scenario);
    trajectory.final_safety_margin = std::min(
        calculateSafetyMargin(current, scenario.violated_limits),
        calculateSafetyMargin(current, scenario.approaching_limits));
    trajectory.altitude_loss_ft = scenario.initial_state.altitude - current.altitude;

    double max_g = 0;
    double max_bank = 0;
    double min_margin = 1.0;

    for (const auto& wp : trajectory.waypoints) {
        max_g = std::max(max_g, std::abs(wp.target_state.nz));
        max_bank = std::max(max_bank, std::abs(wp.target_state.attitude.roll));
        min_margin = std::min(min_margin, wp.safety_margin);
    }

    trajectory.max_g_load = max_g;
    trajectory.max_bank_angle = max_bank;
    trajectory.min_safety_margin = min_margin;
    trajectory.energy_efficiency = calculateEnergyState(current) /
                                   calculateEnergyState(scenario.initial_state);
    trajectory.passenger_comfort_metric = calculateComfortMetric(trajectory);
    trajectory.feasible = evaluateFeasibility(trajectory, scenario);

    return trajectory;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::generateEnergyOptimalRecovery(
    const RecoveryScenario& scenario) {

    RecoveryTrajectory trajectory;
    trajectory.recovery_strategy = "Energy Optimal - Minimize energy loss";

    AircraftState current = scenario.initial_state;
    AircraftState target = scenario.target_state;

    double time = 0.0;
    double dt = trajectory_resolution_sec_;
    double initial_energy = calculateEnergyState(scenario.initial_state);

    while (time < constraints_.max_recovery_time_sec &&
           std::isfinite(constraints_.max_recovery_time_sec)) {
        dt = std::min(trajectory_resolution_sec_, constraints_.max_recovery_time_sec - time);
        RecoveryWaypoint waypoint;
        waypoint.time_sec = time;
        waypoint.target_state = current;

        // Calculate energy-optimal control commands
        ControlCommands commands;

        double current_energy = calculateEnergyState(current);
        double energy_deficit = initial_energy - current_energy;

        // Prioritize maintaining energy through airspeed management
        double speed_error = target.airspeed - current.airspeed;

        // Use pitch to trade altitude for speed if needed
        if (speed_error > 10.0 && energy_deficit > 0.1) {
            // Losing speed, pitch down slightly to gain speed
            commands.elevator = 0.2;
        } else if (speed_error < -10.0) {
            // Excess speed, can trade for altitude
            commands.elevator = -0.15;
        } else {
            // Normal pitch recovery
            double pitch_error = target.attitude.pitch - current.attitude.pitch;
            commands.elevator = std::clamp(-pitch_error * 0.15, -0.6, 0.6);
        }

        // Roll recovery
        double roll_error = target.attitude.roll - current.attitude.roll;
        commands.aileron = std::clamp(roll_error * 0.15, -0.6, 0.6);

        // Throttle management for energy
        if (energy_deficit > 0.15) {
            commands.throttle = std::min(1.0, (current.thrust_setting_pct / 100.0) + 0.05);
        } else if (energy_deficit < -0.15) {
            commands.throttle = std::max(0.0, (current.thrust_setting_pct / 100.0) - 0.02);
        } else {
            commands.throttle = (current.thrust_setting_pct / 100.0);
        }

        waypoint.required_commands = commands;

        // Propagate dynamics
        current = propagateDynamics(current, commands, dt);

        // Calculate metrics
        waypoint.energy_state = calculateEnergyState(current);
        waypoint.safety_margin = calculateSafetyMargin(current, scenario.violated_limits);
        waypoint.control_authority_used = std::max({
            std::abs(commands.elevator),
            std::abs(commands.aileron),
            std::abs(commands.rudder)
        });

        trajectory.waypoints.push_back(waypoint);

        // Check if recovery complete
        bool pitch_recovered = std::abs(current.attitude.pitch - target.attitude.pitch) < 2.0;
        bool roll_recovered = std::abs(current.attitude.roll - target.attitude.roll) < 2.0;
        bool speed_recovered = std::abs(current.airspeed - target.airspeed) < 5.0;
        bool energy_preserved = (current_energy / initial_energy) > 0.85;

        time += dt;

        if (pitch_recovered && roll_recovered && speed_recovered && energy_preserved &&
            predictedRecoveryReached(current, scenario)) {
            break;
        }
    }

    // Calculate trajectory metrics
    trajectory.total_time_sec = time;
    trajectory.terminal_state = current;
    trajectory.recovery_predicted = !trajectory.waypoints.empty() &&
                                    predictedRecoveryReached(current, scenario);
    trajectory.final_safety_margin = std::min(
        calculateSafetyMargin(current, scenario.violated_limits),
        calculateSafetyMargin(current, scenario.approaching_limits));
    trajectory.altitude_loss_ft = scenario.initial_state.altitude - current.altitude;

    double max_g = 0;
    double max_bank = 0;
    double min_margin = 1.0;

    for (const auto& wp : trajectory.waypoints) {
        max_g = std::max(max_g, std::abs(wp.target_state.nz));
        max_bank = std::max(max_bank, std::abs(wp.target_state.attitude.roll));
        min_margin = std::min(min_margin, wp.safety_margin);
    }

    trajectory.max_g_load = max_g;
    trajectory.max_bank_angle = max_bank;
    trajectory.min_safety_margin = min_margin;
    trajectory.energy_efficiency = calculateEnergyState(current) / initial_energy;
    trajectory.passenger_comfort_metric = calculateComfortMetric(trajectory);
    trajectory.feasible = evaluateFeasibility(trajectory, scenario);

    return trajectory;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::generateMinAltitudeLossRecovery(
    const RecoveryScenario& scenario) {

    RecoveryTrajectory trajectory;
    trajectory.recovery_strategy = "Minimum Altitude Loss - Prioritize altitude preservation";

    AircraftState current = scenario.initial_state;
    AircraftState target = scenario.target_state;

    double time = 0.0;
    double dt = trajectory_resolution_sec_;

    while (time < constraints_.max_recovery_time_sec &&
           std::isfinite(constraints_.max_recovery_time_sec)) {
        dt = std::min(trajectory_resolution_sec_, constraints_.max_recovery_time_sec - time);
        RecoveryWaypoint waypoint;
        waypoint.time_sec = time;
        waypoint.target_state = current;

        // Calculate altitude-preserving control commands
        ControlCommands commands;

        // Prioritize pitch up to minimize altitude loss
        double altitude_error = target.altitude - current.altitude;
        double vertical_speed = current.vertical_speed;

        // Counter any descent immediately
        if (vertical_speed < -100.0 || altitude_error > 50.0) {
            commands.elevator = -0.4;
        } else {
            double pitch_error = target.attitude.pitch - current.attitude.pitch;
            commands.elevator = std::clamp(-pitch_error * 0.25, -0.6, 0.6);
        }

        // Roll recovery
        double roll_error = target.attitude.roll - current.attitude.roll;
        commands.aileron = std::clamp(roll_error * 0.2, -0.7, 0.7);

        // Increase throttle to support pitch up
        if (vertical_speed < 0.0) {
            commands.throttle = std::min(1.0, (current.thrust_setting_pct / 100.0) + 0.1);
        } else {
            double speed_error = target.airspeed - current.airspeed;
            commands.throttle = std::clamp((current.thrust_setting_pct / 100.0) + speed_error * 0.02, 0.0, 1.0);
        }

        waypoint.required_commands = commands;

        // Propagate dynamics
        current = propagateDynamics(current, commands, dt);

        // Calculate metrics
        waypoint.energy_state = calculateEnergyState(current);
        waypoint.safety_margin = calculateSafetyMargin(current, scenario.violated_limits);
        waypoint.control_authority_used = std::max({
            std::abs(commands.elevator),
            std::abs(commands.aileron),
            std::abs(commands.rudder)
        });

        trajectory.waypoints.push_back(waypoint);

        // Check if recovery complete
        bool pitch_recovered = std::abs(current.attitude.pitch - target.attitude.pitch) < 2.0;
        bool roll_recovered = std::abs(current.attitude.roll - target.attitude.roll) < 2.0;
        bool altitude_stable = std::abs(current.vertical_speed) < 200.0;

        time += dt;

        if (pitch_recovered && roll_recovered && altitude_stable &&
            predictedRecoveryReached(current, scenario)) {
            break;
        }
    }

    // Calculate trajectory metrics
    trajectory.total_time_sec = time;
    trajectory.terminal_state = current;
    trajectory.recovery_predicted = !trajectory.waypoints.empty() &&
                                    predictedRecoveryReached(current, scenario);
    trajectory.final_safety_margin = std::min(
        calculateSafetyMargin(current, scenario.violated_limits),
        calculateSafetyMargin(current, scenario.approaching_limits));
    trajectory.altitude_loss_ft = scenario.initial_state.altitude - current.altitude;

    double max_g = 0;
    double max_bank = 0;
    double min_margin = 1.0;

    for (const auto& wp : trajectory.waypoints) {
        max_g = std::max(max_g, std::abs(wp.target_state.nz));
        max_bank = std::max(max_bank, std::abs(wp.target_state.attitude.roll));
        min_margin = std::min(min_margin, wp.safety_margin);
    }

    trajectory.max_g_load = max_g;
    trajectory.max_bank_angle = max_bank;
    trajectory.min_safety_margin = min_margin;
    trajectory.energy_efficiency = calculateEnergyState(current) /
                                   calculateEnergyState(scenario.initial_state);
    trajectory.passenger_comfort_metric = calculateComfortMetric(trajectory);
    trajectory.feasible = evaluateFeasibility(trajectory, scenario);

    return trajectory;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::optimizeTrajectoryGradient(
    const RecoveryTrajectory& initial_trajectory,
    const RecoveryScenario& scenario,
    size_t max_iterations) {

    RecoveryTrajectory optimized = initial_trajectory;
    double current_cost = calculateTrajectoryCost(optimized, scenario);

    for (size_t iter = 0; iter < max_iterations; ++iter) {
        // Perturb trajectory waypoints slightly
        RecoveryTrajectory perturbed = optimized;

        // Adjust control commands slightly for each waypoint
        for (auto& waypoint : perturbed.waypoints) {
            double delta = 0.05;  // Small perturbation

            waypoint.required_commands.elevator += delta * (rand() / double(RAND_MAX) - 0.5);
            waypoint.required_commands.aileron += delta * (rand() / double(RAND_MAX) - 0.5);
            waypoint.required_commands.throttle += delta * (rand() / double(RAND_MAX) - 0.5);

            // Clamp commands
            waypoint.required_commands.elevator =
                std::clamp(waypoint.required_commands.elevator, -1.0, 1.0);
            waypoint.required_commands.aileron =
                std::clamp(waypoint.required_commands.aileron, -1.0, 1.0);
            waypoint.required_commands.throttle =
                std::clamp(waypoint.required_commands.throttle, 0.0, 1.0);
        }

        // Re-propagate trajectory
        AircraftState state = scenario.initial_state;
        for (size_t i = 0; i < perturbed.waypoints.size(); ++i) {
            state = propagateDynamics(state,
                                     perturbed.waypoints[i].required_commands,
                                     trajectory_resolution_sec_);
            perturbed.waypoints[i].target_state = state;
        }

        // Recalculate metrics
        perturbed.min_safety_margin = 1.0;
        for (auto& wp : perturbed.waypoints) {
            wp.safety_margin = calculateSafetyMargin(wp.target_state, scenario.violated_limits);
            perturbed.min_safety_margin = std::min(perturbed.min_safety_margin, wp.safety_margin);
        }

        // Evaluate cost
        double new_cost = calculateTrajectoryCost(perturbed, scenario);

        // Accept if improved
        if (new_cost < current_cost) {
            optimized = perturbed;
            current_cost = new_cost;
        }

        // Check convergence
        if (std::abs(new_cost - current_cost) < convergence_threshold_) {
            break;
        }
    }

    optimized.trajectory_cost = current_cost;
    return optimized;
}

std::vector<TrajectoryCandidate> FEPRecoveryTrajectoryOptimizer::performParetoRanking(
    std::vector<TrajectoryCandidate>& candidates) {

    // Check Pareto dominance for all pairs
    for (size_t i = 0; i < candidates.size(); ++i) {
        candidates[i].dominated = false;
        candidates[i].pareto_rank = 0.0;

        for (size_t j = 0; j < candidates.size(); ++j) {
            if (i != j && dominates(candidates[j].objective_values,
                                   candidates[i].objective_values)) {
                candidates[i].dominated = true;
                candidates[i].pareto_rank += 1.0;
            }
        }
    }

    // Sort by Pareto rank
    std::sort(candidates.begin(), candidates.end(),
              [](const TrajectoryCandidate& a, const TrajectoryCandidate& b) {
                  return a.pareto_rank < b.pareto_rank;
              });

    return candidates;
}

double FEPRecoveryTrajectoryOptimizer::calculateTrajectoryCost(
    const RecoveryTrajectory& trajectory,
    const RecoveryScenario& scenario) const {

    if (!trajectory.feasible) {
        return std::numeric_limits<double>::max();
    }

    // Normalize objectives to [0, 1] range
    double norm_altitude_loss = std::min(1.0,
        trajectory.altitude_loss_ft / constraints_.max_altitude_loss_ft);

    double norm_time = std::min(1.0,
        trajectory.total_time_sec / constraints_.max_recovery_time_sec);

    double norm_safety = 1.0 - trajectory.min_safety_margin;

    double norm_energy = 1.0 - trajectory.energy_efficiency;

    double norm_comfort = 1.0 - trajectory.passenger_comfort_metric;

    double norm_control_effort = 0.0;
    for (const auto& wp : trajectory.waypoints) {
        norm_control_effort += wp.control_authority_used;
    }
    norm_control_effort /= trajectory.waypoints.size();

    // Weighted sum of normalized objectives
    double cost = objectives_.minimize_altitude_loss * norm_altitude_loss +
                  objectives_.minimize_time * norm_time +
                  objectives_.maximize_safety_margin * norm_safety +
                  objectives_.minimize_energy_loss * norm_energy +
                  objectives_.maximize_comfort * norm_comfort +
                  objectives_.minimize_control_effort * norm_control_effort;

    return cost;
}

std::vector<double> FEPRecoveryTrajectoryOptimizer::evaluateObjectives(
    const RecoveryTrajectory& trajectory,
    const RecoveryScenario& scenario) const {

    std::vector<double> objectives;
    objectives.push_back(trajectory.altitude_loss_ft);
    objectives.push_back(trajectory.total_time_sec);
    objectives.push_back(-trajectory.min_safety_margin);  // Negative because we maximize
    objectives.push_back(1.0 - trajectory.energy_efficiency);
    objectives.push_back(1.0 - trajectory.passenger_comfort_metric);

    double avg_control = 0.0;
    for (const auto& wp : trajectory.waypoints) {
        avg_control += wp.control_authority_used;
    }
    avg_control /= trajectory.waypoints.size();
    objectives.push_back(avg_control);

    return objectives;
}

bool FEPRecoveryTrajectoryOptimizer::dominates(
    const std::vector<double>& objectives1,
    const std::vector<double>& objectives2) const {

    if (objectives1.size() != objectives2.size()) {
        return false;
    }

    bool at_least_one_better = false;
    for (size_t i = 0; i < objectives1.size(); ++i) {
        if (objectives1[i] > objectives2[i]) {
            return false;  // objectives1 is worse in at least one objective
        }
        if (objectives1[i] < objectives2[i]) {
            at_least_one_better = true;
        }
    }

    return at_least_one_better;
}

AircraftState FEPRecoveryTrajectoryOptimizer::propagateDynamics(
    const AircraftState& state,
    const ControlCommands& commands,
    double dt) const {

    AircraftState next = state;

    // Simplified aircraft dynamics for trajectory planning
    // In production, this would use the full 6-DOF aircraft model

    // Pitch dynamics
    double pitch_rate_change = -commands.elevator * 5.0;  // deg/s^2
    next.pitch_rate += pitch_rate_change * dt;
    next.pitch_rate = std::clamp(next.pitch_rate,
                                 -constraints_.max_pitch_rate_deg_sec,
                                 constraints_.max_pitch_rate_deg_sec);
    next.attitude.pitch += next.pitch_rate * dt;

    // Roll dynamics
    double roll_rate_change = commands.aileron * 10.0;  // deg/s^2
    next.roll_rate += roll_rate_change * dt;
    next.roll_rate = std::clamp(next.roll_rate,
                                -constraints_.max_roll_rate_deg_sec,
                                constraints_.max_roll_rate_deg_sec);
    next.attitude.roll += next.roll_rate * dt;

    // Airspeed dynamics
    double thrust_accel = commands.throttle * 20.0;  // m/s^2
    double drag_accel = -0.04 * state.airspeed;  // Simplified drag
    double pitch_effect = -GRAVITY_MS2 * std::sin(state.attitude.pitch * DEG_TO_RAD);

    double airspeed_accel = thrust_accel + drag_accel + pitch_effect;
    next.airspeed += airspeed_accel * dt / KNOTS_TO_MS;

    // Vertical speed from pitch and airspeed
    next.vertical_speed = next.airspeed * std::sin(next.attitude.pitch * DEG_TO_RAD) *
                          KNOTS_TO_MS / FEET_TO_METERS * 60.0;  // ft/min

    // Altitude integration
    next.altitude += next.vertical_speed * dt / 60.0;  // ft

    // Load factor from pitch rate and bank angle
    double bank_rad = next.attitude.roll * DEG_TO_RAD;
    double pitch_rate_rad = next.pitch_rate * DEG_TO_RAD;
    double load_factor = std::cos(bank_rad) *
                         (1.0 + (next.airspeed * KNOTS_TO_MS * pitch_rate_rad) /
                                  GRAVITY_MS2);
    next.nz = load_factor;

    // AoA estimation from pitch and flight path angle
    const double speed_mps = next.airspeed * KNOTS_TO_MS;
    double flight_path_angle = speed_mps > 0.0
        ? std::asin(std::clamp(next.vertical_speed * FEET_TO_METERS / 60.0 /
                               speed_mps, -1.0, 1.0))
        : std::numeric_limits<double>::quiet_NaN();
    next.angle_of_attack = (next.attitude.pitch * DEG_TO_RAD - flight_path_angle) * RAD_TO_DEG;

    // Throttle tracking
    next.thrust_setting_pct = commands.throttle * 100.0;

    return next;
}

ControlCommands FEPRecoveryTrajectoryOptimizer::calculateRequiredControls(
    const AircraftState& current_state,
    const AircraftState& target_state,
    double dt) const {

    ControlCommands commands;

    // Pitch control
    double pitch_error = target_state.attitude.pitch - current_state.attitude.pitch;
    commands.elevator = std::clamp(-pitch_error * 0.2, -1.0, 1.0);

    // Roll control
    double roll_error = target_state.attitude.roll - current_state.attitude.roll;
    commands.aileron = std::clamp(roll_error * 0.2, -1.0, 1.0);

    // Throttle control
    double speed_error = target_state.airspeed - current_state.airspeed;
    commands.throttle = std::clamp((current_state.thrust_setting_pct / 100.0) + speed_error * 0.01, 0.0, 1.0);

    commands.rudder = 0.0;  // Coordinated turn assumed

    return commands;
}

double FEPRecoveryTrajectoryOptimizer::calculateEnergyState(const AircraftState& state) const {
    // Total energy = kinetic + potential (normalized)
    double kinetic = 0.5 * std::pow(state.airspeed * KNOTS_TO_MS, 2);
    double potential = GRAVITY_MS2 * state.altitude * FEET_TO_METERS;
    double total_energy = kinetic + potential;

    // Normalize to typical cruise energy at 10000 ft and 250 knots
    double cruise_energy = 0.5 * std::pow(250.0 * KNOTS_TO_MS, 2) +
                          GRAVITY_MS2 * 10000.0 * FEET_TO_METERS;

    return total_energy / cruise_energy;
}

double FEPRecoveryTrajectoryOptimizer::calculateSafetyMargin(
    const AircraftState& state,
    const std::vector<EnvelopeLimit>& limits) const {

    if (limits.empty()) {
        return 1.0;  // No limits, full safety margin
    }

    double min_margin = 1.0;

    for (const auto& limit : limits) {
        double current_value = 0.0;
        bool minimum = false;

        // Extract current value based on limit type
        switch (limit.type) {
            case LimitType::MAX_SPEED:
                current_value = state.airspeed;
                break;
            case LimitType::MIN_SPEED:
                current_value = state.airspeed;
                minimum = true;
                break;
            case LimitType::MAX_AOA:
                current_value = state.angle_of_attack;
                break;
            case LimitType::MIN_AOA:
                current_value = state.angle_of_attack;
                minimum = true;
                break;
            case LimitType::MAX_BANK_ANGLE:
                current_value = std::abs(state.attitude.roll);
                break;
            case LimitType::MAX_PITCH_UP:
                current_value = state.attitude.pitch;
                break;
            case LimitType::MAX_PITCH_DOWN:
                current_value = state.attitude.pitch;
                minimum = true;
                break;
            case LimitType::MAX_LOAD_FACTOR:
                current_value = state.nz;
                break;
            case LimitType::MIN_LOAD_FACTOR:
                current_value = state.nz;
                minimum = true;
                break;
            default:
                continue;
        }

        // Calculate margin to hard limit
        if (!std::isfinite(current_value) || !std::isfinite(limit.hard_limit)) {
            return 0.0;
        }
        double margin = (minimum ? current_value - limit.hard_limit
                                 : limit.hard_limit - current_value) /
                       std::max(0.01, std::abs(limit.hard_limit));

        min_margin = std::min(min_margin, std::max(0.0, margin));
    }

    return min_margin;
}

double FEPRecoveryTrajectoryOptimizer::calculateComfortMetric(
    const RecoveryTrajectory& trajectory) const {

    if (trajectory.waypoints.empty()) {
        return 0.0;
    }

    // Calculate jerk (rate of change of acceleration)
    double total_jerk = 0.0;
    double max_jerk = 0.0;

    for (size_t i = 1; i < trajectory.waypoints.size(); ++i) {
        double dg = trajectory.waypoints[i].target_state.nz -
                   trajectory.waypoints[i-1].target_state.nz;
        double dt = trajectory.waypoints[i].time_sec -
                   trajectory.waypoints[i-1].time_sec;

        if (dt > 0) {
            double jerk = std::abs(dg / dt);
            total_jerk += jerk;
            max_jerk = std::max(max_jerk, jerk);
        }
    }

    double avg_jerk = total_jerk / trajectory.waypoints.size();

    // Normalize comfort metric (lower jerk = higher comfort)
    // Typical acceptable jerk is around 1 g/s
    double comfort = 1.0 / (1.0 + avg_jerk);

    return comfort;
}

RecoveryTrajectory FEPRecoveryTrajectoryOptimizer::smoothTrajectory(
    const RecoveryTrajectory& trajectory,
    double smoothing_factor) const {

    if (trajectory.waypoints.size() < 3) {
        return trajectory;
    }

    RecoveryTrajectory smoothed = trajectory;

    // Apply moving average filter to control commands
    for (size_t i = 1; i < smoothed.waypoints.size() - 1; ++i) {
        auto& prev = trajectory.waypoints[i-1].required_commands;
        auto& curr = trajectory.waypoints[i].required_commands;
        auto& next = trajectory.waypoints[i+1].required_commands;

        smoothed.waypoints[i].required_commands.elevator =
            (1.0 - smoothing_factor) * curr.elevator +
            smoothing_factor * 0.5 * (prev.elevator + next.elevator);

        smoothed.waypoints[i].required_commands.aileron =
            (1.0 - smoothing_factor) * curr.aileron +
            smoothing_factor * 0.5 * (prev.aileron + next.aileron);

        smoothed.waypoints[i].required_commands.throttle =
            (1.0 - smoothing_factor) * curr.throttle +
            smoothing_factor * 0.5 * (prev.throttle + next.throttle);
    }

    // Recalculate comfort metric
    smoothed.passenger_comfort_metric = calculateComfortMetric(smoothed);

    return smoothed;
}

bool FEPRecoveryTrajectoryOptimizer::validateConstraints(
    const RecoveryTrajectory& trajectory,
    const RecoveryConstraints& constraints) const {

    if (!trajectory.recovery_predicted || trajectory.waypoints.empty() ||
        !std::isfinite(trajectory.total_time_sec) ||
        !std::isfinite(trajectory.altitude_loss_ft) ||
        !std::isfinite(trajectory.max_g_load) ||
        !std::isfinite(trajectory.max_bank_angle) ||
        !std::isfinite(trajectory.final_safety_margin) ||
        !std::isfinite(constraints.max_recovery_time_sec) ||
        !std::isfinite(constraints.max_altitude_loss_ft) ||
        !std::isfinite(constraints.max_g_load) ||
        !std::isfinite(constraints.max_bank_angle_deg) ||
        !std::isfinite(constraints.min_safety_margin) ||
        !std::isfinite(constraints.max_pitch_rate_deg_sec) ||
        !std::isfinite(constraints.max_roll_rate_deg_sec) ||
        trajectory.total_time_sec <= 0.0 || constraints.max_recovery_time_sec <= 0.0 ||
        trajectory.total_time_sec > constraints.max_recovery_time_sec) {
        return false;
    }

    // Check altitude loss
    if (trajectory.altitude_loss_ft > constraints.max_altitude_loss_ft) {
        return false;
    }

    // Check maximum g-load
    if (trajectory.max_g_load > constraints.max_g_load) {
        return false;
    }

    // Check negative g if not allowed
    if (!constraints.allow_negative_g) {
        for (const auto& wp : trajectory.waypoints) {
            if (wp.target_state.nz < 0.0) {
                return false;
            }
        }
    }

    // Check bank angle
    if (trajectory.max_bank_angle > constraints.max_bank_angle_deg) {
        return false;
    }

    // Check safety margin
    if (trajectory.final_safety_margin < constraints.min_safety_margin) {
        return false;
    }

    if (!std::isfinite(trajectory.terminal_state.nz) ||
        !std::isfinite(trajectory.terminal_state.altitude) ||
        std::abs(trajectory.terminal_state.nz) > constraints.max_g_load ||
        std::abs(trajectory.terminal_state.attitude.roll) > constraints.max_bank_angle_deg ||
        (!constraints.allow_negative_g && trajectory.terminal_state.nz < 0.0)) {
        return false;
    }

    for (const auto& waypoint : trajectory.waypoints) {
        const auto& command = waypoint.required_commands;
        if (!std::isfinite(waypoint.time_sec) || waypoint.time_sec < 0.0 ||
            waypoint.time_sec > trajectory.total_time_sec ||
            !std::isfinite(waypoint.target_state.altitude) ||
            !std::isfinite(waypoint.target_state.airspeed) ||
            !std::isfinite(waypoint.target_state.nz) ||
            !std::isfinite(command.elevator) || std::abs(command.elevator) > 1.0 ||
            !std::isfinite(command.aileron) || std::abs(command.aileron) > 1.0 ||
            !std::isfinite(command.rudder) || std::abs(command.rudder) > 1.0 ||
            !std::isfinite(command.throttle) || command.throttle < 0.0 || command.throttle > 1.0) {
            return false;
        }
    }

    // Check rate limits
    for (size_t i = 1; i < trajectory.waypoints.size(); ++i) {
        double dt = trajectory.waypoints[i].time_sec -
                   trajectory.waypoints[i-1].time_sec;

        if (!std::isfinite(dt) || dt <= 0.0) {
            return false;
        }
        if (dt > 0) {
            double pitch_rate = std::abs(
                trajectory.waypoints[i].target_state.attitude.pitch -
                trajectory.waypoints[i-1].target_state.attitude.pitch) / dt;

            double roll_rate = std::abs(
                trajectory.waypoints[i].target_state.attitude.roll -
                trajectory.waypoints[i-1].target_state.attitude.roll) / dt;

            if (!std::isfinite(pitch_rate) || !std::isfinite(roll_rate) ||
                pitch_rate > constraints.max_pitch_rate_deg_sec ||
                roll_rate > constraints.max_roll_rate_deg_sec) {
                return false;
            }
        }
    }

    return true;
}

// RecoveryTrajectoryLibrary implementation
void RecoveryTrajectoryLibrary::addTrajectory(const std::string& scenario_key,
                                             const RecoveryTrajectory& trajectory) {
    library_[scenario_key] = trajectory;
}

RecoveryTrajectory RecoveryTrajectoryLibrary::getTrajectory(
    const std::string& scenario_key) const {

    auto it = library_.find(scenario_key);
    if (it != library_.end()) {
        return it->second;
    }

    return RecoveryTrajectory();
}

RecoveryTrajectory RecoveryTrajectoryLibrary::findClosestMatch(
    const RecoveryScenario& scenario) const {

    std::string key = generateScenarioKey(scenario);

    // First try exact match
    auto exact = library_.find(key);
    if (exact != library_.end()) {
        return exact->second;
    }

    // Find closest match based on initial state similarity
    // For production, implement more sophisticated matching
    if (!library_.empty()) {
        return library_.begin()->second;
    }

    return RecoveryTrajectory();
}

std::string RecoveryTrajectoryLibrary::generateScenarioKey(
    const RecoveryScenario& scenario) {

    std::ostringstream key;
    key << "alt_" << static_cast<int>(scenario.initial_state.altitude / 1000.0)
        << "_spd_" << static_cast<int>(scenario.initial_state.airspeed / 10.0)
        << "_pitch_" << static_cast<int>(scenario.initial_state.attitude.pitch)
        << "_roll_" << static_cast<int>(scenario.initial_state.attitude.roll);

    return key.str();
}

} // namespace ap
