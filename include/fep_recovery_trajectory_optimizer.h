#ifndef FEP_RECOVERY_TRAJECTORY_OPTIMIZER_H
#define FEP_RECOVERY_TRAJECTORY_OPTIMIZER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <atomic>
#include <vector>
#include <memory>
#include <functional>
#include <chrono>
#include <map>

namespace ap {

enum class LimitType;
struct EnvelopeLimit;

/**
 * @brief Recovery trajectory waypoint
 */
struct RecoveryWaypoint {
    double time_sec = 0.0;              // Time from recovery initiation
    AircraftState target_state;         // Target aircraft state
    ControlCommands required_commands;  // Required control inputs
    double energy_state = 0.0;          // Total energy (kinetic + potential)
    double safety_margin = 1.0;         // Minimum margin to all limits
    double control_authority_used = 0.0; // Control authority utilization (0-1)
};

/**
 * @brief Complete recovery trajectory
 */
struct RecoveryTrajectory {
    std::vector<RecoveryWaypoint> waypoints;
    double total_time_sec = 0.0;        // Total recovery time
    double altitude_loss_ft = 0.0;      // Total altitude loss
    double max_g_load = 0.0;            // Maximum g-load during recovery
    double max_bank_angle = 0.0;        // Maximum bank angle during recovery
    double min_safety_margin = 1.0;     // Minimum safety margin achieved
    double final_safety_margin = 0.0;   // Minimum margin across active limits at the final state
    double energy_efficiency = 0.0;     // Energy efficiency metric (0-1)
    double passenger_comfort_metric = 0.0; // Comfort metric based on accelerations
    double trajectory_cost = 0.0;       // Total trajectory cost (lower is better)
    bool feasible = false;              // Predicted trajectory meets model constraints
    bool recovery_predicted = false;   // The model reached the recovery target
    AircraftState terminal_state;      // Predicted state after the final command
    std::string recovery_strategy;      // Description of recovery strategy
};

/**
 * @brief Recovery optimization objective weights
 */
struct RecoveryObjectives {
    double minimize_altitude_loss = 0.25; // Weight for altitude loss (0-1)
    double minimize_time = 0.20;          // Weight for recovery time (0-1)
    double maximize_safety_margin = 0.30; // Weight for safety margins (0-1)
    double minimize_energy_loss = 0.10;  // Weight for energy preservation (0-1)
    double maximize_comfort = 0.10;      // Weight for passenger comfort (0-1)
    double minimize_control_effort = 0.05; // Weight for control effort (0-1)
};

/**
 * @brief Recovery trajectory constraints
 */
struct RecoveryConstraints {
    double max_recovery_time_sec = 5.0; // Maximum allowable recovery time
    double max_altitude_loss_ft = 1000.0; // Maximum allowable altitude loss
    double max_g_load = 2.5;            // Maximum allowable g-load
    double max_bank_angle_deg = 45.0;   // Maximum allowable bank angle
    double min_safety_margin = 0.0;     // Minimum required safety margin
    double max_pitch_rate_deg_sec = 10.0; // Maximum pitch rate
    double max_roll_rate_deg_sec = 15.0; // Maximum roll rate
    double max_yaw_rate_deg_sec = 5.0;  // Maximum yaw rate
    bool allow_negative_g = false;      // Allow negative g maneuvers
    bool allow_speed_excursion = true;  // Allow temporary speed excursions
};

/**
 * @brief Recovery scenario parameters
 */
struct RecoveryScenario {
    AircraftState initial_state;        // Initial state at recovery start
    AircraftState target_state;         // Desired final state
    std::vector<EnvelopeLimit> violated_limits;  // Currently violated limits
    std::vector<EnvelopeLimit> approaching_limits;  // Limits being approached
    RecoveryConstraints constraints;    // Recovery constraints
    RecoveryObjectives objectives;      // Optimization objectives
    double ambient_temperature_c = 15.0; // Ambient temperature
    double wind_speed_kts = 0.0;         // Wind speed
    double wind_direction_deg = 0.0;     // Wind direction
    double turbulence_intensity = 0.0;   // Turbulence intensity (0-1)
};

/**
 * @brief Recovery trajectory candidate for multi-objective optimization
 */
struct TrajectoryCandidate {
    RecoveryTrajectory trajectory;
    std::vector<double> objective_values;  // Values for each objective
    double pareto_rank = 0.0;            // Pareto ranking (lower is better)
    bool dominated = false;              // Is dominated by another solution
};

/**
 * @brief FEP Recovery Trajectory Optimizer
 *
 * Calculates optimal recovery trajectories from envelope exceedances
 * using multi-objective optimization to balance competing requirements
 *
 * DAL: A (catastrophic failure condition)
 */
class FEPRecoveryTrajectoryOptimizer {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit FEPRecoveryTrajectoryOptimizer(const AircraftConfiguration& config);

    ~FEPRecoveryTrajectoryOptimizer() = default;

    /**
     * @brief Initialize the recovery trajectory optimizer
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Compute optimal recovery trajectory for current scenario
     * @param scenario Recovery scenario parameters
     * @return Optimal recovery trajectory
     */
    RecoveryTrajectory computeOptimalTrajectory(const RecoveryScenario& scenario);

    /**
     * @brief Compute multiple Pareto-optimal recovery trajectories
     * @param scenario Recovery scenario parameters
     * @param num_candidates Number of candidate trajectories to generate
     * @return Vector of Pareto-optimal trajectories
     */
    std::vector<RecoveryTrajectory> computeParetoOptimalTrajectories(
        const RecoveryScenario& scenario,
        size_t num_candidates);

    /**
     * @brief Get recovery trajectory for specific recovery type
     * @param scenario Recovery scenario
     * @param recovery_type Type of recovery (aggressive, conservative, balanced)
     * @return Recovery trajectory
     */
    RecoveryTrajectory getRecoveryTrajectory(const RecoveryScenario& scenario,
                                            const std::string& recovery_type);

    /**
     * @brief Check whether the current state still follows the predicted trajectory
     * @param current_trajectory Current trajectory being executed
     * @param current_state Current aircraft state
     * @param time_elapsed Time elapsed since trajectory generation
     * @return Trajectory with feasibility cleared when it is stale or diverges
     */
    RecoveryTrajectory updateTrajectory(const RecoveryTrajectory& current_trajectory,
                                       const AircraftState& current_state,
                                       double time_elapsed);
    void updateTrajectoryInPlace(RecoveryTrajectory& trajectory,
                                 const AircraftState& current_state,
                                 double time_elapsed) noexcept;

    /**
     * @brief Evaluate trajectory feasibility
     * @param trajectory Trajectory to evaluate
     * @param scenario Recovery scenario
     * @return True if trajectory is physically feasible
     */
    bool evaluateFeasibility(const RecoveryTrajectory& trajectory,
                           const RecoveryScenario& scenario) const;

    /**
     * @brief Set optimization objectives weights
     * @param objectives Objective weights
     */
    void setObjectives(const RecoveryObjectives& objectives);

    /**
     * @brief Set recovery constraints
     * @param constraints Recovery constraints
     */
    void setConstraints(const RecoveryConstraints& constraints);

    /**
     * @brief Get optimization statistics for certification
     * @return Map of statistics
     */
    std::map<std::string, double> getOptimizationStatistics() const;

    /**
     * @brief Verify optimizer meets DO-178C timing requirements
     * @return True if within 200ms computation requirement
     */
    bool meetsTimingRequirement() const;

    /**
     * @brief Register callback for trajectory updates
     * @param callback Function to call when trajectory is computed
     */
    void registerTrajectoryCallback(
        std::function<void(const RecoveryTrajectory&)> callback);

private:
    /**
     * @brief Generate initial trajectory candidates
     * @param scenario Recovery scenario
     * @param num_candidates Number of candidates to generate
     * @return Vector of candidate trajectories
     */
    std::vector<TrajectoryCandidate> generateCandidates(
        const RecoveryScenario& scenario,
        size_t num_candidates);

    /**
     * @brief Generate trajectory using specific strategy
     * @param scenario Recovery scenario
     * @param strategy Recovery strategy name
     * @return Recovery trajectory
     */
    RecoveryTrajectory generateTrajectoryForStrategy(
        const RecoveryScenario& scenario,
        const std::string& strategy);

    /**
     * @brief Generate aggressive recovery trajectory (minimize time)
     * @param scenario Recovery scenario
     * @return Aggressive recovery trajectory
     */
    RecoveryTrajectory generateAggressiveRecovery(const RecoveryScenario& scenario);

    /**
     * @brief Generate conservative recovery trajectory (maximize safety)
     * @param scenario Recovery scenario
     * @return Conservative recovery trajectory
     */
    RecoveryTrajectory generateConservativeRecovery(const RecoveryScenario& scenario);

    /**
     * @brief Generate balanced recovery trajectory
     * @param scenario Recovery scenario
     * @return Balanced recovery trajectory
     */
    RecoveryTrajectory generateBalancedRecovery(const RecoveryScenario& scenario);

    /**
     * @brief Generate energy-optimal recovery trajectory
     * @param scenario Recovery scenario
     * @return Energy-optimal recovery trajectory
     */
    RecoveryTrajectory generateEnergyOptimalRecovery(const RecoveryScenario& scenario);

    /**
     * @brief Generate minimum altitude loss trajectory
     * @param scenario Recovery scenario
     * @return Minimum altitude loss trajectory
     */
    RecoveryTrajectory generateMinAltitudeLossRecovery(const RecoveryScenario& scenario);

    /**
     * @brief Optimize trajectory using gradient descent
     * @param initial_trajectory Initial trajectory guess
     * @param scenario Recovery scenario
     * @param max_iterations Maximum optimization iterations
     * @return Optimized trajectory
     */
    RecoveryTrajectory optimizeTrajectoryGradient(
        const RecoveryTrajectory& initial_trajectory,
        const RecoveryScenario& scenario,
        size_t max_iterations);

    /**
     * @brief Perform Pareto ranking on candidates
     * @param candidates Trajectory candidates
     * @return Ranked candidates
     */
    std::vector<TrajectoryCandidate> performParetoRanking(
        std::vector<TrajectoryCandidate>& candidates);

    /**
     * @brief Calculate trajectory cost function
     * @param trajectory Trajectory to evaluate
     * @param scenario Recovery scenario
     * @return Total cost value
     */
    double calculateTrajectoryCost(const RecoveryTrajectory& trajectory,
                                  const RecoveryScenario& scenario) const;

    /**
     * @brief Evaluate objective values for trajectory
     * @param trajectory Trajectory to evaluate
     * @param scenario Recovery scenario
     * @return Vector of objective values
     */
    std::vector<double> evaluateObjectives(const RecoveryTrajectory& trajectory,
                                          const RecoveryScenario& scenario) const;

    /**
     * @brief Check if one solution dominates another (Pareto dominance)
     * @param objectives1 Objective values for solution 1
     * @param objectives2 Objective values for solution 2
     * @return True if solution 1 dominates solution 2
     */
    bool dominates(const std::vector<double>& objectives1,
                  const std::vector<double>& objectives2) const;

    /**
     * @brief Propagate aircraft dynamics forward
     * @param state Current state
     * @param commands Control commands
     * @param dt Time step
     * @return Next state
     */
    AircraftState propagateDynamics(const AircraftState& state,
                                   const ControlCommands& commands,
                                   double dt) const;

    /**
     * @brief Calculate required control commands for state transition
     * @param current_state Current state
     * @param target_state Target state
     * @param dt Time step
     * @return Required control commands
     */
    ControlCommands calculateRequiredControls(const AircraftState& current_state,
                                             const AircraftState& target_state,
                                             double dt) const;

    /**
     * @brief Calculate energy state
     * @param state Aircraft state
     * @return Total energy (normalized)
     */
    double calculateEnergyState(const AircraftState& state) const;

    /**
     * @brief Calculate safety margin for state
     * @param state Aircraft state
     * @param limits Envelope limits
     * @return Minimum safety margin (0-1)
     */
    double calculateSafetyMargin(const AircraftState& state,
                                const std::vector<EnvelopeLimit>& limits) const;

    /**
     * @brief Calculate passenger comfort metric
     * @param trajectory Recovery trajectory
     * @return Comfort metric (0-1, higher is better)
     */
    double calculateComfortMetric(const RecoveryTrajectory& trajectory) const;

    /**
     * @brief Apply trajectory smoothing
     * @param trajectory Trajectory to smooth
     * @param smoothing_factor Smoothing factor (0-1)
     * @return Smoothed trajectory
     */
    RecoveryTrajectory smoothTrajectory(const RecoveryTrajectory& trajectory,
                                       double smoothing_factor) const;

    /**
     * @brief Validate trajectory against constraints
     * @param trajectory Trajectory to validate
     * @param constraints Recovery constraints
     * @return True if trajectory meets all constraints
     */
    bool validateConstraints(const RecoveryTrajectory& trajectory,
                           const RecoveryConstraints& constraints) const;

    /**
     * @brief Calculate pitch command for altitude recovery
     * @param current_state Current state
     * @param target_altitude Target altitude
     * @param recovery_rate Desired recovery rate
     * @return Pitch command
     */
    double calculatePitchForAltitudeRecovery(const AircraftState& current_state,
                                           double target_altitude,
                                           double recovery_rate) const;

    /**
     * @brief Calculate roll command for bank recovery
     * @param current_state Current state
     * @param target_bank Target bank angle
     * @param recovery_rate Desired recovery rate
     * @return Roll command
     */
    double calculateRollForBankRecovery(const AircraftState& current_state,
                                       double target_bank,
                                       double recovery_rate) const;

    /**
     * @brief Estimate time to recover from current state
     * @param current_state Current state
     * @param target_state Target state
     * @param constraints Recovery constraints
     * @return Estimated recovery time in seconds
     */
    double estimateRecoveryTime(const AircraftState& current_state,
                               const AircraftState& target_state,
                               const RecoveryConstraints& constraints) const;

    // Configuration
    AircraftConfiguration config_;

    // Optimization parameters
    RecoveryObjectives objectives_;
    RecoveryConstraints constraints_;

    // Optimization settings
    size_t max_optimization_iterations_;
    double convergence_threshold_;
    double trajectory_resolution_sec_;  // Time resolution for waypoints

    // Timing tracking for DO-178C compliance
    mutable std::chrono::steady_clock::time_point last_computation_time_;
    mutable std::chrono::microseconds max_computation_time_;
    mutable std::atomic<size_t> timing_violations_{0};
    mutable std::atomic<size_t> total_computations_{0};

    // Statistics
    std::map<std::string, double> statistics_;

    // Callbacks
    std::vector<std::function<void(const RecoveryTrajectory&)>> callbacks_;

    // Previous trajectory for continuity
    RecoveryTrajectory previous_trajectory_;
    bool has_previous_trajectory_;
    AircraftState last_computation_state_;
    bool has_last_computation_state_;
};

/**
 * @brief Recovery trajectory library for pre-computed trajectories
 */
class RecoveryTrajectoryLibrary {
public:
    /**
     * @brief Add trajectory to library
     * @param scenario_key Scenario identifier
     * @param trajectory Recovery trajectory
     */
    void addTrajectory(const std::string& scenario_key,
                      const RecoveryTrajectory& trajectory);

    /**
     * @brief Get trajectory from library
     * @param scenario_key Scenario identifier
     * @return Recovery trajectory (empty if not found)
     */
    RecoveryTrajectory getTrajectory(const std::string& scenario_key) const;

    /**
     * @brief Find closest matching trajectory
     * @param scenario Current scenario
     * @return Closest matching trajectory
     */
    RecoveryTrajectory findClosestMatch(const RecoveryScenario& scenario) const;

    /**
     * @brief Generate scenario key from parameters
     * @param scenario Recovery scenario
     * @return Unique scenario key
     */
    static std::string generateScenarioKey(const RecoveryScenario& scenario);

private:
    std::map<std::string, RecoveryTrajectory> library_;
};

} // namespace ap

#endif // FEP_RECOVERY_TRAJECTORY_OPTIMIZER_H
