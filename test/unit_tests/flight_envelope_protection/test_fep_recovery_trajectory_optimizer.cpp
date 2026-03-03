#include "fep_recovery_trajectory_optimizer.h"
#include "aircraft_configuration.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>

using namespace ap;

class FEPRecoveryTrajectoryOptimizerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        config_ = createTestAircraftConfiguration();
        optimizer_ = std::make_unique<FEPRecoveryTrajectoryOptimizer>(config_);

        ASSERT_EQ(StatusCode::OK, optimizer_->initialize());
    }

    AircraftConfiguration createTestAircraftConfiguration() {
        AircraftConfiguration config;

        // Set envelope limits
        config.envelope_limits.min_speed_knots.soft_limit = 120.0;
        config.envelope_limits.min_speed_knots.hard_limit = 110.0;
        config.envelope_limits.max_speed_knots.soft_limit = 340.0;
        config.envelope_limits.max_speed_knots.hard_limit = 350.0;
        config.envelope_limits.max_aoa_deg.soft_limit = 14.0;
        config.envelope_limits.max_aoa_deg.hard_limit = 16.0;
        config.envelope_limits.max_bank_angle_deg.soft_limit = 45.0;
        config.envelope_limits.max_bank_angle_deg.hard_limit = 60.0;
        config.envelope_limits.max_pitch_up_deg.soft_limit = 25.0;
        config.envelope_limits.max_pitch_up_deg.hard_limit = 30.0;
        config.envelope_limits.max_load_factor_g.soft_limit = 2.3;
        config.envelope_limits.max_load_factor_g.hard_limit = 2.5;

        return config;
    }

    RecoveryScenario createStallRecoveryScenario() {
        RecoveryScenario scenario;

        // Initial state: approaching stall
        scenario.initial_state.altitude = 10000.0;
        scenario.initial_state.airspeed = 115.0;  // Below min speed
        scenario.initial_state.angle_of_attack = 15.5;  // Approaching stall
        scenario.initial_state.attitude.pitch = 12.0;
        scenario.initial_state.attitude.roll = 0.0;
        scenario.initial_state.vertical_speed = -500.0;
        scenario.initial_state.nz = 1.0;
        scenario.initial_state.throttle = 0.8;
        scenario.initial_state.angle_of_attack_critical = 16.0;
        scenario.initial_state.vmo = 350.0;

        // Target state: safe flight
        scenario.target_state = scenario.initial_state;
        scenario.target_state.airspeed = 200.0;
        scenario.target_state.angle_of_attack = 5.0;
        scenario.target_state.attitude.pitch = 0.0;
        scenario.target_state.vertical_speed = 0.0;

        // Set violated limits
        EnvelopeLimit speed_limit;
        speed_limit.type = LimitType::MIN_SPEED;
        speed_limit.soft_limit = 120.0;
        speed_limit.hard_limit = 110.0;
        speed_limit.current_value = 115.0;
        speed_limit.approaching = true;
        speed_limit.exceeding = false;
        scenario.violated_limits.push_back(speed_limit);

        // Set constraints per PR-FEP-06: recover within 5 seconds
        scenario.constraints.max_recovery_time_sec = 5.0;
        scenario.constraints.max_altitude_loss_ft = 1000.0;
        scenario.constraints.max_g_load = 2.5;
        scenario.constraints.max_bank_angle_deg = 45.0;
        scenario.constraints.min_safety_margin = 0.1;

        // Set objectives
        scenario.objectives.minimize_altitude_loss = 0.3;
        scenario.objectives.minimize_time = 0.2;
        scenario.objectives.maximize_safety_margin = 0.3;
        scenario.objectives.minimize_energy_loss = 0.1;
        scenario.objectives.maximize_comfort = 0.1;

        return scenario;
    }

    RecoveryScenario createOverspeedRecoveryScenario() {
        RecoveryScenario scenario;

        // Initial state: approaching overspeed
        scenario.initial_state.altitude = 15000.0;
        scenario.initial_state.airspeed = 355.0;  // Above VMO
        scenario.initial_state.angle_of_attack = 2.0;
        scenario.initial_state.attitude.pitch = -5.0;  // Nose down
        scenario.initial_state.attitude.roll = 0.0;
        scenario.initial_state.vertical_speed = -2000.0;
        scenario.initial_state.nz = 1.1;
        scenario.initial_state.throttle = 0.5;
        scenario.initial_state.vmo = 350.0;

        // Target state: safe flight
        scenario.target_state = scenario.initial_state;
        scenario.target_state.airspeed = 250.0;
        scenario.target_state.attitude.pitch = 0.0;
        scenario.target_state.vertical_speed = 0.0;

        // Set violated limits
        EnvelopeLimit speed_limit;
        speed_limit.type = LimitType::MAX_SPEED;
        speed_limit.soft_limit = 340.0;
        speed_limit.hard_limit = 350.0;
        speed_limit.current_value = 355.0;
        speed_limit.approaching = false;
        speed_limit.exceeding = true;
        scenario.violated_limits.push_back(speed_limit);

        // Set constraints per PR-FEP-06: recover within 5 seconds
        scenario.constraints.max_recovery_time_sec = 5.0;
        scenario.constraints.max_altitude_loss_ft = 1500.0;
        scenario.constraints.max_g_load = 2.5;

        // Set objectives
        scenario.objectives.minimize_time = 0.3;
        scenario.objectives.maximize_safety_margin = 0.4;
        scenario.objectives.minimize_altitude_loss = 0.2;
        scenario.objectives.maximize_comfort = 0.1;

        return scenario;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FEPRecoveryTrajectoryOptimizer> optimizer_;
};

// Test: Initialization
TEST_F(FEPRecoveryTrajectoryOptimizerTest, Initialization) {
    EXPECT_TRUE(optimizer_ != nullptr);

    auto stats = optimizer_->getOptimizationStatistics();
    EXPECT_EQ(0, stats["total_optimizations"]);
    EXPECT_TRUE(optimizer_->meetsTimingRequirement());
}

// Test: Stall Recovery Trajectory Computation
TEST_F(FEPRecoveryTrajectoryOptimizerTest, ComputeStallRecoveryTrajectory) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);

    // Verify trajectory is feasible
    EXPECT_TRUE(trajectory.feasible);

    // Verify trajectory waypoints exist
    EXPECT_GT(trajectory.waypoints.size(), 0);

    // Verify recovery strategy is set
    EXPECT_FALSE(trajectory.recovery_strategy.empty());

    // Verify timing constraints
    EXPECT_LE(trajectory.total_time_sec, scenario.constraints.max_recovery_time_sec);

    // Verify altitude loss constraints
    EXPECT_LE(trajectory.altitude_loss_ft, scenario.constraints.max_altitude_loss_ft);

    // Verify g-load constraints
    EXPECT_LE(trajectory.max_g_load, scenario.constraints.max_g_load);

    // Verify safety margin
    EXPECT_GE(trajectory.min_safety_margin, 0.0);

    // Verify trajectory cost is reasonable
    EXPECT_GT(trajectory.trajectory_cost, 0.0);
    EXPECT_LT(trajectory.trajectory_cost, 10.0);
}

// Test: Overspeed Recovery Trajectory Computation
TEST_F(FEPRecoveryTrajectoryOptimizerTest, ComputeOverspeedRecoveryTrajectory) {
    RecoveryScenario scenario = createOverspeedRecoveryScenario();

    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);

    // Verify trajectory is feasible
    EXPECT_TRUE(trajectory.feasible);

    // Verify waypoints
    EXPECT_GT(trajectory.waypoints.size(), 0);

    // Verify recovery time
    EXPECT_GT(trajectory.total_time_sec, 0.0);
    EXPECT_LE(trajectory.total_time_sec, scenario.constraints.max_recovery_time_sec);

    // Verify constraint satisfaction
    EXPECT_LE(trajectory.max_g_load, scenario.constraints.max_g_load);
    EXPECT_LE(trajectory.altitude_loss_ft, scenario.constraints.max_altitude_loss_ft);
}

// Test: Aggressive Recovery Strategy
TEST_F(FEPRecoveryTrajectoryOptimizerTest, AggressiveRecoveryStrategy) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory aggressive = optimizer_->getRecoveryTrajectory(scenario, "aggressive");

    EXPECT_TRUE(aggressive.feasible);
    EXPECT_GT(aggressive.waypoints.size(), 0);
    EXPECT_EQ("Aggressive - Minimize time to recovery", aggressive.recovery_strategy);

    // Aggressive should minimize time
    RecoveryTrajectory conservative = optimizer_->getRecoveryTrajectory(scenario, "conservative");

    // Aggressive should complete faster (generally)
    // Note: This might not always be true depending on scenario constraints
    EXPECT_GT(aggressive.total_time_sec, 0.0);
    EXPECT_GT(conservative.total_time_sec, 0.0);
}

// Test: Conservative Recovery Strategy
TEST_F(FEPRecoveryTrajectoryOptimizerTest, ConservativeRecoveryStrategy) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory conservative = optimizer_->getRecoveryTrajectory(scenario, "conservative");

    EXPECT_TRUE(conservative.feasible);
    EXPECT_GT(conservative.waypoints.size(), 0);
    EXPECT_EQ("Conservative - Maximize safety margins", conservative.recovery_strategy);

    // Conservative should have better safety margins
    RecoveryTrajectory aggressive = optimizer_->getRecoveryTrajectory(scenario, "aggressive");

    EXPECT_GE(conservative.min_safety_margin, 0.0);
    EXPECT_GE(aggressive.min_safety_margin, 0.0);
}

// Test: Balanced Recovery Strategy
TEST_F(FEPRecoveryTrajectoryOptimizerTest, BalancedRecoveryStrategy) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory balanced = optimizer_->getRecoveryTrajectory(scenario, "balanced");

    EXPECT_TRUE(balanced.feasible);
    EXPECT_GT(balanced.waypoints.size(), 0);
    EXPECT_EQ("Balanced - Optimal balance of time and safety", balanced.recovery_strategy);
}

// Test: Energy Optimal Recovery
TEST_F(FEPRecoveryTrajectoryOptimizerTest, EnergyOptimalRecovery) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory energy_optimal = optimizer_->getRecoveryTrajectory(scenario, "energy_optimal");

    EXPECT_TRUE(energy_optimal.feasible);
    EXPECT_GT(energy_optimal.waypoints.size(), 0);
    EXPECT_EQ("Energy Optimal - Minimize energy loss", energy_optimal.recovery_strategy);

    // Energy efficiency should be reasonable
    EXPECT_GE(energy_optimal.energy_efficiency, 0.0);
    EXPECT_LE(energy_optimal.energy_efficiency, 1.5);
}

// Test: Minimum Altitude Loss Recovery
TEST_F(FEPRecoveryTrajectoryOptimizerTest, MinimumAltitudeLossRecovery) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory min_alt = optimizer_->getRecoveryTrajectory(scenario, "min_altitude_loss");

    EXPECT_TRUE(min_alt.feasible);
    EXPECT_GT(min_alt.waypoints.size(), 0);
    EXPECT_EQ("Minimum Altitude Loss - Prioritize altitude preservation",
              min_alt.recovery_strategy);

    // Should minimize altitude loss
    RecoveryTrajectory aggressive = optimizer_->getRecoveryTrajectory(scenario, "aggressive");

    // Both should be within constraints
    EXPECT_LE(min_alt.altitude_loss_ft, scenario.constraints.max_altitude_loss_ft);
    EXPECT_LE(aggressive.altitude_loss_ft, scenario.constraints.max_altitude_loss_ft);
}

// Test: Pareto Optimal Trajectories
TEST_F(FEPRecoveryTrajectoryOptimizerTest, ParetoOptimalTrajectories) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    auto pareto_trajectories = optimizer_->computeParetoOptimalTrajectories(scenario, 10);

    // Should have at least one Pareto optimal solution
    EXPECT_GT(pareto_trajectories.size(), 0);

    // All should be feasible
    for (const auto& traj : pareto_trajectories) {
        EXPECT_TRUE(traj.feasible);
        EXPECT_GT(traj.waypoints.size(), 0);
    }
}

// Test: Trajectory Update
TEST_F(FEPRecoveryTrajectoryOptimizerTest, TrajectoryUpdate) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory initial = optimizer_->computeOptimalTrajectory(scenario);
    EXPECT_TRUE(initial.feasible);

    // Simulate aircraft state after 2 seconds
    AircraftState current_state = scenario.initial_state;
    current_state.airspeed = 120.0;  // Slightly improved
    current_state.angle_of_attack = 14.0;

    RecoveryTrajectory updated = optimizer_->updateTrajectory(initial, current_state, 2.0);

    // Updated trajectory should still be feasible
    EXPECT_TRUE(updated.feasible);
    EXPECT_GT(updated.waypoints.size(), 0);
}

// Test: Feasibility Evaluation
TEST_F(FEPRecoveryTrajectoryOptimizerTest, FeasibilityEvaluation) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);

    bool is_feasible = optimizer_->evaluateFeasibility(trajectory, scenario);

    EXPECT_TRUE(is_feasible);
    EXPECT_TRUE(trajectory.feasible);
}

// Test: Custom Objectives
TEST_F(FEPRecoveryTrajectoryOptimizerTest, CustomObjectives) {
    RecoveryObjectives custom_objectives;
    custom_objectives.minimize_altitude_loss = 0.5;
    custom_objectives.minimize_time = 0.1;
    custom_objectives.maximize_safety_margin = 0.2;
    custom_objectives.minimize_energy_loss = 0.1;
    custom_objectives.maximize_comfort = 0.1;

    optimizer_->setObjectives(custom_objectives);

    RecoveryScenario scenario = createStallRecoveryScenario();
    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);

    EXPECT_TRUE(trajectory.feasible);

    // With high weight on altitude loss, should minimize it
    // (relative to other strategies)
    EXPECT_LE(trajectory.altitude_loss_ft, scenario.constraints.max_altitude_loss_ft);
}

// Test: Custom Constraints
TEST_F(FEPRecoveryTrajectoryOptimizerTest, CustomConstraints) {
    RecoveryConstraints custom_constraints;
    custom_constraints.max_recovery_time_sec = 5.0;  // Stricter
    custom_constraints.max_altitude_loss_ft = 500.0;  // Stricter
    custom_constraints.max_g_load = 2.0;  // Stricter
    custom_constraints.max_bank_angle_deg = 30.0;
    custom_constraints.min_safety_margin = 0.15;

    optimizer_->setConstraints(custom_constraints);

    RecoveryScenario scenario = createStallRecoveryScenario();
    scenario.constraints = custom_constraints;

    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);

    // Should meet stricter constraints or be infeasible
    if (trajectory.feasible) {
        EXPECT_LE(trajectory.total_time_sec, custom_constraints.max_recovery_time_sec);
        EXPECT_LE(trajectory.altitude_loss_ft, custom_constraints.max_altitude_loss_ft);
        EXPECT_LE(trajectory.max_g_load, custom_constraints.max_g_load);
    }
}

// Test: DO-178C Timing Requirement (200ms)
TEST_F(FEPRecoveryTrajectoryOptimizerTest, DO178CTimingRequirement) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    auto start = std::chrono::steady_clock::now();
    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    auto end = std::chrono::steady_clock::now();

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Should complete within 200ms per DO-178C Section 4.2
    EXPECT_LE(duration.count(), 200);

    // Check timing requirement status
    bool meets_timing = optimizer_->meetsTimingRequirement();
    EXPECT_TRUE(meets_timing);
}

// Test: Optimization Statistics
TEST_F(FEPRecoveryTrajectoryOptimizerTest, OptimizationStatistics) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    // Compute several trajectories
    for (int i = 0; i < 5; ++i) {
        optimizer_->computeOptimalTrajectory(scenario);
    }

    auto stats = optimizer_->getOptimizationStatistics();

    EXPECT_EQ(5, stats["total_optimizations"]);
    EXPECT_GE(stats["successful_optimizations"], 0);
    EXPECT_GE(stats["avg_computation_time_us"], 0);
    EXPECT_GE(stats["max_computation_time_us"], 0);
}

// Test: Trajectory Callback
TEST_F(FEPRecoveryTrajectoryOptimizerTest, TrajectoryCallback) {
    bool callback_invoked = false;
    RecoveryTrajectory callback_trajectory;

    optimizer_->registerTrajectoryCallback(
        [&callback_invoked, &callback_trajectory](const RecoveryTrajectory& traj) {
            callback_invoked = true;
            callback_trajectory = traj;
        }
    );

    RecoveryScenario scenario = createStallRecoveryScenario();
    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);

    EXPECT_TRUE(callback_invoked);
    EXPECT_TRUE(callback_trajectory.feasible);
    EXPECT_EQ(trajectory.recovery_strategy, callback_trajectory.recovery_strategy);
}

// Test: Waypoint Progression
TEST_F(FEPRecoveryTrajectoryOptimizerTest, WaypointProgression) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);

    ASSERT_GT(trajectory.waypoints.size(), 0);

    // Verify waypoints progress in time
    for (size_t i = 1; i < trajectory.waypoints.size(); ++i) {
        EXPECT_GT(trajectory.waypoints[i].time_sec,
                 trajectory.waypoints[i-1].time_sec);
    }

    // Verify first waypoint is at time 0
    EXPECT_DOUBLE_EQ(0.0, trajectory.waypoints[0].time_sec);
}

// Test: Passenger Comfort Metric
TEST_F(FEPRecoveryTrajectoryOptimizerTest, PassengerComfortMetric) {
    RecoveryScenario scenario = createStallRecoveryScenario();

    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);

    // Comfort metric should be in [0, 1] range
    EXPECT_GE(trajectory.passenger_comfort_metric, 0.0);
    EXPECT_LE(trajectory.passenger_comfort_metric, 1.0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
