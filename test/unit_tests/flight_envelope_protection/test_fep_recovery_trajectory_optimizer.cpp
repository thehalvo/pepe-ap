#include "fep_recovery_trajectory_optimizer.h"
#include "flight_envelope_protection.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

using namespace ap;

class FEPRecoveryTrajectoryOptimizerTest : public ::testing::Test {
protected:
    void SetUp() override {
        optimizer_ = std::make_unique<FEPRecoveryTrajectoryOptimizer>(config_);
        ASSERT_EQ(optimizer_->initialize(), StatusCode::OK);
    }

    RecoveryScenario nominalScenario() const {
        RecoveryScenario scenario;
        scenario.initial_state.altitude = 10000.0;
        scenario.initial_state.airspeed = 250.0;
        scenario.initial_state.attitude.pitch = 0.0;
        scenario.initial_state.attitude.roll = 0.0;
        scenario.initial_state.nz = 1.0;
        scenario.initial_state.thrust_setting_pct = 50.0;
        scenario.target_state = scenario.initial_state;
        return scenario;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FEPRecoveryTrajectoryOptimizer> optimizer_;
};

TEST_F(FEPRecoveryTrajectoryOptimizerTest, ReachedTargetProducesPredictedRecovery) {
    const RecoveryScenario scenario = nominalScenario();
    const RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    ASSERT_TRUE(trajectory.feasible);
    ASSERT_TRUE(trajectory.recovery_predicted);
    ASSERT_FALSE(trajectory.waypoints.empty());
    EXPECT_TRUE(optimizer_->evaluateFeasibility(trajectory, scenario));
    EXPECT_LE(trajectory.total_time_sec, 5.0);
    EXPECT_LT(std::abs(trajectory.terminal_state.airspeed - scenario.target_state.airspeed), 5.0);
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, UnreachedTargetIsNotFeasible) {
    RecoveryScenario scenario = nominalScenario();
    scenario.target_state.airspeed = 500.0;
    const RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    ASSERT_FALSE(trajectory.waypoints.empty());
    EXPECT_FALSE(trajectory.recovery_predicted);
    EXPECT_FALSE(trajectory.feasible);
    EXPECT_FALSE(optimizer_->evaluateFeasibility(trajectory, scenario));
    EXPECT_LE(trajectory.total_time_sec, 5.0);
    EXPECT_GE(std::abs(trajectory.terminal_state.airspeed - scenario.target_state.airspeed), 5.0);
    EXPECT_EQ(optimizer_->getOptimizationStatistics().at("failed_optimizations"), 1.0);
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, EachStrategyHonorsRequestedDeadline) {
    RecoveryScenario scenario = nominalScenario();
    scenario.target_state.airspeed = 500.0;
    scenario.constraints.max_recovery_time_sec = 0.25;
    for (const std::string& strategy : {"aggressive", "conservative", "balanced",
                                        "energy_optimal", "min_altitude_loss"}) {
        const RecoveryTrajectory trajectory = optimizer_->getRecoveryTrajectory(scenario, strategy);
        ASSERT_FALSE(trajectory.waypoints.empty()) << strategy;
        EXPECT_NEAR(trajectory.total_time_sec, 0.25, 1.0e-9) << strategy;
        EXPECT_FALSE(trajectory.recovery_predicted) << strategy;
        EXPECT_FALSE(trajectory.feasible) << strategy;
        EXPECT_LT(trajectory.waypoints.back().time_sec, trajectory.total_time_sec) << strategy;
    }
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, ZeroAndNonfiniteDeadlinesAreRejected) {
    RecoveryScenario scenario = nominalScenario();
    for (double deadline : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
        scenario.constraints.max_recovery_time_sec = deadline;
        const RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
        EXPECT_FALSE(trajectory.feasible);
        EXPECT_FALSE(trajectory.recovery_predicted);
    }
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, PitchCommandUsesControlSurfaceConvention) {
    RecoveryScenario scenario = nominalScenario();
    scenario.initial_state.attitude.pitch = 10.0;
    scenario.target_state.attitude.pitch = 0.0;
    const RecoveryTrajectory trajectory = optimizer_->getRecoveryTrajectory(scenario, "balanced");
    ASSERT_GE(trajectory.waypoints.size(), 2u);
    EXPECT_GT(trajectory.waypoints.front().required_commands.elevator, 0.0);
    EXPECT_LT(trajectory.waypoints[1].target_state.attitude.pitch,
              trajectory.waypoints.front().target_state.attitude.pitch);
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, LimitMustBeClearedBeforeRecoveryIsPredicted) {
    RecoveryScenario scenario = nominalScenario();
    scenario.initial_state.airspeed = 105.0;
    scenario.target_state = scenario.initial_state;
    scenario.violated_limits.push_back(
        {LimitType::MIN_SPEED, 120.0, 110.0, 105.0, true, true, "Minimum speed"});
    const RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    EXPECT_FALSE(trajectory.recovery_predicted);
    EXPECT_FALSE(trajectory.feasible);
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, FeasibilityRejectsChangedTargetAndInvalidState) {
    RecoveryScenario scenario = nominalScenario();
    RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    ASSERT_TRUE(trajectory.feasible);
    scenario.target_state.airspeed += 20.0;
    EXPECT_FALSE(optimizer_->evaluateFeasibility(trajectory, scenario));
    scenario = nominalScenario();
    trajectory.terminal_state.airspeed = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(optimizer_->evaluateFeasibility(trajectory, scenario));
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, ExpiredOrDivergedPlanIsNotFeasible) {
    const RecoveryScenario scenario = nominalScenario();
    const RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    ASSERT_TRUE(trajectory.feasible);
    AircraftState diverged = scenario.initial_state;
    diverged.attitude.roll = 10.0;
    EXPECT_FALSE(optimizer_->updateTrajectory(trajectory, diverged, 0.0).feasible);
    EXPECT_FALSE(optimizer_->updateTrajectory(
        trajectory, scenario.initial_state, trajectory.total_time_sec + 0.01).feasible);
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, InPlaceUpdateDoesNotCopyWaypoints) {
    const RecoveryScenario scenario = nominalScenario();
    RecoveryTrajectory in_place = optimizer_->computeOptimalTrajectory(scenario);
    ASSERT_TRUE(in_place.feasible);

    AircraftState diverged = scenario.initial_state;
    diverged.attitude.roll = 10.0;
    const auto* waypoint_storage = in_place.waypoints.data();
    const RecoveryTrajectory copied_result = optimizer_->updateTrajectory(
        in_place, diverged, 0.0);

    optimizer_->updateTrajectoryInPlace(in_place, diverged, 0.0);

    EXPECT_FALSE(in_place.feasible);
    EXPECT_FALSE(in_place.recovery_predicted);
    EXPECT_EQ(in_place.feasible, copied_result.feasible);
    EXPECT_EQ(in_place.recovery_predicted, copied_result.recovery_predicted);
    EXPECT_EQ(in_place.waypoints.data(), waypoint_storage);
    EXPECT_EQ(in_place.waypoints.size(), copied_result.waypoints.size());
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, CallbackReportsInfeasiblePlans) {
    bool called = false;
    bool feasible = true;
    optimizer_->registerTrajectoryCallback([&](const RecoveryTrajectory& trajectory) {
        called = true;
        feasible = trajectory.feasible;
    });
    RecoveryScenario scenario = nominalScenario();
    scenario.target_state.airspeed = 500.0;
    const RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    EXPECT_TRUE(called);
    EXPECT_FALSE(feasible);
    EXPECT_FALSE(trajectory.feasible);
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, EachStrategyCanRecognizeAReachedTarget) {
    const RecoveryScenario scenario = nominalScenario();
    for (const std::string& strategy : {"aggressive", "conservative", "balanced",
                                        "energy_optimal", "min_altitude_loss"}) {
        const RecoveryTrajectory trajectory = optimizer_->getRecoveryTrajectory(scenario, strategy);
        ASSERT_TRUE(trajectory.feasible) << strategy;
        EXPECT_TRUE(optimizer_->evaluateFeasibility(trajectory, scenario)) << strategy;
        EXPECT_GE(trajectory.passenger_comfort_metric, 0.0) << strategy;
        EXPECT_LE(trajectory.passenger_comfort_metric, 1.0) << strategy;
        for (size_t i = 1; i < trajectory.waypoints.size(); ++i) {
            EXPECT_GT(trajectory.waypoints[i].time_sec, trajectory.waypoints[i - 1].time_sec);
        }
    }
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, ParetoCandidatesHaveValidPredictedEndpoints) {
    const RecoveryScenario scenario = nominalScenario();
    const auto candidates = optimizer_->computeParetoOptimalTrajectories(scenario, 5);
    ASSERT_FALSE(candidates.empty());
    for (const auto& candidate : candidates) {
        EXPECT_TRUE(candidate.feasible);
        EXPECT_TRUE(optimizer_->evaluateFeasibility(candidate, scenario));
    }
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, OverspeedIsNotRecoveredAtPlanningCutoff) {
    RecoveryScenario scenario = nominalScenario();
    scenario.initial_state.airspeed = 355.0;
    scenario.target_state.airspeed = 250.0;
    scenario.constraints.max_recovery_time_sec = 0.1;
    scenario.violated_limits.push_back(
        {LimitType::MAX_SPEED, 340.0, 350.0, 355.0, true, true, "Maximum speed"});
    const RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    EXPECT_FALSE(trajectory.feasible);
    EXPECT_FALSE(trajectory.recovery_predicted);
    EXPECT_GT(trajectory.terminal_state.airspeed, 350.0);
    EXPECT_DOUBLE_EQ(trajectory.final_safety_margin, 0.0);
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, StatisticsCountSuccessfulAndFailedPredictions) {
    RecoveryScenario scenario = nominalScenario();
    ASSERT_TRUE(optimizer_->computeOptimalTrajectory(scenario).feasible);
    scenario.target_state.airspeed = 500.0;
    ASSERT_FALSE(optimizer_->computeOptimalTrajectory(scenario).feasible);
    const auto statistics = optimizer_->getOptimizationStatistics();
    EXPECT_EQ(statistics.at("total_optimizations"), 2.0);
    EXPECT_EQ(statistics.at("successful_optimizations"), 1.0);
    EXPECT_EQ(statistics.at("failed_optimizations"), 1.0);
    EXPECT_TRUE(optimizer_->meetsTimingRequirement());
}

TEST_F(FEPRecoveryTrajectoryOptimizerTest, PlanningHorizonCannotExtendRecoveryDeadline) {
    RecoveryScenario scenario = nominalScenario();
    scenario.constraints.max_recovery_time_sec = 10.0;
    scenario.target_state.airspeed = 500.0;
    const RecoveryTrajectory trajectory = optimizer_->computeOptimalTrajectory(scenario);
    EXPECT_FALSE(trajectory.feasible);
    EXPECT_LE(trajectory.total_time_sec, 5.0);
}
