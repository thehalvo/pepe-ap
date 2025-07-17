#include <gtest/gtest.h>
#include "mode_transition_handler.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class ModeTransitionHandlerTest : public ::testing::Test {
protected:
    void SetUp() override {
        handler_ = std::make_unique<ModeTransitionHandler>();
        handler_->initialize();
    }
    
    std::unique_ptr<ModeTransitionHandler> handler_;
};

TEST_F(ModeTransitionHandlerTest, InitializationTest) {
    EXPECT_FALSE(handler_->isTransitionActive());
    EXPECT_EQ(handler_->getTransitionProgress(), 0.0);
}

TEST_F(ModeTransitionHandlerTest, StartTransitionTest) {
    Attitude current_attitude{5.0, 10.0, 180.0}; // pitch, roll, yaw
    
    StatusCode result = handler_->startTransition(
        AutopilotMode::ALTITUDE_HOLD, 
        AutopilotMode::HEADING_HOLD,
        current_attitude);
    
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(handler_->isTransitionActive());
    
    auto state = handler_->getTransitionState();
    EXPECT_EQ(state.from_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(state.to_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(state.initial_attitude.pitch, 5.0);
    EXPECT_EQ(state.initial_attitude.roll, 10.0);
}

TEST_F(ModeTransitionHandlerTest, AttitudeLimitValidationTest) {
    Attitude initial_attitude{0.0, 0.0, 0.0};
    
    handler_->startTransition(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::APPROACH,
        initial_attitude);
    
    // Test within limits
    Attitude current_attitude{3.0, 4.0, 0.0}; // Within ±5° limits
    auto validation = handler_->validateTransition(current_attitude);
    EXPECT_TRUE(validation.pitch_limit_ok);
    EXPECT_TRUE(validation.bank_limit_ok);
    EXPECT_TRUE(validation.valid);
    
    // Test exceeding pitch limit
    current_attitude.pitch = 6.0; // Exceeds 5° limit
    validation = handler_->validateTransition(current_attitude);
    EXPECT_FALSE(validation.pitch_limit_ok);
    EXPECT_FALSE(validation.valid);
    
    // Test exceeding bank limit
    current_attitude.pitch = 2.0;
    current_attitude.roll = 7.0; // Exceeds 5° limit
    validation = handler_->validateTransition(current_attitude);
    EXPECT_FALSE(validation.bank_limit_ok);
    EXPECT_FALSE(validation.valid);
}

TEST_F(ModeTransitionHandlerTest, ControlCommandBlendingTest) {
    ControlCommands from_commands;
    from_commands.elevator = -0.5;
    from_commands.aileron = 0.2;
    from_commands.rudder = 0.0;
    from_commands.throttle = 0.7;
    
    ControlCommands to_commands;
    to_commands.elevator = 0.3;
    to_commands.aileron = -0.1;
    to_commands.rudder = 0.1;
    to_commands.throttle = 0.8;
    
    // Test at 0% blend
    auto blended = handler_->blendControlCommands(from_commands, to_commands, 0.0);
    EXPECT_NEAR(blended.elevator, from_commands.elevator, 0.01);
    EXPECT_NEAR(blended.aileron, from_commands.aileron, 0.01);
    
    // Test at 50% blend
    blended = handler_->blendControlCommands(from_commands, to_commands, 0.5);
    EXPECT_LT(blended.elevator, to_commands.elevator);
    EXPECT_GT(blended.elevator, from_commands.elevator);
    
    // Test at 100% blend
    blended = handler_->blendControlCommands(from_commands, to_commands, 1.0);
    EXPECT_NEAR(blended.elevator, to_commands.elevator, 0.01);
    EXPECT_NEAR(blended.aileron, to_commands.aileron, 0.01);
}

TEST_F(ModeTransitionHandlerTest, TransitionProgressTest) {
    Attitude attitude{0.0, 0.0, 0.0};
    
    handler_->startTransition(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        attitude);
    
    // Initial progress should be 0
    EXPECT_EQ(handler_->getTransitionProgress(), 0.0);
    
    // Update transition multiple times
    for (int i = 0; i < 50; ++i) {
        handler_->updateTransition(attitude, 0.04); // 40ms updates
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    
    // After 2 seconds, transition should be complete or nearly complete
    double progress = handler_->getTransitionProgress();
    EXPECT_GT(progress, 0.9);
}

TEST_F(ModeTransitionHandlerTest, GoAroundTransitionTest) {
    // Go-around transitions should have relaxed limits
    Attitude initial_attitude{-2.0, 5.0, 90.0};
    
    handler_->startTransition(
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        initial_attitude);
    
    // Go-around allows larger attitude changes
    Attitude current_attitude{8.0, 12.0, 90.0}; // 10° pitch change, 7° bank change
    auto validation = handler_->validateTransition(current_attitude);
    
    // Should be valid for go-around even though it exceeds normal limits
    auto limits = handler_->getTransitionLimits(
        AutopilotMode::APPROACH, 
        AutopilotMode::GO_AROUND);
    
    EXPECT_GE(limits.max_pitch_change_deg, 10.0);
    EXPECT_GE(limits.max_bank_change_deg, 10.0);
}

TEST_F(ModeTransitionHandlerTest, SmoothnessScoreTest) {
    ControlCommands cmd1;
    cmd1.elevator = 0.0;
    cmd1.aileron = 0.0;
    
    ControlCommands cmd2;
    cmd2.elevator = 0.1; // Small change
    cmd2.aileron = 0.05;
    
    double smoothness = handler_->calculateSmoothnessScore(cmd1, cmd2, 0.1); // 100ms
    EXPECT_GT(smoothness, 0.7); // Should be relatively smooth
    
    // Large sudden change
    cmd2.elevator = 0.8;
    cmd2.aileron = 0.7;
    
    smoothness = handler_->calculateSmoothnessScore(cmd1, cmd2, 0.1);
    EXPECT_LT(smoothness, 0.3); // Should indicate poor smoothness
}

TEST_F(ModeTransitionHandlerTest, TransitionMetricsTest) {
    Attitude attitude{0.0, 0.0, 0.0};
    
    // Perform a transition
    handler_->startTransition(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        attitude);
    
    // Simulate some attitude changes
    attitude.pitch = 3.0;
    attitude.roll = 4.0;
    handler_->updateTransition(attitude, 0.02);
    
    handler_->completeTransition();
    
    auto metrics = handler_->getTransitionMetrics();
    
    EXPECT_GT(metrics["total_transitions"], 0.0);
    EXPECT_GT(metrics["successful_transitions"], 0.0);
    EXPECT_GE(metrics["max_pitch_deviation_deg"], 3.0);
    EXPECT_GE(metrics["max_bank_deviation_deg"], 4.0);
}

TEST_F(ModeTransitionHandlerTest, AbortTransitionTest) {
    Attitude attitude{0.0, 0.0, 0.0};
    
    handler_->startTransition(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        attitude);
    
    EXPECT_TRUE(handler_->isTransitionActive());
    
    StatusCode result = handler_->abortTransition("Test abort");
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_FALSE(handler_->isTransitionActive());
    
    auto metrics = handler_->getTransitionMetrics();
    EXPECT_GT(metrics["aborted_transitions"], 0.0);
}

TEST_F(ModeTransitionHandlerTest, ConfigureCustomLimitsTest) {
    ModeTransitionLimits custom_limits;
    custom_limits.max_pitch_change_deg = 3.0;
    custom_limits.max_bank_change_deg = 3.0;
    custom_limits.max_pitch_rate_deg_per_sec = 2.0;
    custom_limits.max_bank_rate_deg_per_sec = 3.0;
    custom_limits.transition_time_sec = 3.0;
    custom_limits.smooth_transition_required = true;
    
    handler_->configureTransitionLimits(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::APPROACH,
        custom_limits);
    
    auto retrieved_limits = handler_->getTransitionLimits(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::APPROACH);
    
    EXPECT_EQ(retrieved_limits.max_pitch_change_deg, 3.0);
    EXPECT_EQ(retrieved_limits.max_bank_change_deg, 3.0);
    EXPECT_EQ(retrieved_limits.transition_time_sec, 3.0);
}

} // namespace test
} // namespace ap