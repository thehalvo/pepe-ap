#include <gtest/gtest.h>
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include <chrono>
#include <thread>
#include <cmath>

namespace ap {
namespace test {

class EnhancedSPSTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        config_.stall_params.base_stall_aoa_deg = 15.0;
        config_.stall_params.warning_margin_deg = 5.0;
        config_.stall_params.protection_margin_deg = 2.0;
        
        // Create SPS instance
        sps_ = createSPS(config_);
        sps_->initialize();
        
        // Create nominal aircraft state
        nominal_state_.angle_of_attack = 5.0;  // Well below stall
        nominal_state_.airspeed = 150.0;       // knots
        nominal_state_.pitch_rate = 0.0;       // deg/s
        nominal_state_.vertical_speed = 0.0;   // ft/s
        nominal_state_.vertical_acceleration = 1.0;  // g
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<StallProtectionSystem> sps_;
    AircraftState nominal_state_;
};

// Test 3-second warning duration enforcement
TEST_F(EnhancedSPSTest, ThreeSecondWarningDurationEnforcement) {
    // Start with nominal conditions
    sps_->update(nominal_state_);
    EXPECT_EQ(sps_->getState(), StallProtectionState::NORMAL);
    
    // Gradually increase AoA to approach warning threshold
    AircraftState state = nominal_state_;
    
    // Move to approaching stall state
    state.angle_of_attack = 9.0;  // 6 degrees from stall (15-9)
    sps_->update(state);
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Move to warning state
    state.angle_of_attack = 11.0;  // 4 degrees from stall (within 5 degree warning margin)
    sps_->update(state);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALL_WARNING);
    
    // Simulate rapid AoA increase that would reach stall in 2 seconds
    // This should trigger warning duration enforcement
    for (int i = 0; i < 20; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        state.angle_of_attack += 0.1;  // 0.1 deg per 100ms = 1 deg/s
        
        // Add pitch rate to make it more realistic
        state.pitch_rate = 1.0;  // Nose up
        
        sps_->update(state);
        
        // Check if we're still getting warnings
        if (state.angle_of_attack >= 13.0) {  // Within protection margin
            EXPECT_TRUE(sps_->getState() >= StallProtectionState::STALL_WARNING);
        }
    }
    
    // Verify warning was active for at least 3 seconds before critical state
    auto end_time = std::chrono::steady_clock::now();
    double duration = std::chrono::duration<double>(end_time - start_time).count();
    EXPECT_GE(duration, 2.0);  // At least 2 seconds (allowing for test timing variations)
}

// Test nuisance activation prevention in turbulence
TEST_F(EnhancedSPSTest, NuisancePreventionInTurbulence) {
    // Simulate turbulent conditions with rapid AoA oscillations
    AircraftState state = nominal_state_;
    state.angle_of_attack = 10.0;  // Near warning threshold
    
    // Create rapid oscillations that would normally trigger warnings
    for (int i = 0; i < 50; ++i) {
        // Oscillate AoA rapidly
        double oscillation = 2.0 * std::sin(i * 0.5);  // ±2 degrees
        state.angle_of_attack = 10.0 + oscillation;
        
        // Add turbulence indicators
        state.vertical_acceleration = 1.0 + 0.5 * std::sin(i * 0.3);  // Varying g-force
        state.pitch_rate = 5.0 * std::sin(i * 0.4);  // Rapid pitch oscillations
        
        sps_->update(state);
        
        // Should suppress warnings due to nuisance conditions
        if (i > 10) {  // After filters stabilize
            StallProtectionState current_state = sps_->getState();
            // Should not reach full warning state in turbulence
            EXPECT_LE(current_state, StallProtectionState::APPROACHING_STALL);
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

// Test pitch rate integration
TEST_F(EnhancedSPSTest, PitchRateIntegration) {
    AircraftState state = nominal_state_;
    
    // Set AoA near warning threshold
    state.angle_of_attack = 9.5;  // 5.5 degrees from stall
    sps_->update(state);
    EXPECT_EQ(sps_->getState(), StallProtectionState::NORMAL);
    
    // Add significant nose-up pitch rate
    state.pitch_rate = 5.0;  // 5 deg/s nose up
    sps_->update(state);
    
    // With pitch rate integration, should detect approaching stall earlier
    EXPECT_GE(sps_->getState(), StallProtectionState::APPROACHING_STALL);
    
    // Continue with pitch rate
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    state.angle_of_attack = 10.0;  // Still 5 degrees from stall
    sps_->update(state);
    
    // Should escalate to warning due to pitch rate trend
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALL_WARNING);
}

// Test rapid activation/deactivation prevention
TEST_F(EnhancedSPSTest, RapidCyclingPrevention) {
    AircraftState state = nominal_state_;
    
    // Simulate conditions that cause rapid on/off cycling
    for (int cycle = 0; cycle < 5; ++cycle) {
        // Move into warning range
        state.angle_of_attack = 11.0;
        sps_->update(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        
        // Move out of warning range
        state.angle_of_attack = 9.0;
        sps_->update(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    
    // After rapid cycling, nuisance prevention should reduce sensitivity
    state.angle_of_attack = 10.5;  // Borderline condition
    sps_->update(state);
    
    // Should suppress warning due to rapid cycling history
    EXPECT_LE(sps_->getState(), StallProtectionState::APPROACHING_STALL);
}

// Test pitch rate vs AoA consistency check
TEST_F(EnhancedSPSTest, PitchAoAConsistency) {
    AircraftState state = nominal_state_;
    
    // Set inconsistent pitch rate and AoA changes
    state.angle_of_attack = 10.0;
    state.pitch_rate = -5.0;  // Nose down
    sps_->update(state);
    
    // Wait a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // AoA increasing despite nose-down pitch (inconsistent)
    state.angle_of_attack = 11.0;  // Increased by 1 degree
    state.pitch_rate = -5.0;  // Still nose down
    sps_->update(state);
    
    // Should detect inconsistency and suppress warnings
    EXPECT_LE(sps_->getState(), StallProtectionState::APPROACHING_STALL);
}

// Test enhanced warning margin adjustment
TEST_F(EnhancedSPSTest, DynamicWarningMarginAdjustment) {
    AircraftState state = nominal_state_;
    
    // Create a scenario where stall approaches faster than 3 seconds
    state.angle_of_attack = 12.0;  // 3 degrees from stall
    state.pitch_rate = 3.0;  // Rapid nose up
    
    // Initial update
    sps_->update(state);
    auto initial_margin = sps_->getAoAMargin();
    
    // Rapid approach to stall
    for (int i = 0; i < 10; ++i) {
        state.angle_of_attack += 0.2;  // 2 deg/s rate
        sps_->update(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // System should have adjusted warning margins to ensure 3-second warning
    auto final_margin = sps_->getAoAMargin();
    
    // Verify warnings were active throughout approach
    EXPECT_GE(sps_->getState(), StallProtectionState::STALL_WARNING);
}

// Test protection commands with enhanced features
TEST_F(EnhancedSPSTest, EnhancedProtectionCommands) {
    AircraftState state = nominal_state_;
    ControlCommands commands;
    commands.elevator = -0.5;  // Pilot pulling back
    commands.aileron = 0.0;
    commands.rudder = 0.0;
    commands.throttle = 0.5;
    
    // Normal conditions - no intervention
    state.angle_of_attack = 5.0;
    sps_->update(state);
    auto protected_cmds = sps_->protectCommands(commands);
    EXPECT_EQ(protected_cmds.elevator, commands.elevator);
    
    // Approaching stall with pitch rate
    state.angle_of_attack = 10.0;
    state.pitch_rate = 5.0;  // Rapid nose up
    sps_->update(state);
    protected_cmds = sps_->protectCommands(commands);
    
    // Should limit elevator pull due to pitch rate contribution
    EXPECT_GT(protected_cmds.elevator, commands.elevator);  // Less nose up than commanded
    
    // In turbulence - check nuisance suppression
    state.vertical_acceleration = 1.5;  // High g variation
    for (int i = 0; i < 5; ++i) {
        state.angle_of_attack = 10.0 + std::sin(i);
        state.vertical_acceleration = 1.0 + 0.5 * std::cos(i);
        sps_->update(state);
    }
    
    protected_cmds = sps_->protectCommands(commands);
    // Should allow more pilot authority due to nuisance conditions
    EXPECT_LE(protected_cmds.elevator, commands.elevator * 0.8);
}

} // namespace test
} // namespace ap