#include "../test_fixtures.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <cmath>

namespace ap {
namespace test {

class FEPStallProtectionIntegrationTest : public FEPStallProtectionFixture {
protected:
    void SetUp() override {
        FEPStallProtectionFixture::SetUp();
        
        // Make sure both systems are enabled
        fep->setEnabled(true);
        sps->setEnabled(true);
        
        // Create valid normal state data
        normal_state_ = createValidSensorData().state;
        
        // Create approaching stall state data
        approaching_stall_state_ = createApproachingStallData().state;
        
        // Create overspeed state data
        overspeed_state_ = createOverspeedData().state;
        
        // Create neutral control commands
        neutral_commands_ = ControlCommands();
        
        // Create control commands that would worsen problematic conditions
        dangerous_commands_.elevator = 0.5;   // Strong nose-up
        dangerous_commands_.aileron = 0.7;    // Strong bank
    }
    
    AircraftState normal_state_;
    AircraftState approaching_stall_state_;
    AircraftState overspeed_state_;
    ControlCommands neutral_commands_;
    ControlCommands dangerous_commands_;
};

/**
 * @brief Test FEP response to high AoA according to section 4.1 and 4.2
 * 
 * Verifies that FEP detects high angle of attack and intervenes
 * with appropriate control actions.
 */
TEST_F(FEPStallProtectionIntegrationTest, HighAoAResponse) {
    // Get the limits to see what the high AoA threshold is
    auto limits = fep->getLimits();
    
    // Find the MAX_AOA limit
    EnvelopeLimit aoa_limit;
    bool found_limit = false;
    
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_AOA) {
            aoa_limit = limit;
            found_limit = true;
            break;
        }
    }
    
    ASSERT_TRUE(found_limit) << "MAX_AOA limit not found";
    
    // Create state data approaching the AoA limit
    AircraftState high_aoa_state = normal_state_;
    
    // Set AoA to slightly below the hard limit but above the soft limit
    high_aoa_state.angle_of_attack = (aoa_limit.soft_limit + aoa_limit.hard_limit) / 2.0;
    
    // Create a control command that would further increase AoA
    ControlCommands pitch_up_command;
    pitch_up_command.elevator = 0.5;  // Strong nose-up command
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Update FEP with the high AoA state
    ASSERT_EQ(fep->update(high_aoa_state), StatusCode::OK);
    
    // Apply FEP to the pitch-up command
    ControlCommands protected_commands = fep->protectCommands(pitch_up_command);
    
    // Record end time
    auto end_time = std::chrono::steady_clock::now();
    
    // Calculate intervention time
    auto intervention_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Requirement 4.2: Intervention timing < 200 ms
    EXPECT_LT(intervention_time, 200) 
        << "FEP intervention took " << intervention_time << "ms, exceeding 200ms requirement";
    
    // Verify protection was applied - elevator command should be limited
    EXPECT_LT(protected_commands.elevator, pitch_up_command.elevator)
        << "FEP did not limit pitch-up command with high AoA";
    
    // Protection should be active
    EXPECT_TRUE(fep->isProtectionActive()) 
        << "FEP protection not active despite high AoA";
    
    // Now test with a state exceeding the hard limit
    high_aoa_state.angle_of_attack = aoa_limit.hard_limit + 1.0;
    
    // Update FEP again
    ASSERT_EQ(fep->update(high_aoa_state), StatusCode::OK);
    
    // Apply FEP to the pitch-up command again
    protected_commands = fep->protectCommands(pitch_up_command);
    
    // With AoA exceeding the hard limit, the elevator command should be negative
    // (pushing the nose down regardless of input)
    EXPECT_LT(protected_commands.elevator, 0.0) 
        << "FEP did not override with nose-down command when exceeding AoA hard limit";
}

/**
 * @brief Test FEP response to overspeed according to section 4.1 and 4.2
 * 
 * Verifies that FEP detects overspeed conditions and intervenes
 * with appropriate control actions.
 */
TEST_F(FEPStallProtectionIntegrationTest, OverspeedResponse) {
    // Get the limits to see what the overspeed threshold is
    auto limits = fep->getLimits();
    
    // Find the MAX_SPEED limit
    EnvelopeLimit speed_limit;
    bool found_limit = false;
    
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_SPEED) {
            speed_limit = limit;
            found_limit = true;
            break;
        }
    }
    
    ASSERT_TRUE(found_limit) << "MAX_SPEED limit not found";
    
    // Create state data approaching the speed limit (5 knots below VMO)
    AircraftState approaching_vmo_state = normal_state_;
    approaching_vmo_state.airspeed = speed_limit.hard_limit - 5.0;
    
    // Create a nose-down command that would increase speed
    ControlCommands nose_down_command;
    nose_down_command.elevator = -0.5;  // Strong nose-down command
    
    // Update FEP with the approaching VMO state
    ASSERT_EQ(fep->update(approaching_vmo_state), StatusCode::OK);
    
    // Apply FEP to the nose-down command
    ControlCommands protected_commands = fep->protectCommands(nose_down_command);
    
    // Requirement 4.2: If the aircraft's speed approaches 5 knots below VMO,
    // FEP initiates a limiting action
    EXPECT_NE(protected_commands.elevator, nose_down_command.elevator)
        << "FEP did not limit nose-down command with speed approaching VMO";
    
    // Now test with a state exceeding VMO
    AircraftState exceeding_vmo_state = normal_state_;
    exceeding_vmo_state.airspeed = speed_limit.hard_limit + 10.0;
    
    // Update FEP again
    ASSERT_EQ(fep->update(exceeding_vmo_state), StatusCode::OK);
    
    // Apply FEP to the nose-down command again
    protected_commands = fep->protectCommands(nose_down_command);
    
    // With speed exceeding VMO, the elevator command should be positive
    // (raising the nose to reduce speed regardless of input)
    EXPECT_GT(protected_commands.elevator, 0.0) 
        << "FEP did not override with nose-up command when exceeding VMO";
    
    // Protection should be active
    EXPECT_TRUE(fep->isProtectionActive()) 
        << "FEP protection not active despite exceeding VMO";
}

/**
 * @brief Test FEP response to excessive bank angle according to section 4.1 and 4.2
 * 
 * Verifies that FEP detects excessive bank angles and intervenes
 * with appropriate control actions.
 */
TEST_F(FEPStallProtectionIntegrationTest, ExcessiveBankAngleResponse) {
    // Get the limits to see what the bank angle threshold is
    auto limits = fep->getLimits();
    
    // Find the MAX_BANK_ANGLE limit
    EnvelopeLimit bank_limit;
    bool found_limit = false;
    
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_BANK_ANGLE) {
            bank_limit = limit;
            found_limit = true;
            break;
        }
    }
    
    ASSERT_TRUE(found_limit) << "MAX_BANK_ANGLE limit not found";
    
    // Create state data approaching the bank angle limit
    AircraftState high_bank_state = normal_state_;
    high_bank_state.attitude.roll = bank_limit.soft_limit * 0.9;  // 90% of the soft limit
    
    // Create a command that would further increase bank angle
    ControlCommands bank_increase_command;
    bank_increase_command.aileron = 0.7;  // Strong bank command
    
    // Update FEP with the high bank state
    ASSERT_EQ(fep->update(high_bank_state), StatusCode::OK);
    
    // Apply FEP to the bank command
    ControlCommands protected_commands = fep->protectCommands(bank_increase_command);
    
    // FEP should limit the aileron command
    EXPECT_LT(std::abs(protected_commands.aileron), std::abs(bank_increase_command.aileron))
        << "FEP did not limit aileron command with high bank angle";
    
    // Now test with a state exceeding the hard limit
    high_bank_state.attitude.roll = bank_limit.hard_limit + 5.0;
    
    // Update FEP again
    ASSERT_EQ(fep->update(high_bank_state), StatusCode::OK);
    
    // Apply FEP to the bank command again
    protected_commands = fep->protectCommands(bank_increase_command);
    
    // With bank exceeding the hard limit, the aileron command should be of opposite sign
    // (rolling back to level flight regardless of input)
    EXPECT_LT(protected_commands.aileron * std::copysign(1.0, high_bank_state.attitude.roll), 0.0) 
        << "FEP did not override with opposite direction command when exceeding bank angle hard limit";
    
    // Protection should be active
    EXPECT_TRUE(fep->isProtectionActive()) 
        << "FEP protection not active despite exceeding bank angle hard limit";
}

/**
 * @brief Test coordination between FEP and stall protection according to sections 4.3 and 5.3
 * 
 * Verifies that FEP and stall protection systems coordinate their actions
 * to prevent conflicting commands.
 */
TEST_F(FEPStallProtectionIntegrationTest, FEPStallProtectionCoordination) {
    // Create a near-stall state
    AircraftState near_stall_state = approaching_stall_state_;
    
    // Update both FEP and stall protection
    ASSERT_EQ(fep->update(near_stall_state), StatusCode::OK);
    ASSERT_EQ(sps->update(near_stall_state), StatusCode::OK);
    
    // The stall state should be APPROACHING_STALL or STALL_WARNING
    EXPECT_NE(sps->getState(), StallProtectionState::NORMAL) 
        << "Stall Protection not activated with near-stall condition";
    
    // Check if stick shaker is active
    StickShakerStatus shaker_status = sps->getStickShakerStatus();
    EXPECT_TRUE(shaker_status.active) 
        << "Stick shaker not active with near-stall condition";
    
    // Create a control command that would worsen the stall
    ControlCommands worsen_stall_command;
    worsen_stall_command.elevator = 0.8;  // Strong nose-up command
    
    // Apply both protections in sequence (FEP then SPS)
    ControlCommands fep_protected = fep->protectCommands(worsen_stall_command);
    ControlCommands fully_protected = sps->protectCommands(fep_protected);
    
    // Both protections should limit the elevator command
    EXPECT_LT(fep_protected.elevator, worsen_stall_command.elevator)
        << "FEP did not limit elevator command in near-stall condition";
    
    EXPECT_LT(fully_protected.elevator, fep_protected.elevator)
        << "SPS did not further limit elevator command in near-stall condition";
    
    // Now create a more severe stall condition to trigger stick pusher
    AircraftState severe_stall_state = approaching_stall_state_;
    severe_stall_state.angle_of_attack = 17.0;  // Very high AOA
    
    // Update both systems
    ASSERT_EQ(fep->update(severe_stall_state), StatusCode::OK);
    ASSERT_EQ(sps->update(severe_stall_state), StatusCode::OK);
    
    // The stall state should be STALL_PROTECTION
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_PROTECTION) 
        << "Stall Protection not in STALL_PROTECTION state with severe stall condition";
    
    // Check if stick pusher is active
    StickPusherStatus pusher_status = sps->getStickPusherStatus();
    EXPECT_TRUE(pusher_status.active) 
        << "Stick pusher not active with severe stall condition";
    
    // Apply both protections again
    fep_protected = fep->protectCommands(worsen_stall_command);
    fully_protected = sps->protectCommands(fep_protected);
    
    // With stick pusher active, the fully protected elevator command should be strongly negative
    EXPECT_LT(fully_protected.elevator, -0.3) 
        << "SPS did not apply strong nose-down command with stick pusher active";
}

/**
 * @brief Test stall detection according to section 5.1 and 5.2
 * 
 * Verifies that the stall protection system correctly detects
 * approach-to-stall conditions and provides appropriate alerts.
 */
TEST_F(FEPStallProtectionIntegrationTest, StallDetection) {
    // Get the current AOA margin
    double initial_margin = sps->getAoAMargin();
    
    // This should be positive in normal flight
    EXPECT_GT(initial_margin, 0.0) 
        << "Initial AoA margin is negative in normal state";
    
    // Create a series of increasing AoA states to test progressive stall detection
    const int num_steps = 10;
    
    // Start with normal AoA and progress to high AoA
    double start_aoa = normal_state_.angle_of_attack;
    double end_aoa = 18.0;  // Well into stall territory
    
    for (int i = 0; i < num_steps; i++) {
        // Calculate AoA for this step
        double current_aoa = start_aoa + (end_aoa - start_aoa) * i / (num_steps - 1);
        
        // Create state with this AoA
        AircraftState test_state = normal_state_;
        test_state.angle_of_attack = current_aoa;
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // Get the current state
        StallProtectionState state = sps->getState();
        
        // Get shaker and pusher status
        StickShakerStatus shaker = sps->getStickShakerStatus();
        StickPusherStatus pusher = sps->getStickPusherStatus();
        
        // Get AoA margin
        double margin = sps->getAoAMargin();
        
        // Output test details for debugging
        std::cout << "Step " << i << ": AoA = " << current_aoa 
                  << ", Margin = " << margin 
                  << ", State = " << static_cast<int>(state)
                  << ", Shaker = " << (shaker.active ? "ON" : "OFF")
                  << ", Pusher = " << (pusher.active ? "ON" : "OFF")
                  << std::endl;
        
        // As AoA increases, margin should decrease
        EXPECT_LE(margin, initial_margin) 
            << "AoA margin did not decrease with increasing AoA";
        
        // Requirement 5.2: Stick shaker should activate at least 5 knots above stall
        if (margin < 5.0 && margin > 0.0) {
            EXPECT_TRUE(shaker.active) 
                << "Stick shaker not active with AoA margin < 5.0";
        }
        
        // When margin is negative, we should be in STALLED state
        if (margin < 0.0) {
            EXPECT_EQ(state, StallProtectionState::STALLED) 
                << "Not in STALLED state with negative AoA margin";
        }
    }
    
    // Verify that we transitioned through all the expected states
    // Reset to normal state
    ASSERT_EQ(sps->update(normal_state_), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::NORMAL);
    
    // Progress to approaching stall
    AircraftState approaching_state = normal_state_;
    approaching_state.angle_of_attack = normal_state_.angle_of_attack + 5.0;
    ASSERT_EQ(sps->update(approaching_state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::APPROACHING_STALL);
    
    // Progress to stall warning (stick shaker)
    AircraftState warning_state = normal_state_;
    warning_state.angle_of_attack = normal_state_.angle_of_attack + 8.0;
    ASSERT_EQ(sps->update(warning_state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    
    // Progress to stall protection (stick pusher)
    AircraftState protection_state = normal_state_;
    protection_state.angle_of_attack = normal_state_.angle_of_attack + 12.0;
    ASSERT_EQ(sps->update(protection_state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_PROTECTION);
    EXPECT_TRUE(sps->getStickPusherStatus().active);
}

/**
 * @brief Test stick pusher timing according to section 5.2
 * 
 * Verifies that the stick pusher activates within the required
 * timeframe after a sustained critical AoA exceedance.
 */
TEST_F(FEPStallProtectionIntegrationTest, StickPusherTiming) {
    // Create a severe stall state
    AircraftState severe_stall_state = approaching_stall_state_;
    severe_stall_state.angle_of_attack = 17.0;  // Very high AOA
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Update stall protection
    ASSERT_EQ(sps->update(severe_stall_state), StatusCode::OK);
    
    // Check if stick pusher was activated and when
    StickPusherStatus pusher = sps->getStickPusherStatus();
    
    // If stick pusher is active, measure the activation time
    ASSERT_TRUE(pusher.active) << "Stick pusher not activated with severe stall condition";
    
    // Calculate time from start to activation
    auto activation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        pusher.start_time - start_time).count();
    
    // Requirement 5.2: Stick pusher shall activate within 1 second of sustained critical AoA
    EXPECT_LT(activation_time, 1000) 
        << "Stick pusher activation took " << activation_time << "ms, exceeding 1000ms requirement";
    
    // Verify that the stick pusher command significantly affects control
    ControlCommands neutral;
    ControlCommands protected_commands = sps->protectCommands(neutral);
    
    // Should have a strong nose-down elevator command
    EXPECT_LT(protected_commands.elevator, -0.3) 
        << "Stick pusher did not apply strong nose-down command";
    
    // Apply a nose-up command that conflicts with the pusher
    ControlCommands nose_up;
    nose_up.elevator = 0.8;
    
    protected_commands = sps->protectCommands(nose_up);
    
    // The pusher should override the nose-up command
    EXPECT_LT(protected_commands.elevator, 0.0) 
        << "Stick pusher failed to override nose-up command";
}

/**
 * @brief Test stall warning threshold according to section 5.2
 * 
 * Verifies that the stall warning provides at least the required
 * margin above the actual stall speed/AoA.
 */
TEST_F(FEPStallProtectionIntegrationTest, StallWarningThreshold) {
    // First, determine the actual stall AoA by testing different AoA values
    double stall_aoa = 0.0;
    
    for (double aoa = 10.0; aoa <= 20.0; aoa += 0.5) {
        AircraftState test_state = normal_state_;
        test_state.angle_of_attack = aoa;
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // If the margin is negative, we're beyond the stall point
        if (sps->getAoAMargin() < 0.0) {
            stall_aoa = aoa;
            break;
        }
    }
    
    // We should have found a stall AoA
    ASSERT_GT(stall_aoa, 0.0) << "Could not determine stall AoA";
    
    // Now find the AoA where the shaker activates
    double shaker_aoa = 0.0;
    
    for (double aoa = 5.0; aoa <= stall_aoa; aoa += 0.5) {
        AircraftState test_state = normal_state_;
        test_state.angle_of_attack = aoa;
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // If the shaker is active, we've found the threshold
        if (sps->getStickShakerStatus().active) {
            shaker_aoa = aoa;
            break;
        }
    }
    
    // We should have found a shaker activation AoA
    ASSERT_GT(shaker_aoa, 0.0) << "Could not determine shaker activation AoA";
    ASSERT_LT(shaker_aoa, stall_aoa) << "Shaker AoA not less than stall AoA";
    
    // Requirement 5.2: The threshold for pre-stall warning must be at least an angle-of-attack margin above stall
    double margin = stall_aoa - shaker_aoa;
    EXPECT_GT(margin, 0.0) << "No margin between shaker activation and stall";
    
    // Similarly, test for airspeed margin by varying the airspeed
    // Find a reference stall speed by gradually decreasing airspeed
    double stall_speed = 0.0;
    
    for (double speed = 200.0; speed >= 100.0; speed -= 5.0) {
        AircraftState test_state = normal_state_;
        test_state.airspeed = speed;
        test_state.angle_of_attack = 10.0;  // Fixed high AoA
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // If we're in STALLED state, we've found the stall speed
        if (sps->getState() == StallProtectionState::STALLED) {
            stall_speed = speed;
            break;
        }
    }
    
    // We should have found a stall speed
    ASSERT_GT(stall_speed, 0.0) << "Could not determine stall speed";
    
    // Now find the speed where the shaker activates
    double shaker_speed = 0.0;
    
    for (double speed = 200.0; speed >= stall_speed; speed -= 5.0) {
        AircraftState test_state = normal_state_;
        test_state.airspeed = speed;
        test_state.angle_of_attack = 10.0;  // Fixed high AoA
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // If the shaker is active, we've found the threshold
        if (sps->getStickShakerStatus().active) {
            shaker_speed = speed;
            break;
        }
    }
    
    // We should have found a shaker activation speed
    ASSERT_GT(shaker_speed, 0.0) << "Could not determine shaker activation speed";
    
    // Requirement 5.2: The threshold for pre-stall warning must activate at least 5 knots above stall speed
    double speed_margin = shaker_speed - stall_speed;
    EXPECT_GE(speed_margin, 5.0) 
        << "Speed margin of " << speed_margin << " knots is less than required 5 knots";
}

/**
 * @brief Test stall warning timing according to section 5.2
 * 
 * Verifies that the stall warning provides at least the required
 * 3-second warning prior to entering a stalled condition.
 */
TEST_F(FEPStallProtectionIntegrationTest, StallWarningTiming) {
    // First, reset to normal state
    ASSERT_EQ(sps->update(normal_state_), StatusCode::OK);
    
    // Create a state that will gradually approach stall
    AircraftState gradual_stall_state = normal_state_;
    
    // Record when the warning activated
    std::chrono::steady_clock::time_point warning_time;
    bool warning_recorded = false;
    
    // Record when the stall occurred
    std::chrono::steady_clock::time_point stall_time;
    bool stall_recorded = false;
    
    // Gradually increase AoA and record timing
    for (double aoa = 5.0; aoa <= 20.0; aoa += 0.5) {
        gradual_stall_state.angle_of_attack = aoa;
        
        // Update stall protection
        ASSERT_EQ(sps->update(gradual_stall_state), StatusCode::OK);
        
        // Check if shaker is now active
        if (!warning_recorded && sps->getStickShakerStatus().active) {
            warning_time = std::chrono::steady_clock::now();
            warning_recorded = true;
        }
        
        // Check if now stalled
        if (warning_recorded && !stall_recorded && sps->getState() == StallProtectionState::STALLED) {
            stall_time = std::chrono::steady_clock::now();
            stall_recorded = true;
            break;
        }
        
        // Wait a bit between steps to simulate gradual approach to stall
        waitFor(300.0);
    }
    
    // We should have recorded both events
    ASSERT_TRUE(warning_recorded) << "Stick shaker never activated";
    ASSERT_TRUE(stall_recorded) << "Stall state never reached";
    
    // Calculate the warning time
    auto warning_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        stall_time - warning_time).count();
    
    double warning_seconds = warning_duration / 1000.0;
    
    // Requirement 5.2: The system shall maintain at least a 3-second warning prior to stall
    EXPECT_GE(warning_seconds, 3.0) 
        << "Warning time of " << warning_seconds << " seconds is less than required 3 seconds";
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}