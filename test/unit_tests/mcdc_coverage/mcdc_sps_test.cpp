/**
 * @file mcdc_sps_test.cpp
 * @brief MC/DC Coverage Tests for Stall Protection System (DAL A)
 * 
 * This test suite is designed to achieve 100% Modified Condition/Decision Coverage
 * as required by DO-178C for Design Assurance Level A software.
 * 
 * Test objectives:
 * - Exercise all decision outcomes in stall detection logic
 * - Ensure each condition independently affects decision outcomes
 * - Verify stick shaker and pusher activation under all scenarios
 * - Validate timing requirements for stall warnings and interventions
 * 
 * Requirements traced:
 * - STALL-1.1: Stall detection and warning system
 * - STALL-1.2: Stick shaker activation timing
 * - STALL-1.3: Stick pusher activation and force
 * - STALL-2.1: Predictive stall detection
 * - STALL-2.2: Multiple sensor validation
 * - STALL-3.1: Recovery assistance
 * - STALL-4.1: Pilot override capabilities
 */

#include <gtest/gtest.h>
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "mock_aircraft_simulation.h"
#include "certification_test_utilities.h"
#include <chrono>
#include <cmath>

using namespace ap;
using namespace testing;

class MCDCStallProtectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure aircraft for stall protection testing
        config_ = createTestAircraftConfiguration();
        config_.stall_params.base_stall_aoa_deg = 16.0;
        config_.stall_params.warning_margin_deg = 3.0;  // Warning at 13° AoA
        config_.stall_params.protection_margin_deg = 5.0;  // Protection at 11° AoA
        config_.stall_params.stick_shaker_threshold_deg = 13.0;
        config_.stall_params.stick_pusher_threshold_deg = 15.0;
        
        // Create warning system mock
        warning_system_ = std::make_unique<MockWarningSystem>();
        
        // Create SPS instance
        sps_ = std::make_unique<StandardSPS>(config_, warning_system_.get());
        
        // Initialize nominal flight state
        initializeNominalFlightState();
    }
    
    void initializeNominalFlightState() {
        state_.airspeed_kts = 120.0;
        state_.altitude_ft = 5000.0;
        state_.aoa_deg = 8.0;  // Well below stall
        state_.aoa_rate_deg_per_sec = 0.0;
        state_.pitch_deg = 5.0;
        state_.roll_deg = 0.0;
        state_.load_factor_g = 1.0;
        state_.configuration = FlightConfiguration::CLEAN;
        state_.timestamp_ms = getCurrentTimeMs();
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<MockWarningSystem> warning_system_;
    std::unique_ptr<StandardSPS> sps_;
    FlightState state_;
};

/**
 * @test MC/DC Test for Basic Stall Detection
 * Tests primary stall detection decision logic
 * 
 * Decision: (aoa >= stall_threshold) && (airspeed_valid) && (aoa_valid)
 * Conditions:
 * - C1: aoa >= stall_threshold
 * - C2: airspeed_valid
 * - C3: aoa_valid
 */
TEST_F(MCDCStallProtectionTest, BasicStallDetection_MCDC) {
    StallProtectionOutput output;
    
    // Test Case 1: C1=true, C2=true, C3=true (All conditions met)
    state_.aoa_deg = 17.0;  // Above stall threshold (16°)
    state_.sensor_status.airspeed_valid = true;
    state_.sensor_status.aoa_valid = true;
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.stall_detected);
    EXPECT_EQ(output.protection_state, StallProtectionState::STALL_DETECTED);
    EXPECT_TRUE(output.stick_pusher_active);
    
    // Test Case 2: C1=false, C2=true, C3=true (Below stall threshold)
    state_.aoa_deg = 14.0;  // Below stall threshold
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stall_detected);
    EXPECT_NE(output.protection_state, StallProtectionState::STALL_DETECTED);
    
    // Test Case 3: C1=true, C2=false, C3=true (Invalid airspeed)
    state_.aoa_deg = 17.0;  // Above stall threshold
    state_.sensor_status.airspeed_valid = false;
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stall_detected);  // Should not detect stall with invalid airspeed
    EXPECT_TRUE(output.degraded_mode_active);
    
    // Test Case 4: C1=true, C2=true, C3=false (Invalid AoA)
    state_.sensor_status.airspeed_valid = true;
    state_.sensor_status.aoa_valid = false;
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stall_detected);  // Cannot detect stall without valid AoA
    EXPECT_TRUE(output.degraded_mode_active);
}

/**
 * @test MC/DC Test for Stick Shaker Logic
 * Tests stick shaker activation conditions
 * 
 * Decision: (aoa >= shaker_threshold) && (protection_enabled) && (!pilot_override) && (airspeed < shaker_speed_limit)
 */
TEST_F(MCDCStallProtectionTest, StickShakerActivation_MCDC) {
    StallProtectionOutput output;
    
    // Enable protection for all test cases
    sps_->setEnabled(true);
    
    // Test Case 1: All conditions true (should activate shaker)
    state_.aoa_deg = 14.0;  // Above shaker threshold (13°)
    state_.airspeed_kts = 100.0;  // Low speed
    state_.pilot_input.override_detected = false;
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.stick_shaker_active);
    EXPECT_GT(output.stick_shaker_intensity, 0.0);
    EXPECT_EQ(output.protection_state, StallProtectionState::SHAKER_ACTIVE);
    
    // Test Case 2: C1=false (Below shaker threshold)
    state_.aoa_deg = 12.0;  // Below shaker threshold
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stick_shaker_active);
    EXPECT_EQ(output.stick_shaker_intensity, 0.0);
    
    // Test Case 3: C2=false (Protection disabled)
    sps_->setEnabled(false);
    state_.aoa_deg = 14.0;  // Above shaker threshold
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stick_shaker_active);
    
    // Test Case 4: C3=false (Pilot override active)
    sps_->setEnabled(true);
    state_.pilot_input.override_detected = true;
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stick_shaker_active);  // Overridden by pilot
    
    // Test Case 5: C4=false (High speed - no shaker needed)
    state_.pilot_input.override_detected = false;
    state_.airspeed_kts = 200.0;  // High speed
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stick_shaker_active);  // No shaker at high speed
}

/**
 * @test MC/DC Test for Stick Pusher Logic
 * Tests stick pusher activation with complex conditions
 * 
 * Decision: (aoa >= pusher_threshold) && (stall_imminent || stall_detected) && (altitude > min_pusher_alt) && (!manual_override)
 */
TEST_F(MCDCStallProtectionTest, StickPusherActivation_MCDC) {
    StallProtectionOutput output;
    
    const double min_pusher_altitude = 500.0;  // Minimum altitude for pusher activation
    
    // Test Case 1: All conditions true (should activate pusher)
    state_.aoa_deg = 16.0;  // Above pusher threshold (15°)
    state_.altitude_ft = 2000.0;  // Above minimum altitude
    state_.pilot_input.manual_override = false;
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.stick_pusher_active);
    EXPECT_GT(output.pusher_force_lbs, 0.0);
    EXPECT_EQ(output.protection_state, StallProtectionState::PUSHER_ACTIVE);
    
    // Test Case 2: C1=false (Below pusher threshold)
    state_.aoa_deg = 14.0;  // Below pusher threshold
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stick_pusher_active);
    
    // Test Case 3: C3=false (Below minimum altitude)
    state_.aoa_deg = 16.0;  // Above pusher threshold
    state_.altitude_ft = 300.0;  // Below minimum pusher altitude
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stick_pusher_active);  // Too low for pusher
    EXPECT_TRUE(output.low_altitude_mode);
    
    // Test Case 4: C4=false (Manual override)
    state_.altitude_ft = 2000.0;  // Above minimum altitude
    state_.pilot_input.manual_override = true;
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stick_pusher_active);  // Overridden
    EXPECT_TRUE(output.pilot_override_active);
}

/**
 * @test MC/DC Test for Predictive Stall Detection
 * Tests predictive algorithms with rate and trend analysis
 * 
 * Decision: (aoa_trend > critical_rate) && (time_to_stall < warning_time) && (confidence > threshold)
 */
TEST_F(MCDCStallProtectionTest, PredictiveStallDetection_MCDC) {
    StallProtectionOutput output;
    
    // Test Case 1: All predictive conditions met
    state_.aoa_deg = 12.0;  // Not yet at stall, but approaching
    state_.aoa_rate_deg_per_sec = 4.0;  // Rapid AoA increase
    state_.aoa_acceleration_deg_per_sec2 = 2.0;  // Accelerating
    
    // Simulate trend over multiple updates
    for (int i = 0; i < 5; ++i) {
        state_.aoa_deg += 0.5;  // Gradually increasing AoA
        state_.timestamp_ms += 100;  // 100ms intervals
        output = sps_->update(state_);
    }
    
    EXPECT_TRUE(output.stall_warning_active);
    EXPECT_GT(output.prediction_confidence, 0.7);  // High confidence
    EXPECT_LT(output.predicted_time_to_stall_sec, 3.0);  // Imminent stall
    
    // Test Case 2: Low rate of change (no prediction)
    state_.aoa_rate_deg_per_sec = 0.5;  // Slow change
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stall_warning_active);
    EXPECT_LT(output.prediction_confidence, 0.5);
    
    // Test Case 3: High rate but decreasing (recovery)
    state_.aoa_rate_deg_per_sec = -3.0;  // Decreasing AoA
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.stall_warning_active);
    EXPECT_EQ(output.protection_state, StallProtectionState::RECOVERY);
}

/**
 * @test MC/DC Test for Multi-Sensor Validation
 * Tests sensor fusion and validation logic
 * 
 * Decision: (primary_aoa_valid && backup_aoa_valid && sensors_agree) || (single_sensor_mode && primary_valid)
 */
TEST_F(MCDCStallProtectionTest, MultiSensorValidation_MCDC) {
    StallProtectionOutput output;
    
    // Test Case 1: Both sensors valid and agree
    state_.sensor_status.primary_aoa_valid = true;
    state_.sensor_status.backup_aoa_valid = true;
    state_.aoa_deg = 14.0;  // Primary sensor
    state_.backup_aoa_deg = 14.2;  // Backup sensor (close agreement)
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.sensors_valid);
    EXPECT_FALSE(output.degraded_mode_active);
    EXPECT_EQ(output.sensor_mode, SensorMode::DUAL_VALID);
    
    // Test Case 2: Sensors disagree
    state_.backup_aoa_deg = 18.0;  // Significant disagreement
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.sensors_valid);
    EXPECT_TRUE(output.degraded_mode_active);
    EXPECT_EQ(output.sensor_mode, SensorMode::DISAGREEMENT);
    
    // Test Case 3: Single sensor mode with valid primary
    state_.sensor_status.backup_aoa_valid = false;
    state_.aoa_deg = 14.0;
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.sensors_valid);  // Single sensor acceptable
    EXPECT_TRUE(output.degraded_mode_active);  // But degraded
    EXPECT_EQ(output.sensor_mode, SensorMode::PRIMARY_ONLY);
    
    // Test Case 4: No valid sensors
    state_.sensor_status.primary_aoa_valid = false;
    output = sps_->update(state_);
    
    EXPECT_FALSE(output.sensors_valid);
    EXPECT_TRUE(output.degraded_mode_active);
    EXPECT_EQ(output.sensor_mode, SensorMode::NO_VALID_SENSORS);
}

/**
 * @test MC/DC Test for Configuration-Dependent Stall Speeds
 * Tests stall speed adjustments based on aircraft configuration
 * 
 * Decision: (flaps_extended && gear_down) ? clean_stall_speed * 0.8 : 
 *           (flaps_extended) ? clean_stall_speed * 0.9 : clean_stall_speed
 */
TEST_F(MCDCStallProtectionTest, ConfigurationDependentStallSpeeds_MCDC) {
    StallProtectionOutput output;
    
    const double base_airspeed = 80.0;
    
    // Test Case 1: Clean configuration
    state_.configuration = FlightConfiguration::CLEAN;
    state_.airspeed_kts = base_airspeed;
    output = sps_->update(state_);
    
    double clean_stall_margin = output.stall_margin_kts;
    
    // Test Case 2: Flaps extended only
    state_.configuration = FlightConfiguration::FLAPS_EXTENDED;
    output = sps_->update(state_);
    
    EXPECT_GT(output.stall_margin_kts, clean_stall_margin);  // Better margin with flaps
    
    // Test Case 3: Landing configuration (flaps + gear)
    state_.configuration = FlightConfiguration::LANDING;
    output = sps_->update(state_);
    
    EXPECT_GT(output.stall_margin_kts, clean_stall_margin);  // Best margin in landing config
    
    // Verify stall detection sensitivity changes with configuration
    state_.aoa_deg = 15.0;  // Same AoA for all configurations
    
    // Clean config - should be closer to stall
    state_.configuration = FlightConfiguration::CLEAN;
    output = sps_->update(state_);
    bool clean_stall_detected = output.stall_detected;
    
    // Landing config - should have more margin
    state_.configuration = FlightConfiguration::LANDING;
    output = sps_->update(state_);
    bool landing_stall_detected = output.stall_detected;
    
    // Clean config should be more likely to detect stall at same AoA
    EXPECT_TRUE(clean_stall_detected || !landing_stall_detected);
}

/**
 * @test MC/DC Test for Recovery Assistance
 * Tests automatic recovery assistance logic
 * 
 * Decision: (stall_detected) && (recovery_mode_enabled) && (pilot_input_insufficient) && (altitude_sufficient)
 */
TEST_F(MCDCStallProtectionTest, RecoveryAssistance_MCDC) {
    StallProtectionOutput output;
    
    // Enable recovery assistance
    sps_->setRecoveryAssistanceEnabled(true);
    
    // Test Case 1: All conditions met for recovery assistance
    state_.aoa_deg = 17.0;  // Stall detected
    state_.altitude_ft = 3000.0;  // Sufficient altitude
    state_.pilot_input.stick_force_lbs = 2.0;  // Insufficient pilot input
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.stall_detected);
    EXPECT_TRUE(output.recovery_assistance_active);
    EXPECT_GT(output.recovery_elevator_command, 0.0);  // Nose down command
    EXPECT_EQ(output.protection_state, StallProtectionState::RECOVERY_ASSISTANCE);
    
    // Test Case 2: Sufficient pilot input (no assistance needed)
    state_.pilot_input.stick_force_lbs = 15.0;  // Strong pilot input
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.stall_detected);
    EXPECT_FALSE(output.recovery_assistance_active);  // Pilot handling recovery
    
    // Test Case 3: Insufficient altitude for assistance
    state_.pilot_input.stick_force_lbs = 2.0;  // Weak pilot input
    state_.altitude_ft = 800.0;  // Low altitude
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.stall_detected);
    EXPECT_FALSE(output.recovery_assistance_active);  // Too low for auto recovery
    EXPECT_TRUE(output.low_altitude_mode);
    
    // Test Case 4: Recovery assistance disabled
    sps_->setRecoveryAssistanceEnabled(false);
    state_.altitude_ft = 3000.0;  // Good altitude
    output = sps_->update(state_);
    
    EXPECT_TRUE(output.stall_detected);
    EXPECT_FALSE(output.recovery_assistance_active);  // Disabled
}

/**
 * @test MC/DC Test for Timing Requirements
 * Tests timing requirements for warnings and interventions
 */
TEST_F(MCDCStallProtectionTest, TimingRequirements_MCDC) {
    StallProtectionOutput output;
    
    // Test warning timing (should activate within 1 second)
    auto start_time = std::chrono::high_resolution_clock::now();
    
    state_.aoa_deg = 14.0;  // Above warning threshold
    output = sps_->update(state_);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    EXPECT_TRUE(output.stick_shaker_active);
    EXPECT_LT(duration_ms, 100);  // Should respond quickly
    EXPECT_LT(output.response_time_ms, 100);
    
    // Test pusher timing (should activate within 1 second of critical AoA)
    start_time = std::chrono::high_resolution_clock::now();
    
    state_.aoa_deg = 16.0;  // Critical AoA
    output = sps_->update(state_);
    
    end_time = std::chrono::high_resolution_clock::now();
    duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    EXPECT_TRUE(output.stick_pusher_active);
    EXPECT_LT(duration_ms, 100);
    EXPECT_LT(output.pusher_activation_time_ms, 1000);
}

/**
 * @test MC/DC Test for Load Factor Effects
 * Tests stall speed adjustments for maneuvering flight
 * 
 * Decision: (load_factor > 1.0) ? base_stall_speed * sqrt(load_factor) : base_stall_speed
 */
TEST_F(MCDCStallProtectionTest, LoadFactorEffects_MCDC) {
    StallProtectionOutput output;
    
    // Test Case 1: 1G flight (no load factor effect)
    state_.load_factor_g = 1.0;
    state_.airspeed_kts = 85.0;
    output = sps_->update(state_);
    
    double baseline_margin = output.stall_margin_kts;
    
    // Test Case 2: 2G turn (stall speed increases)
    state_.load_factor_g = 2.0;
    state_.airspeed_kts = 85.0;  // Same airspeed
    output = sps_->update(state_);
    
    EXPECT_LT(output.stall_margin_kts, baseline_margin);  // Less margin at higher load factor
    EXPECT_GT(output.effective_stall_speed_kts, 85.0);  // Higher effective stall speed
    
    // Test Case 3: High load factor approaching stall
    state_.load_factor_g = 3.0;
    state_.aoa_deg = 12.0;  // Moderate AoA
    output = sps_->update(state_);
    
    // Should activate protection earlier due to high load factor
    EXPECT_TRUE(output.stick_shaker_active || output.stall_warning_active);
}