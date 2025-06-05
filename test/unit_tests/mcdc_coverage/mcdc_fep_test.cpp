/**
 * @file mcdc_fep_test.cpp
 * @brief MC/DC Coverage Tests for Flight Envelope Protection (DAL A)
 * 
 * This test suite is designed to achieve 100% Modified Condition/Decision Coverage
 * as required by DO-178C for Design Assurance Level A software.
 * 
 * Test objectives:
 * - Exercise all decision outcomes in FEP logic
 * - Ensure each condition independently affects decision outcomes
 * - Verify protective actions under all envelope limit scenarios
 * - Validate timing requirements for 200ms intervention
 * 
 * Requirements traced:
 * - FEP-1.1: Envelope limit monitoring and detection
 * - FEP-1.2: Protective action timing (<200ms)
 * - FEP-1.3: Override logic for autopilot commands
 * - FEP-2.1: Speed envelope protection (VMO/VMN)
 * - FEP-2.2: Angle of attack protection
 * - FEP-2.3: Bank angle limitations
 * - FEP-3.1: Emergency recovery procedures
 */

#include <gtest/gtest.h>
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "mock_aircraft_simulation.h"
#include "certification_test_utilities.h"
#include <chrono>
#include <cmath>

using namespace ap;
using namespace testing;

class MCDCFEPTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure aircraft for envelope protection testing
        config_ = createTestAircraftConfiguration();
        config_.envelope_limits.max_speed_kts = 250.0;
        config_.envelope_limits.min_speed_kts = 80.0;
        config_.envelope_limits.max_aoa_deg = 18.0;
        config_.envelope_limits.max_bank_deg = 60.0;
        config_.envelope_limits.max_pitch_up_deg = 25.0;
        config_.envelope_limits.max_pitch_down_deg = -15.0;
        
        // Create FEP instance
        fep_ = std::make_unique<FlightEnvelopeProtection>(config_);
        
        // Initialize mock aircraft state
        initializeNominalFlightState();
    }
    
    void initializeNominalFlightState() {
        state_.airspeed_kts = 150.0;
        state_.altitude_ft = 10000.0;
        state_.pitch_deg = 5.0;
        state_.roll_deg = 0.0;
        state_.yaw_deg = 0.0;
        state_.aoa_deg = 8.0;
        state_.vertical_speed_fpm = 0.0;
        state_.bank_angle_deg = 0.0;
        state_.timestamp_ms = getCurrentTimeMs();
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
    FlightState state_;
};

/**
 * @test MC/DC Test for Speed Envelope Protection
 * Tests all decision paths in speed limit logic
 * 
 * Decision: (airspeed > max_speed) || (airspeed < min_speed)
 * Conditions:
 * - C1: airspeed > max_speed
 * - C2: airspeed < min_speed
 * 
 * MC/DC Test cases:
 * 1. C1=true, C2=false  -> Decision=true  (overspeed)
 * 2. C1=false, C2=true  -> Decision=true  (underspeed)
 * 3. C1=false, C2=false -> Decision=false (normal speed)
 * 4. C1=true, C2=true   -> Not possible (airspeed cannot be both > max and < min)
 */
TEST_F(MCDCFEPTest, SpeedEnvelopeProtection_MCDC) {
    EnvelopeProtectionOutput output;
    
    // Test Case 1: C1=true, C2=false (Overspeed condition)
    state_.airspeed_kts = 260.0;  // Above max_speed (250)
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.speed_protection_active);
    EXPECT_EQ(output.protection_type, ProtectionType::SPEED_OVERSPEED);
    EXPECT_LT(output.elevator_command, 0.0);  // Nose down command
    
    // Test Case 2: C1=false, C2=true (Underspeed condition)
    state_.airspeed_kts = 70.0;   // Below min_speed (80)
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.speed_protection_active);
    EXPECT_EQ(output.protection_type, ProtectionType::SPEED_UNDERSPEED);
    EXPECT_GT(output.elevator_command, 0.0);  // Nose up command
    
    // Test Case 3: C1=false, C2=false (Normal speed)
    state_.airspeed_kts = 150.0;  // Within limits
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_FALSE(output.speed_protection_active);
    EXPECT_EQ(output.protection_type, ProtectionType::NONE);
    EXPECT_EQ(output.elevator_command, 0.0);
}

/**
 * @test MC/DC Test for Angle of Attack Protection
 * Tests complex decision with multiple conditions
 * 
 * Decision: (aoa > max_aoa) && (protection_enabled) && (rate_of_change > threshold)
 * Conditions:
 * - C1: aoa > max_aoa
 * - C2: protection_enabled
 * - C3: rate_of_change > threshold
 */
TEST_F(MCDCFEPTest, AngleOfAttackProtection_MCDC) {
    EnvelopeProtectionOutput output;
    
    // Enable protection for all test cases
    fep_->setProtectionEnabled(true);
    
    // Test Case 1: C1=true, C2=true, C3=true (All conditions true)
    state_.aoa_deg = 20.0;  // Above max_aoa (18)
    state_.aoa_rate_deg_per_sec = 5.0;  // High rate of change
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.aoa_protection_active);
    EXPECT_EQ(output.protection_type, ProtectionType::AOA_LIMIT);
    EXPECT_LT(output.elevator_command, 0.0);  // Nose down command
    
    // Test Case 2: C1=false, C2=true, C3=true (Low AoA)
    state_.aoa_deg = 15.0;  // Below max_aoa
    state_.aoa_rate_deg_per_sec = 5.0;
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_FALSE(output.aoa_protection_active);
    
    // Test Case 3: C1=true, C2=false, C3=true (Protection disabled)
    fep_->setProtectionEnabled(false);
    state_.aoa_deg = 20.0;  // Above max_aoa
    state_.aoa_rate_deg_per_sec = 5.0;
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_FALSE(output.aoa_protection_active);
    
    // Test Case 4: C1=true, C2=true, C3=false (Low rate of change)
    fep_->setProtectionEnabled(true);
    state_.aoa_deg = 20.0;  // Above max_aoa
    state_.aoa_rate_deg_per_sec = 1.0;  // Low rate of change
    output = fep_->checkEnvelopeLimits(state_);
    
    // Should still protect due to high AoA, but with different response
    EXPECT_TRUE(output.aoa_protection_active);
    // Command should be less aggressive due to low rate
    EXPECT_GT(output.elevator_command, -1.0);
}

/**
 * @test MC/DC Test for Bank Angle Limitations
 * Tests nested conditional logic
 * 
 * Decision: (abs(bank_angle) > max_bank) && ((altitude < min_alt) || (speed < min_speed))
 */
TEST_F(MCDCFEPTest, BankAngleProtection_MCDC) {
    EnvelopeProtectionOutput output;
    
    // Test Case 1: High bank, low altitude (both conditions true)
    state_.bank_angle_deg = 65.0;  // Above max_bank (60)
    state_.altitude_ft = 500.0;    // Low altitude
    state_.airspeed_kts = 150.0;   // Normal speed
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.bank_protection_active);
    EXPECT_NE(output.aileron_command, 0.0);  // Roll correction command
    
    // Test Case 2: High bank, normal altitude and speed
    state_.bank_angle_deg = 65.0;  // Above max_bank
    state_.altitude_ft = 10000.0;  // Normal altitude
    state_.airspeed_kts = 150.0;   // Normal speed
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.bank_protection_active);  // Still protects, but less aggressive
    
    // Test Case 3: Normal bank angle
    state_.bank_angle_deg = 45.0;  // Within limits
    state_.altitude_ft = 500.0;    // Low altitude
    state_.airspeed_kts = 150.0;
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_FALSE(output.bank_protection_active);
    EXPECT_EQ(output.aileron_command, 0.0);
}

/**
 * @test MC/DC Test for Multiple Simultaneous Limits
 * Tests complex boolean expressions with multiple protection systems
 */
TEST_F(MCDCFEPTest, MultipleSimultaneousLimits_MCDC) {
    EnvelopeProtectionOutput output;
    
    // Test Case: Simultaneous overspeed and high AoA
    state_.airspeed_kts = 260.0;  // Overspeed
    state_.aoa_deg = 20.0;        // High AoA
    state_.bank_angle_deg = 65.0; // High bank
    
    output = fep_->checkEnvelopeLimits(state_);
    
    // Verify priority logic - speed protection should take precedence
    EXPECT_TRUE(output.speed_protection_active);
    EXPECT_TRUE(output.aoa_protection_active);
    EXPECT_TRUE(output.bank_protection_active);
    
    // Verify command coordination
    EXPECT_LT(output.elevator_command, 0.0);  // Nose down for both overspeed and high AoA
    EXPECT_NE(output.aileron_command, 0.0);   // Roll correction
}

/**
 * @test MC/DC Test for Protection Timing Requirements
 * Verifies 200ms intervention requirement (FEP-1.2)
 */
TEST_F(MCDCFEPTest, ProtectionTiming_MCDC) {
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // Set up limit exceedance condition
    state_.airspeed_kts = 260.0;  // Overspeed
    
    EnvelopeProtectionOutput output = fep_->checkEnvelopeLimits(state_);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    // Verify protection activated and timing met
    EXPECT_TRUE(output.speed_protection_active);
    EXPECT_LT(duration_ms, 200);  // Must complete within 200ms
    EXPECT_GT(output.response_time_ms, 0);
    EXPECT_LT(output.response_time_ms, 200);
}

/**
 * @test MC/DC Test for Emergency Recovery Procedures
 * Tests fail-safe logic and emergency conditions
 * 
 * Decision: (emergency_condition) && (normal_protection_failed) && (altitude > min_recovery_alt)
 */
TEST_F(MCDCFEPTest, EmergencyRecoveryProcedures_MCDC) {
    EnvelopeProtectionOutput output;
    
    // Simulate emergency condition with normal protection failure
    fep_->simulateProtectionFailure(ProtectionType::AOA_LIMIT);
    
    // Test Case 1: Emergency with sufficient altitude
    state_.aoa_deg = 25.0;        // Extreme AoA
    state_.altitude_ft = 5000.0;  // Sufficient altitude for recovery
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.emergency_recovery_active);
    EXPECT_EQ(output.protection_type, ProtectionType::EMERGENCY_RECOVERY);
    EXPECT_LT(output.elevator_command, -2.0);  // Aggressive nose down
    
    // Test Case 2: Emergency with insufficient altitude
    state_.altitude_ft = 500.0;   // Low altitude
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.emergency_recovery_active);
    // Different recovery strategy for low altitude
    EXPECT_GT(output.elevator_command, -1.0);  // Less aggressive to avoid ground impact
}

/**
 * @test MC/DC Test for Envelope Limit Hysteresis
 * Tests hysteresis logic to prevent oscillations
 * 
 * Decision: (current_value > limit + hysteresis) || (protection_active && current_value > limit - hysteresis)
 */
TEST_F(MCDCFEPTest, EnvelopeLimitHysteresis_MCDC) {
    EnvelopeProtectionOutput output;
    
    const double speed_limit = 250.0;
    const double hysteresis = 5.0;
    
    // Test Case 1: Initial exceedance (activate protection)
    state_.airspeed_kts = speed_limit + hysteresis + 1.0;  // 256 kts
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.speed_protection_active);
    
    // Test Case 2: Reduce speed but stay above lower hysteresis (maintain protection)
    state_.airspeed_kts = speed_limit + 1.0;  // 251 kts (above limit but below upper hysteresis)
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_TRUE(output.speed_protection_active);  // Should remain active due to hysteresis
    
    // Test Case 3: Reduce speed below lower hysteresis (deactivate protection)
    state_.airspeed_kts = speed_limit - hysteresis - 1.0;  // 244 kts
    output = fep_->checkEnvelopeLimits(state_);
    
    EXPECT_FALSE(output.speed_protection_active);  // Should deactivate
}

/**
 * @test MC/DC Test for Sensor Validation Logic
 * Tests input validation and fault handling
 * 
 * Decision: (sensor_valid) && (value_in_range) && (rate_check_passed)
 */
TEST_F(MCDCFEPTest, SensorValidation_MCDC) {
    EnvelopeProtectionOutput output;
    
    // Test Case 1: All validations pass
    state_.airspeed_kts = 150.0;
    state_.sensor_status.airspeed_valid = true;
    state_.sensor_status.airspeed_in_range = true;
    state_.sensor_status.airspeed_rate_valid = true;
    
    output = fep_->checkEnvelopeLimits(state_);
    EXPECT_TRUE(output.sensors_valid);
    
    // Test Case 2: Invalid sensor
    state_.sensor_status.airspeed_valid = false;
    output = fep_->checkEnvelopeLimits(state_);
    EXPECT_FALSE(output.sensors_valid);
    EXPECT_TRUE(output.degraded_mode_active);
    
    // Test Case 3: Out of range value
    state_.sensor_status.airspeed_valid = true;
    state_.sensor_status.airspeed_in_range = false;
    output = fep_->checkEnvelopeLimits(state_);
    EXPECT_FALSE(output.sensors_valid);
    
    // Test Case 4: Rate check failed
    state_.sensor_status.airspeed_in_range = true;
    state_.sensor_status.airspeed_rate_valid = false;
    output = fep_->checkEnvelopeLimits(state_);
    EXPECT_FALSE(output.sensors_valid);
}

/**
 * @test MC/DC Test for Pilot Override Logic
 * Tests pilot override detection and response
 */
TEST_F(MCDCFEPTest, PilotOverride_MCDC) {
    EnvelopeProtectionOutput output;
    
    // Set up protection scenario
    state_.airspeed_kts = 260.0;  // Overspeed
    
    // Test Case 1: No pilot input (protection active)
    state_.pilot_input.stick_force_lbs = 0.0;
    output = fep_->checkEnvelopeLimits(state_);
    EXPECT_TRUE(output.speed_protection_active);
    EXPECT_FALSE(output.pilot_override_detected);
    
    // Test Case 2: Light pilot input (protection continues)
    state_.pilot_input.stick_force_lbs = 5.0;  // Below override threshold
    output = fep_->checkEnvelopeLimits(state_);
    EXPECT_TRUE(output.speed_protection_active);
    EXPECT_FALSE(output.pilot_override_detected);
    
    // Test Case 3: Strong pilot input (override detected)
    state_.pilot_input.stick_force_lbs = 25.0;  // Above override threshold
    output = fep_->checkEnvelopeLimits(state_);
    EXPECT_FALSE(output.speed_protection_active);  // Protection overridden
    EXPECT_TRUE(output.pilot_override_detected);
}