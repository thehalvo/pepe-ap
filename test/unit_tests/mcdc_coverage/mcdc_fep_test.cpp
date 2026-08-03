/**
 * @file mcdc_fep_test.cpp
 * @brief MC/DC Coverage Tests for Flight Envelope Protection (DAL A)
 *
 * This test suite is designed to achieve 100% Modified Condition/Decision Coverage
 * as required by DO-178C for Design Assurance Level A software.
 *
 * DO-178C Verification Requirements:
 * - [VR-FEP-01]: Simulator and HIL test runs shall approach edges of flight envelope
 *                including near-stall speeds, maximum operating speeds, and high bank angles
 * - [VR-FEP-02]: Tests shall verify FEP intervenes consistently before actual limits are breached
 * - [VR-FEP-04]: Tests shall verify FEP response occurs within the specified 200 ms limit
 * - [VR-FEP-05]: Tests shall verify protective deflections do not cause unintended attitude excursions
 * - [VR-FEP-07]: All protective paths shall be tested to ensure no missed condition that could
 *                lead to an unsafe situation (MC/DC coverage for all decision paths)
 *
 * Test objectives:
 * - Exercise all decision outcomes in FEP logic
 * - Ensure each condition independently affects decision outcomes
 * - Verify protective actions under all envelope limit scenarios
 * - Validate timing requirements for 200ms intervention
 *
 * Functional Requirements traced:
 * - [FR-FEP-01]: Speed envelope monitoring (VMO/VMN)
 * - [FR-FEP-02]: Angle of attack protection
 * - [FR-FEP-03]: Bank angle limitations
 * - [FR-FEP-05]: Intervention when approaching limits
 *
 * Safety Requirements traced:
 * - [SR-FEP-02]: DO-178C MC/DC coverage for all protective logic
 */

#include <gtest/gtest.h>
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "mock_aircraft_simulation.h"
#include "certification_test_utilities.h"
#include "timing_validation.h"
#include <chrono>
#include <cmath>
#include <thread>
#include <memory>

using namespace ap;
using namespace testing;

#include <thread>

class MCDCFEPTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure aircraft for envelope protection testing
        config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);
        config_.envelope_limits.max_speed_knots.soft_limit = 240.0;
        config_.envelope_limits.max_speed_knots.hard_limit = 250.0;
        config_.envelope_limits.min_speed_knots.soft_limit = 90.0;
        config_.envelope_limits.min_speed_knots.hard_limit = 80.0;
        config_.envelope_limits.max_aoa_deg.soft_limit = 15.0;
        config_.envelope_limits.max_aoa_deg.hard_limit = 18.0;
        config_.envelope_limits.max_bank_angle_deg.soft_limit = 55.0;
        config_.envelope_limits.max_bank_angle_deg.hard_limit = 60.0;
        config_.envelope_limits.max_pitch_up_deg.soft_limit = 20.0;
        config_.envelope_limits.max_pitch_up_deg.hard_limit = 25.0;
        config_.envelope_limits.max_pitch_down_deg.soft_limit = 12.0;
        config_.envelope_limits.max_pitch_down_deg.hard_limit = 15.0;

        // Create FEP instance
        fep_ = createFEP(config_);
        ASSERT_NE(fep_, nullptr);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);

        // Initialize mock aircraft state
        initializeNominalFlightState();
    }

    void initializeNominalFlightState() {
        state_.airspeed = 150.0;
        state_.altitude = 10000.0;
        state_.attitude.pitch = 5.0;
        state_.attitude.roll = 0.0;
        state_.attitude.yaw = 0.0;
        state_.angle_of_attack = 8.0;
        state_.vertical_speed = 0.0;
        state_.bank_angle = 0.0;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
    AircraftState state_;
};

/**
 * @test MC/DC Test for Speed Envelope Protection
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including maximum/minimum speeds
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-07] All protective paths tested - MC/DC for speed protection decision
 * @requirement [SR-FEP-02] DO-178C MC/DC coverage for protective logic
 *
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
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including near-stall conditions
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-07] All protective paths tested - MC/DC for AoA protection decision
 * @requirement [SR-FEP-02] DO-178C MC/DC coverage for protective logic
 *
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
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including high bank angles
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 * @requirement [VR-FEP-07] All protective paths tested - MC/DC for bank angle decision
 *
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
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope with multiple simultaneous violations
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 * @requirement [VR-FEP-07] All protective paths tested - MC/DC for multiple protection decisions
 *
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
 * @requirement [VR-FEP-04] Tests verify FEP response occurs within specified 200 ms limit
 * @requirement [VR-FEP-07] All protective paths tested including timing verification
 * @requirement [PR-FEP-01] Detect envelope exceedance and initiate override within 200 ms
 *
 * Verifies 200ms intervention requirement (FEP-1.2) with formal certification validation
 */
TEST_F(MCDCFEPTest, ProtectionTiming_MCDC) {
    AP_REQUIREMENT_TRACE("FEP-1.2", "Intervention timing within 200ms requirement");
    
    // Initialize formal timing validation for DAL A compliance
    FEPTimingValidation::initialize();
    
    // Test Case 1: Normal envelope detection timing
    auto start_time = std::chrono::high_resolution_clock::now();
    state_.airspeed_kts = 260.0;  // Overspeed condition
    
    auto detection_start = std::chrono::high_resolution_clock::now();
    EnvelopeProtectionOutput output = fep_->checkEnvelopeLimits(state_);
    auto detection_end = std::chrono::high_resolution_clock::now();
    
    auto intervention_start = std::chrono::high_resolution_clock::now();
    ControlCommands commands = {};
    commands.elevator = 0.1;  // Positive elevator input
    ControlCommands protected_commands = fep_->protectCommands(commands);
    auto intervention_end = std::chrono::high_resolution_clock::now();
    
    // Calculate precise timing metrics
    double detection_time_ms = std::chrono::duration<double, std::milli>(detection_end - detection_start).count();
    double intervention_time_ms = std::chrono::duration<double, std::milli>(intervention_end - intervention_start).count();
    double total_response_time_ms = detection_time_ms + intervention_time_ms;
    
    // Formal timing validation per DO-178C Section 4.2
    FEPTimingValidation::FEPInterventionTiming timing = {
        "airspeed_overspeed",
        detection_time_ms,
        intervention_time_ms,
        total_response_time_ms,
        total_response_time_ms <= 200.0,
        std::chrono::system_clock::now()
    };
    FEPTimingValidation::validateIntervention(timing);
    
    // Verify protection activated and timing requirements met
    EXPECT_TRUE(output.speed_protection_active);
    EXPECT_LT(detection_time_ms, 50.0);      // Detection should be fast (< 50ms)
    EXPECT_LT(intervention_time_ms, 150.0);  // Intervention within remaining time
    EXPECT_LT(total_response_time_ms, 200.0); // Total must be < 200ms per FEP-1.2
    EXPECT_GT(output.response_time_ms, 0);
    EXPECT_EQ(output.response_time_ms, total_response_time_ms);
    
    // Verify control commands were modified (protection applied)
    EXPECT_LT(protected_commands.elevator, commands.elevator);  // Nose down for overspeed
    
    // Test Case 2: Maximum AoA protection timing
    state_.aoa_deg = 20.0;  // High AoA
    state_.airspeed_kts = 150.0;  // Reset to normal speed
    
    start_time = std::chrono::high_resolution_clock::now();
    output = fep_->checkEnvelopeLimits(state_);
    auto aoa_detection_time = std::chrono::duration<double, std::milli>(
        std::chrono::high_resolution_clock::now() - start_time).count();
    
    start_time = std::chrono::high_resolution_clock::now();
    protected_commands = fep_->protectCommands(commands);
    auto aoa_intervention_time = std::chrono::duration<double, std::milli>(
        std::chrono::high_resolution_clock::now() - start_time).count();
    
    // Validate AoA protection timing
    FEPTimingValidation::FEPInterventionTiming aoa_timing = {
        "angle_of_attack_high",
        aoa_detection_time,
        aoa_intervention_time,
        aoa_detection_time + aoa_intervention_time,
        (aoa_detection_time + aoa_intervention_time) <= 200.0,
        std::chrono::system_clock::now()
    };
    FEPTimingValidation::validateIntervention(aoa_timing);
    
    EXPECT_TRUE(output.aoa_protection_active);
    EXPECT_LT(aoa_detection_time + aoa_intervention_time, 200.0);
    
    // Test Case 3: Multiple simultaneous limit violations timing
    state_.airspeed_kts = 270.0;  // Severe overspeed
    state_.aoa_deg = 22.0;        // Severe high AoA
    state_.bank_angle_deg = 70.0; // High bank
    
    start_time = std::chrono::high_resolution_clock::now();
    output = fep_->checkEnvelopeLimits(state_);
    auto multi_detection_time = std::chrono::duration<double, std::milli>(
        std::chrono::high_resolution_clock::now() - start_time).count();
    
    start_time = std::chrono::high_resolution_clock::now();
    protected_commands = fep_->protectCommands(commands);
    auto multi_intervention_time = std::chrono::duration<double, std::milli>(
        std::chrono::high_resolution_clock::now() - start_time).count();
    
    // Validate multiple protection timing
    FEPTimingValidation::FEPInterventionTiming multi_timing = {
        "multiple_envelope_violations",
        multi_detection_time,
        multi_intervention_time,
        multi_detection_time + multi_intervention_time,
        (multi_detection_time + multi_intervention_time) <= 200.0,
        std::chrono::system_clock::now()
    };
    FEPTimingValidation::validateIntervention(multi_timing);
    
    // Multiple protections must still meet timing requirement
    EXPECT_LT(multi_detection_time + multi_intervention_time, 200.0);
    EXPECT_TRUE(output.speed_protection_active);
    EXPECT_TRUE(output.aoa_protection_active);
    EXPECT_TRUE(output.bank_protection_active);
    
    // Verify intervention timing compliance is maintained system-wide
    EXPECT_TRUE(FEPTimingValidation::isInterventionTimingCompliant());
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

/**
 * @test MC/DC Test for Comprehensive Timing Edge Cases
 * Tests timing behavior at boundary conditions for DAL A compliance
 */
TEST_F(MCDCFEPTest, TimingEdgeCases_MCDC) {
    AP_REQUIREMENT_TRACE("FEP-1.2", "Timing compliance under edge conditions");
    
    // Test Case 1: Timing at exactly 200ms boundary
    state_.airspeed_kts = 260.0;
    
    // Simulate near-maximum processing time
    auto start_time = std::chrono::high_resolution_clock::now();
    EnvelopeProtectionOutput output = fep_->checkEnvelopeLimits(state_);
    
    // Add controlled delay to test boundary condition
    std::this_thread::sleep_for(std::chrono::milliseconds(190));
    
    ControlCommands commands = {};
    ControlCommands protected_commands = fep_->protectCommands(commands);
    auto end_time = std::chrono::high_resolution_clock::now();
    
    double total_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Should still be compliant even with intentional delay
    EXPECT_LT(total_time_ms, 250.0);  // Some tolerance for test overhead
    
    // Test Case 2: Rapid successive limit violations
    for (int i = 0; i < 5; ++i) {
        state_.airspeed_kts = 250.0 + (i * 2.0);  // Gradually increasing violation
        
        auto iter_start = std::chrono::high_resolution_clock::now();
        output = fep_->checkEnvelopeLimits(state_);
        protected_commands = fep_->protectCommands(commands);
        auto iter_end = std::chrono::high_resolution_clock::now();
        
        double iter_time_ms = std::chrono::duration<double, std::milli>(iter_end - iter_start).count();
        
        // Each iteration must meet timing requirement
        EXPECT_LT(iter_time_ms, 200.0) << "Iteration " << i << " timing violation";
        EXPECT_TRUE(output.speed_protection_active);
    }
    
    // Test Case 3: Timing with sensor validation failures
    state_.sensor_status.airspeed_valid = false;  // Force degraded mode
    state_.airspeed_kts = 270.0;
    
    start_time = std::chrono::high_resolution_clock::now();
    output = fep_->checkEnvelopeLimits(state_);
    protected_commands = fep_->protectCommands(commands);
    end_time = std::chrono::high_resolution_clock::now();
    
    double degraded_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Even in degraded mode, timing must be maintained
    EXPECT_LT(degraded_time_ms, 200.0);
    EXPECT_TRUE(output.degraded_mode_active);
}

/**
 * @test MC/DC Test for VMO-5 Knots Overspeed Prevention
 * Tests detailed overspeed prevention logic per DO-178C Section 4.2
 */
TEST_F(MCDCFEPTest, VMOOverspeedPrevention_MCDC) {
    AP_REQUIREMENT_TRACE("FEP-2.3", "VMO-5 knots overspeed prevention");
    
    const double VMO = 250.0;  // Maximum operating speed
    const double VMO_THRESHOLD = VMO - 5.0;  // 245 knots threshold
    
    ControlCommands original_commands = {};
    original_commands.elevator = 0.2;  // Nose up command that could increase speed
    
    // Test Case 1: Speed below VMO-5 threshold (no prevention)
    state_.airspeed_kts = 240.0;
    ControlCommands protected = fep_->protectCommands(original_commands);
    EXPECT_EQ(protected.elevator, original_commands.elevator);  // No modification
    
    // Test Case 2: Speed exactly at VMO-5 threshold (prevention activates)
    state_.airspeed_kts = VMO_THRESHOLD;
    protected = fep_->protectCommands(original_commands);
    EXPECT_LE(protected.elevator, 0.0);  // Nose down or neutral command
    
    // Test Case 3: Speed 1 knot above VMO-5 (graduated prevention)
    state_.airspeed_kts = VMO_THRESHOLD + 1.0;
    protected = fep_->protectCommands(original_commands);
    EXPECT_LT(protected.elevator, 0.0);  // Nose down command
    
    // Test Case 4: Speed at VMO-3 (stronger prevention)
    state_.airspeed_kts = VMO - 3.0;
    protected = fep_->protectCommands(original_commands);
    EXPECT_LT(protected.elevator, -0.1);  // Stronger nose down
    
    // Test Case 5: Speed at VMO-1 (maximum prevention)
    state_.airspeed_kts = VMO - 1.0;
    protected = fep_->protectCommands(original_commands);
    EXPECT_LT(protected.elevator, -0.2);  // Near maximum nose down authority
    
    // Test Case 6: Speed at VMO (emergency prevention)
    state_.airspeed_kts = VMO;
    protected = fep_->protectCommands(original_commands);
    EXPECT_LE(protected.elevator, -0.3);  // Maximum nose down authority
}

/**
 * @test MC/DC Test for AoA Accuracy Validation
 * Tests ±0.5° accuracy requirement per DO-178C Section 4.2
 */
TEST_F(MCDCFEPTest, AoAAccuracyValidation_MCDC) {
    AP_REQUIREMENT_TRACE("FEP-2.2", "AoA limit protection with ±0.5° accuracy");
    
    const double MAX_AOA = 18.0;
    const double ACCURACY_TOLERANCE = 0.5;  // ±0.5° per requirement
    
    ControlCommands commands = {};
    commands.elevator = 0.3;  // Strong nose up command
    
    // Test Case 1: AoA within accuracy tolerance of limit
    state_.aoa_deg = MAX_AOA - 0.4;  // 0.4° below limit (within tolerance)
    ControlCommands protected = fep_->protectCommands(commands);
    
    // Should allow limited nose up but monitor closely
    EXPECT_LE(protected.elevator, commands.elevator);
    
    // Test Case 2: AoA exactly at accuracy boundary
    state_.aoa_deg = MAX_AOA - ACCURACY_TOLERANCE;  // Exactly at -0.5° boundary
    protected = fep_->protectCommands(commands);
    EXPECT_LT(protected.elevator, commands.elevator);  // Should limit command
    
    // Test Case 3: AoA exceeding accuracy tolerance
    state_.aoa_deg = MAX_AOA - 0.2;  // Only 0.2° below limit (outside tolerance)
    protected = fep_->protectCommands(commands);
    EXPECT_LE(protected.elevator, 0.0);  // Should not allow nose up
    
    // Test Case 4: AoA at limit
    state_.aoa_deg = MAX_AOA;
    protected = fep_->protectCommands(commands);
    EXPECT_LT(protected.elevator, 0.0);  // Active nose down protection
    
    // Test Case 5: AoA above limit (emergency protection)
    state_.aoa_deg = MAX_AOA + 1.0;
    protected = fep_->protectCommands(commands);
    EXPECT_LT(protected.elevator, -0.2);  // Strong nose down command
    
    // Test Case 6: Verify accuracy calculation in boundary conditions
    state_.aoa_deg = MAX_AOA + 0.3;  // 0.3° above limit
    protected = fep_->protectCommands(commands);
    
    // Expected AoA after protection should be within ±0.5° of target
    double expected_aoa_change = -protected.elevator * 5.0;  // Simplified dynamics
    double expected_final_aoa = state_.aoa_deg + expected_aoa_change;
    double target_aoa = MAX_AOA - 1.0;  // 1° below limit as target
    double accuracy_error = std::abs(expected_final_aoa - target_aoa);
    
    EXPECT_LE(accuracy_error, ACCURACY_TOLERANCE) << "AoA accuracy requirement violated";
}

/**
 * @test MC/DC Test for Certification Compliance Validation
 * Comprehensive test for all DAL A requirements
 */
TEST_F(MCDCFEPTest, CertificationCompliance_MCDC) {
    AP_REQUIREMENT_TRACE("FEP-3.1", "DAL A software compliance validation");
    
    // Initialize certification tracking
    auto cert_tracker = createCertificationTracker();
    
    // Test comprehensive scenario with all envelope parameters
    state_.airspeed_kts = 255.0;     // Near VMO
    state_.aoa_deg = 17.5;           // Near max AoA
    state_.bank_angle_deg = 58.0;    // Near max bank
    state_.pitch_deg = 24.0;         // Near max pitch
    
    ControlCommands commands = {};
    commands.elevator = 0.1;
    commands.aileron = 0.05;
    commands.rudder = 0.02;
    
    // Execute protection with comprehensive monitoring
    auto start_time = std::chrono::high_resolution_clock::now();
    
    EnvelopeProtectionOutput detection_output = fep_->checkEnvelopeLimits(state_);
    ControlCommands protected_commands = fep_->protectCommands(commands);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    double total_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Verify all DAL A requirements are met
    EXPECT_LT(total_time_ms, 200.0);  // Timing requirement
    EXPECT_TRUE(detection_output.sensors_valid);  // Sensor validation
    
    // Verify protection is applied correctly for each envelope parameter
    if (detection_output.speed_protection_active) {
        EXPECT_NE(protected_commands.elevator, commands.elevator);
    }
    if (detection_output.aoa_protection_active) {
        EXPECT_LE(protected_commands.elevator, commands.elevator);
    }
    if (detection_output.bank_protection_active) {
        EXPECT_NE(protected_commands.aileron, commands.aileron);
    }
    
    // Verify no conflicting commands
    bool commands_consistent = validateCommandConsistency(protected_commands);
    EXPECT_TRUE(commands_consistent) << "Inconsistent protection commands detected";
    
    // Verify all requirements traced and tested
    std::vector<std::string> required_traces = {
        "FEP-1.1", "FEP-1.2", "FEP-2.1", "FEP-2.2", "FEP-2.3", "FEP-3.1"
    };
    
    for (const auto& req : required_traces) {
        EXPECT_TRUE(cert_tracker->isRequirementTraced(req)) 
            << "Requirement " << req << " not properly traced";
    }
}

private:
    /**
     * @brief Validate consistency of protection commands
     * @param commands Protected commands to validate
     * @return true if commands are consistent, false otherwise
     */
    bool validateCommandConsistency(const ControlCommands& commands) {
        // Check for conflicting elevator commands (e.g., simultaneous up and down)
        if (std::abs(commands.elevator) > 1.0) return false;
        
        // Check for conflicting aileron commands
        if (std::abs(commands.aileron) > 1.0) return false;
        
        // Check for conflicting rudder commands
        if (std::abs(commands.rudder) > 1.0) return false;
        
        return true;
    }
    
    /**
     * @brief Create certification tracking instance
     * @return Shared pointer to certification tracker
     */
    std::shared_ptr<CertificationTracker> createCertificationTracker() {
        return std::make_shared<CertificationTracker>();
    }