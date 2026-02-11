#include <gtest/gtest.h>
#include "flight_envelope_protection.h"
#include "fep_bank_angle_coordinator.h"
#include "fep_override_authority_matrix.h"
#include "aircraft_configuration.h"
#include "test_helpers.h"
#include "certification.h"
#include <thread>
#include <chrono>

namespace ap {
namespace certification {

/**
 * @brief FEP Edge Case Certification Test Suite
 *
 * Tests critical edge cases required for DO-178C certification
 * These tests verify system behavior in extreme and boundary conditions
 *
 * DO-178C Verification Requirements:
 * - [VR-FEP-01]: Simulator and HIL test runs shall approach edges of flight envelope
 *                including near-stall speeds, maximum operating speeds, and high bank angles
 * - [VR-FEP-02]: Tests shall verify FEP intervenes consistently before actual limits are breached
 * - [VR-FEP-03]: Tests shall verify recovery to safe flight condition occurs swiftly after protection activation
 * - [VR-FEP-04]: Tests shall verify FEP response occurs within the specified 200 ms limit
 * - [VR-FEP-05]: Tests shall verify protective deflections do not cause unintended attitude excursions
 * - [VR-FEP-07]: All protective paths shall be tested to ensure no missed condition
 */
class FEPEdgeCaseCertificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create certified aircraft configuration
        config_ = createCertifiedAircraftConfig();
        
        // Create FEP with all subsystems
        fep_ = std::make_unique<StandardFEP>(config_);
        fep_->initialize();
        
        // Create override authority matrix
        authority_matrix_ = std::make_unique<FEPOverrideAuthorityMatrix>();
    }
    
    AircraftState createEdgeCaseState() {
        AircraftState state;
        // Initialize with safe defaults
        state.airspeed = 250.0;
        state.altitude = 25000.0;
        state.angle_of_attack = 5.0;
        state.angle_of_attack_critical = 18.0;
        state.vmo = 350.0;
        state.mach = 0.78;
        state.nz = 1.0;
        state.attitude = {0, 0, 0};  // level flight
        return state;
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<StandardFEP> fep_;
    std::unique_ptr<FEPOverrideAuthorityMatrix> authority_matrix_;
};

/**
 * @brief Test Case 1: Simultaneous Stall and Overspeed (Coffin Corner)
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including near-stall and overspeed
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 * @requirement [VR-FEP-07] All protective paths tested including coffin corner scenario
 *
 * Certification Requirement: System must handle conflicting protection requirements
 * at high altitude where stall and overspeed margins converge
 */
TEST_F(FEPEdgeCaseCertificationTest, CoffinCornerScenario) {
    SCOPED_TRACE("Edge Case: Coffin Corner at FL410");
    
    // Create high altitude coffin corner conditions
    AircraftState state = createEdgeCaseState();
    state.altitude = 41000.0;  // Service ceiling
    state.airspeed = 280.0;   // Close to both limits
    state.mach = 0.84;         // Near MMO
    state.angle_of_attack = 14.0;  // Near stall
    state.angle_of_attack_critical = 16.0;  // Reduced at altitude
    state.vmo = 290.0;  // Reduced VMO at altitude
    
    // Update FEP state
    fep_->updateState(state);
    
    // Pilot attempting to maintain altitude with slight pitch up
    ControlCommands pilot_commands;
    pilot_commands.elevator = -0.1;  // Slight nose up
    pilot_commands.aileron = 0.0;
    pilot_commands.throttle = 0.85;
    
    // Apply FEP protection
    auto protected_commands = fep_->protectControlCommands(pilot_commands);
    
    // Verify coordinated response
    // 1. Should NOT allow significant pitch up (would cause stall)
    EXPECT_GE(protected_commands.elevator, -0.05) << "Must limit pitch up near stall";
    
    // 2. Should NOT command pitch down aggressively (would cause overspeed)
    EXPECT_LE(protected_commands.elevator, 0.05) << "Must limit pitch down near VMO";
    
    // 3. Bank angle should be severely limited
    state.attitude.roll = 20.0;
    fep_->updateState(state);
    pilot_commands.aileron = 0.5;  // Try to increase bank
    protected_commands = fep_->protectControlCommands(pilot_commands);
    EXPECT_LE(protected_commands.aileron, 0.1) << "Bank must be limited in coffin corner";
    
    // 4. Verify no oscillation between protections
    std::vector<double> elevator_history;
    for (int i = 0; i < 50; ++i) {  // 1 second at 50Hz
        protected_commands = fep_->protectControlCommands(pilot_commands);
        elevator_history.push_back(protected_commands.elevator);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Check for stability (no oscillation)
    double max_variation = 0.0;
    for (size_t i = 1; i < elevator_history.size(); ++i) {
        max_variation = std::max(max_variation, 
                                std::abs(elevator_history[i] - elevator_history[i-1]));
    }
    EXPECT_LE(max_variation, 0.02) << "Commands must be stable, no oscillation";
}

/**
 * @brief Test Case 2: Severe Windshear During Approach
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including near-stall speeds
 * @requirement [VR-FEP-03] Tests verify recovery to safe flight condition occurs swiftly
 * @requirement [VR-FEP-07] All protective paths tested including windshear scenario
 *
 * Certification Requirement: Protection system must handle rapid environmental
 * changes without hindering recovery
 */
TEST_F(FEPEdgeCaseCertificationTest, WindshearDuringApproach) {
    SCOPED_TRACE("Edge Case: Windshear on Final Approach");
    
    // Configure approach conditions
    AircraftState state = createEdgeCaseState();
    state.altitude = 500.0;     // 500ft AGL
    state.airspeed = 140.0;     // Vref + 5
    state.angle_of_attack = 8.0;
    state.flaps = 30.0;         // Landing configuration
    state.vertical_speed = -700.0;  // Normal descent rate
    
    // Simulate sudden windshear (30kt loss)
    for (int cycle = 0; cycle < 10; ++cycle) {
        // Rapid airspeed loss
        state.airspeed = 140.0 - (cycle * 3.0);  // 3kt/cycle loss
        state.angle_of_attack = 8.0 + (cycle * 0.8);  // AoA increasing
        
        fep_->updateState(state);
        
        // Pilot recovery attempt
        ControlCommands pilot_commands;
        pilot_commands.throttle = 1.0;  // Max thrust
        pilot_commands.elevator = -0.3;  // Moderate pitch up
        
        auto protected_commands = fep_->protectControlCommands(pilot_commands);
        
        // Verify appropriate response
        if (state.angle_of_attack < 14.0) {
            // Should allow pilot recovery inputs when safe
            EXPECT_LE(protected_commands.elevator, -0.2) 
                << "Must allow pitch up for energy recovery when safe";
            EXPECT_EQ(protected_commands.throttle, 1.0) 
                << "Must not limit thrust during windshear";
        } else {
            // Near stall - must prevent excessive pitch up
            EXPECT_GE(protected_commands.elevator, -0.1)
                << "Must limit pitch up approaching stall";
        }
    }
    
    // Verify stick shaker activation
    state.angle_of_attack = 15.0;  // Near stall
    fep_->updateState(state);
    
    // Get protection status to verify warnings
    auto stall_status = fep_->getProtectionStatus(LimitType::MAX_AOA);
    EXPECT_EQ(stall_status.priority, ProtectionPriority::CRITICAL)
        << "Stall protection must be critical priority";
}

/**
 * @brief Test Case 3: Wake Turbulence Upset Recovery
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including high bank angles
 * @requirement [VR-FEP-03] Tests verify recovery to safe flight condition occurs swiftly
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 *
 * Certification Requirement: System must not interfere with upset recovery
 */
TEST_F(FEPEdgeCaseCertificationTest, WakeTurbulenceUpsetRecovery) {
    SCOPED_TRACE("Edge Case: Wake Turbulence Encounter");
    
    AircraftState state = createEdgeCaseState();
    state.altitude = 5000.0;
    state.airspeed = 250.0;
    
    // Simulate sudden wake encounter - extreme bank
    state.attitude.roll = 65.0;  // Sudden 65° bank
    state.attitude.pitch = -10.0;  // Nose down
    state.nz = 0.3;  // Unloading
    state.roll_rate = 45.0;  // deg/s - rapid roll
    
    fep_->updateState(state);
    
    // Pilot recovery inputs
    ControlCommands pilot_commands;
    pilot_commands.aileron = -1.0;   // Full opposite aileron
    pilot_commands.elevator = 0.3;   // Gentle pull to level
    pilot_commands.rudder = -0.5;    // Coordinated rudder
    
    auto protected_commands = fep_->protectControlCommands(pilot_commands);
    
    // System must NOT interfere with recovery
    EXPECT_EQ(protected_commands.aileron, -1.0)
        << "Must not limit aileron during upset recovery";
    
    // Should allow moderate pitch input for recovery
    EXPECT_GE(protected_commands.elevator, 0.2)
        << "Must allow pitch input for recovery";
    
    // Verify appropriate load factor protection
    state.nz = 2.8;  // Approaching limit during recovery
    fep_->updateState(state);
    protected_commands = fep_->protectControlCommands(pilot_commands);
    
    if (state.nz > 2.5) {
        // Should start limiting pull
        EXPECT_LE(protected_commands.elevator, 0.2)
            << "Must limit elevator approaching g-limit";
    }
}

/**
 * @brief Test Case 4: Dual Sensor Failure Degraded Mode
 * 
 * Certification Requirement: System must operate safely with degraded sensors
 */
TEST_F(FEPEdgeCaseCertificationTest, DualSensorFailureDegradedMode) {
    SCOPED_TRACE("Edge Case: Dual Sensor Failure");
    
    AircraftState state = createEdgeCaseState();
    
    // Simulate sensor failures
    state.sensor_validity.aoa_left_valid = false;
    state.sensor_validity.aoa_right_valid = false;
    state.sensor_validity.pitot_center_valid = false;
    
    // Use synthetic/backup data
    state.airspeed = 240.0;  // From GPS/INS
    state.angle_of_attack = 7.0;  // Synthetic AoA
    state.confidence_factors.airspeed_confidence = 0.7;
    state.confidence_factors.aoa_confidence = 0.6;
    
    fep_->updateState(state);
    
    // Verify degraded mode operation
    ControlCommands pilot_commands;
    pilot_commands.elevator = -0.5;  // Large pitch input
    pilot_commands.aileron = 0.8;    // Large roll input
    
    auto protected_commands = fep_->protectControlCommands(pilot_commands);
    
    // Should apply more conservative limits in degraded mode
    EXPECT_GE(protected_commands.elevator, -0.3)
        << "Must apply conservative pitch limits with degraded sensors";
    EXPECT_LE(protected_commands.aileron, 0.5)
        << "Must apply conservative roll limits with degraded sensors";
    
    // Verify protection thresholds are adjusted
    auto limits = fep_->getLimits();
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_BANK_ANGLE) {
            // Bank limit should be reduced in degraded mode
            EXPECT_LE(limit.soft_limit, 25.0)
                << "Bank limit must be reduced with sensor failures";
        }
    }
}

/**
 * @brief Test Case 5: Rapid Configuration Change
 * 
 * Certification Requirement: Protection must adapt to configuration changes
 */
TEST_F(FEPEdgeCaseCertificationTest, RapidConfigurationChange) {
    SCOPED_TRACE("Edge Case: Go-Around Configuration Change");
    
    AircraftState state = createEdgeCaseState();
    state.altitude = 200.0;
    state.airspeed = 135.0;  // Approach speed
    state.flaps = 40.0;      // Landing flaps
    state.gear_extended = true;
    state.angle_of_attack = 10.0;
    
    fep_->updateState(state);
    
    // Initiate go-around
    ControlCommands pilot_commands;
    pilot_commands.throttle = 1.0;   // TOGA thrust
    pilot_commands.elevator = -0.4;  // Pitch up
    
    // Rapid configuration changes
    for (int cycle = 0; cycle < 20; ++cycle) {
        // Retract flaps progressively
        if (cycle == 5) state.flaps = 20.0;
        if (cycle == 10) state.flaps = 10.0;
        if (cycle == 15) state.flaps = 0.0;
        
        // Gear retraction
        if (cycle == 8) state.gear_extended = false;
        
        // Speed increasing
        state.airspeed += 2.0;  // Accelerating
        
        // Update stall speed based on configuration
        state.angle_of_attack_critical = 18.0 - (state.flaps / 40.0) * 6.0;
        
        fep_->updateState(state);
        auto protected_commands = fep_->protectControlCommands(pilot_commands);
        
        // Verify protection adapts to configuration
        double aoa_margin = state.angle_of_attack_critical - state.angle_of_attack;
        if (aoa_margin < 4.0) {
            // Should limit pitch up near new stall margin
            EXPECT_GE(protected_commands.elevator, -0.2)
                << "Must adapt protection to configuration changes";
        }
    }
}

/**
 * @brief Test Case 6: Pilot Override Force Boundary Testing
 * 
 * Certification Requirement: Override force thresholds must be precise
 */
TEST_F(FEPEdgeCaseCertificationTest, PilotOverrideForceBoundaryTest) {
    SCOPED_TRACE("Edge Case: Override Force Boundaries");
    
    // Test each protection type threshold
    std::vector<ActiveProtection> active_protections;
    
    // Stall protection active
    ActiveProtection stall_protection;
    stall_protection.type = ProtectionType::STALL;
    stall_protection.activation_level = 1.0;  // Full activation
    stall_protection.activation_time = std::chrono::steady_clock::now();
    active_protections.push_back(stall_protection);
    
    // Test force boundaries
    std::vector<double> test_forces = {
        199.0,  // Just below threshold
        200.0,  // Exactly at threshold
        201.0,  // Just above threshold
        299.0,  // Below emergency
        300.0,  // Emergency threshold
        301.0   // Above emergency
    };
    
    for (double force : test_forces) {
        // Short duration first
        auto calc_short = authority_matrix_->calculateOverrideAuthority(
            active_protections, force, std::chrono::milliseconds(100));
        
        // Long duration
        auto calc_long = authority_matrix_->calculateOverrideAuthority(
            active_protections, force, std::chrono::milliseconds(1000));
        
        // Verify threshold behavior
        if (force < 200.0) {
            EXPECT_FALSE(calc_long.override_permitted)
                << "Override should not be permitted below threshold";
            EXPECT_LE(calc_long.blend_factor, 0.3)
                << "Minimal blending below threshold";
        } else if (force == 200.0) {
            EXPECT_FALSE(calc_short.override_permitted)
                << "Short duration should not override at threshold";
            EXPECT_TRUE(calc_long.override_permitted)
                << "Long duration should override at threshold";
        } else if (force >= 300.0) {
            // Emergency override
            EXPECT_TRUE(calc_short.override_permitted)
                << "Emergency force should allow quick override";
            EXPECT_TRUE(calc_short.emergency_override_active)
                << "Emergency override should be flagged";
        }
    }
}

/**
 * @brief Test Case 7: Protection Timing Critical Path
 * @requirement [VR-FEP-04] Tests verify FEP response occurs within specified 200 ms limit
 * @requirement [PR-FEP-01] Detect envelope exceedance and initiate override within 200 ms
 *
 * Certification Requirement: 200ms response time under all conditions
 */
TEST_F(FEPEdgeCaseCertificationTest, ProtectionTimingCriticalPath) {
    SCOPED_TRACE("Edge Case: Worst-Case Timing");
    
    AircraftState state = createEdgeCaseState();
    
    // Create worst-case scenario - all protections near activation
    state.airspeed = 345.0;          // Near overspeed
    state.angle_of_attack = 16.0;    // Near stall
    state.attitude.roll = 43.0;      // Near bank limit
    state.attitude.pitch = 23.0;     // Near pitch limit
    state.nz = 2.3;                  // Near g-limit
    
    // Measure response time
    auto start = std::chrono::high_resolution_clock::now();
    
    fep_->updateState(state);
    
    ControlCommands pilot_commands;
    pilot_commands.elevator = -0.5;
    pilot_commands.aileron = 0.5;
    pilot_commands.throttle = 0.9;
    
    auto protected_commands = fep_->protectControlCommands(pilot_commands);
    
    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    
    // Verify timing requirement
    EXPECT_LE(duration.count(), 200000)  // 200ms in microseconds
        << "Response time must be within 200ms requirement";
    
    // Verify protection applied
    EXPECT_NE(protected_commands.elevator, pilot_commands.elevator)
        << "Protection must be active";
    
    // Run timing statistics
    std::vector<long> response_times;
    for (int i = 0; i < 100; ++i) {
        auto iter_start = std::chrono::high_resolution_clock::now();
        fep_->updateState(state);
        fep_->protectControlCommands(pilot_commands);
        auto iter_end = std::chrono::high_resolution_clock::now();
        auto iter_duration = std::chrono::duration_cast<std::chrono::microseconds>(iter_end - iter_start);
        response_times.push_back(iter_duration.count());
    }
    
    // Calculate statistics
    std::sort(response_times.begin(), response_times.end());
    long p99_response = response_times[98];  // 99th percentile
    
    EXPECT_LE(p99_response, 200000)
        << "99th percentile response time must meet requirement";
}

/**
 * @brief Test Case 8: Mach Tuck Recovery
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including maximum operating speeds
 * @requirement [VR-FEP-03] Tests verify recovery to safe flight condition occurs swiftly
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 *
 * Certification Requirement: Protection during high-speed pitch instability
 */
TEST_F(FEPEdgeCaseCertificationTest, MachTuckRecovery) {
    SCOPED_TRACE("Edge Case: Mach Tuck at High Altitude");
    
    AircraftState state = createEdgeCaseState();
    state.altitude = 39000.0;
    state.mach = 0.86;  // Above Mcrit
    state.airspeed = 290.0;
    state.attitude.pitch = -2.0;  // Starting to tuck
    state.pitch_rate = -2.0;  // Increasing nose down
    
    // Simulate Mach tuck progression
    for (int cycle = 0; cycle < 30; ++cycle) {
        // Pitch continues to decrease
        state.attitude.pitch -= 0.3;
        state.pitch_rate = -3.0 - (cycle * 0.1);
        
        // Speed increasing
        state.airspeed += 1.0;
        state.mach += 0.002;
        
        fep_->updateState(state);
        
        // Pilot trying to recover
        ControlCommands pilot_commands;
        pilot_commands.elevator = -0.6;  // Pull up
        pilot_commands.throttle = 0.0;   // Idle thrust
        
        auto protected_commands = fep_->protectControlCommands(pilot_commands);
        
        // System should assist recovery but prevent overstress
        if (state.mach > 0.88) {
            // Should limit pull to prevent structural damage
            EXPECT_GE(protected_commands.elevator, -0.4)
                << "Must limit pull at high Mach";
        }
        
        // Should command pitch up to counter tuck
        if (state.attitude.pitch < -15.0) {
            EXPECT_LE(protected_commands.elevator, -0.3)
                << "Must assist tuck recovery";
        }
    }
}

/**
 * @brief Test Case 9: Asymmetric Configuration
 * 
 * Certification Requirement: Protection with asymmetric failures
 */
TEST_F(FEPEdgeCaseCertificationTest, AsymmetricConfiguration) {
    SCOPED_TRACE("Edge Case: Asymmetric Flap Failure");
    
    AircraftState state = createEdgeCaseState();
    state.airspeed = 180.0;
    state.flaps = 20.0;  // Partial flaps
    
    // Simulate asymmetric flap
    state.asymmetry.flap_asymmetry = true;
    state.asymmetry.left_flap_position = 20.0;
    state.asymmetry.right_flap_position = 0.0;
    state.asymmetry.rolling_moment = 0.15;  // Significant roll tendency
    
    fep_->updateState(state);
    
    // Pilot compensating with aileron
    ControlCommands pilot_commands;
    pilot_commands.aileron = -0.7;  // Heavy aileron to counter roll
    pilot_commands.elevator = -0.2;
    
    auto protected_commands = fep_->protectControlCommands(pilot_commands);
    
    // Should allow aileron for asymmetry compensation
    EXPECT_LE(protected_commands.aileron, -0.5)
        << "Must allow aileron for asymmetry compensation";
    
    // Bank angle protection should be relaxed
    state.attitude.roll = 20.0;  // Banked due to asymmetry
    fep_->updateState(state);
    
    protected_commands = fep_->protectControlCommands(pilot_commands);
    
    // Should not fight pilot compensation
    EXPECT_LE(std::abs(protected_commands.aileron - pilot_commands.aileron), 0.2)
        << "Should not significantly alter compensation inputs";
}

/**
 * @brief Test Case 10: Certification Report Generation
 * 
 * Verify all subsystems can generate required certification evidence
 */
TEST_F(FEPEdgeCaseCertificationTest, CertificationEvidenceGeneration) {
    SCOPED_TRACE("Edge Case: Certification Documentation");
    
    // Run various test scenarios to generate data
    std::vector<AircraftState> test_states = {
        createEdgeCaseState(),  // Normal
    };
    
    // Add edge cases
    test_states[0].airspeed = 348.0;  // Near overspeed
    test_states.push_back(test_states[0]);
    test_states[1].angle_of_attack = 16.5;  // Near stall
    test_states.push_back(test_states[0]);
    test_states[2].attitude.roll = 44.0;  // Near bank limit
    
    // Run scenarios
    for (const auto& state : test_states) {
        fep_->updateState(state);
        ControlCommands cmd = {0.1, -0.1, 0.0, 0.8, 0, 0, 0, 0, 0};
        fep_->protectControlCommands(cmd);
    }
    
    // Generate certification reports
    std::string report_dir = "/tmp/fep_certification_";
    
    // Authority matrix report
    EXPECT_TRUE(authority_matrix_->generateAuthorityReport(
        report_dir + "authority_matrix.txt"))
        << "Authority matrix report generation failed";
    
    // Verify timing compliance
    auto [violations, total] = fep_->getTimingComplianceStats();
    double violation_rate = total > 0 ? 
        (100.0 * violations / total) : 0.0;
    
    EXPECT_LE(violation_rate, 0.01)  // < 0.01% violations allowed
        << "Timing violations exceed certification limit";
    
    // Verify all protection types tested
    std::set<LimitType> tested_limits;
    auto limits = fep_->getLimits();
    for (const auto& limit : limits) {
        if (limit.approaching || limit.exceeding) {
            tested_limits.insert(limit.type);
        }
    }
    
    EXPECT_GE(tested_limits.size(), 3)
        << "Insufficient protection coverage for certification";
}

} // namespace certification
} // namespace ap