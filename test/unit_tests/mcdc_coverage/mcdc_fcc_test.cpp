/**
 * @file mcdc_fcc_test.cpp
 * @brief MC/DC Coverage Tests for Flight Control Computers (DAL A)
 *
 * DO-178C DAL A Verification Evidence:
 * - [VR-FCC-02]: Structural coverage analysis shall meet DO-178C DAL A/B guidelines
 *                with no missed or partial paths for flight-critical logic
 * - [DR-FCC-02]: Software shall achieve MC/DC (Modified Condition/Decision Coverage)
 *                for DAL A allocation
 * - [CR-SW-01]: All DAL A software modules shall achieve MC/DC structural coverage
 *
 * This test suite is designed to achieve 100% Modified Condition/Decision Coverage
 * as required by DO-178C for Design Assurance Level A software.
 *
 * Test objectives:
 * - Exercise all decision outcomes in FCC control logic
 * - Ensure each condition independently affects decision outcomes
 * - Verify redundancy management and fault detection
 * - Validate timing requirements for control loops and fault detection
 *
 * Requirements traced:
 * - FCC-1.1: Real-time control law execution
 * - FCC-1.2: Sensor input processing and validation
 * - FCC-1.3: Cross-channel comparison and fault detection
 * - FCC-2.1: Timing requirements (20ms cycle, 40ms loop delay)
 * - FCC-2.2: Performance requirements (70% CPU utilization limit)
 * - FCC-3.1: Redundancy management and failover
 * - FCC-3.2: Fault isolation within 100ms
 */

#include <gtest/gtest.h>
#include "flight_control_computer.h"
#include "control_laws.h"
#include "redundancy_manager.h"
#include "fault_detector.h"
#include "aircraft_configuration.h"
#include "mock_aircraft_simulation.h"
#include "certification_test_utilities.h"
#include <chrono>
#include <thread>

using namespace ap;
using namespace testing;

class MCDCFlightControlComputerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure FCC for testing
        config_ = createTestAircraftConfiguration();
        
        // Create FCC instances for redundancy testing
        primary_fcc_ = std::make_unique<FlightControlComputer>(50);  // 50 Hz
        secondary_fcc_ = std::make_unique<FlightControlComputer>(50);
        
        // Initialize sensor interfaces
        sensor_interface_ = std::make_unique<MockSensorInterface>();
        
        // Initialize nominal state
        initializeNominalState();
    }
    
    void initializeNominalState() {
        state_.airspeed_kts = 150.0;
        state_.altitude_ft = 10000.0;
        state_.pitch_deg = 5.0;
        state_.roll_deg = 0.0;
        state_.yaw_deg = 0.0;
        state_.pitch_rate_deg_per_sec = 0.0;
        state_.roll_rate_deg_per_sec = 0.0;
        state_.yaw_rate_deg_per_sec = 0.0;
        state_.timestamp_ms = getCurrentTimeMs();
        
        // Initialize pilot commands
        pilot_commands_.pitch_command = 0.0;
        pilot_commands_.roll_command = 0.0;
        pilot_commands_.yaw_command = 0.0;
        pilot_commands_.autopilot_mode = AutopilotMode::ALTITUDE_HOLD;
        pilot_commands_.target_altitude_ft = 10000.0;
        pilot_commands_.target_heading_deg = 0.0;
    }
    
    AircraftConfiguration config_;
    std::unique_ptr<FlightControlComputer> primary_fcc_;
    std::unique_ptr<FlightControlComputer> secondary_fcc_;
    std::unique_ptr<MockSensorInterface> sensor_interface_;
    FlightState state_;
    PilotCommands pilot_commands_;
};

/**
 * @test MC/DC Test for Control Law Selection
 * @requirement [VR-FCC-02] Structural coverage analysis shall meet DO-178C DAL A/B
 *              guidelines with no missed or partial paths for flight-critical logic
 * @requirement [DR-FCC-02] Software shall achieve MC/DC for DAL A allocation
 *
 * Tests control law selection based on flight phase and mode
 *
 * Decision: (altitude_hold_mode && altitude_error_small) ? altitude_hold_law :
 *           (heading_hold_mode && heading_error_small) ? heading_hold_law : manual_law
 */
TEST_F(MCDCFlightControlComputerTest, ControlLawSelection_MCDC) {
    ControlSurfaceCommands commands;
    
    // Test Case 1: Altitude hold mode with small error
    pilot_commands_.autopilot_mode = AutopilotMode::ALTITUDE_HOLD;
    pilot_commands_.target_altitude_ft = 10050.0;  // Small altitude error (50ft)
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_EQ(commands.control_law_active, ControlLaw::ALTITUDE_HOLD);
    EXPECT_NE(commands.elevator_command, 0.0);  // Should command correction
    
    // Test Case 2: Altitude hold mode with large error
    pilot_commands_.target_altitude_ft = 11000.0;  // Large altitude error (1000ft)
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_EQ(commands.control_law_active, ControlLaw::CLIMB_DESCENT);
    EXPECT_GT(std::abs(commands.elevator_command), 0.1);  // More aggressive command
    
    // Test Case 3: Heading hold mode with small error
    pilot_commands_.autopilot_mode = AutopilotMode::HEADING_HOLD;
    pilot_commands_.target_heading_deg = 5.0;  // Small heading error (5°)
    state_.yaw_deg = 0.0;
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_EQ(commands.control_law_active, ControlLaw::HEADING_HOLD);
    EXPECT_NE(commands.rudder_command, 0.0);
    
    // Test Case 4: Manual mode
    pilot_commands_.autopilot_mode = AutopilotMode::NONE;
    pilot_commands_.pitch_command = 0.1;  // Manual input
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_EQ(commands.control_law_active, ControlLaw::MANUAL);
    EXPECT_NEAR(commands.elevator_command, 0.1, 0.01);  // Direct pilot input
}

/**
 * @test MC/DC Test for Sensor Input Validation
 * @requirement [VR-FCC-02] Structural coverage analysis shall meet DO-178C DAL A/B
 *              guidelines with no missed or partial paths for flight-critical logic
 *
 * Tests sensor validation and fault detection logic
 *
 * Decision: (sensor_valid && value_in_range && rate_check_passed && cross_check_passed) ? use_sensor : use_backup
 */
TEST_F(MCDCFlightControlComputerTest, SensorInputValidation_MCDC) {
    ControlSurfaceCommands commands;
    
    // Test Case 1: All validations pass
    state_.sensor_status.airspeed_valid = true;
    state_.sensor_status.airspeed_in_range = true;
    state_.sensor_status.airspeed_rate_valid = true;
    state_.sensor_status.cross_check_passed = true;
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_TRUE(commands.sensors_valid);
    EXPECT_FALSE(commands.degraded_mode);
    EXPECT_EQ(commands.sensor_source, SensorSource::PRIMARY);
    
    // Test Case 2: Sensor invalid
    state_.sensor_status.airspeed_valid = false;
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_FALSE(commands.sensors_valid);
    EXPECT_TRUE(commands.degraded_mode);
    EXPECT_EQ(commands.sensor_source, SensorSource::BACKUP);
    
    // Test Case 3: Out of range value
    state_.sensor_status.airspeed_valid = true;
    state_.sensor_status.airspeed_in_range = false;
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_FALSE(commands.sensors_valid);
    EXPECT_TRUE(commands.degraded_mode);
    
    // Test Case 4: Rate check failed
    state_.sensor_status.airspeed_in_range = true;
    state_.sensor_status.airspeed_rate_valid = false;
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_FALSE(commands.sensors_valid);
    EXPECT_TRUE(commands.degraded_mode);
    
    // Test Case 5: Cross-check failed
    state_.sensor_status.airspeed_rate_valid = true;
    state_.sensor_status.cross_check_passed = false;
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_FALSE(commands.sensors_valid);
    EXPECT_TRUE(commands.degraded_mode);
}

/**
 * @test MC/DC Test for Cross-Channel Comparison
 * @requirement [VR-FCC-02] Structural coverage analysis shall meet DO-178C DAL A/B
 *              guidelines with no missed or partial paths for flight-critical logic
 * @requirement [SR-FCC-02] System shall implement cross-check logic comparing
 *              critical parameters between redundant channels
 *
 * Tests redundancy manager cross-channel comparison logic
 *
 * Decision: (primary_valid && secondary_valid && channels_agree) ? dual_channel :
 *           (primary_valid && !secondary_valid) ? primary_only :
 *           (!primary_valid && secondary_valid) ? secondary_only : failed
 */
TEST_F(MCDCFlightControlComputerTest, CrossChannelComparison_MCDC) {
    // Configure both FCCs with same inputs
    ControlSurfaceCommands primary_commands, secondary_commands;
    RedundancyStatus redundancy_status;
    
    // Test Case 1: Both channels valid and agree
    primary_commands = primary_fcc_->update(state_, pilot_commands_);
    secondary_commands = secondary_fcc_->update(state_, pilot_commands_);
    
    redundancy_status = primary_fcc_->getRedundancyManager()->compareChannels(
        primary_commands, secondary_commands);
    
    EXPECT_TRUE(redundancy_status.primary_valid);
    EXPECT_TRUE(redundancy_status.secondary_valid);
    EXPECT_TRUE(redundancy_status.channels_agree);
    EXPECT_EQ(redundancy_status.active_channel, RedundantChannel::DUAL);
    
    // Test Case 2: Primary valid, secondary failed
    secondary_fcc_->simulateFailure(FailureType::PROCESSOR_FAULT);
    secondary_commands = secondary_fcc_->update(state_, pilot_commands_);
    
    redundancy_status = primary_fcc_->getRedundancyManager()->compareChannels(
        primary_commands, secondary_commands);
    
    EXPECT_TRUE(redundancy_status.primary_valid);
    EXPECT_FALSE(redundancy_status.secondary_valid);
    EXPECT_EQ(redundancy_status.active_channel, RedundantChannel::PRIMARY_ONLY);
    
    // Test Case 3: Secondary valid, primary failed
    secondary_fcc_->clearFailures();
    primary_fcc_->simulateFailure(FailureType::SENSOR_FAULT);
    primary_commands = primary_fcc_->update(state_, pilot_commands_);
    secondary_commands = secondary_fcc_->update(state_, pilot_commands_);
    
    redundancy_status = primary_fcc_->getRedundancyManager()->compareChannels(
        primary_commands, secondary_commands);
    
    EXPECT_FALSE(redundancy_status.primary_valid);
    EXPECT_TRUE(redundancy_status.secondary_valid);
    EXPECT_EQ(redundancy_status.active_channel, RedundantChannel::SECONDARY_ONLY);
    
    // Test Case 4: Both channels valid but disagree
    primary_fcc_->clearFailures();
    primary_fcc_->setBiasError(0.5);  // Introduce bias error
    primary_commands = primary_fcc_->update(state_, pilot_commands_);
    secondary_commands = secondary_fcc_->update(state_, pilot_commands_);
    
    redundancy_status = primary_fcc_->getRedundancyManager()->compareChannels(
        primary_commands, secondary_commands);
    
    EXPECT_TRUE(redundancy_status.primary_valid);
    EXPECT_TRUE(redundancy_status.secondary_valid);
    EXPECT_FALSE(redundancy_status.channels_agree);
    EXPECT_EQ(redundancy_status.active_channel, RedundantChannel::DISAGREEMENT);
}

/**
 * @test MC/DC Test for Fault Detection Timing
 * Tests fault detection within 100ms requirement
 * 
 * Decision: (fault_detected && detection_time < 100ms) ? isolate_fault : continue_monitoring
 */
TEST_F(MCDCFlightControlComputerTest, FaultDetectionTiming_MCDC) {
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // Inject sensor fault
    state_.sensor_status.airspeed_valid = false;
    state_.sensor_status.fault_injected = true;
    
    ControlSurfaceCommands commands = primary_fcc_->update(state_, pilot_commands_);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto detection_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    EXPECT_TRUE(commands.fault_detected);
    EXPECT_LT(detection_time_ms, 100);  // Must detect fault within 100ms
    EXPECT_LT(commands.fault_detection_time_ms, 100);
    EXPECT_TRUE(commands.fault_isolated);
}

/**
 * @test MC/DC Test for Control Loop Timing
 * Tests 20ms cycle time and 40ms loop delay requirements
 * 
 * Decision: (cycle_time <= 20ms && loop_delay <= 40ms) ? normal_operation : timing_violation
 */
TEST_F(MCDCFlightControlComputerTest, ControlLoopTiming_MCDC) {
    const int num_cycles = 10;
    std::vector<double> cycle_times;
    std::vector<double> loop_delays;
    
    for (int i = 0; i < num_cycles; ++i) {
        auto cycle_start = std::chrono::high_resolution_clock::now();
        
        ControlSurfaceCommands commands = primary_fcc_->update(state_, pilot_commands_);
        
        auto cycle_end = std::chrono::high_resolution_clock::now();
        auto cycle_time_ms = std::chrono::duration_cast<std::chrono::microseconds>(
            cycle_end - cycle_start).count() / 1000.0;
        
        cycle_times.push_back(cycle_time_ms);
        loop_delays.push_back(commands.loop_delay_ms);
        
        // Verify timing requirements
        EXPECT_LT(cycle_time_ms, 20.0);  // Cycle time < 20ms
        EXPECT_LT(commands.loop_delay_ms, 40.0);  // Loop delay < 40ms
        EXPECT_FALSE(commands.timing_violation);
        
        // Simulate real-time operation
        std::this_thread::sleep_for(std::chrono::milliseconds(18));
    }
    
    // Verify consistent timing performance
    double avg_cycle_time = std::accumulate(cycle_times.begin(), cycle_times.end(), 0.0) / num_cycles;
    double avg_loop_delay = std::accumulate(loop_delays.begin(), loop_delays.end(), 0.0) / num_cycles;
    
    EXPECT_LT(avg_cycle_time, 15.0);  // Well within limit
    EXPECT_LT(avg_loop_delay, 35.0);  // Well within limit
}

/**
 * @test MC/DC Test for CPU Utilization Monitoring
 * Tests CPU utilization limit of 70%
 * 
 * Decision: (cpu_utilization <= 70%) ? normal_load : overload_condition
 */
TEST_F(MCDCFlightControlComputerTest, CPUUtilizationMonitoring_MCDC) {
    ControlSurfaceCommands commands;
    
    // Test Case 1: Normal CPU load
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_LT(commands.cpu_utilization_percent, 70.0);
    EXPECT_FALSE(commands.cpu_overload);
    EXPECT_EQ(commands.performance_status, PerformanceStatus::NORMAL);
    
    // Test Case 2: Simulate high CPU load
    primary_fcc_->simulateHighCPULoad(80.0);  // 80% utilization
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_GT(commands.cpu_utilization_percent, 70.0);
    EXPECT_TRUE(commands.cpu_overload);
    EXPECT_EQ(commands.performance_status, PerformanceStatus::OVERLOAD);
    
    // Verify graceful degradation
    EXPECT_TRUE(commands.degraded_mode);
    EXPECT_LT(commands.update_rate_hz, 50.0);  // Reduced update rate
}

/**
 * @test MC/DC Test for Autopilot Mode Transitions
 * Tests mode transition logic and safety checks
 * 
 * Decision: (new_mode_valid && conditions_met && safety_checks_passed) ? switch_mode : reject_transition
 */
TEST_F(MCDCFlightControlComputerTest, AutopilotModeTransitions_MCDC) {
    ControlSurfaceCommands commands;
    
    // Test Case 1: Valid mode transition (Manual to Altitude Hold)
    pilot_commands_.autopilot_mode = AutopilotMode::NONE;  // Start in manual
    commands = primary_fcc_->update(state_, pilot_commands_);
    EXPECT_EQ(commands.autopilot_mode, AutopilotMode::NONE);
    
    pilot_commands_.autopilot_mode = AutopilotMode::ALTITUDE_HOLD;
    pilot_commands_.target_altitude_ft = 10000.0;  // Valid target
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_EQ(commands.autopilot_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(commands.mode_transition_success);
    
    // Test Case 2: Invalid mode transition (unsafe conditions)
    state_.airspeed_kts = 60.0;  // Too slow for autopilot
    pilot_commands_.autopilot_mode = AutopilotMode::HEADING_HOLD;
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_NE(commands.autopilot_mode, AutopilotMode::HEADING_HOLD);  // Should reject
    EXPECT_FALSE(commands.mode_transition_success);
    EXPECT_TRUE(commands.mode_transition_rejected);
    
    // Test Case 3: Mode transition with missing parameters
    state_.airspeed_kts = 150.0;  // Good airspeed
    pilot_commands_.autopilot_mode = AutopilotMode::APPROACH;
    pilot_commands_.approach_course_deg = std::numeric_limits<double>::quiet_NaN();  // Invalid
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_NE(commands.autopilot_mode, AutopilotMode::APPROACH);
    EXPECT_FALSE(commands.mode_transition_success);
    EXPECT_TRUE(commands.invalid_parameters);
}

/**
 * @test MC/DC Test for Emergency Modes
 * Tests emergency mode activation and control law changes
 * 
 * Decision: (emergency_detected && (multiple_failures || critical_failure)) ? emergency_mode : normal_mode
 */
TEST_F(MCDCFlightControlComputerTest, EmergencyModes_MCDC) {
    ControlSurfaceCommands commands;
    
    // Test Case 1: Single non-critical failure (normal mode continues)
    primary_fcc_->simulateFailure(FailureType::SENSOR_FAULT);
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_FALSE(commands.emergency_mode_active);
    EXPECT_TRUE(commands.degraded_mode);
    EXPECT_EQ(commands.control_law_active, ControlLaw::DEGRADED);
    
    // Test Case 2: Multiple failures (emergency mode)
    primary_fcc_->simulateFailure(FailureType::ACTUATOR_FAULT);  // Second failure
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_TRUE(commands.emergency_mode_active);
    EXPECT_EQ(commands.control_law_active, ControlLaw::EMERGENCY);
    EXPECT_TRUE(commands.manual_reversion_available);
    
    // Test Case 3: Critical failure (immediate emergency mode)
    primary_fcc_->clearFailures();
    primary_fcc_->simulateFailure(FailureType::CRITICAL_PROCESSOR_FAULT);
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_TRUE(commands.emergency_mode_active);
    EXPECT_EQ(commands.control_law_active, ControlLaw::EMERGENCY);
    EXPECT_TRUE(commands.immediate_pilot_takeover_required);
}

/**
 * @test MC/DC Test for Control Surface Limit Logic
 * Tests control surface limiting and authority management
 * 
 * Decision: (command > max_limit) ? max_limit : (command < min_limit) ? min_limit : command
 */
TEST_F(MCDCFlightControlComputerTest, ControlSurfaceLimits_MCDC) {
    ControlSurfaceCommands commands;
    
    // Configure extreme pilot inputs to test limiting
    pilot_commands_.pitch_command = 2.0;  // Extreme nose up (beyond limits)
    pilot_commands_.roll_command = 1.5;   // Extreme roll right
    pilot_commands_.yaw_command = -1.8;   // Extreme yaw left
    pilot_commands_.autopilot_mode = AutopilotMode::NONE;  // Manual mode
    
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    // Verify commands are limited to safe ranges
    EXPECT_LE(commands.elevator_command, 1.0);   // Max elevator limit
    EXPECT_GE(commands.elevator_command, -1.0);  // Min elevator limit
    EXPECT_LE(commands.aileron_command, 1.0);    // Max aileron limit
    EXPECT_GE(commands.aileron_command, -1.0);   // Min aileron limit
    EXPECT_LE(commands.rudder_command, 1.0);     // Max rudder limit
    EXPECT_GE(commands.rudder_command, -1.0);    // Min rudder limit
    
    EXPECT_TRUE(commands.limits_active);
    EXPECT_TRUE(commands.pilot_input_limited);
    
    // Test normal inputs (no limiting)
    pilot_commands_.pitch_command = 0.2;
    pilot_commands_.roll_command = 0.3;
    pilot_commands_.yaw_command = -0.1;
    
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_NEAR(commands.elevator_command, 0.2, 0.01);
    EXPECT_NEAR(commands.aileron_command, 0.3, 0.01);
    EXPECT_NEAR(commands.rudder_command, -0.1, 0.01);
    EXPECT_FALSE(commands.limits_active);
}

/**
 * @test MC/DC Test for Flight Envelope Integration
 * Tests integration with Flight Envelope Protection
 * 
 * Decision: (fep_active && fep_override_required) ? apply_fep_commands : apply_normal_commands
 */
TEST_F(MCDCFlightControlComputerTest, FlightEnvelopeIntegration_MCDC) {
    ControlSurfaceCommands commands;
    
    // Test Case 1: Normal flight (no FEP intervention)
    state_.airspeed_kts = 150.0;  // Normal speed
    state_.aoa_deg = 8.0;         // Normal AoA
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_FALSE(commands.fep_override_active);
    EXPECT_EQ(commands.envelope_protection_level, ProtectionLevel::NONE);
    
    // Test Case 2: Speed exceedance (FEP intervention)
    state_.airspeed_kts = 260.0;  // Overspeed
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_TRUE(commands.fep_override_active);
    EXPECT_EQ(commands.envelope_protection_level, ProtectionLevel::SPEED_PROTECTION);
    EXPECT_LT(commands.elevator_command, 0.0);  // Nose down command from FEP
    
    // Test Case 3: High AoA (FEP intervention)
    state_.airspeed_kts = 150.0;  // Normal speed
    state_.aoa_deg = 20.0;        // High AoA
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_TRUE(commands.fep_override_active);
    EXPECT_EQ(commands.envelope_protection_level, ProtectionLevel::AOA_PROTECTION);
    EXPECT_LT(commands.elevator_command, 0.0);  // Nose down command from FEP
    
    // Verify FEP has higher priority than autopilot
    pilot_commands_.autopilot_mode = AutopilotMode::ALTITUDE_HOLD;
    pilot_commands_.target_altitude_ft = 11000.0;  // Climb command
    commands = primary_fcc_->update(state_, pilot_commands_);
    
    EXPECT_TRUE(commands.fep_override_active);
    EXPECT_LT(commands.elevator_command, 0.0);  // FEP overrides autopilot climb
}