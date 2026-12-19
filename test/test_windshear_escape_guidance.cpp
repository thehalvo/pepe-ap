#include <gtest/gtest.h>
#include "windshear_escape_guidance.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "weather_radar_interface.h"
#include "aural_alert_system.h"
#include "windshear_escape_integration.h"
#include <chrono>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for windshear escape guidance system
 * 
 * Comprehensive test suite for DO-178C DAL A compliance testing
 * of the windshear escape guidance automation system
 */
class WindshearEscapeGuidanceTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create windshear escape guidance system with test configuration
        WindshearEscapeConfig test_config;
        test_config.caution_threshold_fps = 3.0;
        test_config.warning_threshold_fps = 5.0;
        test_config.critical_threshold_fps = 8.0;
        test_config.max_pitch_angle_deg = 20.0;
        test_config.target_pitch_rate_dps = 3.0;
        test_config.speed_reference_increment_kts = 15.0;
        test_config.minimum_escape_altitude_agl = 50.0;
        test_config.max_detection_time_ms = 500.0;
        test_config.max_activation_time_ms = 200.0;
        test_config.max_guidance_update_rate_hz = 50.0;
        
        windshear_escape_ = std::make_shared<WindshearEscapeGuidance>(test_config);
        
        // Create mock systems
        aircraft_config_ = createTestAircraftConfig();
        afd_ = std::make_shared<AutopilotFlightDirector>(aircraft_config_);
        fcc_ = std::make_shared<FlightControlComputer>();
        fep_ = std::make_shared<StandardFEP>(aircraft_config_);
        sps_ = std::make_shared<StandardSPS>(aircraft_config_);
        
        // Initialize systems
        windshear_escape_->initialize();
        afd_->initialize();
        fcc_->initialize();
        fep_->initialize();
        sps_->initialize();
        
        // Set up system integration
        windshear_escape_->setFlightControlComputer(fcc_);
        windshear_escape_->setAutopilotFlightDirector(afd_);
        windshear_escape_->setFlightEnvelopeProtection(fep_);
        windshear_escape_->setStallProtection(sps_);
    }
    
    void TearDown() override {
        // Reset systems
        windshear_escape_->reset();
    }
    
    // Helper function to create test aircraft configuration
    AircraftConfiguration createTestAircraftConfig() {
        AircraftConfiguration config;
        config.name = "Test Aircraft";
        config.max_speed = 350.0;  // knots
        config.stall_params.base_stall_speed_kts = 120.0;  // knots
        config.max_altitude = 41000.0;  // feet
        config.max_bank_angle = 30.0;  // degrees
        config.max_pitch_angle = 25.0;  // degrees
        config.stall_params.base_stall_aoa_deg = 18.0;  // degrees
        return config;
    }
    
    // Helper function to create test sensor data with windshear
    SensorData createWindshearSensorData(WindshearSeverity severity, double intensity_knots) {
        SensorData data;
        data.state.altitude = 1000.0;
        data.state.radar_altitude = 1000.0;
        data.state.airspeed = 150.0;
        data.state.attitude.pitch = 5.0;
        data.state.attitude.roll = 0.0;
        data.state.heading = 90.0;
        data.state.angle_of_attack = 8.0;
        data.state.vertical_speed = -500.0;
        
        data.windshear_detection.severity = severity;
        data.windshear_detection.intensity_knots = intensity_knots;
        data.windshear_detection.gradient_per_100ft = intensity_knots / 5.0;
        data.windshear_detection.wind_direction = 270.0;
        data.windshear_detection.distance_nm = 0.5;
        data.windshear_detection.altitude_agl_ft = 1000.0;
        data.windshear_detection.microburst_detected = (severity >= WindshearSeverity::WARNING);
        data.windshear_detection.wind_gusts_detected = true;
        data.windshear_detection.warning_active = (severity >= WindshearSeverity::WARNING);
        data.windshear_detection.caution_active = (severity >= WindshearSeverity::CAUTION);
        
        return data;
    }
    
    StatusCode submitAircraftState(AircraftState state) {
        state.timestamp = std::chrono::steady_clock::now();
        return afd_->updateScheduledInputSnapshot(state, ControlCommands{});
    }

    AircraftState createModeState(FlightPhase phase) {
        AircraftState state;
        state.altitude = 1000.0;
        state.radar_altitude = 1000.0;
        state.airspeed = 150.0;
        state.attitude.pitch = 5.0;
        state.attitude.roll = 0.0;
        state.heading = 90.0;
        state.angle_of_attack = 8.0;
        state.vertical_speed = -500.0;
        state.flight_phase = phase;
        return state;
    }

    // Test systems
    std::shared_ptr<WindshearEscapeGuidance> windshear_escape_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    AircraftConfiguration aircraft_config_;
};

// Test 1: Initialization and self-test
TEST_F(WindshearEscapeGuidanceTest, InitializationAndSelfTest) {
    // System should be initialized in SetUp
    EXPECT_TRUE(windshear_escape_->runBuiltInTest());
    
    // Verify initial state
    EXPECT_FALSE(windshear_escape_->isEscapeGuidanceActive());
    auto status = windshear_escape_->getEscapeStatus();
    EXPECT_EQ(status.current_phase, WindshearEscapePhase::INACTIVE);
    EXPECT_FALSE(status.guidance_active);
}

// Test 2: Windshear detection timing (DO-178C requirement)
TEST_F(WindshearEscapeGuidanceTest, DetectionTimingRequirement) {
    // Create windshear condition
    auto sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 30.0);
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Update with windshear data
    StatusCode result = windshear_escape_->update(sensor_data.state, sensor_data);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Measure detection time
    auto detection_time = std::chrono::steady_clock::now() - start_time;
    auto detection_ms = std::chrono::duration_cast<std::chrono::milliseconds>(detection_time).count();
    
    // Verify detection time meets DO-178C requirement (< 500ms)
    EXPECT_LT(detection_ms, 500);
    
    // Verify system detected windshear
    auto status = windshear_escape_->getEscapeStatus();
    EXPECT_NE(status.current_phase, WindshearEscapePhase::INACTIVE);
}

// Test 3: Activation timing requirement (DO-178C)
TEST_F(WindshearEscapeGuidanceTest, ActivationTimingRequirement) {
    // Create severe windshear condition
    auto sensor_data = createWindshearSensorData(WindshearSeverity::CRITICAL, 50.0);
    
    // First update to detect windshear
    windshear_escape_->update(sensor_data.state, sensor_data);
    
    // Record activation start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Continue updates until guidance becomes active
    int update_count = 0;
    while (!windshear_escape_->isEscapeGuidanceActive() && update_count < 10) {
        windshear_escape_->update(sensor_data.state, sensor_data);
        update_count++;
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50Hz update
    }
    
    auto activation_time = std::chrono::steady_clock::now() - start_time;
    auto activation_ms = std::chrono::duration_cast<std::chrono::milliseconds>(activation_time).count();
    
    // Verify activation time meets requirement (< 200ms)
    EXPECT_LT(activation_ms, 200);
    EXPECT_TRUE(windshear_escape_->isEscapeGuidanceActive());
}

// Test 4: Escape command generation
TEST_F(WindshearEscapeGuidanceTest, EscapeCommandGeneration) {
    // Force windshear escape activation
    windshear_escape_->forceActivationForTesting(WindshearSeverity::CRITICAL);
    
    // Update to transition to escape phase
    auto sensor_data = createWindshearSensorData(WindshearSeverity::CRITICAL, 50.0);
    windshear_escape_->update(sensor_data.state, sensor_data);
    windshear_escape_->update(sensor_data.state, sensor_data); // Second update to activate
    
    // Get escape commands
    ControlCommands current_commands;
    current_commands.elevator = 0.0;
    current_commands.aileron = 0.1;  // Small bank
    current_commands.rudder = 0.0;
    current_commands.throttle = 0.7;  // Not max thrust
    
    ControlCommands escape_commands = windshear_escape_->getEscapeCommands(current_commands);
    
    // Verify escape commands
    EXPECT_EQ(escape_commands.throttle, 1.0);  // Maximum thrust
    EXPECT_LT(escape_commands.elevator, 0.0);  // Pitch up command (negative elevator)
    EXPECT_NEAR(escape_commands.aileron, 0.0, 0.1);  // Wings level tendency
    
    // Verify flight director guidance
    auto fd_guidance = windshear_escape_->getFlightDirectorGuidance();
    EXPECT_GT(fd_guidance.first, 10.0);  // Pitch up guidance
    EXPECT_NEAR(fd_guidance.second, 0.0, 1.0);  // Wings level
}

// Test 5: Configuration freeze during escape
TEST_F(WindshearEscapeGuidanceTest, ConfigurationFreeze) {
    // Activate windshear escape
    windshear_escape_->forceActivationForTesting(WindshearSeverity::WARNING);
    auto sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 30.0);
    
    // Update until active
    for (int i = 0; i < 5; i++) {
        windshear_escape_->update(sensor_data.state, sensor_data);
    }
    
    // Verify configuration is frozen during escape
    EXPECT_TRUE(windshear_escape_->isConfigurationFrozen());
    
    // Verify thrust command
    EXPECT_EQ(windshear_escape_->getEscapeThrustCommand(), 1.0);
}

// Test 6: Phase transitions
TEST_F(WindshearEscapeGuidanceTest, PhaseTransitions) {
    // Start with no windshear
    auto sensor_data = createWindshearSensorData(WindshearSeverity::NO_WINDSHEAR, 0.0);
    windshear_escape_->update(sensor_data.state, sensor_data);
    
    auto status = windshear_escape_->getEscapeStatus();
    EXPECT_EQ(status.current_phase, WindshearEscapePhase::INACTIVE);
    
    // Introduce windshear
    sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 30.0);
    windshear_escape_->update(sensor_data.state, sensor_data);
    
    status = windshear_escape_->getEscapeStatus();
    EXPECT_EQ(status.current_phase, WindshearEscapePhase::DETECTION);
    
    // Continue updates to progress through phases
    for (int i = 0; i < 10; i++) {
        windshear_escape_->update(sensor_data.state, sensor_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    status = windshear_escape_->getEscapeStatus();
    EXPECT_TRUE(status.current_phase == WindshearEscapePhase::INITIAL_RECOVERY ||
                status.current_phase == WindshearEscapePhase::SUSTAINED_ESCAPE);
}

// Test 7: Altitude loss tracking
TEST_F(WindshearEscapeGuidanceTest, AltitudeLossTracking) {
    // Activate windshear escape at specific altitude
    auto sensor_data = createWindshearSensorData(WindshearSeverity::CRITICAL, 50.0);
    sensor_data.state.altitude = 1000.0;
    
    windshear_escape_->forceActivationForTesting(WindshearSeverity::CRITICAL);
    windshear_escape_->update(sensor_data.state, sensor_data);
    windshear_escape_->update(sensor_data.state, sensor_data);
    
    // Simulate altitude loss during escape
    sensor_data.state.altitude = 950.0;
    windshear_escape_->update(sensor_data.state, sensor_data);
    
    sensor_data.state.altitude = 920.0;
    windshear_escape_->update(sensor_data.state, sensor_data);
    
    // Verify altitude loss tracking
    auto status = windshear_escape_->getEscapeStatus();
    EXPECT_GT(status.altitude_loss_ft, 0.0);
    EXPECT_EQ(status.minimum_altitude_ft, 920.0);
}

// Test 8: Escape completion and recovery
TEST_F(WindshearEscapeGuidanceTest, EscapeCompletionAndRecovery) {
    // Activate and execute windshear escape
    auto sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 30.0);
    sensor_data.state.altitude = 1000.0;
    
    windshear_escape_->forceActivationForTesting(WindshearSeverity::WARNING);
    
    // Execute escape for several updates
    for (int i = 0; i < 20; i++) {
        windshear_escape_->update(sensor_data.state, sensor_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Clear windshear and increase altitude
    sensor_data = createWindshearSensorData(WindshearSeverity::NO_WINDSHEAR, 0.0);
    sensor_data.state.altitude = 1600.0;  // 600ft above detection altitude
    
    // Continue updates until escape completes
    for (int i = 0; i < 50; i++) {
        windshear_escape_->update(sensor_data.state, sensor_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Verify escape has completed
    auto status = windshear_escape_->getEscapeStatus();
    EXPECT_FALSE(status.guidance_active);
    EXPECT_GT(status.total_escape_time_s, 0.0);
}

// Test 9: Performance metrics validation
TEST_F(WindshearEscapeGuidanceTest, PerformanceMetricsValidation) {
    // Execute multiple windshear escape scenarios
    for (int scenario = 0; scenario < 3; scenario++) {
        windshear_escape_->reset();
        
        auto sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 25.0 + scenario * 10);
        windshear_escape_->forceActivationForTesting(WindshearSeverity::WARNING);
        
        // Execute escape
        for (int i = 0; i < 30; i++) {
            windshear_escape_->update(sensor_data.state, sensor_data);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        
        // Clear windshear
        sensor_data = createWindshearSensorData(WindshearSeverity::NO_WINDSHEAR, 0.0);
        sensor_data.state.altitude += 1000.0;
        
        for (int i = 0; i < 40; i++) {
            windshear_escape_->update(sensor_data.state, sensor_data);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
    
    // Get performance metrics
    auto metrics = windshear_escape_->getPerformanceMetrics();
    
    // Verify metrics
    EXPECT_EQ(metrics.total_activations, 3);
    EXPECT_EQ(metrics.successful_escapes, 3);
    EXPECT_GT(metrics.average_detection_time_ms, 0.0);
    EXPECT_LT(metrics.average_detection_time_ms, 500.0);  // DO-178C requirement
    EXPECT_GT(metrics.average_response_time_ms, 0.0);
    EXPECT_LT(metrics.average_response_time_ms, 700.0);  // DO-178C requirement
}

// Test 10: Timing requirements validation
TEST_F(WindshearEscapeGuidanceTest, TimingRequirementsValidation) {
    // Execute updates at required rate
    auto sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 30.0);
    
    auto next_update = std::chrono::steady_clock::now();
    for (int i = 0; i < 100; i++) {
        auto start = std::chrono::steady_clock::now();
        
        windshear_escape_->update(sensor_data.state, sensor_data);
        
        auto elapsed = std::chrono::steady_clock::now() - start;
        auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count();
        
        // Verify update completes within required time (20ms for 50Hz)
        EXPECT_LT(elapsed_us, 20000);
        
        next_update += std::chrono::milliseconds(20);
        std::this_thread::sleep_until(next_update);
    }
    
    // Verify timing requirements are met
    EXPECT_TRUE(windshear_escape_->validateTimingRequirements());
}

TEST_F(WindshearEscapeGuidanceTest, RejectsSlowUpdateRate) {
    auto sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 30.0);

    for (int i = 0; i < 20; i++) {
        windshear_escape_->update(sensor_data.state, sensor_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    EXPECT_FALSE(windshear_escape_->validateTimingRequirements());
}

// Test 11: Integration with autopilot mode transitions
TEST_F(WindshearEscapeGuidanceTest, AutopilotModeIntegration) {
    // Initialize integration
    StatusCode result = WindshearEscapeIntegration::initializeIntegration(
        windshear_escape_, afd_, fcc_);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Start in altitude hold mode
    ASSERT_EQ(submitAircraftState(createModeState(FlightPhase::CRUISE)), StatusCode::OK);
    ASSERT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);

    // Attempt to engage windshear escape mode
    ASSERT_EQ(submitAircraftState(createModeState(FlightPhase::EMERGENCY)), StatusCode::OK);
    result = afd_->engageMode(AutopilotMode::WINDSHEAR_ESCAPE);
    // Should succeed as transition is valid
    EXPECT_EQ(result, StatusCode::OK);
}

// Test 12: Stall protection coordination
TEST_F(WindshearEscapeGuidanceTest, StallProtectionCoordination) {
    // Create high angle of attack scenario
    auto sensor_data = createWindshearSensorData(WindshearSeverity::CRITICAL, 50.0);
    sensor_data.state.angle_of_attack = 16.0;  // Near stall
    
    windshear_escape_->forceActivationForTesting(WindshearSeverity::CRITICAL);
    windshear_escape_->update(sensor_data.state, sensor_data);
    windshear_escape_->update(sensor_data.state, sensor_data);
    
    // Get escape commands
    ControlCommands escape_commands = windshear_escape_->getEscapeCommands(ControlCommands{});
    
    // Verify pitch command is limited to prevent stall
    // The exact limit depends on stall protection implementation
    EXPECT_LT(escape_commands.elevator, 0.0);  // Still pitch up
    EXPECT_GT(escape_commands.elevator, -1.0);  // But limited
}

// Test 13: Certification evidence generation
TEST_F(WindshearEscapeGuidanceTest, CertificationEvidenceGeneration) {
    // Execute some test scenarios first
    auto sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 30.0);
    windshear_escape_->forceActivationForTesting(WindshearSeverity::WARNING);
    
    for (int i = 0; i < 50; i++) {
        windshear_escape_->update(sensor_data.state, sensor_data);
    }
    
    // Get certification evidence
    auto evidence = windshear_escape_->getCertificationEvidence();
    
    // Verify required evidence is present
    EXPECT_TRUE(evidence.find("total_activations") != evidence.end());
    EXPECT_TRUE(evidence.find("timing_requirements_met") != evidence.end());
    EXPECT_TRUE(evidence.find("average_detection_time_ms") != evidence.end());
    EXPECT_TRUE(evidence.find("average_response_time_ms") != evidence.end());
    EXPECT_TRUE(evidence.find("DAL_level") != evidence.end());
    EXPECT_EQ(evidence["DAL_level"], "A");
}

// Test 14: Fault injection - sensor failure
TEST_F(WindshearEscapeGuidanceTest, SensorFailureHandling) {
    // Create invalid sensor data
    SensorData invalid_data;
    invalid_data.state.altitude = -1000.0;  // Invalid altitude
    invalid_data.state.airspeed = -50.0;    // Invalid airspeed
    invalid_data.windshear_detection.severity = WindshearSeverity::WARNING;
    
    // System should handle gracefully
    StatusCode result = windshear_escape_->update(invalid_data.state, invalid_data);
    EXPECT_NE(result, StatusCode::OK);
    
    // Verify system remains in safe state
    EXPECT_FALSE(windshear_escape_->isEscapeGuidanceActive());
}

// Test 15: Integrated system test
TEST_F(WindshearEscapeGuidanceTest, IntegratedSystemTest) {
    // Initialize all integrations
    StatusCode result = WindshearEscapeIntegration::initializeIntegration(
        windshear_escape_, afd_, fcc_);
    EXPECT_EQ(result, StatusCode::OK);

    result = WindshearEscapeIntegration::connectEnvelopeProtection(
        windshear_escape_, fep_, sps_);
    EXPECT_EQ(result, StatusCode::OK);

    // Perform integrated test
    ASSERT_EQ(submitAircraftState(createModeState(FlightPhase::EMERGENCY)), StatusCode::OK);
    bool test_passed = WindshearEscapeIntegration::performIntegratedTest(
        windshear_escape_, afd_, fcc_);
    EXPECT_TRUE(test_passed);

    // Generate certification evidence
    auto evidence = WindshearEscapeIntegration::generateCertificationEvidence(
        windshear_escape_);
    EXPECT_EQ(evidence["integration_status"], "COMPLETE");
}

// Test 16: AFD WINDSHEAR_ESCAPE mode control law generation (FR-AFDM-04)
TEST_F(WindshearEscapeGuidanceTest, AFDWindshearEscapeModeControlLaw) {
    // FR-AFDM-04: Verify that when WINDSHEAR_ESCAPE mode is engaged,
    // the autopilot control law switch statement generates valid control commands
    // using the windshear escape guidance system

    // Connect windshear escape guidance to AFD (bidirectional)
    afd_->setWindshearEscapeGuidance(windshear_escape_);
    EXPECT_TRUE(afd_->isWindshearEscapeGuidanceConnected());

    // Trigger windshear escape
    StatusCode result = windshear_escape_->forceActivationForTesting(WindshearSeverity::WARNING);
    EXPECT_EQ(result, StatusCode::OK);

    // Create aircraft state during windshear encounter
    AircraftState state;
    state.altitude = 1000.0;
    state.radar_altitude = 1000.0;
    state.airspeed = 150.0;
    state.attitude.pitch = 5.0;
    state.attitude.roll = 0.0;
    state.heading = 90.0;
    state.angle_of_attack = 8.0;
    state.vertical_speed = -500.0;

    // Update windshear escape with sensor data to activate guidance
    SensorData sensor_data = createWindshearSensorData(WindshearSeverity::WARNING, 30.0);

    // Run multiple updates to trigger escape activation
    for (int i = 0; i < 10; ++i) {
        windshear_escape_->update(state, sensor_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Verify escape guidance is active
    EXPECT_TRUE(windshear_escape_->isEscapeGuidanceActive());

    // Engage WINDSHEAR_ESCAPE mode on AFD
    state.flight_phase = FlightPhase::EMERGENCY;
    ASSERT_EQ(submitAircraftState(state), StatusCode::OK);
    result = afd_->engageMode(AutopilotMode::WINDSHEAR_ESCAPE);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::WINDSHEAR_ESCAPE);

    // Create pilot input (neutral)
    ControlCommands pilot_input;
    pilot_input.elevator = 0.0;
    pilot_input.aileron = 0.0;
    pilot_input.rudder = 0.0;
    pilot_input.throttle = 0.0;

    // Generate control commands from AFD
    ControlCommands commands = afd_->generateControlCommands(state, pilot_input);

    // Verify valid control commands are generated (not falling through to default case)
    EXPECT_TRUE(commands.valid) << "WINDSHEAR_ESCAPE mode should generate valid commands";

    // Verify escape maneuver commands
    EXPECT_GT(commands.throttle, 0.9) << "Windshear escape requires max thrust";
    EXPECT_GT(commands.pitch_angle_command, 0.0) << "Windshear escape requires pitch up";

    // Verify wings level command
    EXPECT_NEAR(commands.bank_angle_command, 0.0, 1.0) << "Windshear escape requires wings level";

    // Verify elevator command for pitch up (negative for pitch up convention)
    EXPECT_LT(commands.elevator, 0.0) << "Elevator should command pitch up";

    // Reset for cleanup
    windshear_escape_->reset();
    afd_->disengageAll();
}

// Test 17: AFD WINDSHEAR_ESCAPE mode without guidance connection
TEST_F(WindshearEscapeGuidanceTest, AFDWindshearEscapeModeNoGuidanceConnection) {
    // Verify that when WINDSHEAR_ESCAPE mode is engaged but guidance is not connected,
    // the AFD returns invalid commands (safety fallback)

    // Do NOT connect windshear escape guidance to AFD
    EXPECT_FALSE(afd_->isWindshearEscapeGuidanceConnected());

    // Create aircraft state
    AircraftState state;
    state.altitude = 1000.0;
    state.airspeed = 150.0;
    state.attitude.pitch = 5.0;
    state.attitude.roll = 0.0;

    // Engage WINDSHEAR_ESCAPE mode (this should still allow mode engagement)
    state.flight_phase = FlightPhase::EMERGENCY;
    ASSERT_EQ(submitAircraftState(state), StatusCode::OK);
    StatusCode result = afd_->engageMode(AutopilotMode::WINDSHEAR_ESCAPE);
    EXPECT_EQ(result, StatusCode::OK);

    // Create pilot input (neutral)
    ControlCommands pilot_input;
    pilot_input.elevator = 0.0;
    pilot_input.aileron = 0.0;

    // Generate control commands from AFD
    ControlCommands commands = afd_->generateControlCommands(state, pilot_input);

    // Without guidance connection, commands should be invalid
    EXPECT_FALSE(commands.valid) << "Without guidance connection, commands should be invalid";

    afd_->disengageAll();
}

} // namespace test
} // namespace ap
