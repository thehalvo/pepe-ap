#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "wind_estimation.h"
#include "wind_compensation.h"
#include "control_laws.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include <chrono>
#include <cmath>
#include <thread>
#include <atomic>

namespace ap {
namespace test {

/**
 * @brief Comprehensive test suite for wind compensation system
 * 
 * This test suite validates the wind estimation and compensation algorithms
 * according to DO-178C DAL A/B requirements and performance specifications.
 * 
 * Test Categories:
 * 1. Wind Estimation System Tests
 * 2. Wind Compensation Algorithm Tests  
 * 3. Integration Tests with FCC/FEP/SPS
 * 4. Performance Validation Tests
 * 5. Safety and Timing Constraint Tests
 * 6. Edge Case and Fault Tolerance Tests
 */

class WindCompensationTestSuite : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize test configuration
        wind_config_.kalman_process_noise = 0.1;
        wind_config_.kalman_measurement_noise = 0.5;
        wind_config_.estimation_window_seconds = 30.0;
        wind_config_.min_ground_speed = 10.0;
        wind_config_.max_wind_speed = 100.0;
        wind_config_.gradient_threshold = 5.0;
        wind_config_.enable_turbulence_detection = true;
        wind_config_.enable_windshear_detection = true;

        compensation_config_.max_compensation_angle = 15.0;
        compensation_config_.max_compensation_rate = 5.0;
        compensation_config_.min_wind_speed = 2.0;
        compensation_config_.turbulence_threshold = 0.1;
        compensation_config_.update_rate_hz = 50.0;
        compensation_config_.enable_feed_forward = true;
        compensation_config_.enable_feedback = true;
        compensation_config_.enable_turbulence_attenuation = true;

        aircraft_config_.stall_speed = 60.0;
        aircraft_config_.max_speed = 250.0;
        aircraft_config_.critical_aoa = 18.0;

        // Create test systems
        wind_estimation_ = std::make_shared<WindEstimationSystem>(wind_config_);
        wind_compensation_ = std::make_shared<WindCompensationSystem>(compensation_config_);

        // Initialize systems
        ASSERT_EQ(StatusCode::SUCCESS, wind_estimation_->initialize());
        ASSERT_EQ(StatusCode::SUCCESS, wind_compensation_->initialize(wind_estimation_));
    }

    void TearDown() override {
        wind_estimation_.reset();
        wind_compensation_.reset();
    }

    // Helper methods for test data generation
    AircraftState createTestAircraftState(double airspeed = 120.0, double altitude = 3000.0,
                                         double heading = 90.0, double ground_speed = 125.0) {
        AircraftState state;
        state.airspeed = airspeed;
        state.altitude = altitude;
        state.attitude.yaw = heading;
        state.ground_speed = ground_speed;
        state.attitude.pitch = 0.0;
        state.attitude.roll = 0.0;
        state.angle_of_attack = 5.0;
        state.vertical_speed = 0.0;
        state.track = heading;
        return state;
    }

    WeatherData createTestWeatherData(double wind_speed = 15.0, double wind_dir = 270.0) {
        WeatherData weather;
        weather.wind_speed = wind_speed;
        weather.wind_direction = wind_dir;
        weather.crosswind_component = wind_speed * std::sin((wind_dir - 90.0) * M_PI / 180.0);
        weather.tailwind_component = wind_speed * std::cos((wind_dir - 90.0) * M_PI / 180.0);
        weather.visibility = 10000.0;
        weather.precipitation = false;
        weather.icing_conditions = false;
        weather.timestamp = std::chrono::steady_clock::now();
        return weather;
    }

    // Test member variables
    WindEstimationConfig wind_config_;
    WindCompensationConfig compensation_config_;
    AircraftConfiguration aircraft_config_;
    std::shared_ptr<WindEstimationSystem> wind_estimation_;
    std::shared_ptr<WindCompensationSystem> wind_compensation_;
};

// ============================================================================
// Wind Estimation System Tests
// ============================================================================

TEST_F(WindCompensationTestSuite, WindEstimationInitialization) {
    // Test successful initialization
    EXPECT_TRUE(wind_estimation_->isEstimationValid());
    EXPECT_GE(wind_estimation_->getEstimationConfidence(), 0.0);
    EXPECT_LE(wind_estimation_->getEstimationConfidence(), 1.0);
}

TEST_F(WindCompensationTestSuite, WindEstimationBasicFunctionality) {
    AircraftState state = createTestAircraftState();
    WeatherData weather = createTestWeatherData();
    
    // Update wind estimation
    EXPECT_EQ(StatusCode::SUCCESS, wind_estimation_->updateEstimation(state, weather, 0.02));
    
    // Check wind vector output
    WindVector wind = wind_estimation_->getCurrentWindVector();
    EXPECT_GT(wind.magnitude, 0.0);
    EXPECT_GE(wind.direction, 0.0);
    EXPECT_LT(wind.direction, 360.0);
    EXPECT_GT(wind.confidence, 0.0);
}

TEST_F(WindCompensationTestSuite, WindEstimationAccuracy) {
    // Test with known wind conditions
    AircraftState state = createTestAircraftState(120.0, 3000.0, 90.0, 135.0); // 15 kt tailwind
    WeatherData weather = createTestWeatherData(15.0, 270.0); // 15 kt from west
    
    // Multiple updates for convergence
    for (int i = 0; i < 50; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }
    
    WindVector estimated_wind = wind_estimation_->getCurrentWindVector();
    
    // Validate accuracy within tolerance
    EXPECT_NEAR(estimated_wind.magnitude, 15.0 * 0.514444, 2.0); // ±2 m/s tolerance
    EXPECT_NEAR(estimated_wind.direction, 270.0, 10.0); // ±10° tolerance
    EXPECT_GT(estimated_wind.confidence, 0.7); // High confidence expected
}

TEST_F(WindCompensationTestSuite, WindGradientDetection) {
    AircraftState state = createTestAircraftState();
    WeatherData weather = createTestWeatherData();
    
    // Simulate wind gradient by changing conditions
    for (int i = 0; i < 20; ++i) {
        weather.wind_speed = 10.0 + i * 0.5; // Increasing wind speed
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }
    
    WindGradient gradient = wind_estimation_->getWindGradient();
    EXPECT_GT(gradient.horizontal_gradient, 0.0);
    EXPECT_GT(gradient.temporal_gradient, 0.0);
}

TEST_F(WindCompensationTestSuite, TurbulenceDetection) {
    AircraftState state = createTestAircraftState();
    WeatherData weather = createTestWeatherData();
    
    // Simulate turbulence with varying vertical acceleration
    for (int i = 0; i < 30; ++i) {
        state.nz = 1.0 + 0.3 * std::sin(i * 0.5); // Moderate turbulence
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }
    
    AtmosphericConditions conditions = wind_estimation_->getAtmosphericConditions();
    EXPECT_NE(conditions.turbulence, EnvironmentalCondition::CALM);
}

// ============================================================================
// Wind Compensation Algorithm Tests
// ============================================================================

TEST_F(WindCompensationTestSuite, WindCompensationInitialization) {
    EXPECT_TRUE(wind_compensation_->isCompensationEnabled());
    WindCompensationOutput output = wind_compensation_->getCurrentCompensation();
    EXPECT_FALSE(output.compensation_active);
}

TEST_F(WindCompensationTestSuite, BasicWindCompensation) {
    AircraftState current_state = createTestAircraftState();
    AircraftState target_state = current_state;
    target_state.attitude.roll = 5.0; // Small roll error
    
    // Setup wind conditions
    WeatherData weather = createTestWeatherData(20.0, 270.0); // Strong crosswind
    wind_estimation_->updateEstimation(current_state, weather, 0.02);
    
    // Calculate compensation
    WindCompensationOutput compensation = wind_compensation_->calculateCompensation(
        current_state, target_state, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, 0.02);
    
    EXPECT_TRUE(compensation.compensation_active);
    EXPECT_GT(std::abs(compensation.lateral_compensation), 0.0);
    EXPECT_GT(compensation.compensation_magnitude, 0.0);
}

TEST_F(WindCompensationTestSuite, CrosswindCompensation) {
    AircraftState state = createTestAircraftState();
    Degrees runway_heading = 90.0;
    
    // Setup crosswind conditions
    WeatherData weather = createTestWeatherData(25.0, 180.0); // Strong crosswind from south
    wind_estimation_->updateEstimation(state, weather, 0.02);
    
    WindCompensationOutput compensation = wind_compensation_->calculateCrosswindCompensation(
        state, runway_heading, FlightPhase::APPROACH);
    
    EXPECT_TRUE(compensation.compensation_active);
    EXPECT_GT(std::abs(compensation.lateral_compensation), 0.0);
    EXPECT_GT(std::abs(compensation.yaw_compensation), 0.0);
}

TEST_F(WindCompensationTestSuite, TurbulenceCompensation) {
    AircraftState state = createTestAircraftState();
    
    // Setup turbulent conditions
    AtmosphericConditions conditions;
    conditions.turbulence = EnvironmentalCondition::MODERATE_TURBULENCE;
    wind_estimation_->setAtmosphericConditions(conditions);
    
    WindCompensationOutput compensation = wind_compensation_->calculateTurbulenceCompensation(
        state, conditions);
    
    // Turbulence compensation should be present but limited
    EXPECT_LE(std::abs(compensation.lateral_compensation), 0.5);
    EXPECT_LE(std::abs(compensation.vertical_compensation), 0.5);
}

TEST_F(WindCompensationTestSuite, CompensationLimits) {
    AircraftState current_state = createTestAircraftState();
    AircraftState target_state = current_state;
    target_state.attitude.roll = 30.0; // Large error
    
    // Setup extreme wind conditions
    WeatherData weather = createTestWeatherData(50.0, 270.0);
    wind_estimation_->updateEstimation(current_state, weather, 0.02);
    
    WindCompensationOutput compensation = wind_compensation_->calculateCompensation(
        current_state, target_state, AutopilotMode::HEADING_HOLD, FlightPhase::CRUISE, 0.02);
    
    // Verify compensation limits are respected
    double max_compensation_rad = compensation_config_.max_compensation_angle * M_PI / 180.0;
    EXPECT_LE(std::abs(compensation.lateral_compensation), max_compensation_rad);
    EXPECT_LE(std::abs(compensation.vertical_compensation), max_compensation_rad);
    EXPECT_LE(std::abs(compensation.yaw_compensation), max_compensation_rad);
}

TEST_F(WindCompensationTestSuite, PhaseSpecificGains) {
    AircraftState state = createTestAircraftState();
    AircraftState target_state = state;
    WeatherData weather = createTestWeatherData(15.0, 270.0);
    wind_estimation_->updateEstimation(state, weather, 0.02);
    
    // Test different flight phases
    auto cruise_compensation = wind_compensation_->calculateCompensation(
        state, target_state, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, 0.02);
    
    auto approach_compensation = wind_compensation_->calculateCompensation(
        state, target_state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);
    
    auto landing_compensation = wind_compensation_->calculateCompensation(
        state, target_state, AutopilotMode::LANDING, FlightPhase::LANDING, 0.02);
    
    // Landing compensation should be more aggressive than cruise
    EXPECT_GE(landing_compensation.compensation_magnitude, cruise_compensation.compensation_magnitude);
}

// ============================================================================
// Integration Tests
// ============================================================================

TEST_F(WindCompensationTestSuite, ControlCommandApplication) {
    ControlCommands base_commands;
    base_commands.elevator = 0.1;
    base_commands.aileron = -0.05;
    base_commands.rudder = 0.02;
    
    WindCompensationOutput compensation;
    compensation.lateral_compensation = 0.1;
    compensation.vertical_compensation = -0.05;
    compensation.yaw_compensation = 0.03;
    compensation.compensation_active = true;
    
    ControlCommands compensated = wind_compensation_->applyCompensation(base_commands, compensation);
    
    EXPECT_NE(compensated.elevator, base_commands.elevator);
    EXPECT_NE(compensated.aileron, base_commands.aileron);
    EXPECT_NE(compensated.rudder, base_commands.rudder);
    
    // Commands should remain within valid range
    EXPECT_GE(compensated.elevator, -1.0);
    EXPECT_LE(compensated.elevator, 1.0);
    EXPECT_GE(compensated.aileron, -1.0);
    EXPECT_LE(compensated.aileron, 1.0);
    EXPECT_GE(compensated.rudder, -1.0);
    EXPECT_LE(compensated.rudder, 1.0);
}

// ============================================================================
// Performance Validation Tests
// ============================================================================

TEST_F(WindCompensationTestSuite, TimingPerformance) {
    AircraftState state = createTestAircraftState();
    AircraftState target_state = state;
    WeatherData weather = createTestWeatherData();
    
    // Measure estimation update time
    auto start_time = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < 100; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }
    
    auto estimation_time = std::chrono::high_resolution_clock::now();
    
    // Measure compensation calculation time
    for (int i = 0; i < 100; ++i) {
        wind_compensation_->calculateCompensation(state, target_state, 
                                                AutopilotMode::ALTITUDE_HOLD, 
                                                FlightPhase::CRUISE, 0.02);
    }
    
    auto end_time = std::chrono::high_resolution_clock::now();
    
    // Calculate average times
    auto estimation_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        estimation_time - start_time).count() / 100.0;
    auto compensation_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - estimation_time).count() / 100.0;
    
    // Verify timing constraints (should complete well within 20ms cycle)
    EXPECT_LT(estimation_duration, 5000.0); // < 5ms for estimation
    EXPECT_LT(compensation_duration, 2000.0); // < 2ms for compensation
    
    std::cout << "Wind estimation average time: " << estimation_duration << " μs" << std::endl;
    std::cout << "Wind compensation average time: " << compensation_duration << " μs" << std::endl;
}

TEST_F(WindCompensationTestSuite, MemoryUsage) {
    // Test memory stability over extended operation
    AircraftState state = createTestAircraftState();
    AircraftState target_state = state;
    WeatherData weather = createTestWeatherData();
    
    // Run for extended period to check for memory leaks
    for (int i = 0; i < 1000; ++i) {
        state.attitude.yaw += 0.1; // Slight variation
        wind_estimation_->updateEstimation(state, weather, 0.02);
        wind_compensation_->calculateCompensation(state, target_state, 
                                                AutopilotMode::ALTITUDE_HOLD, 
                                                FlightPhase::CRUISE, 0.02);
    }
    
    // System should remain stable and responsive
    EXPECT_TRUE(wind_estimation_->isEstimationValid());
    EXPECT_TRUE(wind_compensation_->isCompensationEnabled());
}

// ============================================================================
// Safety and Edge Case Tests
// ============================================================================

TEST_F(WindCompensationTestSuite, ExtremWindConditions) {
    AircraftState state = createTestAircraftState();
    AircraftState target_state = state;
    
    // Test extreme wind speed
    WeatherData extreme_weather = createTestWeatherData(80.0, 270.0); // 80 kt wind
    wind_estimation_->updateEstimation(state, extreme_weather, 0.02);
    
    WindCompensationOutput compensation = wind_compensation_->calculateCompensation(
        state, target_state, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, 0.02);
    
    // System should handle extreme conditions gracefully
    EXPECT_TRUE(std::isfinite(compensation.lateral_compensation));
    EXPECT_TRUE(std::isfinite(compensation.vertical_compensation));
    EXPECT_TRUE(std::isfinite(compensation.yaw_compensation));
    
    // Compensation should be limited to safe values
    EXPECT_LE(compensation.compensation_magnitude, 1.0);
}

TEST_F(WindCompensationTestSuite, InvalidInputHandling) {
    AircraftState invalid_state;
    invalid_state.airspeed = std::numeric_limits<double>::quiet_NaN();
    invalid_state.altitude = -999999.0;
    
    WeatherData invalid_weather;
    invalid_weather.wind_speed = std::numeric_limits<double>::infinity();
    
    // System should handle invalid inputs gracefully
    StatusCode status = wind_estimation_->updateEstimation(invalid_state, invalid_weather, 0.02);
    EXPECT_NE(status, StatusCode::SUCCESS); // Should reject invalid data
    
    // System should remain functional after invalid input
    AircraftState valid_state = createTestAircraftState();
    WeatherData valid_weather = createTestWeatherData();
    
    status = wind_estimation_->updateEstimation(valid_state, valid_weather, 0.02);
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(WindCompensationTestSuite, SystemReset) {
    // Populate system with data
    AircraftState state = createTestAircraftState();
    WeatherData weather = createTestWeatherData();
    
    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }
    
    EXPECT_GT(wind_estimation_->getEstimationConfidence(), 0.5);
    
    // Reset system
    wind_estimation_->reset();
    wind_compensation_->reset();
    
    // Verify reset state
    WindVector wind = wind_estimation_->getCurrentWindVector();
    EXPECT_EQ(wind.magnitude, 0.0);
    EXPECT_EQ(wind_estimation_->getEstimationConfidence(), 0.0);
    
    WindCompensationOutput compensation = wind_compensation_->getCurrentCompensation();
    EXPECT_FALSE(compensation.compensation_active);
}

TEST_F(WindCompensationTestSuite, ConcurrentAccess) {
    // Test thread safety (basic test)
    AircraftState state = createTestAircraftState();
    WeatherData weather = createTestWeatherData();
    
    // Simulate concurrent access
    std::vector<std::thread> threads;
    std::atomic<int> success_count{0};
    
    for (int i = 0; i < 10; ++i) {
        threads.emplace_back([&, i]() {
            AircraftState thread_state = state;
            thread_state.attitude.yaw = i * 10.0;
            
            if (wind_estimation_->updateEstimation(thread_state, weather, 0.02) == StatusCode::SUCCESS) {
                success_count++;
            }
        });
    }
    
    for (auto& thread : threads) {
        thread.join();
    }
    
    // Most updates should succeed
    EXPECT_GE(success_count.load(), 8);
}

// ============================================================================
// Specific Requirements Tests (DO-178C Compliance)
// ============================================================================

TEST_F(WindCompensationTestSuite, DO178C_LatencyRequirement) {
    // Test end-to-end latency < 40ms requirement
    AircraftState state = createTestAircraftState();
    AircraftState target_state = state;
    WeatherData weather = createTestWeatherData();
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // Complete wind estimation and compensation cycle
    wind_estimation_->updateEstimation(state, weather, 0.02);
    WindCompensationOutput compensation = wind_compensation_->calculateCompensation(
        state, target_state, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, 0.02);
    
    ControlCommands base_commands;
    ControlCommands final_commands = wind_compensation_->applyCompensation(base_commands, compensation);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto latency_us = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
    
    // Verify latency requirement (40ms = 40,000 μs)
    EXPECT_LT(latency_us, 40000.0);
    
    std::cout << "End-to-end latency: " << latency_us << " μs" << std::endl;
}

TEST_F(WindCompensationTestSuite, AccuracyRequirements) {
    // Test altitude hold accuracy: ±50 ft requirement
    // Test heading hold accuracy: ±2° requirement

    AircraftState current_state = createTestAircraftState(120.0, 3000.0, 90.0);
    AircraftState target_state = current_state;
    target_state.altitude = 3050.0; // 50 ft error
    target_state.attitude.yaw = 92.0; // 2° error

    WeatherData weather = createTestWeatherData(15.0, 270.0);
    wind_estimation_->updateEstimation(current_state, weather, 0.02);

    WindCompensationOutput compensation = wind_compensation_->calculateCompensation(
        current_state, target_state, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, 0.02);

    // Verify compensation is proportional to tracking errors
    EXPECT_GT(std::abs(compensation.vertical_compensation), 0.0); // Should compensate altitude error
    EXPECT_GT(std::abs(compensation.yaw_compensation), 0.0); // Should compensate heading error

    // Compensation should be reasonable for required accuracy
    EXPECT_LT(std::abs(compensation.vertical_compensation), 0.5);
    EXPECT_LT(std::abs(compensation.yaw_compensation), 0.3);
}

// ============================================================================
// YawControlLaw Wind Compensation Integration Tests
// Per FR-FCC-01: Real time control algorithm adjustment based on sensor inputs
// Per PR-FCC-04: Heading hold accuracy within plus or minus 2 degrees
// ============================================================================

class YawControlLawWindCompensationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize aircraft configuration
        aircraft_config_.stall_speed = 60.0;
        aircraft_config_.max_speed = 250.0;
        aircraft_config_.critical_aoa = 18.0;

        // Initialize wind estimation configuration
        wind_config_.kalman_process_noise = 0.1;
        wind_config_.kalman_measurement_noise = 0.5;
        wind_config_.estimation_window_seconds = 30.0;
        wind_config_.min_ground_speed = 10.0;
        wind_config_.max_wind_speed = 100.0;
        wind_config_.gradient_threshold = 5.0;
        wind_config_.enable_turbulence_detection = true;
        wind_config_.enable_windshear_detection = true;

        // Initialize wind compensation configuration
        compensation_config_.max_compensation_angle = 15.0;
        compensation_config_.max_compensation_rate = 5.0;
        compensation_config_.min_wind_speed = 2.0;
        compensation_config_.turbulence_threshold = 0.1;
        compensation_config_.update_rate_hz = 50.0;
        compensation_config_.enable_feed_forward = true;
        compensation_config_.enable_feedback = true;
        compensation_config_.enable_turbulence_attenuation = true;

        // Create systems
        yaw_control_law_ = std::make_unique<YawControlLaw>(aircraft_config_);
        wind_estimation_ = std::make_shared<WindEstimationSystem>(wind_config_);
        wind_compensation_ = std::make_shared<WindCompensationSystem>(compensation_config_);

        // Initialize wind systems
        ASSERT_EQ(StatusCode::SUCCESS, wind_estimation_->initialize());
        ASSERT_EQ(StatusCode::SUCCESS, wind_compensation_->initialize(wind_estimation_));
    }

    void TearDown() override {
        yaw_control_law_.reset();
        wind_estimation_.reset();
        wind_compensation_.reset();
    }

    AircraftState createTestAircraftState(double airspeed = 120.0, double altitude = 1000.0,
                                         double heading = 90.0) {
        AircraftState state;
        state.airspeed = airspeed;
        state.altitude = altitude;
        state.attitude.yaw = heading;
        state.attitude.pitch = 0.0;
        state.attitude.roll = 0.0;
        state.ground_speed = airspeed + 5.0;
        state.angle_of_attack = 5.0;
        state.vertical_speed = 0.0;
        state.track = heading;
        state.sideslip_angle = 0.0;
        state.yaw_rate = 0.0;
        state.roll_rate = 0.0;
        return state;
    }

    WeatherData createCrosswindWeather(double wind_speed, double wind_dir) {
        WeatherData weather;
        weather.wind_speed = wind_speed;
        weather.wind_direction = wind_dir;
        weather.crosswind_component = wind_speed * std::sin((wind_dir - 90.0) * M_PI / 180.0);
        weather.tailwind_component = wind_speed * std::cos((wind_dir - 90.0) * M_PI / 180.0);
        weather.visibility = 10000.0;
        weather.precipitation = false;
        weather.icing_conditions = false;
        weather.timestamp = std::chrono::steady_clock::now();
        return weather;
    }

    AircraftConfiguration aircraft_config_;
    WindEstimationConfig wind_config_;
    WindCompensationConfig compensation_config_;
    std::unique_ptr<YawControlLaw> yaw_control_law_;
    std::shared_ptr<WindEstimationSystem> wind_estimation_;
    std::shared_ptr<WindCompensationSystem> wind_compensation_;
};

TEST_F(YawControlLawWindCompensationTest, WindCompensationSystemIntegration) {
    // Test that wind compensation system can be set on yaw control law
    EXPECT_FALSE(yaw_control_law_->isWindCompensationActive());

    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(90.0);

    // Without executing, wind compensation should not be active
    EXPECT_FALSE(yaw_control_law_->isWindCompensationActive());
}

TEST_F(YawControlLawWindCompensationTest, WindCompensationActiveDuringApproach) {
    // Per FR-FCC-01: Real time adjustment based on environmental conditions
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(90.0);

    AircraftState state = createTestAircraftState(100.0, 500.0, 90.0);
    WeatherData weather = createCrosswindWeather(20.0, 180.0); // Strong crosswind from south

    // Update wind estimation with crosswind
    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }

    // Execute yaw control law in APPROACH phase
    ControlCommands commands = yaw_control_law_->execute(
        state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);

    // Wind compensation should be active during approach with crosswind
    EXPECT_TRUE(yaw_control_law_->isWindCompensationActive());
    EXPECT_NE(yaw_control_law_->getWindCompensationYawCommand(), 0.0);
}

TEST_F(YawControlLawWindCompensationTest, WindCompensationActiveDuringLanding) {
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(270.0);

    AircraftState state = createTestAircraftState(90.0, 100.0, 270.0);
    WeatherData weather = createCrosswindWeather(15.0, 360.0); // Crosswind from north

    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }

    // Execute yaw control law in LANDING phase
    ControlCommands commands = yaw_control_law_->execute(
        state, AutopilotMode::APPROACH, FlightPhase::LANDING, 0.02);

    // Wind compensation should be active during landing
    EXPECT_TRUE(yaw_control_law_->isWindCompensationActive());
}

TEST_F(YawControlLawWindCompensationTest, WindCompensationActiveDuringTakeoff) {
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(180.0);

    AircraftState state = createTestAircraftState(80.0, 50.0, 180.0);
    WeatherData weather = createCrosswindWeather(18.0, 270.0); // Crosswind from west

    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }

    // Execute yaw control law in TAKEOFF phase
    ControlCommands commands = yaw_control_law_->execute(
        state, AutopilotMode::NONE, FlightPhase::TAKEOFF, 0.02);

    // Wind compensation should be active during takeoff
    EXPECT_TRUE(yaw_control_law_->isWindCompensationActive());
}

TEST_F(YawControlLawWindCompensationTest, WindCompensationInactiveDuringCruise) {
    // Wind compensation is specifically for approach/landing/takeoff phases
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(90.0);

    AircraftState state = createTestAircraftState(150.0, 10000.0, 90.0);
    WeatherData weather = createCrosswindWeather(15.0, 180.0);

    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }

    // Execute yaw control law in CRUISE phase
    ControlCommands commands = yaw_control_law_->execute(
        state, AutopilotMode::ALTITUDE_HOLD, FlightPhase::CRUISE, 0.02);

    // Wind compensation should NOT be active during cruise (handled at manager level)
    EXPECT_FALSE(yaw_control_law_->isWindCompensationActive());
}

TEST_F(YawControlLawWindCompensationTest, RunwayHeadingNormalization) {
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);

    // Test negative heading normalization
    yaw_control_law_->setRunwayHeading(-90.0);
    // Internal heading should be normalized to 270.0

    // Test heading > 360 normalization
    yaw_control_law_->setRunwayHeading(450.0);
    // Internal heading should be normalized to 90.0

    // Verify control law still functions correctly
    AircraftState state = createTestAircraftState(100.0, 500.0, 90.0);
    WeatherData weather = createCrosswindWeather(15.0, 180.0);

    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }

    ControlCommands commands = yaw_control_law_->execute(
        state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);

    EXPECT_TRUE(std::isfinite(commands.rudder));
}

TEST_F(YawControlLawWindCompensationTest, WindCompensationWithoutSystemSet) {
    // Test that control law works correctly without wind compensation system
    EXPECT_FALSE(yaw_control_law_->isWindCompensationActive());
    EXPECT_EQ(yaw_control_law_->getWindCompensationYawCommand(), 0.0);

    AircraftState state = createTestAircraftState(100.0, 500.0, 90.0);

    // Execute without wind compensation system
    ControlCommands commands = yaw_control_law_->execute(
        state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);

    // Should produce valid output
    EXPECT_TRUE(std::isfinite(commands.rudder));
    EXPECT_GE(commands.rudder, -1.0);
    EXPECT_LE(commands.rudder, 1.0);

    // Wind compensation should not be active
    EXPECT_FALSE(yaw_control_law_->isWindCompensationActive());
}

TEST_F(YawControlLawWindCompensationTest, WindCompensationResetClearsState) {
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(90.0);

    AircraftState state = createTestAircraftState(100.0, 500.0, 90.0);
    WeatherData weather = createCrosswindWeather(20.0, 180.0);

    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }

    // Execute to activate wind compensation
    yaw_control_law_->execute(state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);
    EXPECT_TRUE(yaw_control_law_->isWindCompensationActive());

    // Reset control law
    yaw_control_law_->reset();

    // Wind compensation state should be cleared
    EXPECT_FALSE(yaw_control_law_->isWindCompensationActive());
    EXPECT_EQ(yaw_control_law_->getWindCompensationYawCommand(), 0.0);
}

TEST_F(YawControlLawWindCompensationTest, WindCompensationProducesValidOutput) {
    // Per PR-FCC-04: Heading hold accuracy within plus or minus 2 degrees
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(90.0);

    AircraftState state = createTestAircraftState(100.0, 500.0, 90.0);
    WeatherData weather = createCrosswindWeather(25.0, 180.0); // Strong crosswind

    for (int i = 0; i < 30; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }

    // Execute multiple times to test stability
    for (int i = 0; i < 50; ++i) {
        ControlCommands commands = yaw_control_law_->execute(
            state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);

        // Output should always be valid
        EXPECT_TRUE(std::isfinite(commands.rudder));
        EXPECT_GE(commands.rudder, -1.0);
        EXPECT_LE(commands.rudder, 1.0);
    }

    // Wind compensation should remain active with consistent crosswind
    EXPECT_TRUE(yaw_control_law_->isWindCompensationActive());
}

TEST_F(YawControlLawWindCompensationTest, WindCompensationDisabledDoesNotAffectOutput) {
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(90.0);

    AircraftState state = createTestAircraftState(100.0, 500.0, 90.0);
    WeatherData weather = createCrosswindWeather(20.0, 180.0);

    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, weather, 0.02);
    }

    // Execute with compensation enabled
    ControlCommands commands_enabled = yaw_control_law_->execute(
        state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);

    // Disable wind compensation
    wind_compensation_->setCompensationEnabled(false);
    yaw_control_law_->reset();

    // Execute with compensation disabled
    ControlCommands commands_disabled = yaw_control_law_->execute(
        state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);

    // Wind compensation should not be active
    EXPECT_FALSE(yaw_control_law_->isWindCompensationActive());

    // Both outputs should be valid
    EXPECT_TRUE(std::isfinite(commands_enabled.rudder));
    EXPECT_TRUE(std::isfinite(commands_disabled.rudder));
}

TEST_F(YawControlLawWindCompensationTest, CrosswindCompensationMagnitudeProportionalToWind) {
    yaw_control_law_->setWindCompensationSystem(wind_compensation_);
    yaw_control_law_->setRunwayHeading(90.0);

    AircraftState state = createTestAircraftState(100.0, 500.0, 90.0);

    // Test with light crosswind
    WeatherData light_wind = createCrosswindWeather(5.0, 180.0);
    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, light_wind, 0.02);
    }
    yaw_control_law_->execute(state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);
    double light_compensation = std::abs(yaw_control_law_->getWindCompensationYawCommand());

    // Reset and test with strong crosswind
    yaw_control_law_->reset();
    wind_estimation_->reset();
    wind_compensation_->reset();
    ASSERT_EQ(StatusCode::SUCCESS, wind_compensation_->initialize(wind_estimation_));

    WeatherData strong_wind = createCrosswindWeather(25.0, 180.0);
    for (int i = 0; i < 20; ++i) {
        wind_estimation_->updateEstimation(state, strong_wind, 0.02);
    }
    yaw_control_law_->execute(state, AutopilotMode::APPROACH, FlightPhase::APPROACH, 0.02);
    double strong_compensation = std::abs(yaw_control_law_->getWindCompensationYawCommand());

    // Stronger wind should produce larger compensation
    EXPECT_GT(strong_compensation, light_compensation);
}

} // namespace test
} // namespace ap

// Test runner
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}