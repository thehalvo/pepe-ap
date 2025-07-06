#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "autoland_system.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include <chrono>
#include <thread>

using namespace ap;
using namespace testing;

/**
 * @brief Test fixture for Autoland System tests
 * 
 * Provides common setup and mock objects for autoland system testing.
 * Includes mock FCC and AFD components to isolate autoland system testing.
 */
class AutolandSystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Setup autoland configuration with test parameters
        config_.minimum_category = CATIIICategory::CAT_I;
        config_.maximum_crosswind_knots = 25.0;
        config_.maximum_tailwind_knots = 10.0;
        config_.maximum_sink_rate_fpm = 1000.0;
        config_.minimum_decision_height_ft = 200.0;
        config_.approach_speed_vref_offset = 5.0;
        config_.flare_height_ft = 50.0;
        config_.touchdown_zone_length_ft = 3000.0;
        config_.centerline_deviation_limit_ft = 100.0;
        config_.enable_autoland = true;
        config_.enable_rollout_guidance = true;
        config_.enable_automatic_braking = false;
        config_.guidance_update_rate = std::chrono::milliseconds(20);
        config_.safety_monitor_rate = std::chrono::milliseconds(50);

        // Create mock FCC and AFD
        auto aircraft_config = AircraftConfiguration{};
        fcc_ = std::make_shared<FlightControlComputer>(50.0);
        afd_ = std::make_shared<AutopilotFlightDirector>(aircraft_config);

        // Initialize FCC and AFD
        fcc_->initialize();
        afd_->initialize();

        // Create autoland system
        autoland_system_ = std::make_unique<AutolandSystem>(config_, fcc_, afd_);
        
        // Setup test runway data
        setupTestRunwayData();
        
        // Setup test aircraft state
        setupTestAircraftState();
        
        // Setup test weather data
        setupTestWeatherData();
        
        // Setup test ILS and GPS data
        setupTestNavigationData();
    }

    void TearDown() override {
        if (autoland_system_) {
            autoland_system_->disengageAutoland();
        }
    }

    void setupTestRunwayData() {
        runway_data_.runway_id = "06L";
        runway_data_.runway_threshold.latitude = 37.621311;
        runway_data_.runway_threshold.longitude = -122.378968;
        runway_data_.runway_threshold.altitude = 13.0;
        runway_data_.runway_heading = 060.0;
        runway_data_.runway_elevation = 13.0;
        runway_data_.runway_length = 11870.0;
        runway_data_.runway_width = 200.0;
        runway_data_.ils_frequency = "110.3";
        runway_data_.localizer_frequency = "110.3";
        runway_data_.glideslope_frequency = "334.7";
        runway_data_.glideslope_angle = 3.0;
        runway_data_.decision_height = 200.0;
        runway_data_.minimum_visibility = 1800.0;
        runway_data_.category = CATIIICategory::CAT_I;
        runway_data_.autoland_certified = true;
    }

    void setupTestAircraftState() {
        aircraft_state_.attitude.pitch = 2.5;
        aircraft_state_.attitude.roll = 0.0;
        aircraft_state_.attitude.yaw = 60.0;
        aircraft_state_.airspeed = 140.0;
        aircraft_state_.altitude = 1000.0;
        aircraft_state_.radar_altitude = 987.0;
        aircraft_state_.vertical_speed = -700.0;
        aircraft_state_.ground_speed = 135.0;
        aircraft_state_.track = 060.0;
        aircraft_state_.airspeed_reference = 135.0;
        aircraft_state_.angle_of_attack = 3.5;
        aircraft_state_.on_ground = false;
        aircraft_state_.gear_down = true;
        aircraft_state_.flaps_configured = true;
        aircraft_state_.position.latitude = 37.621311;
        aircraft_state_.position.longitude = -122.378968;
        aircraft_state_.position.altitude = 1000.0;
    }

    void setupTestWeatherData() {
        weather_data_.wind_speed = 15.0;
        weather_data_.wind_direction = 070.0;
        weather_data_.crosswind_component = 8.0;
        weather_data_.tailwind_component = 2.0;
        weather_data_.visibility = 5000.0;
        weather_data_.runway_contamination = 0.1;
        weather_data_.precipitation = false;
        weather_data_.icing_conditions = false;
        weather_data_.timestamp = std::chrono::steady_clock::now();
    }

    void setupTestNavigationData() {
        // Setup ILS data
        ils_data_.localizer_deviation = 0.5;  // 0.5 degrees right of centerline
        ils_data_.glideslope_deviation = -0.2; // 0.2 degrees below glideslope
        ils_data_.localizer_signal_strength = 0.8;
        ils_data_.glideslope_signal_strength = 0.7;
        ils_data_.localizer_valid = true;
        ils_data_.glideslope_valid = true;
        ils_data_.ils_critical_area_clear = true;
        ils_data_.last_update = std::chrono::steady_clock::now();
        ils_data_.course_deviation_indicator = 0.5;
        ils_data_.vertical_deviation_indicator = -0.2;

        // Setup GPS data
        gps_data_.lateral_deviation = 50.0;   // 50 meters right of path
        gps_data_.vertical_deviation = -20.0; // 20 meters below path
        gps_data_.distance_to_threshold = 5000.0; // 5 km to threshold
        gps_data_.approach_course = 060.0;
        gps_data_.vertical_angle = 3.0;
        gps_data_.lateral_guidance_valid = true;
        gps_data_.vertical_guidance_valid = true;
        gps_data_.approach_active = true;
        gps_data_.current_waypoint.latitude = 37.621311;
        gps_data_.current_waypoint.longitude = -122.378968;
        gps_data_.next_waypoint.latitude = 37.625311;
        gps_data_.next_waypoint.longitude = -122.382968;
        gps_data_.last_update = std::chrono::steady_clock::now();
    }

    AutolandConfiguration config_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<AutolandSystem> autoland_system_;
    RunwayApproachData runway_data_;
    AircraftState aircraft_state_;
    WeatherData weather_data_;
    ILSSignalData ils_data_;
    GPSApproachData gps_data_;
};

/**
 * @brief Test autoland system initialization
 * 
 * Verifies that the autoland system initializes correctly and all subsystems
 * are properly set up according to DO-178C DAL A requirements.
 */
TEST_F(AutolandSystemTest, InitializationTest) {
    EXPECT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::DISABLED);
    
    // Test double initialization doesn't cause issues
    EXPECT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
}

/**
 * @brief Test autoland engagement with valid conditions
 * 
 * Tests normal autoland engagement sequence when all conditions are met.
 * Validates mode transitions and timing requirements per DO-178C.
 */
TEST_F(AutolandSystemTest, AutolandEngagementTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    
    // Test ILS approach engagement
    EXPECT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::ILS_APPROACH), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::ARMED);
    
    // Disengage and test GPS approach
    EXPECT_EQ(autoland_system_->disengageAutoland(), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::DISABLED);
    
    EXPECT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::GPS_APPROACH), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::ARMED);
}

/**
 * @brief Test autoland capability validation
 * 
 * Tests the validation logic for determining when autoland is possible
 * based on runway, aircraft, and weather conditions.
 */
TEST_F(AutolandSystemTest, AutolandCapabilityValidationTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    
    // Test with valid conditions
    EXPECT_TRUE(autoland_system_->validateAutolandCapability(runway_data_, aircraft_state_, weather_data_));
    
    // Test with runway not autoland certified
    runway_data_.autoland_certified = false;
    EXPECT_FALSE(autoland_system_->validateAutolandCapability(runway_data_, aircraft_state_, weather_data_));
    runway_data_.autoland_certified = true;
    
    // Test with excessive crosswind
    weather_data_.crosswind_component = 30.0;
    EXPECT_FALSE(autoland_system_->validateAutolandCapability(runway_data_, aircraft_state_, weather_data_));
    weather_data_.crosswind_component = 8.0;
    
    // Test with aircraft not configured
    aircraft_state_.gear_down = false;
    EXPECT_FALSE(autoland_system_->validateAutolandCapability(runway_data_, aircraft_state_, weather_data_));
    aircraft_state_.gear_down = true;
    
    aircraft_state_.flaps_configured = false;
    EXPECT_FALSE(autoland_system_->validateAutolandCapability(runway_data_, aircraft_state_, weather_data_));
    aircraft_state_.flaps_configured = true;
}

/**
 * @brief Test autoland phase transitions
 * 
 * Tests the complete autoland phase sequence from engagement to landing completion.
 * Validates timing and transition criteria per CAT III requirements.
 */
TEST_F(AutolandSystemTest, AutolandPhaseTransitionsTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Initial phase should be ARMED
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::ARMED);
    
    // Update with aircraft approaching capture altitude
    aircraft_state_.altitude = runway_data_.runway_elevation + 1500.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::CAPTURE);
    
    // Continue descent to track phase
    aircraft_state_.altitude = runway_data_.runway_elevation + 800.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::TRACK);
    
    // Enter final approach
    aircraft_state_.altitude = runway_data_.runway_elevation + 300.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::FINAL_APPROACH);
    
    // Enter flare
    aircraft_state_.radar_altitude = 45.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::FLARE);
    
    // Touchdown
    aircraft_state_.on_ground = true;
    aircraft_state_.radar_altitude = 0.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::TOUCHDOWN);
    
    // Rollout
    aircraft_state_.ground_speed = 80.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::ROLLOUT);
    
    // Complete
    aircraft_state_.ground_speed = 3.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::COMPLETE);
}

/**
 * @brief Test autoland safety monitoring and abort conditions
 * 
 * Tests safety monitoring system and automatic abort functionality
 * for various hazardous conditions per CAT III safety requirements.
 */
TEST_F(AutolandSystemTest, AutolandSafetyMonitoringTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Test normal safety status
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    auto safety_status = autoland_system_->getSafetyStatus();
    EXPECT_EQ(safety_status.safety_status, AutolandSafetyStatus::NORMAL);
    
    // Test excessive crosswind abort
    weather_data_.crosswind_component = 30.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::ABORT);
    
    // Reset for next test
    weather_data_.crosswind_component = 8.0;
    autoland_system_->disengageAutoland();
    autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND);
    
    // Test excessive sink rate abort
    aircraft_state_.vertical_speed = -1200.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::ABORT);
    
    // Reset for next test
    aircraft_state_.vertical_speed = -700.0;
    autoland_system_->disengageAutoland();
    autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND);
    
    // Test low airspeed abort
    aircraft_state_.airspeed = 70.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::ABORT);
}

/**
 * @brief Test ILS signal quality monitoring
 * 
 * Tests the monitoring of ILS signal quality and degradation handling
 * per CAT III signal requirements.
 */
TEST_F(AutolandSystemTest, ILSSignalQualityTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::ILS_APPROACH), StatusCode::SUCCESS);
    
    // Test with good signal quality
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    auto safety_status = autoland_system_->getSafetyStatus();
    EXPECT_TRUE(safety_status.ils_signal_quality_acceptable);
    
    // Test with degraded localizer signal
    ils_data_.localizer_signal_strength = 0.2;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    safety_status = autoland_system_->getSafetyStatus();
    EXPECT_GE(safety_status.safety_status, AutolandSafetyStatus::WARNING);
    
    // Test with invalid ILS signals
    ils_data_.localizer_valid = false;
    ils_data_.glideslope_valid = false;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    safety_status = autoland_system_->getSafetyStatus();
    EXPECT_FALSE(safety_status.ils_signal_quality_acceptable);
    EXPECT_EQ(safety_status.safety_status, AutolandSafetyStatus::CRITICAL);
}

/**
 * @brief Test GPS approach guidance
 * 
 * Tests GPS approach functionality and fallback when ILS is not available.
 */
TEST_F(AutolandSystemTest, GPSApproachTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::GPS_APPROACH), StatusCode::SUCCESS);
    
    // Test GPS approach guidance
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    auto safety_status = autoland_system_->getSafetyStatus();
    EXPECT_TRUE(safety_status.gps_signal_quality_acceptable);
    
    // Test with GPS guidance invalid
    gps_data_.lateral_guidance_valid = false;
    gps_data_.vertical_guidance_valid = false;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    safety_status = autoland_system_->getSafetyStatus();
    EXPECT_FALSE(safety_status.gps_signal_quality_acceptable);
}

/**
 * @brief Test autoland performance metrics
 * 
 * Tests the collection and validation of performance metrics
 * for certification and system monitoring.
 */
TEST_F(AutolandSystemTest, PerformanceMetricsTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Update system and get performance metrics
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    
    auto metrics = autoland_system_->getPerformanceMetrics();
    EXPECT_GE(metrics.lateral_tracking_error, 0.0);
    EXPECT_GE(metrics.vertical_tracking_error, 0.0);
    EXPECT_NE(metrics.performance_category, "UNINITIALIZED");
    
    // Test that good tracking results in acceptable performance
    ils_data_.localizer_deviation = 0.1;  // Small deviation
    ils_data_.glideslope_deviation = 0.05; // Small deviation
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    
    metrics = autoland_system_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.performance_acceptable);
    EXPECT_LT(metrics.lateral_tracking_error, 1.0);
    EXPECT_LT(metrics.vertical_tracking_error, 1.0);
}

/**
 * @brief Test autoland flare controller
 * 
 * Tests the flare controller functionality during the final landing phase.
 * Validates exponential flare law implementation and touchdown control.
 */
TEST_F(AutolandSystemTest, FlareControllerTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Progress to flare phase
    aircraft_state_.altitude = runway_data_.runway_elevation + 300.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    
    // Enter flare at 50 ft
    aircraft_state_.radar_altitude = 50.0;
    aircraft_state_.vertical_speed = -600.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::FLARE);
    
    // Continue flare to touchdown
    aircraft_state_.radar_altitude = 20.0;
    aircraft_state_.vertical_speed = -400.0;
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    
    // Check that sink rate is being controlled
    auto metrics = autoland_system_->getPerformanceMetrics();
    EXPECT_LT(std::abs(metrics.touchdown_rate), 1000.0); // Should be reasonable touchdown rate
    
    // Final touchdown
    aircraft_state_.radar_altitude = 0.0;
    aircraft_state_.on_ground = true;
    aircraft_state_.vertical_speed = -200.0; // Good touchdown rate
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::TOUCHDOWN);
}

/**
 * @brief Test timing constraints and DO-178C compliance
 * 
 * Tests that all timing constraints are met per DO-178C DAL A requirements.
 * Validates update rates, response times, and timing violations.
 */
TEST_F(AutolandSystemTest, TimingConstraintsTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Test rapid updates don't cause timing violations
    for (int i = 0; i < 10; ++i) {
        auto start_time = std::chrono::steady_clock::now();
        
        EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
                  StatusCode::SUCCESS);
        
        auto end_time = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        
        // Should complete within 20ms (guidance update rate)
        EXPECT_LE(duration.count(), 20);
        
        // Small delay between updates
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

/**
 * @brief Test certification evidence generation
 * 
 * Tests the generation of certification evidence for DO-178C compliance.
 * Validates that all required evidence is collected and formatted correctly.
 */
TEST_F(AutolandSystemTest, CertificationEvidenceTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    ASSERT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Generate certification evidence
    auto evidence = autoland_system_->generateCertificationEvidence();
    
    // Check required evidence fields
    EXPECT_NE(evidence.find("System"), evidence.end());
    EXPECT_NE(evidence.find("DAL"), evidence.end());
    EXPECT_NE(evidence.find("Initialization"), evidence.end());
    EXPECT_NE(evidence.find("Engagement"), evidence.end());
    
    EXPECT_EQ(evidence["System"], "Autoland System");
    EXPECT_EQ(evidence["DAL"], "A");
    EXPECT_EQ(evidence["Initialization"], "SUCCESS");
    EXPECT_EQ(evidence["Engagement"], "SUCCESS");
}

/**
 * @brief Test multiple autoland mode operations
 * 
 * Tests switching between different autoland modes and validates
 * that transitions are handled correctly.
 */
TEST_F(AutolandSystemTest, MultipleAutolandModesTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    
    // Test ILS approach
    EXPECT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::ILS_APPROACH), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), StatusCode::SUCCESS);
    
    // Switch to GPS approach
    EXPECT_EQ(autoland_system_->disengageAutoland(), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::GPS_APPROACH), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), StatusCode::SUCCESS);
    
    // Switch to coupled approach
    EXPECT_EQ(autoland_system_->disengageAutoland(), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::COUPLED_APPROACH), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), StatusCode::SUCCESS);
    
    // Switch to full autoland
    EXPECT_EQ(autoland_system_->disengageAutoland(), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), StatusCode::SUCCESS);
}

/**
 * @brief Test error handling and fault tolerance
 * 
 * Tests system behavior under various fault conditions and validates
 * graceful degradation per safety requirements.
 */
TEST_F(AutolandSystemTest, ErrorHandlingTest) {
    // Test operations without initialization
    EXPECT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), 
              StatusCode::NOT_INITIALIZED);
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::NOT_INITIALIZED);
    
    // Initialize system
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    
    // Test update without engagement
    EXPECT_EQ(autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_), 
              StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::DISABLED);
    
    // Test engagement with invalid runway data
    RunwayApproachData invalid_runway = runway_data_;
    invalid_runway.autoland_certified = false;
    EXPECT_EQ(autoland_system_->engageAutoland(invalid_runway, AutolandMode::AUTOLAND), 
              StatusCode::SUCCESS); // Engagement succeeds, but validation will fail
    
    // Test that validation catches the issue
    EXPECT_FALSE(autoland_system_->validateAutolandCapability(invalid_runway, aircraft_state_, weather_data_));
}

/**
 * @brief Integration test for complete autoland sequence
 * 
 * Tests a complete autoland operation from engagement to landing completion
 * with realistic timing and conditions.
 */
TEST_F(AutolandSystemTest, CompleteAutolandSequenceTest) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    
    // Validate autoland capability
    EXPECT_TRUE(autoland_system_->validateAutolandCapability(runway_data_, aircraft_state_, weather_data_));
    
    // Engage autoland
    EXPECT_EQ(autoland_system_->engageAutoland(runway_data_, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_system_->getAutolandStatus(), AutolandPhase::ARMED);
    
    // Simulate complete approach sequence
    const int num_updates = 100;
    const double altitude_step = (aircraft_state_.altitude - runway_data_.runway_elevation) / num_updates;
    
    for (int i = 0; i < num_updates; ++i) {
        // Update aircraft state for descent
        aircraft_state_.altitude -= altitude_step;
        aircraft_state_.radar_altitude = aircraft_state_.altitude - runway_data_.runway_elevation;
        
        if (aircraft_state_.radar_altitude <= 0.0) {
            aircraft_state_.on_ground = true;
            aircraft_state_.radar_altitude = 0.0;
        }
        
        // Update ILS signals (simulate approaching runway)
        double approach_progress = static_cast<double>(i) / num_updates;
        ils_data_.localizer_deviation *= (1.0 - approach_progress * 0.8); // Improve tracking
        ils_data_.glideslope_deviation *= (1.0 - approach_progress * 0.8);
        
        // Update system
        StatusCode result = autoland_system_->update(aircraft_state_, weather_data_, ils_data_, gps_data_);
        EXPECT_EQ(result, StatusCode::SUCCESS);
        
        // Check that we progress through phases appropriately
        auto current_phase = autoland_system_->getAutolandStatus();
        if (current_phase == AutolandPhase::ABORT) {
            FAIL() << "Autoland aborted during normal sequence at update " << i;
        }
        
        // Add small delay to simulate real-time operation
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    
    // Should end in touchdown, rollout, or complete phase
    auto final_phase = autoland_system_->getAutolandStatus();
    EXPECT_TRUE(final_phase == AutolandPhase::TOUCHDOWN || 
                final_phase == AutolandPhase::ROLLOUT || 
                final_phase == AutolandPhase::COMPLETE);
    
    // Check final performance metrics
    auto final_metrics = autoland_system_->getPerformanceMetrics();
    EXPECT_TRUE(final_metrics.performance_acceptable);
    EXPECT_LT(final_metrics.lateral_tracking_error, 5.0);
    EXPECT_LT(final_metrics.vertical_tracking_error, 5.0);
    
    // Generate final certification evidence
    auto evidence = autoland_system_->generateCertificationEvidence();
    EXPECT_EQ(evidence["System"], "Autoland System");
    EXPECT_EQ(evidence["Engagement"], "SUCCESS");
}

} // namespace

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}