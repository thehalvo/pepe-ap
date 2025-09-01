#include <gtest/gtest.h>
#include "autoland_system.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include <thread>
#include <chrono>

using namespace ap;

class AutolandCATIIITest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create CAT III configuration
        config_.minimum_category = CATIIICategory::CAT_IIIB;
        config_.maximum_crosswind_knots = 25.0;
        config_.maximum_tailwind_knots = 10.0;
        config_.maximum_sink_rate_fpm = 1000.0;
        config_.minimum_decision_height_ft = 0.0; // CAT IIIB/C
        config_.approach_speed_vref_offset = 5.0;
        config_.flare_height_ft = 50.0;
        config_.touchdown_zone_length_ft = 3000.0;
        config_.centerline_deviation_limit_ft = 30.0;
        config_.enable_autoland = true;
        config_.enable_rollout_guidance = true;
        config_.enable_automatic_braking = true;
        config_.guidance_update_rate = std::chrono::milliseconds(50);
        config_.safety_monitor_rate = std::chrono::milliseconds(100);
        
        // Create FCC and AFD
        fcc_ = std::make_shared<FlightControlComputer>(50.0);
        AircraftConfiguration aircraft_config;
        afd_ = std::make_shared<AutopilotFlightDirector>(aircraft_config);
        
        // Initialize systems
        fcc_->initialize();
        afd_->initialize();
        
        // Create autoland system
        autoland_ = std::make_unique<AutolandSystem>(config_, fcc_, afd_);
    }
    
    void TearDown() override {
        if (autoland_->getAutolandStatus() != AutolandPhase::DISABLED) {
            autoland_->disengageAutoland();
        }
    }
    
    RunwayApproachData createCATIIIRunway(CATIIICategory category) {
        RunwayApproachData runway;
        runway.runway_id = "27R";
        runway.runway_threshold = {51.4775, -0.4614, 80.0}; // LHR 27R
        runway.runway_heading = 270.0;
        runway.runway_elevation = 80.0;
        runway.runway_length = 12802.0;
        runway.runway_width = 164.0;
        runway.ils_frequency = "109.5";
        runway.localizer_frequency = "109.5";
        runway.glideslope_frequency = "335.0";
        runway.glideslope_angle = 3.0;
        runway.category = category;
        runway.autoland_certified = true;
        
        // Set decision height based on category
        switch (category) {
            case CATIIICategory::CAT_I:
                runway.decision_height = 200.0;
                runway.minimum_visibility = 1800.0;
                break;
            case CATIIICategory::CAT_II:
                runway.decision_height = 100.0;
                runway.minimum_visibility = 1200.0;
                break;
            case CATIIICategory::CAT_IIIA:
                runway.decision_height = 50.0;
                runway.minimum_visibility = 700.0;
                break;
            case CATIIICategory::CAT_IIIB:
                runway.decision_height = 0.0;
                runway.minimum_visibility = 150.0;
                break;
            case CATIIICategory::CAT_IIIC:
                runway.decision_height = 0.0;
                runway.minimum_visibility = 0.0;
                break;
        }
        
        return runway;
    }
    
    AircraftState createApproachState(double altitude, double distance_nm) {
        AircraftState state;
        state.altitude_ft = altitude;
        state.radio_altitude = altitude - 80.0; // Runway elevation
        state.airspeed_kts = 140.0;
        state.groundspeed = 135.0; // 5kt headwind
        state.vertical_speed_fpm = -700.0;
        state.latitude_deg = 51.4775 + (distance_nm * 0.016); // Approximate
        state.longitude_deg = -0.4614;
        state.heading_deg = 270.0;
        state.pitch_deg = -2.5;
        state.roll_deg = 0.0;
        state.weight_on_wheels = false;
        state.on_ground = false;
        state.wind_speed = 15.0;
        state.wind_direction = 250.0;
        state.crosswind_component = 5.2; // ~20° off runway heading
        return state;
    }
    
    ILSSignalData createILSData(bool degraded = false) {
        ILSSignalData ils;
        ils.localizer_deviation = degraded ? 0.0 : -0.05;
        ils.glideslope_deviation = degraded ? 0.0 : 0.1;
        ils.localizer_signal_strength = degraded ? 0.05 : 0.95;
        ils.glideslope_signal_strength = degraded ? 0.05 : 0.92;
        ils.localizer_valid = !degraded;
        ils.glideslope_valid = !degraded;
        ils.ils_critical_area_clear = true;
        ils.course_deviation_indicator = ils.localizer_deviation * 2.5;
        ils.vertical_deviation_indicator = ils.glideslope_deviation * 2.5;
        ils.last_update = std::chrono::steady_clock::now();
        return ils;
    }
    
    WeatherData createLowVisibilityWeather(double visibility_m) {
        WeatherData weather;
        weather.wind_speed = 12.0;
        weather.wind_direction = 250.0;
        weather.crosswind_component = 5.2;
        weather.tailwind_component = -10.9; // Headwind
        weather.visibility = visibility_m;
        weather.runway_visual_range = visibility_m;
        weather.runway_contamination = 0.0; // Dry
        weather.temperature_celsius = 10.0;
        weather.pressure_hpa = 1013.0;
        return weather;
    }
    
    AutolandConfiguration config_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<AutolandSystem> autoland_;
};

// Test CAT IIIB autoland in zero visibility
TEST_F(AutolandCATIIITest, CATIIIBZeroVisibility) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createCATIIIRunway(CATIIICategory::CAT_IIIB);
    AircraftState state = createApproachState(2000.0, 6.0);
    WeatherData weather = createLowVisibilityWeather(75.0); // 75m RVR
    ILSSignalData ils = createILSData();
    GPSApproachData gps;
    gps.lateral_guidance_valid = true;
    gps.vertical_guidance_valid = true;
    gps.approach_active = true;
    
    // Verify autoland capability in low visibility
    EXPECT_TRUE(autoland_->validateAutolandCapability(runway, state, weather));
    
    // Engage autoland
    EXPECT_EQ(autoland_->engageAutoland(runway, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Update through approach
    for (int i = 0; i < 50; i++) {
        EXPECT_EQ(autoland_->update(state, weather, ils, gps), StatusCode::SUCCESS);
        
        // Simulate descent
        state.altitude_ft -= 40.0;
        state.radio_altitude = state.altitude_ft - 80.0;
        
        // Check phase transitions
        AutolandPhase phase = autoland_->getAutolandStatus();
        if (state.radio_altitude < 100.0) {
            EXPECT_TRUE(phase == AutolandPhase::FLARE || 
                       phase == AutolandPhase::TOUCHDOWN ||
                       phase == AutolandPhase::ROLLOUT);
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    // Verify performance
    auto metrics = autoland_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.performance_acceptable);
    EXPECT_LT(metrics.lateral_tracking_error, 10.0); // Within 10m
    EXPECT_LT(metrics.touchdown_rate, 400.0); // Soft touchdown
}

// Test ILS signal degradation handling
TEST_F(AutolandCATIIITest, ILSDegradationHandling) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createCATIIIRunway(CATIIICategory::CAT_IIIA);
    EXPECT_EQ(autoland_->engageAutoland(runway, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    AircraftState state = createApproachState(200.0, 0.5);
    WeatherData weather = createLowVisibilityWeather(600.0);
    ILSSignalData ils = createILSData();
    GPSApproachData gps;
    gps.lateral_guidance_valid = true;
    gps.vertical_guidance_valid = true;
    
    // Normal operation
    EXPECT_EQ(autoland_->update(state, weather, ils, gps), StatusCode::SUCCESS);
    
    // Degrade ILS during flare
    state.radio_altitude = 45.0;
    ils = createILSData(true); // Degraded
    
    // System should continue with inertial guidance
    EXPECT_EQ(autoland_->update(state, weather, ils, gps), StatusCode::SUCCESS);
    
    // Should still be in flare phase
    EXPECT_EQ(autoland_->getAutolandStatus(), AutolandPhase::FLARE);
    
    // Safety monitor should note degradation
    auto safety = autoland_->getSafetyStatus();
    EXPECT_FALSE(safety.ils_signal_quality_acceptable);
}

// Test rollout guidance with centerline tracking
TEST_F(AutolandCATIIITest, RolloutCenterlineTracking) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createCATIIIRunway(CATIIICategory::CAT_IIIB);
    EXPECT_EQ(autoland_->engageAutoland(runway, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Start in touchdown phase
    AircraftState state;
    state.altitude_ft = 80.0; // On runway
    state.radio_altitude = 0.0;
    state.airspeed_kts = 120.0;
    state.groundspeed = 120.0;
    state.weight_on_wheels = true;
    state.on_ground = true;
    state.heading_deg = 271.0; // Slightly off centerline
    
    WeatherData weather = createLowVisibilityWeather(150.0);
    
    ILSSignalData ils = createILSData();
    ils.localizer_deviation = 0.5; // Right of centerline
    
    GPSApproachData gps;
    gps.lateral_guidance_valid = true;
    
    // Force rollout phase
    autoland_->update(state, weather, ils, gps);
    
    // Verify rollout guidance is active
    EXPECT_EQ(autoland_->getAutolandStatus(), AutolandPhase::ROLLOUT);
    
    // Check that steering commands are generated
    auto commands = fcc_->getControlCommands();
    EXPECT_NE(commands.rudder_command, 0.0); // Should be steering
    
    // Verify automatic braking is engaged
    // Note: This would be checked through FCC interface
}

// Test automatic braking during rollout
TEST_F(AutolandCATIIITest, AutomaticBraking) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createCATIIIRunway(CATIIICategory::CAT_IIIC);
    EXPECT_EQ(autoland_->engageAutoland(runway, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Touchdown state
    AircraftState state;
    state.altitude_ft = 80.0;
    state.radio_altitude = 0.0;
    state.airspeed_kts = 130.0;
    state.groundspeed = 130.0;
    state.weight_on_wheels = true;
    state.on_ground = true;
    state.longitudinal_acceleration = 0.0;
    
    WeatherData weather = createLowVisibilityWeather(0.0); // Zero visibility
    ILSSignalData ils = createILSData();
    GPSApproachData gps;
    
    // Simulate rollout with deceleration
    for (int i = 0; i < 30; i++) {
        autoland_->update(state, weather, ils, gps);
        
        // Simulate braking effect
        state.groundspeed -= 2.0;
        state.airspeed_kts = state.groundspeed;
        state.longitudinal_acceleration = -5.0; // Deceleration
        
        if (state.groundspeed < 5.0) {
            break;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // Should complete autoland when stopped
    EXPECT_EQ(autoland_->getAutolandStatus(), AutolandPhase::COMPLETE);
}

// Test wind compensation during approach
TEST_F(AutolandCATIIITest, WindCompensation) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createCATIIIRunway(CATIIICategory::CAT_IIIA);
    EXPECT_EQ(autoland_->engageAutoland(runway, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Strong crosswind conditions
    AircraftState state = createApproachState(500.0, 1.5);
    state.wind_speed = 25.0;
    state.crosswind_component = 20.0; // Near limit
    
    WeatherData weather = createLowVisibilityWeather(700.0);
    weather.crosswind_component = 20.0;
    weather.wind_speed = 25.0;
    
    ILSSignalData ils = createILSData();
    GPSApproachData gps;
    gps.lateral_guidance_valid = true;
    gps.vertical_guidance_valid = true;
    
    // Update and check compensation
    EXPECT_EQ(autoland_->update(state, weather, ils, gps), StatusCode::SUCCESS);
    
    // Verify approach speed is adjusted for wind
    auto metrics = autoland_->getPerformanceMetrics();
    EXPECT_GT(metrics.approach_speed_deviation, 0.0); // Should have wind additive
    
    // Safety monitor should note high crosswind
    auto safety = autoland_->getSafetyStatus();
    EXPECT_TRUE(safety.wind_within_limits); // Still within CAT III limits
    EXPECT_FALSE(safety.active_cautions.empty()); // But should have caution
}

// Test abort capability
TEST_F(AutolandCATIIITest, AutolandAbort) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createCATIIIRunway(CATIIICategory::CAT_IIIB);
    EXPECT_EQ(autoland_->engageAutoland(runway, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    AircraftState state = createApproachState(300.0, 1.0);
    WeatherData weather = createLowVisibilityWeather(150.0);
    
    // Create unsafe condition - excessive crosswind
    weather.crosswind_component = 30.0; // Exceeds limit
    
    ILSSignalData ils = createILSData();
    GPSApproachData gps;
    
    // Update with unsafe conditions
    EXPECT_EQ(autoland_->update(state, weather, ils, gps), StatusCode::SUCCESS);
    
    // Safety monitor should require abort
    auto safety = autoland_->getSafetyStatus();
    EXPECT_EQ(safety.safety_status, AutolandSafetyStatus::ABORT_REQUIRED);
    
    // Execute abort
    EXPECT_EQ(autoland_->executeAbort("Crosswind exceeds limits"), StatusCode::SUCCESS);
    EXPECT_EQ(autoland_->getAutolandStatus(), AutolandPhase::ABORT);
}

// Test certification evidence generation
TEST_F(AutolandCATIIITest, CertificationEvidence) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createCATIIIRunway(CATIIICategory::CAT_IIIC);
    
    // Perform a complete autoland
    EXPECT_EQ(autoland_->engageAutoland(runway, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    // Simulate approach and landing
    AircraftState state = createApproachState(1000.0, 3.0);
    WeatherData weather = createLowVisibilityWeather(0.0);
    ILSSignalData ils = createILSData();
    GPSApproachData gps;
    gps.lateral_guidance_valid = true;
    gps.vertical_guidance_valid = true;
    
    // Run through complete approach
    while (state.radio_altitude > 0 || state.groundspeed > 5.0) {
        autoland_->update(state, weather, ils, gps);
        
        if (state.radio_altitude > 0) {
            state.altitude_ft -= 20.0;
            state.radio_altitude = std::max(0.0, state.altitude_ft - 80.0);
        } else {
            state.groundspeed = std::max(0.0, state.groundspeed - 3.0);
            state.weight_on_wheels = true;
            state.on_ground = true;
        }
    }
    
    // Generate certification evidence
    auto evidence = autoland_->generateCertificationEvidence();
    
    EXPECT_FALSE(evidence.empty());
    EXPECT_TRUE(evidence.find("Autoland_Phases_Completed") != evidence.end());
    EXPECT_TRUE(evidence.find("Performance_Within_Limits") != evidence.end());
    EXPECT_TRUE(evidence.find("CAT_III_Compliance") != evidence.end());
}

// Test multiple approach categories
TEST_F(AutolandCATIIITest, MultipleCategories) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    std::vector<CATIIICategory> categories = {
        CATIIICategory::CAT_I,
        CATIIICategory::CAT_II,
        CATIIICategory::CAT_IIIA,
        CATIIICategory::CAT_IIIB,
        CATIIICategory::CAT_IIIC
    };
    
    for (auto category : categories) {
        RunwayApproachData runway = createCATIIIRunway(category);
        AircraftState state = createApproachState(1000.0, 3.0);
        
        // Set visibility based on category
        double visibility = 1800.0;
        switch (category) {
            case CATIIICategory::CAT_II:
                visibility = 1000.0;
                break;
            case CATIIICategory::CAT_IIIA:
                visibility = 600.0;
                break;
            case CATIIICategory::CAT_IIIB:
                visibility = 125.0;
                break;
            case CATIIICategory::CAT_IIIC:
                visibility = 0.0;
                break;
            default:
                break;
        }
        
        WeatherData weather = createLowVisibilityWeather(visibility);
        
        // Validate capability for each category
        EXPECT_TRUE(autoland_->validateAutolandCapability(runway, state, weather))
            << "Failed for category " << static_cast<int>(category);
        
        // Disengage between tests
        if (autoland_->getAutolandStatus() != AutolandPhase::DISABLED) {
            autoland_->disengageAutoland();
        }
    }
}

// Performance test - high frequency updates
TEST_F(AutolandCATIIITest, HighFrequencyUpdates) {
    ASSERT_EQ(autoland_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createCATIIIRunway(CATIIICategory::CAT_IIIB);
    EXPECT_EQ(autoland_->engageAutoland(runway, AutolandMode::AUTOLAND), StatusCode::SUCCESS);
    
    AircraftState state = createApproachState(500.0, 1.5);
    WeatherData weather = createLowVisibilityWeather(150.0);
    ILSSignalData ils = createILSData();
    GPSApproachData gps;
    gps.lateral_guidance_valid = true;
    gps.vertical_guidance_valid = true;
    
    // Run 1000 updates as fast as possible
    auto start = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < 1000; i++) {
        EXPECT_EQ(autoland_->update(state, weather, ils, gps), StatusCode::SUCCESS);
    }
    
    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    
    // Should handle 1000 updates quickly (target < 1 second)
    EXPECT_LT(duration.count(), 1000) << "Update performance too slow: " << duration.count() << "ms";
    
    // System should still be stable
    EXPECT_NE(autoland_->getAutolandStatus(), AutolandPhase::ABORT);
    auto metrics = autoland_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.performance_acceptable);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}