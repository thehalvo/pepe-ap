#include <gtest/gtest.h>
#include "emergency_descent_system.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include <thread>
#include <chrono>

using namespace ap;

class EmergencyDescentSystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test configuration
        config_.cabin_altitude_threshold_ft = 10000.0;
        config_.pressure_loss_rate_threshold_fpm = 2000.0;
        config_.pilot_inactivity_timeout_s = 300.0;
        config_.target_altitude_ft = 10000.0;
        config_.max_descent_rate_fpm = 6000.0;
        config_.emergency_descent_speed_kts = 250.0;
        config_.initial_turn_angle_deg = 45.0;
        config_.max_bank_angle_deg = 45.0;
        config_.terrain_clearance_ft = 2000.0;
        config_.level_off_altitude_buffer_ft = 500.0;
        config_.max_g_load = 2.5;
        config_.min_oxygen_altitude_ft = 14000.0;
        config_.auto_deploy_oxygen_masks = true;
        config_.auto_transponder_squawk = true;
        config_.auto_notify_atc = true;
        config_.enable_terrain_avoidance = true;
        config_.detection_delay_ms = std::chrono::milliseconds(1000);
        config_.response_time_ms = std::chrono::milliseconds(500);
        config_.status_update_rate_ms = std::chrono::milliseconds(100);
        
        // Create FCC and AFD
        fcc_ = std::make_shared<FlightControlComputer>(50.0);
        
        AircraftConfiguration aircraft_config;
        afd_ = std::make_shared<AutopilotFlightDirector>(aircraft_config);
        
        // Initialize systems
        fcc_->initialize();
        afd_->initialize();
        
        // Create emergency descent system
        system_ = std::make_unique<EmergencyDescentSystem>(config_, fcc_, afd_);
    }
    
    void TearDown() override {
        if (system_ && system_->isActive()) {
            system_->cancelEmergencyDescent();
        }
    }
    
    AircraftState createTestAircraftState(double altitude_ft, double airspeed_kts) {
        AircraftState state;
        state.altitude_ft = altitude_ft;
        state.airspeed_kts = airspeed_kts;
        state.vertical_speed_fpm = 0.0;
        state.radio_altitude = altitude_ft - 1000.0; // Assume 1000ft terrain
        state.latitude_deg = 40.0;
        state.longitude_deg = -74.0;
        state.heading_deg = 90.0;
        state.pitch_deg = 0.0;
        state.roll_deg = 0.0;
        state.wind_speed = 20.0;
        state.crosswind_component = 10.0;
        state.weight_on_wheels = false;
        state.on_ground = false;
        state.groundspeed = airspeed_kts;
        state.longitudinal_acceleration = 0.0;
        return state;
    }
    
    CabinPressureMonitoring createNormalCabinPressure() {
        CabinPressureMonitoring cabin;
        cabin.cabin_altitude_ft = 8000.0;
        cabin.cabin_pressure_psi = 10.9;
        cabin.pressure_rate_of_change_fpm = 300.0;
        cabin.rapid_decompression_detected = false;
        cabin.pressure_within_limits = true;
        cabin.time_of_useful_consciousness_s = 300.0;
        cabin.last_update = std::chrono::steady_clock::now();
        return cabin;
    }
    
    CabinPressureMonitoring createRapidDecompression() {
        CabinPressureMonitoring cabin;
        cabin.cabin_altitude_ft = 25000.0;
        cabin.cabin_pressure_psi = 5.5;
        cabin.pressure_rate_of_change_fpm = 5000.0;
        cabin.rapid_decompression_detected = true;
        cabin.pressure_within_limits = false;
        cabin.time_of_useful_consciousness_s = 15.0;
        cabin.last_update = std::chrono::steady_clock::now();
        return cabin;
    }
    
    PilotMonitoring createActivePilot() {
        PilotMonitoring pilot;
        pilot.time_since_last_input_s = 5.0;
        pilot.pilot_responsive = true;
        pilot.autopilot_engaged = true;
        pilot.manual_override_detected = false;
        pilot.last_input_time = std::chrono::steady_clock::now();
        pilot.recent_inputs = {"HDG SEL", "ALT HOLD", "SPEED"};
        return pilot;
    }
    
    PilotMonitoring createIncapacitatedPilot() {
        PilotMonitoring pilot;
        pilot.time_since_last_input_s = 400.0; // Over timeout
        pilot.pilot_responsive = false;
        pilot.autopilot_engaged = false;
        pilot.manual_override_detected = false;
        pilot.last_input_time = std::chrono::steady_clock::now() - std::chrono::seconds(400);
        pilot.recent_inputs.clear();
        return pilot;
    }
    
    EmergencyDescentConfig config_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<EmergencyDescentSystem> system_;
};

// Test initialization
TEST_F(EmergencyDescentSystemTest, Initialization) {
    EXPECT_EQ(system_->initialize(), StatusCode::SUCCESS);
    EXPECT_FALSE(system_->isActive());
    EXPECT_EQ(system_->getCurrentPhase(), EmergencyDescentPhase::INACTIVE);
}

// Test cabin pressure loss detection
TEST_F(EmergencyDescentSystemTest, CabinPressureLossDetection) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    AircraftState state = createTestAircraftState(35000.0, 250.0);
    CabinPressureMonitoring cabin = createRapidDecompression();
    PilotMonitoring pilot = createActivePilot();
    
    // Update system - should trigger emergency descent
    EXPECT_EQ(system_->update(state, cabin, pilot), StatusCode::SUCCESS);
    
    // Give system time to process
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check that emergency descent was triggered
    EXPECT_TRUE(system_->isActive());
    EXPECT_EQ(system_->getStatus().trigger_reason, EmergencyDescentTrigger::CABIN_PRESSURE_LOSS);
}

// Test pilot incapacitation detection
TEST_F(EmergencyDescentSystemTest, PilotIncapacitationDetection) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    AircraftState state = createTestAircraftState(35000.0, 250.0);
    CabinPressureMonitoring cabin = createNormalCabinPressure();
    PilotMonitoring pilot = createIncapacitatedPilot();
    
    // Update system - should trigger emergency descent
    EXPECT_EQ(system_->update(state, cabin, pilot), StatusCode::SUCCESS);
    
    // Check that emergency descent was triggered
    EXPECT_TRUE(system_->isActive());
    EXPECT_EQ(system_->getStatus().trigger_reason, EmergencyDescentTrigger::PILOT_INCAPACITATION);
}

// Test manual activation
TEST_F(EmergencyDescentSystemTest, ManualActivation) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    // Manually trigger emergency descent
    EXPECT_EQ(system_->triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION), 
              StatusCode::SUCCESS);
    
    EXPECT_TRUE(system_->isActive());
    EXPECT_EQ(system_->getCurrentPhase(), EmergencyDescentPhase::INITIATING);
    
    EmergencyDescentStatus status = system_->getStatus();
    EXPECT_EQ(status.trigger_reason, EmergencyDescentTrigger::MANUAL_ACTIVATION);
    EXPECT_TRUE(status.descent_active);
}

// Test descent phase progression
TEST_F(EmergencyDescentSystemTest, DescentPhaseProgression) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    // Start emergency descent
    EXPECT_EQ(system_->triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION), 
              StatusCode::SUCCESS);
    
    // Simulate descent through phases
    AircraftState state = createTestAircraftState(35000.0, 250.0);
    CabinPressureMonitoring cabin = createNormalCabinPressure();
    PilotMonitoring pilot = createActivePilot();
    
    // Update multiple times to progress through phases
    for (int i = 0; i < 20; i++) {
        EXPECT_EQ(system_->update(state, cabin, pilot), StatusCode::SUCCESS);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        // Simulate descent
        state.altitude_ft -= 500.0;
        state.vertical_speed_fpm = -5000.0;
        
        // Check phase progression
        EmergencyDescentPhase phase = system_->getCurrentPhase();
        if (state.altitude_ft < 11000.0) {
            EXPECT_TRUE(phase == EmergencyDescentPhase::LEVELING || 
                       phase == EmergencyDescentPhase::STABILIZED);
            break;
        }
    }
}

// Test emergency descent cancellation
TEST_F(EmergencyDescentSystemTest, EmergencyDescentCancellation) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    // Start emergency descent
    EXPECT_EQ(system_->triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION), 
              StatusCode::SUCCESS);
    EXPECT_TRUE(system_->isActive());
    
    // Cancel emergency descent
    EXPECT_EQ(system_->cancelEmergencyDescent(true), StatusCode::SUCCESS);
    EXPECT_FALSE(system_->isActive());
    
    EmergencyDescentStatus status = system_->getStatus();
    EXPECT_FALSE(status.descent_active);
    EXPECT_TRUE(status.current_phase == EmergencyDescentPhase::RECOVERY || 
                status.current_phase == EmergencyDescentPhase::COMPLETE);
}

// Test trigger configuration
TEST_F(EmergencyDescentSystemTest, TriggerConfiguration) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    // Disable cabin pressure trigger
    EXPECT_EQ(system_->configureTrigger(EmergencyDescentTrigger::CABIN_PRESSURE_LOSS, false), 
              StatusCode::SUCCESS);
    
    // Try to trigger with cabin pressure loss - should not activate
    AircraftState state = createTestAircraftState(35000.0, 250.0);
    CabinPressureMonitoring cabin = createRapidDecompression();
    PilotMonitoring pilot = createActivePilot();
    
    EXPECT_EQ(system_->update(state, cabin, pilot), StatusCode::SUCCESS);
    EXPECT_FALSE(system_->isActive());
    
    // Re-enable and verify it works
    EXPECT_EQ(system_->configureTrigger(EmergencyDescentTrigger::CABIN_PRESSURE_LOSS, true), 
              StatusCode::SUCCESS);
    
    EXPECT_EQ(system_->update(state, cabin, pilot), StatusCode::SUCCESS);
    EXPECT_TRUE(system_->isActive());
}

// Test performance metrics
TEST_F(EmergencyDescentSystemTest, PerformanceMetrics) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    // Start emergency descent
    EXPECT_EQ(system_->triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION), 
              StatusCode::SUCCESS);
    
    // Simulate descent
    AircraftState state = createTestAircraftState(35000.0, 250.0);
    CabinPressureMonitoring cabin = createNormalCabinPressure();
    PilotMonitoring pilot = createActivePilot();
    
    // Update with high descent rate
    state.vertical_speed_fpm = -5500.0;
    state.roll_deg = 40.0;
    
    EXPECT_EQ(system_->update(state, cabin, pilot), StatusCode::SUCCESS);
    
    EmergencyDescentMetrics metrics = system_->getMetrics();
    EXPECT_GT(metrics.max_descent_rate_achieved_fpm, 5000.0);
    EXPECT_GT(metrics.max_bank_angle_used_deg, 35.0);
    EXPECT_TRUE(metrics.performance_within_limits);
}

// Test certification evidence generation
TEST_F(EmergencyDescentSystemTest, CertificationEvidence) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    auto evidence = system_->generateCertificationEvidence();
    
    EXPECT_FALSE(evidence.empty());
    EXPECT_EQ(evidence["DO-178C_DAL"], "A");
    EXPECT_EQ(evidence["ARP4754A_Compliance"], "Full");
    EXPECT_TRUE(evidence.find("Emergency_Response_Time") != evidence.end());
    EXPECT_TRUE(evidence.find("Terrain_Clearance") != evidence.end());
    EXPECT_TRUE(evidence.find("Max_Descent_Rate") != evidence.end());
}

// Test monitor functionality
TEST_F(EmergencyDescentSystemTest, EmergencyDescentMonitor) {
    EmergencyDescentMonitor monitor(config_);
    
    EXPECT_EQ(monitor.initialize(), StatusCode::SUCCESS);
    
    AircraftState state = createTestAircraftState(35000.0, 250.0);
    EmergencyDescentHealth health;
    health.overall_health = 0.95;
    health.subsystem_health["FCC"] = 1.0;
    health.subsystem_health["AFD"] = 1.0;
    
    EXPECT_EQ(monitor.updateMonitoring(state, health), StatusCode::SUCCESS);
    
    // Initially no emergency recommended
    EXPECT_FALSE(monitor.isEmergencyDescentRecommended());
    EXPECT_TRUE(monitor.getDetectedTriggers().empty());
    EXPECT_GT(monitor.getMonitoringConfidence(), 0.8);
}

// Test concurrent operations
TEST_F(EmergencyDescentSystemTest, ConcurrentOperations) {
    ASSERT_EQ(system_->initialize(), StatusCode::SUCCESS);
    
    std::atomic<bool> stop_flag(false);
    std::vector<std::thread> threads;
    
    // Thread 1: Continuous updates
    threads.emplace_back([this, &stop_flag]() {
        AircraftState state = createTestAircraftState(35000.0, 250.0);
        CabinPressureMonitoring cabin = createNormalCabinPressure();
        PilotMonitoring pilot = createActivePilot();
        
        while (!stop_flag) {
            system_->update(state, cabin, pilot);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });
    
    // Thread 2: Status queries
    threads.emplace_back([this, &stop_flag]() {
        while (!stop_flag) {
            system_->getStatus();
            system_->getMetrics();
            system_->isActive();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });
    
    // Let threads run
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    // Trigger emergency descent
    EXPECT_EQ(system_->triggerEmergencyDescent(EmergencyDescentTrigger::MANUAL_ACTIVATION), 
              StatusCode::SUCCESS);
    
    // Let it run with emergency active
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    // Stop threads
    stop_flag = true;
    for (auto& t : threads) {
        t.join();
    }
    
    // Verify system is still healthy
    EXPECT_TRUE(system_->isActive());
}

// Integration test with autoland system
class AutolandIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create autoland configuration
        autoland_config_.minimum_category = CATIIICategory::CAT_IIIB;
        autoland_config_.maximum_crosswind_knots = 25.0;
        autoland_config_.maximum_tailwind_knots = 10.0;
        autoland_config_.maximum_sink_rate_fpm = 1000.0;
        autoland_config_.minimum_decision_height_ft = 0.0;
        autoland_config_.approach_speed_vref_offset = 5.0;
        autoland_config_.flare_height_ft = 50.0;
        autoland_config_.touchdown_zone_length_ft = 3000.0;
        autoland_config_.centerline_deviation_limit_ft = 30.0;
        autoland_config_.enable_autoland = true;
        autoland_config_.enable_rollout_guidance = true;
        autoland_config_.enable_automatic_braking = true;
        autoland_config_.guidance_update_rate = std::chrono::milliseconds(50);
        autoland_config_.safety_monitor_rate = std::chrono::milliseconds(100);
        
        // Create FCC and AFD
        fcc_ = std::make_shared<FlightControlComputer>(50.0);
        AircraftConfiguration aircraft_config;
        afd_ = std::make_shared<AutopilotFlightDirector>(aircraft_config);
        
        // Initialize systems
        fcc_->initialize();
        afd_->initialize();
        
        // Create autoland system
        autoland_system_ = std::make_unique<AutolandSystem>(autoland_config_, fcc_, afd_);
    }
    
    RunwayApproachData createTestRunway() {
        RunwayApproachData runway;
        runway.runway_id = "09L";
        runway.runway_threshold = {40.6413, -73.7781, 13.0}; // JFK 09L
        runway.runway_heading = 93.0;
        runway.runway_elevation = 13.0;
        runway.runway_length = 14511.0;
        runway.runway_width = 200.0;
        runway.ils_frequency = "111.5";
        runway.localizer_frequency = "111.5";
        runway.glideslope_frequency = "332.8";
        runway.glideslope_angle = 3.0;
        runway.decision_height = 0.0;
        runway.minimum_visibility = 0.0;
        runway.category = CATIIICategory::CAT_IIIC;
        runway.autoland_certified = true;
        return runway;
    }
    
    AutolandConfiguration autoland_config_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<AutolandSystem> autoland_system_;
};

TEST_F(AutolandIntegrationTest, CATIIIAutolandOperation) {
    ASSERT_EQ(autoland_system_->initialize(), StatusCode::SUCCESS);
    
    RunwayApproachData runway = createTestRunway();
    
    // Engage autoland
    EXPECT_EQ(autoland_system_->engageAutoland(runway, AutolandMode::AUTOLAND), 
              StatusCode::SUCCESS);
    
    // Create test conditions
    AircraftState state;
    state.altitude_ft = 2000.0;
    state.airspeed_kts = 140.0;
    state.radio_altitude = 1987.0;
    state.latitude_deg = 40.65;
    state.longitude_deg = -73.75;
    
    WeatherData weather;
    weather.wind_speed = 15.0;
    weather.wind_direction = 270.0;
    weather.crosswind_component = 12.0;
    weather.tailwind_component = 3.0;
    weather.visibility = 200.0; // CAT IIIB conditions
    weather.runway_visual_range = 150.0;
    
    ILSSignalData ils;
    ils.localizer_deviation = 0.1;
    ils.glideslope_deviation = -0.2;
    ils.localizer_signal_strength = 0.95;
    ils.glideslope_signal_strength = 0.92;
    ils.localizer_valid = true;
    ils.glideslope_valid = true;
    ils.ils_critical_area_clear = true;
    
    GPSApproachData gps;
    gps.lateral_deviation = 5.0;
    gps.vertical_deviation = -10.0;
    gps.distance_to_threshold = 5000.0;
    gps.approach_course = 93.0;
    gps.vertical_angle = 3.0;
    gps.lateral_guidance_valid = true;
    gps.vertical_guidance_valid = true;
    gps.approach_active = true;
    
    // Update autoland system
    EXPECT_EQ(autoland_system_->update(state, weather, ils, gps), StatusCode::SUCCESS);
    
    // Verify autoland is active
    EXPECT_NE(autoland_system_->getAutolandStatus(), AutolandPhase::DISABLED);
    
    // Check performance metrics
    auto metrics = autoland_system_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.performance_acceptable);
    
    // Check safety status
    auto safety = autoland_system_->getSafetyStatus();
    EXPECT_TRUE(safety.wind_within_limits);
    EXPECT_TRUE(safety.ils_signal_quality_acceptable);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}