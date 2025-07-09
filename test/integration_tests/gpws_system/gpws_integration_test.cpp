/*
 * GPWS System Integration Tests
 * 
 * Integration test suite for Ground Proximity Warning System
 * testing end-to-end functionality with real sensor interfaces
 * and navigation database integration.
 * 
 * DO-178C DAL B compliance validation through integration testing.
 * 
 * @file gpws_integration_test.cpp
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <vector>

#include "gpws_system.h"
#include "taws_integration.h"
#include "sensor_interface.h"
#include "navigation_database.h"
#include "warning_system.h"
#include "certification_test_framework.h"

using namespace autopilot::gpws;
using namespace testing;

/**
 * @brief GPWS Integration Test Fixture
 * 
 * Integration test fixture with real system components
 * for end-to-end GPWS system validation.
 */
class GPWSIntegrationTest : public Test {
protected:
    void SetUp() override {
        // Create real system components
        sensor_interface_ = std::make_shared<SensorInterface>();
        nav_database_ = std::make_shared<NavigationDatabaseManager>();
        warning_system_ = std::make_shared<WarningSystem>();
        
        // Initialize components
        ASSERT_EQ(sensor_interface_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(nav_database_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(warning_system_->initialize(), StatusCode::SUCCESS);
        
        // Create GPWS configuration
        config_ = GPWSConfiguration();
        config_.system_enabled = true;
        config_.update_rate_hz = 50;
        
        // Setup test aircraft state
        setupTestAircraftState();
        
        // Create alert callback handler
        alert_callback_invoked_ = false;
        last_alert_received_ = GPWSAlert();
    }
    
    void TearDown() override {
        if (gpws_system_) {
            gpws_system_->setSystemEnabled(false);
        }
        gpws_system_.reset();
        taws_integration_.reset();
    }
    
    void setupTestAircraftState() {
        test_state_.position = Position(37.7749, -122.4194);  // San Francisco
        test_state_.pressure_altitude = 2000;
        test_state_.radio_altitude = 1000;
        test_state_.track_angle = 90;
        test_state_.ground_speed = 150;
        test_state_.indicated_airspeed = 140;
        test_state_.pitch_angle = 0;
        test_state_.roll_angle = 0;
        test_state_.heading = 90;
        test_state_.vertical_speed = 0;
        test_state_.radio_altitude_rate = 0;
        test_state_.flight_phase = FlightPhase::CRUISE;
        test_state_.gear_down = false;
        test_state_.flaps_extended = false;
        test_state_.glideslope_deviation = 0;
        test_state_.loc_deviation_valid = false;
        test_state_.glideslope_valid = false;
        test_state_.autopilot_engaged = true;
        test_state_.flight_director_engaged = true;
        test_state_.timestamp = std::chrono::steady_clock::now();
    }
    
    void createGPWSSystem() {
        gpws_system_ = GPWSSystemFactory::create(
            config_,
            sensor_interface_,
            nav_database_,
            warning_system_
        );
        ASSERT_NE(gpws_system_, nullptr);
        ASSERT_TRUE(gpws_system_->isSystemOperational());
    }
    
    void createTAWSIntegration() {
        auto taws_system = TAWSFactory::createPlaceholder();
        ASSERT_NE(taws_system, nullptr);
        
        taws_integration_ = TAWSFactory::createIntegrationManager(
            gpws_system_,
            std::move(taws_system)
        );
        ASSERT_NE(taws_integration_, nullptr);
    }
    
    void setupAlertCallback() {
        gpws_system_->setAlertCallback([this](const GPWSAlert& alert) {
            alert_callback_invoked_ = true;
            last_alert_received_ = alert;
        });
    }
    
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::shared_ptr<WarningSystem> warning_system_;
    GPWSConfiguration config_;
    AircraftState test_state_;
    std::unique_ptr<GPWSSystem> gpws_system_;
    std::unique_ptr<TAWSIntegrationManager> taws_integration_;
    
    bool alert_callback_invoked_;
    GPWSAlert last_alert_received_;
};

/**
 * @brief DO-178C Integration Test: GPWS-INT-001
 * Test complete GPWS system initialization and operation
 */
TEST_F(GPWSIntegrationTest, CompleteSystemInitializationAndOperation) {
    createGPWSSystem();
    
    // Verify system is operational
    EXPECT_TRUE(gpws_system_->isSystemOperational());
    
    // Test system status
    std::string status = gpws_system_->getSystemStatus();
    EXPECT_FALSE(status.empty());
    EXPECT_NE(status.find("Operational: Yes"), std::string::npos);
    
    // Test system update
    GPWSStatusCode result = gpws_system_->update(test_state_);
    EXPECT_EQ(result, GPWSStatusCode::SUCCESS);
    
    // Test performance metrics
    std::string metrics = gpws_system_->getPerformanceMetrics();
    EXPECT_FALSE(metrics.empty());
    EXPECT_NE(metrics.find("Update Count"), std::string::npos);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-002
 * Test GPWS system with sensor interface integration
 */
TEST_F(GPWSIntegrationTest, SensorInterfaceIntegration) {
    createGPWSSystem();
    
    // Add radio altimeter sensor
    auto radio_alt_sensor = std::make_unique<RadioAltimeterSensor>();
    ASSERT_EQ(sensor_interface_->addRadioAltimeterSensor(std::move(radio_alt_sensor)), 
              StatusCode::SUCCESS);
    
    // Test sensor data retrieval
    SensorData sensor_data = sensor_interface_->getSensorData();
    EXPECT_TRUE(sensor_data.isValid());
    
    // Update GPWS with sensor data
    test_state_.radio_altitude = sensor_data.radio_altitude;
    test_state_.vertical_speed = sensor_data.vertical_speed;
    
    GPWSStatusCode result = gpws_system_->update(test_state_);
    EXPECT_EQ(result, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-003
 * Test GPWS system with navigation database integration
 */
TEST_F(GPWSIntegrationTest, NavigationDatabaseIntegration) {
    createGPWSSystem();
    
    // Test terrain elevation query
    Feet terrain_elevation;
    StatusCode status = nav_database_->getTerrainElevation(test_state_.position, terrain_elevation);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_GT(terrain_elevation, 0);
    
    // Test terrain threat assessment
    std::vector<TerrainAlert> terrain_alerts;
    status = nav_database_->assessTerrainThreats(
        test_state_.position,
        test_state_.pressure_altitude,
        test_state_.track_angle,
        test_state_.ground_speed,
        terrain_alerts
    );
    EXPECT_EQ(status, StatusCode::SUCCESS);
    
    // Update GPWS system
    GPWSStatusCode result = gpws_system_->update(test_state_);
    EXPECT_EQ(result, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-004
 * Test GPWS system with warning system integration
 */
TEST_F(GPWSIntegrationTest, WarningSystemIntegration) {
    createGPWSSystem();
    setupAlertCallback();
    
    // Setup conditions for Mode 1 alert
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;  // Excessive descent rate
    
    // Process state to trigger alert
    GPWSStatusCode result = gpws_system_->update(test_state_);
    EXPECT_EQ(result, GPWSStatusCode::SUCCESS);
    
    // Verify alert callback was invoked
    EXPECT_TRUE(alert_callback_invoked_);
    EXPECT_EQ(last_alert_received_.mode, GPWSMode::MODE_1);
    
    // Verify warning system received alert
    std::vector<std::string> active_warnings;
    StatusCode status = warning_system_->getActiveWarnings(active_warnings);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_GT(active_warnings.size(), 0);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-005
 * Test GPWS system end-to-end alert generation
 */
TEST_F(GPWSIntegrationTest, EndToEndAlertGeneration) {
    createGPWSSystem();
    
    // Test Mode 1 - Excessive descent rate
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;
    
    gpws_system_->update(test_state_);
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = gpws_system_->getActiveAlerts(alerts);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    bool mode1_alert_found = false;
    for (const auto& alert : alerts) {
        if (alert.mode == GPWSMode::MODE_1) {
            mode1_alert_found = true;
            EXPECT_EQ(alert.severity, AlertSeverity::WARNING);
            EXPECT_EQ(alert.message, "EXCESSIVE DESCENT RATE");
            EXPECT_EQ(alert.aural_message, "SINK RATE, SINK RATE");
        }
    }
    EXPECT_TRUE(mode1_alert_found);
    
    // Test Mode 6 - Altitude callouts
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -800;  // Normal descent
    
    gpws_system_->update(test_state_);
    
    alerts.clear();
    status = gpws_system_->getActiveAlerts(alerts);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    bool mode6_alert_found = false;
    for (const auto& alert : alerts) {
        if (alert.mode == GPWSMode::MODE_6) {
            mode6_alert_found = true;
            EXPECT_EQ(alert.severity, AlertSeverity::ADVISORY);
            EXPECT_EQ(alert.message, "500 FEET");
        }
    }
    EXPECT_TRUE(mode6_alert_found);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-006
 * Test GPWS system with TAWS integration
 */
TEST_F(GPWSIntegrationTest, TAWSIntegration) {
    createGPWSSystem();
    createTAWSIntegration();
    
    // Enable TAWS integration
    GPWSStatusCode status = taws_integration_->setTAWSEnabled(true);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_TRUE(taws_integration_->isTAWSEnabled());
    
    // Test integrated system update
    status = taws_integration_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    // Test consolidated alerts
    std::vector<GPWSAlert> gpws_alerts;
    std::vector<TAWSAlert> taws_alerts;
    status = taws_integration_->getConsolidatedAlerts(gpws_alerts, taws_alerts);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    // Test integration status
    std::string integration_status = taws_integration_->getIntegrationStatus();
    EXPECT_FALSE(integration_status.empty());
    EXPECT_NE(integration_status.find("TAWS Enabled: Yes"), std::string::npos);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-007
 * Test GPWS system timing compliance under load
 */
TEST_F(GPWSIntegrationTest, TimingComplianceUnderLoad) {
    createGPWSSystem();
    
    const int num_iterations = 100;
    std::vector<std::chrono::microseconds> processing_times;
    
    for (int i = 0; i < num_iterations; ++i) {
        auto start = std::chrono::high_resolution_clock::now();
        
        // Update aircraft state
        test_state_.timestamp = std::chrono::steady_clock::now();
        test_state_.radio_altitude = 1000 + (i * 10);  // Varying altitude
        test_state_.vertical_speed = -500 - (i * 5);   // Varying descent rate
        
        GPWSStatusCode status = gpws_system_->update(test_state_);
        EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
        
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        processing_times.push_back(duration);
    }
    
    // Verify timing compliance
    auto max_allowed_time = std::chrono::duration_cast<std::chrono::microseconds>(
        config_.processing_cycle_time);
    
    for (const auto& time : processing_times) {
        EXPECT_LT(time.count(), max_allowed_time.count());
    }
    
    // Calculate statistics
    auto max_time = *std::max_element(processing_times.begin(), processing_times.end());
    auto min_time = *std::min_element(processing_times.begin(), processing_times.end());
    auto avg_time = std::accumulate(processing_times.begin(), processing_times.end(), 
                                   std::chrono::microseconds(0)) / processing_times.size();
    
    std::cout << "Timing Statistics:" << std::endl;
    std::cout << "  Min Time: " << min_time.count() << " µs" << std::endl;
    std::cout << "  Max Time: " << max_time.count() << " µs" << std::endl;
    std::cout << "  Avg Time: " << avg_time.count() << " µs" << std::endl;
    std::cout << "  Max Allowed: " << max_allowed_time.count() << " µs" << std::endl;
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-008
 * Test GPWS system built-in tests integration
 */
TEST_F(GPWSIntegrationTest, BuiltInTestsIntegration) {
    createGPWSSystem();
    
    // Test individual component BITs
    EXPECT_TRUE(sensor_interface_->runBuiltInTests());
    EXPECT_EQ(nav_database_->runBuiltInTests(), StatusCode::SUCCESS);
    EXPECT_EQ(warning_system_->runBuiltInTests(), StatusCode::SUCCESS);
    
    // Test integrated GPWS system BIT
    GPWSStatusCode status = gpws_system_->runBuiltInTests();
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-009
 * Test GPWS system fault tolerance
 */
TEST_F(GPWSIntegrationTest, FaultToleranceIntegration) {
    createGPWSSystem();
    
    // Test sensor fault handling
    test_state_.radio_altitude = -100;  // Invalid altitude
    GPWSStatusCode status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SENSOR_FAULT);
    
    // System should remain operational after fault
    EXPECT_TRUE(gpws_system_->isSystemOperational());
    
    // Test recovery with valid data
    test_state_.radio_altitude = 1000;  // Valid altitude
    status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-010
 * Test GPWS system configuration management
 */
TEST_F(GPWSIntegrationTest, ConfigurationManagementIntegration) {
    createGPWSSystem();
    
    // Test configuration update
    GPWSConfiguration new_config = config_;
    new_config.mode1_enabled = false;
    new_config.mode2_enabled = false;
    new_config.update_rate_hz = 40;
    
    GPWSStatusCode status = gpws_system_->updateConfiguration(new_config);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    // Verify configuration was applied
    const GPWSConfiguration& current_config = gpws_system_->getConfiguration();
    EXPECT_FALSE(current_config.mode1_enabled);
    EXPECT_FALSE(current_config.mode2_enabled);
    EXPECT_EQ(current_config.update_rate_hz, 40);
    
    // Test system operation with new configuration
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;  // Should not trigger Mode 1 (disabled)
    
    status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    std::vector<GPWSAlert> alerts;
    status = gpws_system_->getActiveAlerts(alerts);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    // Verify Mode 1 alert was not generated
    bool mode1_alert_found = false;
    for (const auto& alert : alerts) {
        if (alert.mode == GPWSMode::MODE_1) {
            mode1_alert_found = true;
        }
    }
    EXPECT_FALSE(mode1_alert_found);
}

/**
 * @brief DO-178C Integration Test: GPWS-INT-011
 * Test GPWS system performance under continuous operation
 */
TEST_F(GPWSIntegrationTest, ContinuousOperationPerformance) {
    createGPWSSystem();
    
    // Run continuous operation test
    const int duration_seconds = 10;
    const int update_rate_hz = 50;
    const int total_updates = duration_seconds * update_rate_hz;
    
    auto start_time = std::chrono::steady_clock::now();
    int successful_updates = 0;
    
    for (int i = 0; i < total_updates; ++i) {
        // Simulate time progression
        auto current_time = start_time + std::chrono::milliseconds(i * 20);
        test_state_.timestamp = current_time;
        
        // Vary aircraft state
        test_state_.radio_altitude = 1000 + (i % 100);
        test_state_.vertical_speed = -500 - (i % 50);
        
        GPWSStatusCode status = gpws_system_->update(test_state_);
        if (status == GPWSStatusCode::SUCCESS) {
            successful_updates++;
        }
        
        // Sleep to maintain update rate
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto actual_duration = std::chrono::duration_cast<std::chrono::seconds>(end_time - start_time);
    
    // Verify performance
    EXPECT_GT(successful_updates, total_updates * 0.99);  // 99% success rate
    EXPECT_LE(actual_duration.count(), duration_seconds + 1);  // Within 1 second tolerance
    
    // Verify system is still operational
    EXPECT_TRUE(gpws_system_->isSystemOperational());
    
    // Check performance metrics
    std::string metrics = gpws_system_->getPerformanceMetrics();
    EXPECT_FALSE(metrics.empty());
    EXPECT_NE(metrics.find("Update Count"), std::string::npos);
}

/**
 * @brief Main integration test execution
 */
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}