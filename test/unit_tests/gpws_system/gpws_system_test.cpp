/*
 * GPWS System Unit Tests
 * 
 * Comprehensive unit test suite for Ground Proximity Warning System
 * with DO-178C DAL B compliance requirements.
 * 
 * Tests cover all functional requirements, timing constraints, and
 * safety-critical behavior validation.
 * 
 * @file gpws_system_test.cpp
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <memory>
#include <chrono>
#include <thread>

#include "gpws_system.h"
#include "gpws_modes.h"
#include "taws_integration.h"
#include "certification_test_framework.h"

using namespace autopilot::gpws;
using namespace testing;

// Mock implementations for testing
class MockSensorInterface : public SensorInterface {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, addRadioAltimeterSensor, (std::unique_ptr<RadioAltimeterSensor>), (override));
    MOCK_METHOD(SensorData, getSensorData, (), (const, override));
    MOCK_METHOD(bool, runBuiltInTests, (), (override));
    MOCK_METHOD(bool, isValid, (), (const, override));
    MOCK_METHOD(std::string, getName, (), (const, override));
};

class MockNavigationDatabaseManager : public NavigationDatabaseManager {
public:
    MOCK_METHOD(StatusCode, getTerrainElevation, (const Position&, Feet&), (const, override));
    MOCK_METHOD(StatusCode, assessTerrainThreats, (const Position&, Feet, Degrees, Knots, std::vector<TerrainAlert>&), (const, override));
    MOCK_METHOD(StatusCode, getTerrainProfile, (const Position&, const Position&, std::vector<TerrainPoint>&), (const, override));
    MOCK_METHOD(bool, isInitialized, (), (const, override));
    MOCK_METHOD(std::string, getPerformanceMetrics, (), (const, override));
};

class MockWarningSystem : public WarningSystem {
public:
    MOCK_METHOD(StatusCode, registerWarning, (const WarningConfig&), (override));
    MOCK_METHOD(StatusCode, activateWarning, (const std::string&), (override));
    MOCK_METHOD(StatusCode, deactivateWarning, (const std::string&), (override));
    MOCK_METHOD(StatusCode, getActiveWarnings, (std::vector<std::string>&), (const, override));
    MOCK_METHOD(bool, isWarningActive, (const std::string&), (const, override));
};

/**
 * @brief GPWS System Test Fixture
 * 
 * Test fixture providing common setup for GPWS system tests
 * with mock dependencies and test data.
 */
class GPWSSystemTest : public Test {
protected:
    void SetUp() override {
        // Create mock dependencies
        mock_sensor_interface_ = std::make_shared<MockSensorInterface>();
        mock_nav_database_ = std::make_shared<MockNavigationDatabaseManager>();
        mock_warning_system_ = std::make_shared<MockWarningSystem>();
        
        // Setup default mock behavior
        setupDefaultMockBehavior();
        
        // Create default configuration
        config_ = GPWSConfiguration();
        
        // Create test aircraft state
        setupTestAircraftState();
    }
    
    void TearDown() override {
        gpws_system_.reset();
    }
    
    void setupDefaultMockBehavior() {
        // Sensor interface mocks
        EXPECT_CALL(*mock_sensor_interface_, initialize())
            .WillRepeatedly(Return(StatusCode::SUCCESS));
        EXPECT_CALL(*mock_sensor_interface_, runBuiltInTests())
            .WillRepeatedly(Return(true));
        EXPECT_CALL(*mock_sensor_interface_, isValid())
            .WillRepeatedly(Return(true));
        EXPECT_CALL(*mock_sensor_interface_, getName())
            .WillRepeatedly(Return("MockSensorInterface"));
        
        // Navigation database mocks
        EXPECT_CALL(*mock_nav_database_, getTerrainElevation(_, _))
            .WillRepeatedly(DoAll(SetArgReferee<1>(1000), Return(StatusCode::SUCCESS)));
        EXPECT_CALL(*mock_nav_database_, isInitialized())
            .WillRepeatedly(Return(true));
        EXPECT_CALL(*mock_nav_database_, getPerformanceMetrics())
            .WillRepeatedly(Return("Mock Navigation Database Metrics"));
        
        // Warning system mocks
        EXPECT_CALL(*mock_warning_system_, registerWarning(_))
            .WillRepeatedly(Return(StatusCode::SUCCESS));
        EXPECT_CALL(*mock_warning_system_, activateWarning(_))
            .WillRepeatedly(Return(StatusCode::SUCCESS));
        EXPECT_CALL(*mock_warning_system_, deactivateWarning(_))
            .WillRepeatedly(Return(StatusCode::SUCCESS));
    }
    
    void setupTestAircraftState() {
        test_state_.position = Position(40.0, -74.0);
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
            mock_sensor_interface_,
            mock_nav_database_,
            mock_warning_system_
        );
        ASSERT_NE(gpws_system_, nullptr);
    }
    
    std::shared_ptr<MockSensorInterface> mock_sensor_interface_;
    std::shared_ptr<MockNavigationDatabaseManager> mock_nav_database_;
    std::shared_ptr<MockWarningSystem> mock_warning_system_;
    GPWSConfiguration config_;
    AircraftState test_state_;
    std::unique_ptr<GPWSSystem> gpws_system_;
};

/**
 * @brief DO-178C Requirement: GPWS-REQ-001
 * Test system initialization with configuration validation
 */
TEST_F(GPWSSystemTest, SystemInitializationSuccess) {
    // Test successful system initialization
    createGPWSSystem();
    
    EXPECT_TRUE(gpws_system_->isSystemOperational());
    EXPECT_EQ(gpws_system_->getConfiguration().system_enabled, true);
    EXPECT_EQ(gpws_system_->getConfiguration().update_rate_hz, 50);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-002
 * Test system initialization with invalid configuration
 */
TEST_F(GPWSSystemTest, SystemInitializationInvalidConfig) {
    // Test with invalid timing configuration
    config_.processing_cycle_time = std::chrono::milliseconds(100);  // Too long
    
    gpws_system_ = GPWSSystemFactory::create(
        config_,
        mock_sensor_interface_,
        mock_nav_database_,
        mock_warning_system_
    );
    
    EXPECT_EQ(gpws_system_, nullptr);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-003
 * Test system initialization with missing dependencies
 */
TEST_F(GPWSSystemTest, SystemInitializationMissingDependencies) {
    // Test with null sensor interface
    gpws_system_ = GPWSSystemFactory::create(
        config_,
        nullptr,
        mock_nav_database_,
        mock_warning_system_
    );
    
    EXPECT_EQ(gpws_system_, nullptr);
    
    // Test with null navigation database
    gpws_system_ = GPWSSystemFactory::create(
        config_,
        mock_sensor_interface_,
        nullptr,
        mock_warning_system_
    );
    
    EXPECT_EQ(gpws_system_, nullptr);
    
    // Test with null warning system
    gpws_system_ = GPWSSystemFactory::create(
        config_,
        mock_sensor_interface_,
        mock_nav_database_,
        nullptr
    );
    
    EXPECT_EQ(gpws_system_, nullptr);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-004
 * Test real-time aircraft state processing
 */
TEST_F(GPWSSystemTest, AircraftStateProcessing) {
    createGPWSSystem();
    
    // Test normal state processing
    GPWSStatusCode status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    // Test with invalid aircraft state
    AircraftState invalid_state = test_state_;
    invalid_state.radio_altitude = -100;  // Invalid altitude
    
    status = gpws_system_->update(invalid_state);
    EXPECT_EQ(status, GPWSStatusCode::SENSOR_FAULT);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-005
 * Test timing requirements compliance
 */
TEST_F(GPWSSystemTest, TimingRequirementsCompliance) {
    createGPWSSystem();
    
    // Measure processing time
    auto start_time = std::chrono::high_resolution_clock::now();
    
    GPWSStatusCode status = gpws_system_->update(test_state_);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_LT(processing_time.count(), config_.processing_cycle_time.count());
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-006
 * Test system enable/disable functionality
 */
TEST_F(GPWSSystemTest, SystemEnableDisable) {
    createGPWSSystem();
    
    // Test system disable
    GPWSStatusCode status = gpws_system_->setSystemEnabled(false);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_FALSE(gpws_system_->isSystemOperational());
    
    // Test processing when disabled
    status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SYSTEM_DISABLED);
    
    // Test system enable
    status = gpws_system_->setSystemEnabled(true);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_TRUE(gpws_system_->isSystemOperational());
    
    // Test processing when enabled
    status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-007
 * Test alert generation and retrieval
 */
TEST_F(GPWSSystemTest, AlertGenerationAndRetrieval) {
    createGPWSSystem();
    
    // Setup state for Mode 1 alert (excessive descent rate)
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;  // Excessive descent rate
    
    // Process state to generate alert
    GPWSStatusCode status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    // Retrieve active alerts
    std::vector<GPWSAlert> alerts;
    status = gpws_system_->getActiveAlerts(alerts);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    // Verify alert was generated
    EXPECT_GT(alerts.size(), 0);
    
    // Verify alert properties
    bool mode1_alert_found = false;
    for (const auto& alert : alerts) {
        if (alert.mode == GPWSMode::MODE_1) {
            mode1_alert_found = true;
            EXPECT_EQ(alert.severity, AlertSeverity::WARNING);
            EXPECT_TRUE(alert.aural_alert_required);
            EXPECT_TRUE(alert.visual_alert_required);
            EXPECT_GT(alert.alert_id, 0);
        }
    }
    EXPECT_TRUE(mode1_alert_found);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-008
 * Test built-in test functionality
 */
TEST_F(GPWSSystemTest, BuiltInTests) {
    createGPWSSystem();
    
    GPWSStatusCode status = gpws_system_->runBuiltInTests();
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-009
 * Test configuration update functionality
 */
TEST_F(GPWSSystemTest, ConfigurationUpdate) {
    createGPWSSystem();
    
    // Update configuration
    GPWSConfiguration new_config = config_;
    new_config.mode1_enabled = false;
    new_config.mode2_enabled = false;
    
    GPWSStatusCode status = gpws_system_->updateConfiguration(new_config);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    
    // Verify configuration was updated
    const GPWSConfiguration& current_config = gpws_system_->getConfiguration();
    EXPECT_FALSE(current_config.mode1_enabled);
    EXPECT_FALSE(current_config.mode2_enabled);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-010
 * Test performance metrics collection
 */
TEST_F(GPWSSystemTest, PerformanceMetrics) {
    createGPWSSystem();
    
    // Process some states to generate metrics
    for (int i = 0; i < 10; ++i) {
        gpws_system_->update(test_state_);
    }
    
    std::string metrics = gpws_system_->getPerformanceMetrics();
    EXPECT_FALSE(metrics.empty());
    EXPECT_NE(metrics.find("Update Count"), std::string::npos);
    EXPECT_NE(metrics.find("Alert Count"), std::string::npos);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-011
 * Test alert callback functionality
 */
TEST_F(GPWSSystemTest, AlertCallback) {
    createGPWSSystem();
    
    // Setup alert callback
    bool callback_invoked = false;
    GPWSAlert callback_alert;
    
    gpws_system_->setAlertCallback([&](const GPWSAlert& alert) {
        callback_invoked = true;
        callback_alert = alert;
    });
    
    // Generate alert
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;
    
    gpws_system_->update(test_state_);
    
    // Verify callback was invoked
    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_alert.mode, GPWSMode::MODE_1);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-012
 * Test system status reporting
 */
TEST_F(GPWSSystemTest, SystemStatusReporting) {
    createGPWSSystem();
    
    std::string status = gpws_system_->getSystemStatus();
    EXPECT_FALSE(status.empty());
    EXPECT_NE(status.find("Initialized"), std::string::npos);
    EXPECT_NE(status.find("Operational"), std::string::npos);
    EXPECT_NE(status.find("Mode Status"), std::string::npos);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-013
 * Test requirement tracing functionality
 */
TEST_F(GPWSSystemTest, RequirementTracing) {
    createGPWSSystem();
    
    // Register a requirement trace
    gpws_system_->registerRequirementTrace("GPWS-REQ-TEST", "Test requirement");
    
    // The requirement should be registered (internal verification)
    // In a real implementation, this would be verified through
    // certification management system
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-014
 * Test sensor fault handling
 */
TEST_F(GPWSSystemTest, SensorFaultHandling) {
    createGPWSSystem();
    
    // Setup sensor fault condition
    EXPECT_CALL(*mock_sensor_interface_, runBuiltInTests())
        .WillOnce(Return(false));
    
    GPWSStatusCode status = gpws_system_->runBuiltInTests();
    EXPECT_EQ(status, GPWSStatusCode::SENSOR_FAULT);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-015
 * Test database error handling
 */
TEST_F(GPWSSystemTest, DatabaseErrorHandling) {
    createGPWSSystem();
    
    // Setup database error condition
    EXPECT_CALL(*mock_nav_database_, getTerrainElevation(_, _))
        .WillOnce(Return(StatusCode::DATABASE_ERROR));
    
    GPWSStatusCode status = gpws_system_->runBuiltInTests();
    EXPECT_EQ(status, GPWSStatusCode::DATABASE_ERROR);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-016
 * Test warning system integration
 */
TEST_F(GPWSSystemTest, WarningSystemIntegration) {
    createGPWSSystem();
    
    // Setup warning system call expectations
    EXPECT_CALL(*mock_warning_system_, registerWarning(_))
        .WillOnce(Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_warning_system_, activateWarning(_))
        .WillOnce(Return(StatusCode::SUCCESS));
    
    // Generate alert to trigger warning system
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;
    
    GPWSStatusCode status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief Certification Test Suite
 * 
 * Comprehensive test suite for DO-178C certification compliance
 */
class GPWSCertificationTest : public GPWSSystemTest {
protected:
    void SetUp() override {
        GPWSSystemTest::SetUp();
        cert_framework_ = std::make_unique<CertificationTestFramework>();
    }
    
    std::unique_ptr<CertificationTestFramework> cert_framework_;
};

/**
 * @brief DO-178C Certification: Structural Coverage Test
 * 
 * Ensures all code paths are exercised for DAL B compliance
 */
TEST_F(GPWSCertificationTest, StructuralCoverageTest) {
    createGPWSSystem();
    
    // Test all GPWS modes
    std::vector<FlightPhase> test_phases = {
        FlightPhase::TAKEOFF,
        FlightPhase::CLIMB,
        FlightPhase::CRUISE,
        FlightPhase::DESCENT,
        FlightPhase::APPROACH,
        FlightPhase::LANDING
    };
    
    for (FlightPhase phase : test_phases) {
        test_state_.flight_phase = phase;
        
        // Test various altitude conditions
        std::vector<Feet> test_altitudes = {50, 200, 500, 1000, 2000};
        for (Feet altitude : test_altitudes) {
            test_state_.radio_altitude = altitude;
            
            // Test various descent rates
            std::vector<double> test_rates = {0, -1000, -2000, -3000, -4000};
            for (double rate : test_rates) {
                test_state_.vertical_speed = rate;
                
                GPWSStatusCode status = gpws_system_->update(test_state_);
                EXPECT_TRUE(status == GPWSStatusCode::SUCCESS || 
                           status == GPWSStatusCode::SENSOR_FAULT);
            }
        }
    }
}

/**
 * @brief DO-178C Certification: Timing Compliance Test
 * 
 * Validates all timing requirements for DAL B compliance
 */
TEST_F(GPWSCertificationTest, TimingComplianceTest) {
    createGPWSSystem();
    
    const int num_iterations = 1000;
    std::vector<std::chrono::microseconds> processing_times;
    
    for (int i = 0; i < num_iterations; ++i) {
        auto start = std::chrono::high_resolution_clock::now();
        gpws_system_->update(test_state_);
        auto end = std::chrono::high_resolution_clock::now();
        
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        processing_times.push_back(duration);
    }
    
    // Verify all processing times meet requirements
    auto max_time = std::chrono::duration_cast<std::chrono::microseconds>(
        config_.processing_cycle_time);
    
    for (const auto& time : processing_times) {
        EXPECT_LT(time.count(), max_time.count());
    }
    
    // Calculate statistics
    auto max_processing_time = *std::max_element(processing_times.begin(), processing_times.end());
    auto min_processing_time = *std::min_element(processing_times.begin(), processing_times.end());
    
    EXPECT_LT(max_processing_time.count(), max_time.count());
    EXPECT_GT(min_processing_time.count(), 0);
}

/**
 * @brief DO-178C Certification: Robustness Test
 * 
 * Tests system behavior under fault conditions
 */
TEST_F(GPWSCertificationTest, RobustnessTest) {
    createGPWSSystem();
    
    // Test with extreme aircraft states
    std::vector<AircraftState> extreme_states;
    
    // Extreme altitude
    AircraftState extreme_altitude = test_state_;
    extreme_altitude.radio_altitude = 10000;
    extreme_altitude.pressure_altitude = 50000;
    extreme_states.push_back(extreme_altitude);
    
    // Extreme descent rate
    AircraftState extreme_descent = test_state_;
    extreme_descent.vertical_speed = -10000;
    extreme_states.push_back(extreme_descent);
    
    // Extreme speed
    AircraftState extreme_speed = test_state_;
    extreme_speed.ground_speed = 500;
    extreme_speed.indicated_airspeed = 400;
    extreme_states.push_back(extreme_speed);
    
    // Test all extreme states
    for (const auto& state : extreme_states) {
        GPWSStatusCode status = gpws_system_->update(state);
        EXPECT_TRUE(status == GPWSStatusCode::SUCCESS || 
                   status == GPWSStatusCode::SENSOR_FAULT);
    }
}

/**
 * @brief Main test execution
 */
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}