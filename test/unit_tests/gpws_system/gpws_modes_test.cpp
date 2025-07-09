/*
 * GPWS Mode Processors Unit Tests
 * 
 * Comprehensive unit test suite for GPWS mode processors with
 * DO-178C DAL B compliance validation and individual mode testing.
 * 
 * @file gpws_modes_test.cpp
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <memory>
#include <vector>

#include "gpws_modes.h"
#include "certification_test_framework.h"

using namespace autopilot::gpws;
using namespace testing;

/**
 * @brief Mock Navigation Database for Mode Testing
 */
class MockNavigationDatabase : public NavigationDatabaseManager {
public:
    MOCK_METHOD(StatusCode, getTerrainElevation, (const Position&, Feet&), (const, override));
    MOCK_METHOD(StatusCode, assessTerrainThreats, (const Position&, Feet, Degrees, Knots, std::vector<TerrainAlert>&), (const, override));
    MOCK_METHOD(bool, isInitialized, (), (const, override));
    MOCK_METHOD(std::string, getPerformanceMetrics, (), (const, override));
};

/**
 * @brief GPWS Mode Test Fixture
 */
class GPWSModeTest : public Test {
protected:
    void SetUp() override {
        mock_nav_database_ = std::make_shared<MockNavigationDatabase>();
        
        // Setup default mock behavior
        EXPECT_CALL(*mock_nav_database_, getTerrainElevation(_, _))
            .WillRepeatedly(DoAll(SetArgReferee<1>(1000), Return(StatusCode::SUCCESS)));
        EXPECT_CALL(*mock_nav_database_, isInitialized())
            .WillRepeatedly(Return(true));
        
        config_ = GPWSConfiguration();
        setupTestAircraftState();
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
    
    std::shared_ptr<MockNavigationDatabase> mock_nav_database_;
    GPWSConfiguration config_;
    AircraftState test_state_;
};

/**
 * @brief Mode 1 Processor Tests - Excessive Descent Rate
 */
class Mode1ProcessorTest : public GPWSModeTest {
protected:
    void SetUp() override {
        GPWSModeTest::SetUp();
        mode1_processor_ = std::make_unique<Mode1Processor>();
        mode1_processor_->initialize(config_, mock_nav_database_);
    }
    
    std::unique_ptr<Mode1Processor> mode1_processor_;
};

/**
 * @brief DO-178C Requirement: MODE1-REQ-001
 * Test Mode 1 initialization and configuration
 */
TEST_F(Mode1ProcessorTest, InitializationAndConfiguration) {
    EXPECT_EQ(mode1_processor_->getMode(), GPWSMode::MODE_1);
    EXPECT_TRUE(mode1_processor_->isEnabled());
    
    // Test configuration update
    GPWSConfiguration new_config = config_;
    new_config.mode1_enabled = false;
    new_config.mode1_threshold_high = 3000;
    new_config.mode1_threshold_low = 1500;
    
    GPWSStatusCode status = mode1_processor_->updateConfiguration(new_config);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_FALSE(mode1_processor_->isEnabled());
}

/**
 * @brief DO-178C Requirement: MODE1-REQ-002
 * Test Mode 1 alert generation for excessive descent rate
 */
TEST_F(Mode1ProcessorTest, ExcessiveDescentRateAlert) {
    // Setup approach phase with excessive descent rate
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;  // Excessive descent rate
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode1_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 1);
    EXPECT_EQ(alerts[0].mode, GPWSMode::MODE_1);
    EXPECT_EQ(alerts[0].severity, AlertSeverity::WARNING);
    EXPECT_EQ(alerts[0].message, "EXCESSIVE DESCENT RATE");
    EXPECT_EQ(alerts[0].aural_message, "SINK RATE, SINK RATE");
    EXPECT_TRUE(alerts[0].aural_alert_required);
    EXPECT_TRUE(alerts[0].visual_alert_required);
}

/**
 * @brief DO-178C Requirement: MODE1-REQ-003
 * Test Mode 1 no alert for normal descent rate
 */
TEST_F(Mode1ProcessorTest, NormalDescentRateNoAlert) {
    // Setup approach phase with normal descent rate
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -800;  // Normal descent rate
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode1_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 0);
}

/**
 * @brief DO-178C Requirement: MODE1-REQ-004
 * Test Mode 1 inactive in non-approach phases
 */
TEST_F(Mode1ProcessorTest, InactiveInNonApproachPhases) {
    // Setup cruise phase with excessive descent rate
    test_state_.flight_phase = FlightPhase::CRUISE;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode1_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 0);
}

/**
 * @brief DO-178C Requirement: MODE1-REQ-005
 * Test Mode 1 built-in tests
 */
TEST_F(Mode1ProcessorTest, BuiltInTests) {
    GPWSStatusCode status = mode1_processor_->runBuiltInTests();
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief Mode 2 Processor Tests - Excessive Terrain Closure Rate
 */
class Mode2ProcessorTest : public GPWSModeTest {
protected:
    void SetUp() override {
        GPWSModeTest::SetUp();
        mode2_processor_ = std::make_unique<Mode2Processor>();
        mode2_processor_->initialize(config_, mock_nav_database_);
    }
    
    std::unique_ptr<Mode2Processor> mode2_processor_;
};

/**
 * @brief DO-178C Requirement: MODE2-REQ-001
 * Test Mode 2 initialization and configuration
 */
TEST_F(Mode2ProcessorTest, InitializationAndConfiguration) {
    EXPECT_EQ(mode2_processor_->getMode(), GPWSMode::MODE_2);
    EXPECT_TRUE(mode2_processor_->isEnabled());
    
    // Test configuration update
    GPWSConfiguration new_config = config_;
    new_config.mode2_enabled = false;
    new_config.mode2_threshold = 2000;
    
    GPWSStatusCode status = mode2_processor_->updateConfiguration(new_config);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_FALSE(mode2_processor_->isEnabled());
}

/**
 * @brief DO-178C Requirement: MODE2-REQ-002
 * Test Mode 2 alert generation for excessive terrain closure rate
 */
TEST_F(Mode2ProcessorTest, ExcessiveTerrainClosureRateAlert) {
    // Setup conditions for terrain closure rate alert
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 1000;  // Below threshold
    test_state_.vertical_speed = -2500;  // High descent rate
    test_state_.ground_speed = 150;
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode2_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 1);
    EXPECT_EQ(alerts[0].mode, GPWSMode::MODE_2);
    EXPECT_EQ(alerts[0].severity, AlertSeverity::WARNING);
    EXPECT_EQ(alerts[0].message, "EXCESSIVE TERRAIN CLOSURE RATE");
    EXPECT_EQ(alerts[0].aural_message, "TERRAIN, TERRAIN");
}

/**
 * @brief DO-178C Requirement: MODE2-REQ-003
 * Test Mode 2 inactive in takeoff and climb phases
 */
TEST_F(Mode2ProcessorTest, InactiveInTakeoffAndClimb) {
    // Test takeoff phase
    test_state_.flight_phase = FlightPhase::TAKEOFF;
    test_state_.radio_altitude = 1000;
    test_state_.vertical_speed = -2500;
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode2_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 0);
    
    // Test climb phase
    test_state_.flight_phase = FlightPhase::CLIMB;
    status = mode2_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 0);
}

/**
 * @brief Mode 3 Processor Tests - Altitude Loss After Takeoff
 */
class Mode3ProcessorTest : public GPWSModeTest {
protected:
    void SetUp() override {
        GPWSModeTest::SetUp();
        mode3_processor_ = std::make_unique<Mode3Processor>();
        mode3_processor_->initialize(config_, mock_nav_database_);
    }
    
    std::unique_ptr<Mode3Processor> mode3_processor_;
};

/**
 * @brief DO-178C Requirement: MODE3-REQ-001
 * Test Mode 3 takeoff detection
 */
TEST_F(Mode3ProcessorTest, TakeoffDetection) {
    // Setup takeoff conditions
    test_state_.flight_phase = FlightPhase::TAKEOFF;
    test_state_.radio_altitude = 100;
    test_state_.vertical_speed = 1000;  // Climbing
    test_state_.ground_speed = 100;
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode3_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    // No alert expected during normal takeoff
    EXPECT_EQ(alerts.size(), 0);
}

/**
 * @brief DO-178C Requirement: MODE3-REQ-002
 * Test Mode 3 altitude loss alert after takeoff
 */
TEST_F(Mode3ProcessorTest, AltitudeLossAfterTakeoffAlert) {
    // First, simulate takeoff
    test_state_.flight_phase = FlightPhase::TAKEOFF;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = 1000;
    test_state_.ground_speed = 100;
    
    std::vector<GPWSAlert> alerts;
    mode3_processor_->processState(test_state_, alerts);
    
    // Now simulate altitude loss
    test_state_.flight_phase = FlightPhase::CLIMB;
    test_state_.radio_altitude = 250;  // Significant altitude loss
    test_state_.vertical_speed = -500;  // Descending
    
    GPWSStatusCode status = mode3_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 1);
    EXPECT_EQ(alerts[0].mode, GPWSMode::MODE_3);
    EXPECT_EQ(alerts[0].severity, AlertSeverity::WARNING);
    EXPECT_EQ(alerts[0].message, "ALTITUDE LOSS AFTER TAKEOFF");
    EXPECT_EQ(alerts[0].aural_message, "DON'T SINK");
}

/**
 * @brief Mode 4 Processor Tests - Unsafe Terrain Clearance
 */
class Mode4ProcessorTest : public GPWSModeTest {
protected:
    void SetUp() override {
        GPWSModeTest::SetUp();
        mode4_processor_ = std::make_unique<Mode4Processor>();
        mode4_processor_->initialize(config_, mock_nav_database_);
    }
    
    std::unique_ptr<Mode4Processor> mode4_processor_;
};

/**
 * @brief DO-178C Requirement: MODE4-REQ-001
 * Test Mode 4 unsafe terrain clearance alert
 */
TEST_F(Mode4ProcessorTest, UnsafeTerrainClearanceAlert) {
    // Setup high terrain ahead
    EXPECT_CALL(*mock_nav_database_, getTerrainElevation(_, _))
        .WillOnce(DoAll(SetArgReferee<1>(1000), Return(StatusCode::SUCCESS)))  // Current position
        .WillOnce(DoAll(SetArgReferee<1>(1800), Return(StatusCode::SUCCESS))); // Position ahead
    
    test_state_.flight_phase = FlightPhase::CRUISE;
    test_state_.radio_altitude = 1000;
    test_state_.track_angle = 90;
    test_state_.ground_speed = 150;
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode4_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 1);
    EXPECT_EQ(alerts[0].mode, GPWSMode::MODE_4);
    EXPECT_EQ(alerts[0].severity, AlertSeverity::WARNING);
    EXPECT_EQ(alerts[0].message, "UNSAFE TERRAIN CLEARANCE");
    EXPECT_EQ(alerts[0].aural_message, "TOO LOW TERRAIN");
}

/**
 * @brief Mode 5 Processor Tests - Excessive Descent Below Glideslope
 */
class Mode5ProcessorTest : public GPWSModeTest {
protected:
    void SetUp() override {
        GPWSModeTest::SetUp();
        mode5_processor_ = std::make_unique<Mode5Processor>();
        mode5_processor_->initialize(config_, mock_nav_database_);
    }
    
    std::unique_ptr<Mode5Processor> mode5_processor_;
};

/**
 * @brief DO-178C Requirement: MODE5-REQ-001
 * Test Mode 5 glideslope deviation alert
 */
TEST_F(Mode5ProcessorTest, GlideslopeDeviationAlert) {
    // Setup approach with glideslope deviation
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.glideslope_valid = true;
    test_state_.glideslope_deviation = -2.5;  // Below glideslope
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode5_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 1);
    EXPECT_EQ(alerts[0].mode, GPWSMode::MODE_5);
    EXPECT_EQ(alerts[0].severity, AlertSeverity::WARNING);
    EXPECT_EQ(alerts[0].message, "EXCESSIVE DESCENT BELOW GLIDESLOPE");
    EXPECT_EQ(alerts[0].aural_message, "GLIDESLOPE");
}

/**
 * @brief DO-178C Requirement: MODE5-REQ-002
 * Test Mode 5 inactive when glideslope invalid
 */
TEST_F(Mode5ProcessorTest, InactiveWhenGlideslopeInvalid) {
    // Setup approach with invalid glideslope
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.glideslope_valid = false;
    test_state_.glideslope_deviation = -2.5;
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode5_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 0);
}

/**
 * @brief Mode 6 Processor Tests - Callouts and Advisory Messages
 */
class Mode6ProcessorTest : public GPWSModeTest {
protected:
    void SetUp() override {
        GPWSModeTest::SetUp();
        mode6_processor_ = std::make_unique<Mode6Processor>();
        mode6_processor_->initialize(config_, mock_nav_database_);
    }
    
    std::unique_ptr<Mode6Processor> mode6_processor_;
};

/**
 * @brief DO-178C Requirement: MODE6-REQ-001
 * Test Mode 6 altitude callouts
 */
TEST_F(Mode6ProcessorTest, AltitudeCallouts) {
    // Setup approach with altitude for callout
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;  // Should trigger 500 ft callout
    test_state_.vertical_speed = -800;  // Descending
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode6_processor_->processState(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 1);
    EXPECT_EQ(alerts[0].mode, GPWSMode::MODE_6);
    EXPECT_EQ(alerts[0].severity, AlertSeverity::ADVISORY);
    EXPECT_EQ(alerts[0].message, "500 FEET");
    EXPECT_EQ(alerts[0].aural_message, "500");
    EXPECT_TRUE(alerts[0].aural_alert_required);
    EXPECT_FALSE(alerts[0].visual_alert_required);
}

/**
 * @brief DO-178C Requirement: MODE6-REQ-002
 * Test Mode 6 callout only once per altitude
 */
TEST_F(Mode6ProcessorTest, CalloutOnlyOncePerAltitude) {
    // Setup approach with altitude for callout
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -800;
    
    std::vector<GPWSAlert> alerts;
    
    // First call should generate callout
    GPWSStatusCode status = mode6_processor_->processState(test_state_, alerts);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 1);
    
    // Second call at same altitude should not generate callout
    alerts.clear();
    status = mode6_processor_->processState(test_state_, alerts);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_EQ(alerts.size(), 0);
}

/**
 * @brief GPWS Mode Manager Tests
 */
class GPWSModeManagerTest : public GPWSModeTest {
protected:
    void SetUp() override {
        GPWSModeTest::SetUp();
        mode_manager_ = std::make_unique<GPWSModeManager>();
        mode_manager_->initialize(config_, mock_nav_database_);
    }
    
    std::unique_ptr<GPWSModeManager> mode_manager_;
};

/**
 * @brief DO-178C Requirement: MANAGER-REQ-001
 * Test mode manager initialization
 */
TEST_F(GPWSModeManagerTest, Initialization) {
    GPWSStatusCode status = mode_manager_->initialize(config_, mock_nav_database_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Requirement: MANAGER-REQ-002
 * Test mode manager processes all modes
 */
TEST_F(GPWSModeManagerTest, ProcessAllModes) {
    // Setup state that should trigger multiple modes
    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;  // Should trigger Mode 1
    test_state_.glideslope_valid = true;
    test_state_.glideslope_deviation = -2.5;  // Should trigger Mode 5
    
    std::vector<GPWSAlert> alerts;
    GPWSStatusCode status = mode_manager_->processAllModes(test_state_, alerts);
    
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_GT(alerts.size(), 0);
    
    // Check that alerts are sorted by severity
    for (size_t i = 1; i < alerts.size(); ++i) {
        EXPECT_GE(alerts[i-1].severity, alerts[i].severity);
    }
}

/**
 * @brief DO-178C Requirement: MANAGER-REQ-003
 * Test mode manager configuration updates
 */
TEST_F(GPWSModeManagerTest, ConfigurationUpdate) {
    GPWSConfiguration new_config = config_;
    new_config.mode1_enabled = false;
    new_config.mode2_enabled = false;
    
    GPWSStatusCode status = mode_manager_->updateConfiguration(new_config);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Requirement: MANAGER-REQ-004
 * Test mode manager built-in tests
 */
TEST_F(GPWSModeManagerTest, BuiltInTests) {
    GPWSStatusCode status = mode_manager_->runBuiltInTests();
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Requirement: MANAGER-REQ-005
 * Test mode manager performance metrics
 */
TEST_F(GPWSModeManagerTest, PerformanceMetrics) {
    // Process some states to generate metrics
    for (int i = 0; i < 5; ++i) {
        std::vector<GPWSAlert> alerts;
        mode_manager_->processAllModes(test_state_, alerts);
    }
    
    std::string metrics = mode_manager_->getPerformanceMetrics();
    EXPECT_FALSE(metrics.empty());
    EXPECT_NE(metrics.find("Mode Manager"), std::string::npos);
}

/**
 * @brief DO-178C Requirement: MANAGER-REQ-006
 * Test mode manager get specific mode processor
 */
TEST_F(GPWSModeManagerTest, GetModeProcessor) {
    auto mode1_processor = mode_manager_->getModeProcessor(GPWSMode::MODE_1);
    EXPECT_NE(mode1_processor, nullptr);
    EXPECT_EQ(mode1_processor->getMode(), GPWSMode::MODE_1);
    
    auto mode2_processor = mode_manager_->getModeProcessor(GPWSMode::MODE_2);
    EXPECT_NE(mode2_processor, nullptr);
    EXPECT_EQ(mode2_processor->getMode(), GPWSMode::MODE_2);
}

/**
 * @brief Main test execution
 */
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}