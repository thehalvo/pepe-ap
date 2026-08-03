#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "coupled_go_around_system.h"
#include "coupled_go_around_autopilot_integration.h"
#include "mock_fadec_interface.h"
#include "mock_autopilot_flight_director.h"
#include "mock_flight_control_computer.h"
#include <thread>
#include <chrono>

using namespace ap;
using namespace avionics::systems;
using namespace testing;
using namespace std::chrono_literals;

// Mock FADEC Interface
class MockFADECInterface : public FADECInterface {
public:
    MOCK_METHOD(bool, initialize, (const FADECConfig&), (override));
    MOCK_METHOD(bool, setEngineMode, (EngineMode), (override));
    MOCK_METHOD(bool, setThrustTarget, (float), (override));
    MOCK_METHOD(EngineParameters, getEngineParameters, (), (const, override));
    MOCK_METHOD(FADECStatus, getFADECStatus, (), (const, override));
    MOCK_METHOD(bool, sendCommand, (const FADECCommand&), (override));
    MOCK_METHOD(bool, isHealthy, (), (const, override));
    // Add other required mock methods...
    
    // Stub implementations for unused methods
    bool configure(const FADECConfig& config) override { return true; }
    FADECConfig getConfiguration() const override { return {}; }
    ThrustLeverPosition getThrustLeverPosition() const override { return {}; }
    EngineLimits getEngineLimits() const override { return {}; }
    bool initiateStart() override { return true; }
    bool abortStart() override { return true; }
    bool confirmLightOff() override { return true; }
    bool initiateShutdown() override { return true; }
    bool emergencyShutdown() override { return true; }
    bool enableSurgeProtection(bool enable) override { return true; }
    bool enableOverspeedProtection(bool enable) override { return true; }
    bool enableOvertempProtection(bool enable) override { return true; }
    bool deployReverser() override { return false; }
    bool stowReverser() override { return true; }
    bool isReverserDeployed() const override { return false; }
    bool runBuiltInTest() override { return true; }
    std::vector<std::string> getActiveFaults() const override { return {}; }
    void clearFault(uint32_t fault_code) override {}
    FADECPerformanceMetrics getPerformanceMetrics() const override { return {}; }
    void resetPerformanceMetrics() override {}
    void registerParameterCallback(ParameterCallback callback) override {}
    void registerStatusCallback(StatusCallback callback) override {}
    void registerFaultCallback(FaultCallback callback) override {}
};

// Mock FADEC System Manager
class MockFADECSystemManager : public FADECSystemManager {
public:
    MOCK_METHOD(bool, setAllEnginesMode, (EngineMode), (override));
    MOCK_METHOD(bool, setSymmetricThrust, (float), (override));
    MOCK_METHOD((std::map<EnginePosition, EngineParameters>), getAllEngineParameters, (), (const, override));
    MOCK_METHOD(bool, isSystemHealthy, (), (const, override));
    MOCK_METHOD(bool, enableThrustAsymmetryProtection, (bool), (override));
    
    // Stub implementations
    bool registerEngine(EnginePosition position, std::shared_ptr<FADECInterface> fadec) override { return true; }
    bool unregisterEngine(EnginePosition position) override { return true; }
    bool performAutostart() override { return true; }
    bool performAutoshutdown() override { return true; }
    std::map<EnginePosition, FADECStatus> getAllFADECStatus() const override { return {}; }
    bool enableAutoRelight(bool enable) override { return true; }
    float getThrustAsymmetry() const override { return 0.0; }
    std::vector<std::string> getSystemFaults() const override { return {}; }
    bool setAutothrottleActive(bool active) override { return true; }
    bool setAutothrottleMode(const std::string& mode) override { return true; }
    float getComputedThrustCommand() const override { return 0.0; }
};

// Test fixture
class CoupledGoAroundSystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create system under test
        go_around_system_ = std::make_shared<CoupledGoAroundSystem>();
        integration_ = std::make_unique<CoupledGoAroundAutopilotIntegration>();
        
        // Create mocks
        mock_fadec_ = std::make_shared<MockFADECSystemManager>();
        mock_autopilot_ = std::make_shared<MockAutopilotFlightDirector>();
        mock_fcc_ = std::make_shared<MockFlightControlComputer>();
        
        // Default configuration
        config_ = CoupledGoAroundConfig{};
        config_.toga_thrust_pct = 95.0;
        config_.initial_pitch_target_deg = 15.0;
        config_.max_activation_time_ms = 200.0;
        config_.max_thrust_response_ms = 1000.0;
        
        // Initialize system
        ASSERT_EQ(go_around_system_->initialize(config_), StatusCode::SUCCESS);
        go_around_system_->setFADECInterface(mock_fadec_);
        go_around_system_->setAutopilotInterface(mock_autopilot_);
    }
    
    AircraftState createApproachState() {
        AircraftState state{};
        state.altitude = 500.0;
        state.radar_altitude = 450.0;
        state.airspeed = 130.0;
        state.airspeed_reference = 125.0;
        state.attitude.pitch = -3.0;
        state.attitude.roll = 0.0;
        state.vertical_speed = -700.0;
        state.gear_down = true;
        state.flaps_configured = true;
        state.flap_position_deg = 30.0;
        state.thrust_setting_pct = 40.0;
        state.on_ground = false;
        return state;
    }
    
    SensorData createValidSensorData(const AircraftState& state) {
        SensorData data{};
        data.state = state;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.gps_valid = true;
        data.radio_altimeter_valid = true;
        data.timestamp = std::chrono::steady_clock::now();
        return data;
    }
    
    // Test objects
    std::shared_ptr<CoupledGoAroundSystem> go_around_system_;
    std::unique_ptr<CoupledGoAroundAutopilotIntegration> integration_;
    std::shared_ptr<MockFADECSystemManager> mock_fadec_;
    std::shared_ptr<MockAutopilotFlightDirector> mock_autopilot_;
    std::shared_ptr<MockFlightControlComputer> mock_fcc_;
    CoupledGoAroundConfig config_;
};

// Test basic initialization
TEST_F(CoupledGoAroundSystemTest, InitializationTest) {
    CoupledGoAroundSystem system;
    
    // Test with valid config
    EXPECT_EQ(system.initialize(config_), StatusCode::SUCCESS);
    
    // Test with invalid thrust setting
    CoupledGoAroundConfig bad_config = config_;
    bad_config.toga_thrust_pct = 150.0; // Invalid
    EXPECT_EQ(system.initialize(bad_config), StatusCode::ERROR_INVALID_PARAMETER);
    
    // Test with invalid timing
    bad_config = config_;
    bad_config.max_activation_time_ms = 500.0; // Too slow
    EXPECT_EQ(system.initialize(bad_config), StatusCode::ERROR_TIMING_VIOLATION);
}

// Test go-around activation
TEST_F(CoupledGoAroundSystemTest, ActivationTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Update system first
    ASSERT_EQ(go_around_system_->update(state, sensor_data), StatusCode::SUCCESS);
    
    // Test successful activation
    EXPECT_EQ(go_around_system_->activateGoAround(true), StatusCode::SUCCESS);
    EXPECT_TRUE(go_around_system_->isActive());
    EXPECT_EQ(go_around_system_->getCurrentPhase(), CoupledGoAroundPhase::INITIATION);
    
    // Test duplicate activation
    EXPECT_EQ(go_around_system_->activateGoAround(true), StatusCode::ERROR_ALREADY_EXISTS);
}

// Test phase transitions
TEST_F(CoupledGoAroundSystemTest, PhaseTransitionTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Activate go-around
    go_around_system_->update(state, sensor_data);
    ASSERT_EQ(go_around_system_->activateGoAround(true), StatusCode::SUCCESS);
    
    // Simulate phase progression
    for (int i = 0; i < 50; i++) { // 1 second at 50Hz
        go_around_system_->update(state, sensor_data);
        std::this_thread::sleep_for(20ms);
    }
    
    // Should have transitioned past initiation
    EXPECT_NE(go_around_system_->getCurrentPhase(), CoupledGoAroundPhase::INITIATION);
    
    // Simulate thrust advancement
    state.thrust_setting_pct = 95.0;
    sensor_data = createValidSensorData(state);
    
    for (int i = 0; i < 25; i++) { // 0.5 seconds
        go_around_system_->update(state, sensor_data);
        std::this_thread::sleep_for(20ms);
    }
    
    // Should be in rotation or beyond
    auto phase = go_around_system_->getCurrentPhase();
    EXPECT_TRUE(phase == CoupledGoAroundPhase::ROTATION || 
                phase == CoupledGoAroundPhase::CLIMB_ESTABLISHED);
}

// Test thrust management
TEST_F(CoupledGoAroundSystemTest, ThrustManagementTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Set up FADEC expectations
    EXPECT_CALL(*mock_fadec_, setAllEnginesMode(EngineMode::GO_AROUND))
        .Times(AtLeast(1))
        .WillRepeatedly(Return(true));
    
    EXPECT_CALL(*mock_fadec_, setSymmetricThrust(_))
        .Times(AtLeast(1))
        .WillRepeatedly(Return(true));
    
    // Activate and update
    go_around_system_->update(state, sensor_data);
    go_around_system_->activateGoAround(true);
    
    // Get FADEC command
    auto fadec_cmd = go_around_system_->getFADECCommand();
    EXPECT_EQ(fadec_cmd.requested_mode, EngineMode::GO_AROUND);
    EXPECT_NEAR(fadec_cmd.thrust_command_percent, config_.toga_thrust_pct, 5.0);
    EXPECT_TRUE(fadec_cmd.auto_throttle_engaged);
    EXPECT_TRUE(fadec_cmd.continuous_ignition);
}

// Test control command generation
TEST_F(CoupledGoAroundSystemTest, ControlCommandTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Activate go-around
    go_around_system_->update(state, sensor_data);
    go_around_system_->activateGoAround(true);
    
    // Update several times
    for (int i = 0; i < 10; i++) {
        go_around_system_->update(state, sensor_data);
    }
    
    // Get control commands
    auto commands = go_around_system_->getControlCommands();
    EXPECT_TRUE(commands.valid);
    EXPECT_GT(commands.pitch_angle_command, 0.0); // Positive pitch for climb
    EXPECT_NEAR(commands.bank_angle_command, 0.0, 5.0); // Wings level
}

// Test configuration management
TEST_F(CoupledGoAroundSystemTest, ConfigurationManagementTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Enable auto configuration
    config_.auto_configuration_management = true;
    go_around_system_->initialize(config_);
    
    // Activate go-around
    go_around_system_->update(state, sensor_data);
    go_around_system_->activateGoAround(true);
    
    // Simulate climb with positive rate
    state.altitude = 600.0;
    state.radar_altitude = 550.0;
    state.vertical_speed = 1200.0;
    state.attitude.pitch = 15.0;
    state.thrust_setting_pct = config_.toga_thrust_pct;
    sensor_data = createValidSensorData(state);
    
    // Update until gear retraction should occur
    for (int i = 0; i < 50; i++) {
        go_around_system_->update(state, sensor_data);
        state.altitude += 2.0; // Climbing
        state.radar_altitude += 2.0;
        std::this_thread::sleep_for(20ms);
    }
    
    auto status = go_around_system_->getStatus();
    EXPECT_TRUE(status.gear_retraction_commanded);
}

// Test single engine go-around
TEST_F(CoupledGoAroundSystemTest, SingleEngineGoAroundTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Simulate engine failure (asymmetric thrust)
    std::map<EnginePosition, EngineParameters> engine_params;
    EngineParameters left_engine{};
    left_engine.thrust_n = 50000.0;
    left_engine.engine_running = true;
    left_engine.n1_percent = 95.0;
    
    EngineParameters right_engine{};
    right_engine.thrust_n = 0.0; // Failed
    right_engine.engine_running = false;
    right_engine.n1_percent = 0.0;
    
    engine_params[EnginePosition::LEFT_OUTBOARD] = left_engine;
    engine_params[EnginePosition::RIGHT_OUTBOARD] = right_engine;
    
    EXPECT_CALL(*mock_fadec_, getAllEngineParameters())
        .WillRepeatedly(Return(engine_params));
    
    // Allow single engine TOGA
    config_.allow_single_engine_toga = true;
    go_around_system_->initialize(config_);
    go_around_system_->setFADECInterface(mock_fadec_);
    
    // Activate go-around
    go_around_system_->update(state, sensor_data);
    go_around_system_->activateGoAround(true);
    
    // Update and check reduced targets
    for (int i = 0; i < 20; i++) {
        go_around_system_->update(state, sensor_data);
    }
    
    auto status = go_around_system_->getStatus();
    EXPECT_LE(status.target_pitch_deg, 12.0); // Reduced pitch for single engine
}

// Test timing requirements
TEST_F(CoupledGoAroundSystemTest, TimingRequirementsTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Activate go-around
    auto start_time = std::chrono::steady_clock::now();
    go_around_system_->update(state, sensor_data);
    go_around_system_->activateGoAround(true);
    
    // Verify activation timing
    auto activation_time = std::chrono::steady_clock::now() - start_time;
    EXPECT_LT(std::chrono::duration_cast<std::chrono::milliseconds>(activation_time).count(), 
              config_.max_activation_time_ms);
    
    // Test update rate
    std::vector<std::chrono::steady_clock::time_point> update_times;
    for (int i = 0; i < 100; i++) {
        update_times.push_back(std::chrono::steady_clock::now());
        go_around_system_->update(state, sensor_data);
        std::this_thread::sleep_for(18ms); // Slightly faster than 50Hz
    }
    
    // Verify update rate compliance
    for (size_t i = 1; i < update_times.size(); i++) {
        auto delta = update_times[i] - update_times[i-1];
        auto delta_ms = std::chrono::duration_cast<std::chrono::milliseconds>(delta).count();
        EXPECT_GE(delta_ms, 1000.0 / config_.control_update_rate_hz - 5); // Allow 5ms tolerance
    }
}

// Test altitude constraints
TEST_F(CoupledGoAroundSystemTest, AltitudeConstraintsTest) {
    auto state = createApproachState();
    state.radar_altitude = 30.0; // Below minimum
    auto sensor_data = createValidSensorData(state);
    
    // Should not allow go-around below minimum altitude
    go_around_system_->update(state, sensor_data);
    EXPECT_EQ(go_around_system_->activateGoAround(true), StatusCode::ERROR_INVALID_PARAMETER);
    
    // Increase altitude
    state.radar_altitude = 100.0;
    sensor_data = createValidSensorData(state);
    go_around_system_->update(state, sensor_data);
    EXPECT_EQ(go_around_system_->activateGoAround(true), StatusCode::SUCCESS);
}

// Test performance metrics
TEST_F(CoupledGoAroundSystemTest, PerformanceMetricsTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Reset metrics
    go_around_system_->resetPerformanceMetrics();
    auto metrics = go_around_system_->getPerformanceMetrics();
    EXPECT_EQ(metrics.total_activations, 0);
    
    // Perform go-around
    go_around_system_->update(state, sensor_data);
    go_around_system_->activateGoAround(true);
    
    // Simulate complete go-around
    state.thrust_setting_pct = 95.0;
    state.attitude.pitch = 15.0;
    state.vertical_speed = 1500.0;
    
    for (int i = 0; i < 200; i++) { // 4 seconds
        state.altitude += state.vertical_speed / 60.0 / 50.0; // Update altitude
        sensor_data = createValidSensorData(state);
        go_around_system_->update(state, sensor_data);
        std::this_thread::sleep_for(20ms);
    }
    
    // Check metrics
    metrics = go_around_system_->getPerformanceMetrics();
    EXPECT_EQ(metrics.total_activations, 1);
    EXPECT_GT(metrics.average_thrust_response_ms, 0.0);
    EXPECT_GT(metrics.average_climb_rate_fpm, 0.0);
}

// Test deactivation and pilot override
TEST_F(CoupledGoAroundSystemTest, DeactivationTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    // Activate go-around
    go_around_system_->update(state, sensor_data);
    go_around_system_->activateGoAround(true);
    ASSERT_TRUE(go_around_system_->isActive());
    
    // Deactivate
    EXPECT_EQ(go_around_system_->deactivateGoAround(), StatusCode::SUCCESS);
    EXPECT_FALSE(go_around_system_->isActive());
    EXPECT_EQ(go_around_system_->getCurrentPhase(), CoupledGoAroundPhase::INACTIVE);
    
    // Check metrics show pilot intervention
    auto metrics = go_around_system_->getPerformanceMetrics();
    EXPECT_EQ(metrics.pilot_interventions, 1);
}

// Test autopilot integration
TEST_F(CoupledGoAroundSystemTest, AutopilotIntegrationTest) {
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    ASSERT_EQ(go_around_system_->update(state, sensor_data), StatusCode::SUCCESS);

    // Initialize integration
    ASSERT_EQ(integration_->initialize(go_around_system_, mock_autopilot_, 
                                     mock_fcc_, mock_fadec_), StatusCode::SUCCESS);
    
    // Set up mock expectations
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillOnce(Return(AutopilotMode::APPROACH))
        .WillOnce(Return(AutopilotMode::APPROACH))
        .WillOnce(Return(AutopilotMode::APPROACH))
        .WillRepeatedly(Return(AutopilotMode::GO_AROUND));
    
    EXPECT_CALL(*mock_autopilot_, requestModeChange(AutopilotMode::GO_AROUND))
        .WillOnce(Return(StatusCode::SUCCESS));
    
    EXPECT_CALL(*mock_autopilot_, isHealthy())
        .WillRepeatedly(Return(true));
    
    EXPECT_CALL(*mock_fcc_, isHealthy())
        .WillRepeatedly(Return(true));
    
    EXPECT_CALL(*mock_fadec_, isSystemHealthy())
        .WillRepeatedly(Return(true));
    
    // Test activation through integration
    EXPECT_TRUE(integration_->isReadyForGoAround());
    EXPECT_EQ(integration_->activateCoupledGoAround(true), StatusCode::SUCCESS);
    EXPECT_EQ(integration_->getState(), GoAroundIntegrationState::ARMING);
}

// Test certification evidence generation
TEST_F(CoupledGoAroundSystemTest, CertificationEvidenceTest) {
    // Perform some operations
    auto state = createApproachState();
    auto sensor_data = createValidSensorData(state);
    
    go_around_system_->update(state, sensor_data);
    go_around_system_->activateGoAround(true);
    
    for (int i = 0; i < 50; i++) {
        go_around_system_->update(state, sensor_data);
    }
    
    go_around_system_->deactivateGoAround();
    
    // Generate evidence
    std::string filename = "test_cert_evidence.txt";
    EXPECT_TRUE(go_around_system_->generateCertificationEvidence(filename));
    
    // Verify file exists
    std::ifstream file(filename);
    EXPECT_TRUE(file.is_open());
    
    // Clean up
    file.close();
    std::remove(filename.c_str());
}

// Test built-in test
TEST_F(CoupledGoAroundSystemTest, BuiltInTestTest) {
    // Valid configuration should pass
    EXPECT_EQ(go_around_system_->runBuiltInTest(), BITResult::PASS);
    
    // Invalid configuration should fail
    CoupledGoAroundSystem bad_system;
    CoupledGoAroundConfig bad_config = config_;
    bad_config.toga_thrust_pct = 25.0; // Too low
    bad_system.initialize(bad_config);
    EXPECT_EQ(bad_system.runBuiltInTest(), BITResult::FAIL);
}
